//! 電流制御と電圧モードの状態管理。UART 送信完了を待たずに進める。
mod current_test;
mod open_loop;

use crate::adc_stats::{AdcReport, AdcStats};
use crate::commands::Command;
use crate::current::{Controller, HZ, Sensors};
use crate::field::{COUNTS, TURN, cdeg, currents, phases};
use crate::i2c::{self, Request, Transfer};
use crate::{Board, EN_SETTLE_TICKS, SYSCLK_HZ, TICKS_PER_SECOND as SECOND};
use core::fmt::{self, Write};
use core::task::Poll;

const PERIOD: u64 = SECOND / HZ as u64;
const ANGLE_PERIOD: u64 = SECOND / 1000;

#[derive(Default, Debug, PartialEq, Copy, Clone)]
enum Mode {
    #[default]
    Idle,
    Zero,
    Test,
    OpenLoop,
    Align,
    Current,
}

#[derive(Default, Debug, PartialEq, Copy, Clone)]
enum Stage {
    #[default]
    Off,
    PhasesLow,
    Pwm,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fault {
    Pwm,
    Deadline,
    I2c(i2c::Error),
    Magnet,
    Alignment,
    Uart,
    Adc(&'static str),
    UnstableZero,
    SensorRange,
    AdcRail,
    Overcurrent,
    PhaseSum,
    ZeroDrift,
    Tracking,
    TestSignal,
    TestWiring,
}

#[derive(Default)]
struct Alignment {
    travel: i32,
    hold: Option<u64>,
    min: i32,
    max: i32,
}

impl Alignment {
    fn check(&mut self, now: u64, pairs: i32, direction: i32) -> Result<bool, Fault> {
        let held = now - *self.hold.get_or_insert(now);
        if held >= SECOND * 4 / 10 {
            self.min = self.min.min(self.travel);
            self.max = self.max.max(self.travel);
        }
        if held < SECOND / 2 {
            return Ok(false);
        }
        let distance = self.travel.abs();
        let estimate = (COUNTS + distance / 2).checked_div(distance);
        let travel = self.travel * pairs * direction;
        if estimate != Some(pairs)
            || (travel - COUNTS).abs() > COUNTS / 8
            || (self.max - self.min) * pairs > COUNTS / 36
        {
            return Err(Fault::Alignment);
        }
        Ok(true)
    }
}

#[derive(Default)]
pub struct Motor {
    mode: Mode,
    stage: Stage,
    ready_at: u64,
    hold_polls: u32,
    pairs: i32,
    direction: i32,
    offset: Option<i32>,
    align: Alignment,
    sensors: Sensors,
    test: current_test::CurrentTest,
    field: crate::voltage::Field,
    pending_amp: Option<i32>,
    stats: AdcStats,
    control: Controller,
    target: i32,
    reference: [i32; 2],
    sample: Option<[u16; 3]>,
    ma: Option<[i32; 3]>,
    dq: [i32; 2],
    voltage: [i32; 2],
    duty: [u32; 3],
    tracking_errors: u32,
    raw: i32,
    status: u8,
    transfer: Option<Transfer>,
    next_angle: u64,
    start: u64,
    next: u64,
    max_cycle_us: u64,
    fault: Option<Fault>,
}

impl Motor {
    pub fn new() -> Self {
        Self {
            direction: 1,
            ..Self::default()
        }
    }

    fn electrical(&self) -> i32 {
        (self.direction * self.raw * (TURN / COUNTS) * self.pairs - self.offset.unwrap_or(0))
            .rem_euclid(TURN)
    }

    pub fn adc_read(&self, board: &mut impl Board) -> Result<AdcReport, &'static str> {
        let zero = self.sensors.zero;
        let (raw, ma) = if self.stage != Stage::Off {
            // 制御周期で同時に取得・換算した値を使い、追加変換は行わない。
            (self.sample.ok_or("no current sample")?, self.ma)
        } else {
            let raw = board.read_adc()?;
            (raw, self.sensors.measure(raw).ok())
        };
        Ok(AdcReport::Sample { raw, zero, ma })
    }

    pub fn adc_stat(&self) -> AdcReport {
        AdcReport::Stats(self.stats)
    }

    pub fn adc_sync_test(&mut self, board: &mut impl Board, out: &mut impl Write) -> fmt::Result {
        if self.mode != Mode::Idle || self.stage != Stage::Off {
            return out.write_str("error: foc_stop first\r\n");
        }
        board.disable();
        if !board.phases_low(false)
            || !board.pwm_init()
            || !board.start_timer(false)
            || !board.sync_only_ok(false)
        {
            self.fail(board, Fault::Pwm);
            return out.write_str("error: TIMER3 sync setup or GPIO mismatch\r\n");
        }
        // 駆動前と同じ ADC0・DMA0 経路を通し、EN と三相を一度も有効にしない。
        let sample = board.read_adc();
        let pins_ok = board.sync_only_ok(false);
        board.disable();
        if !pins_ok || !board.phases_low(false) {
            self.fail(board, Fault::Pwm);
            return out.write_str("error: TIMER3 sync shutdown or GPIO mismatch\r\n");
        }
        let status = board.sync_status();
        let result = sample.and_then(|raw| {
            if status.is_some_and(crate::AdcSyncStatus::valid) {
                Ok(raw)
            } else {
                Err("ADC sync flags mismatch")
            }
        });
        if let Err(reason) = result {
            self.fail(board, Fault::Adc(reason));
        }
        if let Some(s) = status {
            write!(
                out,
                "TIMER3 CH3IF={} ADC0 STRC={} DMA0 CH0 FTF={} ERR={} remaining={}\r\n",
                s.compared as u8, s.started as u8, s.complete as u8, s.dma_error as u8, s.remaining
            )?;
        }
        match result {
            Ok(raw) => {
                out.write_str("ADC sync OK, outputs disabled\r\n")?;
                crate::commands::print_sample(out, ["CS1", " CS2", " CS3"], raw)
            }
            Err(reason) => write!(out, "error: {reason}\r\n"),
        }
    }

    pub fn adc_en_test(&mut self, board: &mut impl Board) -> Result<[u16; 3], &'static str> {
        if self.mode != Mode::Idle {
            return Err("foc_stop first");
        }
        board.disable();
        if !board.phases_low(false) {
            self.fail(board, Fault::Pwm);
            return Err("PWM or EN not low");
        }

        // EN 設定が途中で失敗した場合も、結果の判定・整形・送信より先に必ず遮断する。
        let result = board.enable_driver().and_then(|()| {
            board.wait_for_en()?;
            if !board.phases_low(true) {
                return Err("ADC test GPIO mismatch");
            }
            board.read_adc()
        });
        board.disable();
        if !board.phases_low(false) {
            self.fail(board, Fault::Pwm);
            return Err("PWM or EN not low after ADC test");
        }
        result
    }

    // 整定中もシェルを処理し、停止要求を受け付ける。エラーは poll の呼び出し元で遮断する。
    fn begin_hold(&mut self, board: &mut impl Board) -> Result<(), Fault> {
        board.disable();
        if !board.phases_low(false) {
            return Err(Fault::Pwm);
        }
        board.enable_driver().map_err(Fault::Adc)?;
        self.stage = Stage::PhasesLow;
        self.ready_at = board.ticks() + EN_SETTLE_TICKS;
        self.hold_polls = 0;
        self.sample = None;
        self.ma = None;
        Ok(())
    }

    pub fn stop(&mut self, board: &mut impl Board) {
        board.disable();
        self.stage = Stage::Off;
        self.mode = Mode::Idle;
        self.target = 0;
        self.reference = [0; 2];
        self.voltage = [0; 2];
        self.duty = [0; 3];
        self.field = crate::voltage::Field::default();
        self.pending_amp = None;
        self.control.reset();
        self.tracking_errors = 0;
        // 停止時に残った I2C は poll で後始末だけ行う。
    }

    pub fn uart_stop(&mut self, board: &mut impl Board) {
        // 完全停止を確認できた場合だけ校正値と既存の異常原因を保持する。
        // AS5600 の応答待ちや EN 整定中も駆動開始処理として扱う。
        if self.mode == Mode::Idle && self.stage == Stage::Off && board.phases_low(false) {
            self.stop(board);
        } else {
            self.fail(board, Fault::Uart);
        }
    }

    pub fn fail(&mut self, board: &mut impl Board, fault: Fault) {
        self.stop(board);
        self.fault = Some(fault);
        self.offset = None;
        self.sensors.zero = None;
        if fault == Fault::Pwm {
            self.pairs = 0;
        }
    }

    pub fn execute(
        &mut self,
        cmd: Command,
        board: &mut impl Board,
        out: &mut impl Write,
    ) -> fmt::Result {
        use Command::*;
        match cmd {
            Stop | Current(0) => {
                self.stop(board);
                return out.write_str("Motor outputs disabled\r\n");
            }
            Amp(percent) if self.mode == Mode::OpenLoop => {
                if self.stage == Stage::Pwm {
                    self.field.set_amp(board.ticks(), percent);
                } else {
                    // foc_start 直後の整定待ち中に届いた変更は PWM 開始時から反映。
                    self.pending_amp = Some(percent);
                }
                return write!(out, "target_amp={percent}%\r\n");
            }
            Amp(_) => return out.write_str("error: use foc_amp during foc_start\r\n"),
            Current(n) if self.mode == Mode::Current => {
                if n.abs() >= self.sensors.trip {
                    self.stop(board);
                    return out.write_str("error: Iq exceeds limit, outputs disabled\r\n");
                }
                self.target = n;
                return write!(out, "Iq={n} mA\r\n");
            }
            _ if self.mode != Mode::Idle => return out.write_str("error: foc_stop first\r\n"),
            Init(pairs) => {
                self.stop(board);
                self.offset = None;
                self.sensors.zero = None;
                if !board.pwm_init() {
                    self.fail(board, Fault::Pwm);
                    return out.write_str("error: PWM init failed\r\n");
                }
                self.pairs = pairs;
                self.fault = None;
                return write!(out, "PWM ready, outputs disabled, pole_pairs={pairs}\r\n");
            }
            Config(gain, trip) => {
                self.sensors.gain = gain;
                self.sensors.trip = trip;
                self.sensors.zero = None;
            }
            Gains(kp, ki) => {
                self.control.kp = kp;
                self.control.ki = ki;
            }
            Limit(bp) => self.control.limit = bp,
            Direction(dir) => {
                if self.direction != dir {
                    self.offset = None;
                }
                self.direction = dir;
            }
            _ if self.pairs == 0 => return out.write_str("error: run pwm_init first\r\n"),
            Offset(n) => {
                self.offset = Some(((i64::from(n) * i64::from(TURN) + 18000) / 36000) as i32)
            }
            Start(rpm, percent) => {
                if self.transfer.is_some() {
                    return out.write_str("error: I2C cleanup in progress\r\n");
                }
                return self.begin_open_loop(board, rpm, percent, out);
            }
            _ if self.sensors.trip == 0 => {
                return out.write_str("error: run current_config first\r\n");
            }
            Zero => {
                self.sensors.begin_zero();
                self.mode = Mode::Zero;
                return out.write_str("Measuring zero, EN high, PWM low, foc_stop or Ctrl+C\r\n");
            }
            _ if self.sensors.zero.is_none() => {
                return out.write_str("error: run current_zero first\r\n");
            }
            _ if self.transfer.is_some() => {
                return out.write_str("error: I2C cleanup in progress\r\n");
            }
            Test(tenths) => return self.begin_test(board, tenths, out),
            Current(_) if self.offset.is_none() => {
                return out.write_str("error: run foc_align first\r\n");
            }
            Align(n) | Current(n) => {
                if n.abs() >= self.sensors.trip {
                    return out.write_str("error: target must be below trip current\r\n");
                }
                if matches!(cmd, Align(_)) {
                    self.offset = None;
                    self.align = Alignment {
                        min: i32::MAX,
                        max: i32::MIN,
                        ..Alignment::default()
                    };
                    self.mode = Mode::Align;
                } else {
                    self.mode = Mode::Current;
                }
                self.target = n;
                self.stats = AdcStats::default();
                self.next_angle = board.ticks();
                self.fault = None;
                return write!(out, "{:?} {n} mA, foc_stop or Ctrl+C\r\n", self.mode);
            }
        }
        out.write_str("OK\r\n")
    }

    pub fn poll(&mut self, board: &mut impl Board) -> Result<Option<&'static str>, Fault> {
        let now = board.ticks();
        if self.stage == Stage::PhasesLow {
            // タイマー停止時も EN を無期限に保持しない。測定が進むたびにリセットする。
            self.hold_polls += 1;
            if self.hold_polls >= SYSCLK_HZ / 100 {
                return Err(Fault::Deadline);
            }
            if !board.phases_low(true) {
                return Err(Fault::Pwm);
            }
            if now < self.ready_at {
                return Ok(None);
            }
        }
        if self.mode == Mode::Test {
            return self.poll_test(board, now);
        }
        if self.mode == Mode::OpenLoop {
            self.poll_open_loop(board, now)?;
            return Ok(None);
        }
        if matches!(self.mode, Mode::Idle | Mode::Zero) {
            if let Some(read) = &mut self.transfer
                && read.poll(board.port(), now as u32).is_ready()
            {
                self.transfer = None;
            }
            if self.mode == Mode::Idle {
                return Ok(None);
            }
            if self.stage == Stage::Off {
                self.begin_hold(board)?;
                self.next = self.ready_at;
                return Ok(None);
            }
            if now >= self.next {
                if now >= self.next + ANGLE_PERIOD {
                    return Err(Fault::Deadline);
                }
                self.next = now + ANGLE_PERIOD;
                self.hold_polls = 0;
                let raw = board.read_adc().map_err(Fault::Adc)?;
                self.sample = Some(raw);
                if self.sensors.calibrate(raw)? {
                    self.stop(board);
                    if !board.phases_low(false) {
                        return Err(Fault::Pwm);
                    }
                    self.fault = None;
                    return Ok(Some("Zero calibrated, outputs disabled. See foc_info"));
                }
            }
            return Ok(None);
        }

        // EN を上げる前と整定後に AS5600 を確認。待機時間を角度・電流の期限に含めない。
        if now >= self.next_angle {
            if now >= self.next_angle + ANGLE_PERIOD {
                return Err(Fault::Deadline);
            }
            if let Some(raw) = self.read_angle(board, now)? {
                let delta = (raw - self.raw + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2;
                self.raw = raw;
                if self.stage == Stage::Off {
                    self.begin_hold(board)?;
                    self.next_angle = self.ready_at;
                    return Ok(None);
                }
                self.next_angle += ANGLE_PERIOD;
                if self.stage == Stage::PhasesLow {
                    self.start_drive(board, self.next_angle)?;
                    self.next = self.start;
                } else if self.mode == Mode::Align && now - self.start >= SECOND {
                    self.align.travel += delta;
                    if now - self.start >= 2 * SECOND
                        && self.align.check(now, self.pairs, self.direction)?
                    {
                        // 最後の d 軸電流ベクトルは +α 方向。
                        if (self.dq[0] - self.target).abs() > self.target / 4
                            || self.dq[1].abs() > self.target / 4
                        {
                            return Err(Fault::Tracking);
                        }
                        self.offset = Some(self.electrical());
                        self.stop(board);
                        return Ok(Some("Aligned, outputs disabled. See foc_info"));
                    }
                }
            }
        }
        if self.stage != Stage::Pwm || now < self.next {
            return Ok(None);
        }
        let deadline = self.next + PERIOD;
        if board.ticks() >= deadline {
            return Err(Fault::Deadline);
        }
        let ma = self.sample_currents(board)?;
        let elapsed = self.next - self.start;
        let theta = if self.mode == Mode::Align {
            // 1 秒で Id を上げ、続く 1 秒で電気角を 1 回転させて保持する。
            self.reference = [
                (i64::from(self.target) * elapsed.min(SECOND) as i64 / SECOND as i64) as i32,
                0,
            ];
            (elapsed.saturating_sub(SECOND).min(SECOND) * TURN as u64 / SECOND) as i32 % TURN
        } else {
            // 符号反転時も 1 周期 1 mA ずつ指令を変える。
            self.reference[1] += (self.target - self.reference[1]).signum();
            self.electrical()
        };
        self.dq = currents(theta, ma);
        // 電流がほとんど流れない、または逆方向の状態が続いたら停止する。
        let axis = usize::from(self.mode == Mode::Current);
        let command = self.reference[axis];
        if command != 0 && self.dq[axis] * command.signum() * 4 < command.abs() {
            self.tracking_errors += 1;
            if self.tracking_errors >= HZ / 4 {
                return Err(Fault::Tracking);
            }
        } else {
            self.tracking_errors = 0;
        }
        self.voltage = self.control.step(self.reference, self.dq);
        self.duty = phases(theta, self.voltage);
        self.finish_cycle(board, deadline)?;
        Ok(None)
    }

    fn finish_cycle(&mut self, board: &mut impl Board, deadline: u64) -> Result<(), Fault> {
        if board.ticks() >= deadline {
            return Err(Fault::Deadline);
        }
        board.write_phases(self.duty);
        let end = board.ticks();
        if end >= deadline {
            return Err(Fault::Deadline);
        }
        self.max_cycle_us = self
            .max_cycle_us
            .max((end - self.next) / (SECOND / 1_000_000));
        self.next = deadline;
        Ok(())
    }

    fn start_drive(&mut self, board: &mut impl Board, deadline: u64) -> Result<(), Fault> {
        self.check_start_current(board)?;
        if board.ticks() >= deadline {
            return Err(Fault::Deadline);
        }
        if !board.arm() {
            return Err(Fault::Pwm);
        }
        self.stage = Stage::Pwm;
        self.duty = [crate::PERIOD / 2; 3];
        self.max_cycle_us = 0;
        self.start = board.ticks();
        // 三相 Low での通電前確認は運転中の統計に含めない。
        self.sample = None;
        self.ma = None;
        Ok(())
    }

    fn check_start_current(&mut self, board: &mut impl Board) -> Result<(), Fault> {
        if !board.start_timer(true) {
            return Err(Fault::Pwm);
        }
        let ma = if self.observe_only() {
            self.read_sample(board)?;
            None
        } else {
            Some(self.sample_currents(board)?)
        };
        if !board.sync_only_ok(true) {
            return Err(Fault::Pwm);
        }
        if ma.is_some_and(|ma| ma.iter().any(|i| i.abs() > self.sensors.trip / 8)) {
            return Err(Fault::ZeroDrift);
        }
        Ok(())
    }

    fn read_sample(&mut self, board: &mut impl Board) -> Result<[u16; 3], Fault> {
        self.sample = None;
        self.ma = None;
        let sample = board.read_adc().map_err(Fault::Adc)?;
        self.sample = Some(sample);
        Ok(sample)
    }

    fn sample_currents(&mut self, board: &mut impl Board) -> Result<[i32; 3], Fault> {
        let sample = self.read_sample(board)?;
        let ma = self.sensors.measure(sample)?;
        self.ma = Some(ma);
        if ma.iter().any(|i| i.abs() >= self.sensors.trip) {
            return Err(Fault::Overcurrent);
        }
        let imbalance = if self.mode == Mode::Test && self.stage == Stage::Pwm {
            // 診断時だけ極性が未知。最大の絶対値と残り 2 相の絶対値の和を比較する。
            let [a, b, c] = ma.map(i32::abs);
            (2 * a.max(b).max(c) - a - b - c).abs()
        } else {
            ma.iter().sum::<i32>().abs()
        };
        if imbalance > self.sensors.trip / 4 {
            return Err(Fault::PhaseSum);
        }
        if self.stage == Stage::Pwm && self.mode != Mode::Test {
            self.stats.add(sample);
        }
        Ok(ma)
    }

    // AS5600 の STATUS、RAW ANGLE 上位・下位を連続受信。
    fn read_angle(&mut self, board: &mut impl Board, now: u64) -> Result<Option<i32>, Fault> {
        let read = self.transfer.get_or_insert_with(|| {
            Transfer::new(Request::read(0x36, 0x0b, 3).unwrap(), now as u32)
        });
        match read.poll(board.port(), now as u32) {
            Poll::Pending => return read.fault().map_or(Ok(None), |e| Err(Fault::I2c(e))),
            Poll::Ready(Err(error)) => {
                self.transfer = None;
                return Err(Fault::I2c(error));
            }
            Poll::Ready(Ok(())) => {}
        }
        let bytes = read.bytes();
        self.status = bytes[0];
        let raw = i32::from(u16::from_be_bytes([bytes[1], bytes[2]]) & 0x0fff);
        self.transfer = None;
        if self.status & 0x38 != 0x20 {
            // MD=1, ML=MH=0
            return Err(Fault::Magnet);
        }
        Ok(Some(raw))
    }

    pub fn report(&self) -> Report {
        Report {
            part: 0,
            mode: self.mode,
            stage: self.stage,
            pairs: self.pairs,
            direction: self.direction,
            raw: self.raw,
            status: self.status,
            offset: self.offset.map(cdeg),
            fault: self.fault,
            gain: self.sensors.gain,
            trip: self.sensors.trip,
            zero: self.sensors.zero,
            sample: self.sample,
            ma: self.ma,
            target: self.target,
            reference: self.reference,
            dq: self.dq,
            voltage: self.voltage,
            duty: self.duty,
            kp: self.control.kp,
            ki: self.control.ki,
            limit: self.control.limit,
            max_cycle_us: self.max_cycle_us,
            rpm: self.field.target_rpm,
            target_amp: self.pending_amp.unwrap_or(self.field.target_percent),
            milli_rpm: self.field.milli_rpm,
            amp_bp: self.field.amp_bp,
            field_angle: cdeg(self.field.angle),
        }
    }
}

// 表示中も制御は進むため、全項目をコマンド受理時点にそろえる。
pub struct Report {
    part: u8,
    mode: Mode,
    stage: Stage,
    pairs: i32,
    direction: i32,
    raw: i32,
    status: u8,
    offset: Option<i32>,
    fault: Option<Fault>,
    gain: [i32; 3],
    trip: i32,
    zero: Option<[i32; 3]>,
    sample: Option<[u16; 3]>,
    ma: Option<[i32; 3]>,
    target: i32,
    reference: [i32; 2],
    dq: [i32; 2],
    voltage: [i32; 2],
    duty: [u32; 3],
    kp: i32,
    ki: i32,
    limit: i32,
    max_cycle_us: u64,
    rpm: u32,
    target_amp: i32,
    milli_rpm: u32,
    amp_bp: i32,
    field_angle: i32,
}

impl Report {
    pub fn write_next(&mut self, out: &mut impl Write) -> Result<bool, fmt::Error> {
        match self.part {
            0 => write!(
                out,
                "FOC {:?} {} stage={:?} pairs={} direction={} raw={} status=0x{:02x} offset_cdeg={:?} fault={:?}\r\n",
                self.mode,
                if self.stage == Stage::Off {
                    "enabled=false"
                } else {
                    "enabled=true"
                },
                self.stage,
                self.pairs,
                self.direction,
                self.raw,
                self.status,
                self.offset,
                self.fault
            )?,
            1 => write!(
                out,
                "mV_per_A={:?} trip_mA={} zero={:?} adc={:?} UVW_mA={:?}\r\n",
                self.gain, self.trip, self.zero, self.sample, self.ma
            )?,
            2 if self.mode == Mode::OpenLoop => write!(
                out,
                "target_rpm={} target_amp={}% current_amp_bp={} angle_cdeg={}\r\n",
                self.rpm, self.target_amp, self.amp_bp, self.field_angle
            )?,
            2 => write!(
                out,
                "target_mA={} ref_dq_mA={:?} dq_mA={:?} Udq_bp={:?} compare_UVW={:?}\r\n",
                self.target, self.reference, self.dq, self.voltage, self.duty
            )?,
            3 if self.mode == Mode::OpenLoop => {
                let sense = if self.zero.is_some() {
                    "calibrated"
                } else {
                    "monitor_only"
                };
                write!(
                    out,
                    "milli_rpm={} electrical_mHz={} current_sense={sense}\r\n",
                    self.milli_rpm,
                    self.milli_rpm * self.pairs as u32 / 60
                )?;
            }
            _ if self.mode == Mode::OpenLoop => {
                write!(
                    out,
                    "compare_UVW={:?} current_Hz={HZ} field_Hz=1000 max_cycle_us={}\r\n",
                    self.duty, self.max_cycle_us
                )?;
                return Ok(true);
            }
            _ => {
                write!(
                    out,
                    "kp={} ki={} limit_bp={} current_Hz={HZ} encoder_Hz=1000 max_cycle_us={}\r\n",
                    self.kp, self.ki, self.limit, self.max_cycle_us
                )?;
                return Ok(true);
            }
        }
        self.part += 1;
        Ok(false)
    }
}
