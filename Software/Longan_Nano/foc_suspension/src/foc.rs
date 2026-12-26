//! 電流制御と電圧モードの状態管理。UART 送信完了を待たずに進める。
mod current_test;
mod current_trace;
mod damper;
mod diag;
pub use diag::Diagnostic;
mod i2c_read;
mod ident;
mod open_loop;
mod start_current;
mod swing;
mod swing_trace;
mod trial;

pub use i2c_read::I2cRead;
use i2c_read::{AS5600, STATUS};

use crate::adc_stats::{AdcReport, AdcStats};
use crate::commands::Command;
use crate::current::{Controller, Sensors};
use crate::field::{COUNTS, TURN, cdeg, currents, low_side_pwm, phases};
use crate::i2c::{self, Request, Transfer};
use crate::{Board, EN_SETTLE_TICKS, SYSCLK_HZ, TICKS_PER_SECOND as SECOND};
use core::fmt::{self, Write};
use core::task::Poll;

const ANGLE_PERIOD: u64 = SECOND / 1000;

#[derive(Default, Debug, PartialEq, Copy, Clone)]
enum Mode {
    #[default]
    Idle,
    PosZero,
    Free,
    Zero,
    Noise,
    Test,
    Ident,
    OpenLoop,
    Align,
    Current,
    Trial,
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
    Overspeed,
    Reverse,
    Stall,
    Motion,
    TestSignal,
    TestWiring,
}

#[derive(Default)]
struct Alignment {
    reason: Option<&'static str>,
    travel: i32,
    hold: Option<u64>,
    min: i32,
    max: i32,
    amp_cap: i32,
    ramp_sum: i32,
    ramp_count: i32,
    hold_sum: i32,
    hold_count: i32,
}

impl Alignment {
    // +U 固定中のみ、10 ms の平均が指定値に達した時点で電圧の上昇を止める。
    // 以後は同じ振幅で回転・保持する。瞬時過電流は sample_currents で別途検査。
    fn ramp(&mut self, u_ma: i32, target: i32, amp: i32, window: i32) {
        self.ramp_sum += u_ma;
        self.ramp_count += 1;
        if self.ramp_count == window {
            if self.ramp_sum.abs() >= target * window {
                self.amp_cap = self.amp_cap.min(amp);
            }
            self.ramp_sum = 0;
            self.ramp_count = 0;
        }
    }

    fn check(&mut self, now: u64, pairs: i32) -> Result<Option<i32>, Fault> {
        let held = now - *self.hold.get_or_insert(now);
        if held >= SECOND * 4 / 10 {
            self.hold_sum += self.travel;
            self.hold_count += 1;
            self.min = self.min.min(self.travel);
            self.max = self.max.max(self.travel);
        }
        if held < SECOND / 2 {
            return Ok(None);
        }
        let mean =
            (self.hold_sum + self.hold_sum.signum() * (self.hold_count / 2)) / self.hold_count;
        // 極対数は pwm_init の設定値を使う。移動量からは回転方向だけを求める。
        self.reason = if mean == 0 {
            Some("no rotor movement")
        } else if (self.max - self.min) * pairs > COUNTS / 36 {
            Some("hold variation above 10 electrical degrees")
        } else {
            None
        };
        if self.reason.is_some() {
            return Err(Fault::Alignment);
        }
        Ok(Some(mean))
    }
}

pub(crate) enum Log {
    CurrentTrace,
    PartialIdent,
    Baseline(&'static str),
}

#[derive(Default)]
pub struct Motor {
    pub(crate) pending_log: Option<Log>,
    pub(crate) experiment: bool,
    mode: Mode,
    timing: crate::Timing,
    stage: Stage,
    ready_at: u64,
    start_current: start_current::StartCurrent,
    hold_polls: u32,
    current_missed: bool,
    pairs: i32,
    direction: i32,
    offset: Option<i32>,
    pos_zero: Option<i32>,
    pos_pd: swing::Gains,
    pos_ff: [u32; 3], // J/Kt, B/Kt, mgr/Kt（µA 系）
    swing: Option<swing::Swing>,
    damper: Option<damper::Damper>,
    pendulum_trace: swing_trace::Capture,
    wiring_ok: bool,
    aligned: bool,
    align: Alignment,
    trial: trial::Trial,
    ident: ident::Identification,
    sensors: Sensors,
    test: current_test::CurrentTest,
    field: crate::voltage::Field,
    pending_amp: Option<i32>,
    handoff: open_loop::Handoff,
    stats: AdcStats,
    control: Controller,
    inactive_control: Controller,
    ramp_ma_s: Option<u32>, // 未指定時は従来の 1 mA/周期（2 kHz で 2000 mA/s）
    ramp_remainder: u32,
    target: i32,
    reference: [i32; 2],
    sample: Option<[u16; 3]>,
    ma: Option<[i32; 3]>,
    dq: [i32; 2],
    voltage: [i32; 2],
    duty: [u32; 3],
    limited: bool,
    tracking_errors: u32,
    sum_errors: u8,
    trace: current_trace::Trace,
    weak_seen: bool,
    pub(crate) weak_warning: bool,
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
            inactive_control: Controller::experiment(),
            ..Self::default()
        }
    }

    fn electrical(&self) -> i32 {
        self.electrical_at(self.raw)
    }

    fn electrical_at(&self, raw: i32) -> i32 {
        (self.direction * raw * (TURN / COUNTS) * self.pairs - self.offset.unwrap_or(0))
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

    pub fn write_baseline(&self, label: &str, out: &mut impl Write) -> fmt::Result {
        self.sensors.baseline.write(label, out)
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
            || !board.pwm_init(self.timing)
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
        // 測定試験で別の周波数を選んだ後も、回転駆動は EN を上げる前に 20 kHz に固定。
        if matches!(
            self.mode,
            Mode::OpenLoop | Mode::Current | Mode::Trial | Mode::Align
        ) && self.timing != crate::Timing::Khz20
        {
            self.timing = crate::Timing::Khz20;
            if !board.pwm_init(self.timing) {
                return Err(Fault::Pwm);
            }
        }
        board.enable_driver().map_err(Fault::Adc)?;
        self.start_current = Default::default();
        if let Some(zero) = self.sensors.zero {
            self.trace.begin(zero);
        }
        self.stage = Stage::PhasesLow;
        self.ready_at = board.ticks() + EN_SETTLE_TICKS;
        self.hold_polls = 0;
        self.sample = None;
        self.ma = None;
        Ok(())
    }

    pub fn stop(&mut self, board: &mut impl Board) {
        board.disable();
        if self.stage == Stage::Pwm && self.calibrated_drive() && self.trace.ready() {
            self.pending_log = Some(Log::CurrentTrace);
        }
        // 同定中だけハードウェアの PSC を切り替える。中断時も元の設定に戻す。
        if self.identifying() && !board.pwm_init(self.timing) {
            self.pairs = 0;
            self.fault = Some(Fault::Pwm);
            self.sensors.zero = None;
            self.offset = None;
            self.aligned = false;
        }
        self.stage = Stage::Off;
        self.mode = Mode::Idle;
        self.swing = None;
        self.damper = None;
        self.pendulum_trace.cancel();
        self.target = 0;
        self.reference = [0; 2];
        self.ramp_remainder = 0;
        self.voltage = [0; 2];
        self.duty = [0; 3];
        self.limited = false;
        self.field = crate::voltage::Field::default();
        self.pending_amp = None;
        self.handoff = open_loop::Handoff::default();
        self.control.reset();
        self.tracking_errors = 0;
        self.current_missed = false;
        self.sum_errors = 0;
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
        let mode = self.mode;
        if self.stage == Stage::Pwm
            && self.calibrated_drive()
            && matches!(
                fault,
                Fault::PhaseSum
                    | Fault::Overcurrent
                    | Fault::AdcRail
                    | Fault::Adc(_)
                    | Fault::Pwm
                    | Fault::Deadline
            )
        {
            board.disable();
            self.trace.freeze(fault);
        }
        if mode == Mode::Ident {
            board.disable();
            self.ident_fault(board.ticks(), fault);
            self.pending_log = Some(Log::PartialIdent);
        }
        self.stop(board);
        if mode == Mode::Zero {
            self.pending_log = Some(Log::Baseline("current_zero"));
        } else if mode == Mode::Noise {
            self.pending_log = Some(Log::Baseline("adc_noise_test"));
        }
        if fault == Fault::TestWiring {
            self.wiring_ok = false;
        }
        self.fault = Some(fault);
        self.offset = None;
        self.pos_zero = None;
        self.aligned = false;
        // 移動量・静止の不一致だけならゼロ点は引き続き有効。
        if fault != Fault::Alignment {
            self.sensors.zero = None;
        }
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
            Current(n) if self.mode == Mode::OpenLoop && self.experiment => {
                return self.request_current(n, out);
            }
            Current(n)
                if self.mode == Mode::Current && self.swing.is_none() && self.damper.is_none() =>
            {
                if !self.experiment && n.abs() >= self.sensors.trip {
                    self.stop(board);
                    return out.write_str("error: Iq exceeds limit, outputs disabled\r\n");
                }
                self.target = n;
                return write!(out, "Iq={n} mA\r\n");
            }
            PosPd(kp, kd) => {
                if self.mode != Mode::Idle && self.swing.is_none() {
                    return out.write_str("error: foc_stop first\r\n");
                }
                self.pos_pd = swing::Gains { kp, kd };
                return write!(
                    out,
                    "pos_kp={}.{:03} pos_kd={}.{:03}\r\n",
                    kp / 1000,
                    kp % 1000,
                    kd / 1000,
                    kd % 1000
                );
            }
            _ if self.mode != Mode::Idle => return out.write_str("error: foc_stop first\r\n"),
            Experiment(on) => {
                if self.experiment && !on {
                    // 実験条件で採用した校正値を通常モードへ持ち込まない。
                    self.sensors.begin_zero();
                    self.weak_seen = false;
                    self.offset = None;
                    self.aligned = false;
                    out.write_str("experiment off, run current_zero again\r\n")?;
                } else {
                    out.write_str(if on {
                        "experiment on\r\n"
                    } else {
                        "experiment off\r\n"
                    })?;
                }
                // モードごとに手動調整したゲインと電圧上限を保持する。
                if on != self.experiment {
                    core::mem::swap(&mut self.control, &mut self.inactive_control);
                }
                self.experiment = on;
                return Ok(());
            }
            Noise => {
                self.sensors.baseline = Default::default();
                self.mode = Mode::Noise;
                return out.write_str("ADC noise, EN high, PWM low, foc_stop or Ctrl+C\r\n");
            }
            Init(pairs, timing) => {
                self.timing = timing;
                self.stop(board);
                self.offset = None;
                self.pos_zero = None;
                self.aligned = false;
                self.sensors.zero = None;
                if !board.pwm_init(self.timing) {
                    self.fail(board, Fault::Pwm);
                    return out.write_str("error: PWM init failed\r\n");
                }
                self.pairs = pairs;
                self.fault = None;
                return write!(
                    out,
                    "PWM ready, outputs disabled, pole_pairs={pairs} pwm_Hz={} sample_us={} timeout_us={} current_Hz={}\r\n",
                    timing.pwm_hz(),
                    timing.sample_us(),
                    timing.timeout_us(),
                    timing.control_hz()
                );
            }
            Config(gain, trip) => {
                // 配線確認は CS1/2/3 の符号付き感度に紐付け、ゼロ点とは独立に管理。
                if self.sensors.gain != gain {
                    self.wiring_ok = false;
                }
                self.sensors.gain = gain;
                self.sensors.trip = trip;
                self.aligned = false;
                self.sensors.zero = None;
            }
            Gains(kp, ki) => {
                self.control.kp = kp;
                self.control.ki = ki;
            }
            CurrentRamp(rate) => {
                self.ramp_ma_s = Some(rate);
                return write!(out, "current_ramp={rate} mA/s\r\n");
            }
            PosFf(values) => {
                self.pos_ff = values;
                return write_ff(values, out);
            }
            Limit(bp) => self.control.limit = bp,
            Direction(dir) => {
                if self.direction != dir {
                    self.offset = None;
                    self.aligned = false;
                }
                self.direction = dir;
            }
            _ if self.pairs == 0 => return out.write_str("error: run pwm_init first\r\n"),
            PosZero | Start(..) if self.transfer.is_some() => {
                return out.write_str("error: I2C cleanup in progress\r\n");
            }
            PosZero => {
                self.pos_zero = None;
                self.mode = Mode::PosZero;
                self.next_angle = board.ticks();
                return out.write_str("Reading pendulum position, outputs disabled\r\n");
            }
            Offset(n) => {
                self.aligned = false;
                self.offset = Some(((i64::from(n) * i64::from(TURN) + 18000) / 36000) as i32)
            }
            Start(rpm, percent) => {
                return self.begin_open_loop(board, rpm, percent, out);
            }
            _ if self.sensors.trip == 0 => {
                return out.write_str("error: run current_config first\r\n");
            }
            Zero => {
                self.aligned = false;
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
            Ident(vbus) => {
                self.begin_ident(board, vbus);
                return Ok(());
            }
            Test(tenths) => return self.begin_test(board, tenths, out),
            // 振り子は実験モードでも実測済みの手動オフセットで静止始動できる。
            Swing(..) | Damper(..) if self.offset.is_none() => {
                return out.write_str("error: set foc_dir and foc_offset first\r\n");
            }
            Current(_) if self.experiment && !self.aligned => {
                return out.write_str("error: run foc_align first\r\n");
            }
            Trial(_) if !self.wiring_ok => {
                return out.write_str("error: pass current_test first\r\n");
            }
            Trial(_) if !self.aligned => {
                return out.write_str("error: run foc_align first\r\n");
            }
            Current(_) | Trial(_) if self.offset.is_none() => {
                return out.write_str("error: run foc_align first\r\n");
            }
            Damper(kd, limit) => {
                let Some(zero) = self.pos_zero else {
                    return out.write_str("error: run foc_pos_zero first\r\n");
                };
                if !self.experiment && limit >= self.sensors.trip {
                    return out.write_str("error: target must be below trip current\r\n");
                }
                self.damper = Some(damper::Damper::new(zero, kd, limit));
                self.begin_feedback(Mode::Current, 0, board.ticks());
                return write!(
                    out,
                    "Damper Kd={}.{:03} Iq_max={limit} mA, foc_stop or Ctrl+C\r\n",
                    kd / 1000,
                    kd % 1000
                );
            }
            Swing(deg, seconds) => {
                let Some(zero) = self.pos_zero else {
                    return out.write_str("error: run foc_pos_zero first\r\n");
                };
                let mut motion = swing::Swing::new(zero, deg, seconds);
                motion.set_model(self.pos_ff);
                self.swing = Some(motion);
                self.begin_feedback(Mode::Current, 0, board.ticks());
                return write!(
                    out,
                    "Swing +/-{deg} deg, period={seconds} s, foc_stop or Ctrl+C\r\n"
                );
            }
            Align(n) | Current(n) | Trial(n) => {
                if n.abs() >= self.sensors.trip && !(self.experiment && matches!(cmd, Current(_))) {
                    return out.write_str("error: target must be below trip current\r\n");
                }
                let mode = if matches!(cmd, Align(_)) {
                    self.offset = None;
                    self.aligned = false;
                    self.align = Alignment {
                        amp_cap: self.control.limit,
                        min: i32::MAX,
                        max: i32::MIN,
                        ..Alignment::default()
                    };
                    Mode::Align
                } else if matches!(cmd, Trial(_)) {
                    Mode::Trial
                } else {
                    Mode::Current
                };
                self.begin_feedback(mode, n, board.ticks());
                return write!(out, "{:?} {n} mA, foc_stop or Ctrl+C\r\n", self.mode);
            }
        }
        out.write_str("OK\r\n")
    }

    fn begin_feedback(&mut self, mode: Mode, target: i32, now: u64) {
        self.mode = mode;
        self.target = target;
        self.trial = trial::Trial::default();
        self.stats = AdcStats::default();
        self.next_angle = now;
        self.fault = None;
    }

    pub fn poll(
        &mut self,
        board: &mut impl Board,
        reply: Option<&mut I2cRead>,
        mut diag: Option<&mut Diagnostic>,
    ) -> Result<Option<&'static str>, Fault> {
        let now = board.ticks();
        if self.stage == Stage::PhasesLow {
            // タイマー停止時も EN を無期限に保持しない。測定が進むたびにリセットする。
            self.hold_polls += 1;
            if self.hold_polls >= SYSCLK_HZ / 100 {
                return Err(Fault::Deadline);
            }
            let pins_ok = if self.start_current.started() {
                board.sync_only_ok(true)
            } else {
                board.phases_low(true)
            };
            if !pins_ok {
                return Err(Fault::Pwm);
            }
            if now < self.ready_at || !self.prepare_current(board, now)? {
                return Ok(None);
            }
        }
        if self.identifying() {
            return self.poll_ident(board, now);
        }
        if self.mode == Mode::Test {
            return self.poll_test(board, now);
        }
        if self.mode == Mode::OpenLoop {
            self.poll_open_loop(board, now, diag.as_deref_mut())?;
            if let Some(diag) = diag {
                diag.poll_encoder(self, board);
            } else if self.handoff.reading || (self.transfer.is_none() && reply.is_none()) {
                self.poll_handoff(board)?;
            } else {
                self.poll_read(board, reply);
            }
            return Ok(None);
        }
        if matches!(self.mode, Mode::Idle | Mode::Zero | Mode::Noise) {
            self.poll_read(board, reply);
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
                let noise = self.mode == Mode::Noise;
                let done = if noise {
                    let result = if self.sensors.zero.is_some() {
                        self.sample_currents(board).map(|_| ())
                    } else {
                        self.read_sample(board).and_then(Sensors::check_rails)
                    };
                    let full = self
                        .sample
                        .is_some_and(|raw| self.sensors.baseline.add(raw));
                    result?;
                    full
                } else {
                    let raw = self.read_sample(board)?;
                    self.sensors.zero_sample(raw, self.experiment)?
                };
                if done {
                    board.disable();
                    if !board.phases_low(false) {
                        return Err(Fault::Pwm);
                    }
                    if noise {
                        self.stop(board);
                        self.pending_log = Some(Log::Baseline("adc_noise_test"));
                        return Ok(Some("Noise measured, outputs disabled"));
                    }
                    self.sensors.finish_zero(self.experiment)?;
                    if self.experiment {
                        self.pending_log = Some(Log::Baseline("current_zero"));
                    }
                    self.stop(board);
                    self.fault = None;
                    return Ok(Some("Zero calibrated, outputs disabled. See foc_info"));
                }
            }
            return Ok(None);
        }

        let step = if self.mode == Mode::Align {
            self.timing.sample_step()
        } else {
            self.timing.step()
        };
        if self.stage == Stage::Pwm {
            self.hold_polls += 1;
            if self.hold_polls >= 4096 {
                return Err(Fault::Deadline);
            }
            if self.in_trial() && now - self.start >= trial::DURATION {
                return self.finish_trial(board);
            }
            if now >= self.next + step {
                self.miss_current_cycle(board)?;
                return Ok(None);
            }
        }

        // EN を上げる前と整定後に AS5600 を確認。待機時間を角度・電流の期限に含めない。
        if now >= self.next_angle {
            if now >= self.next_angle + ANGLE_PERIOD {
                return Err(Fault::Deadline);
            }
            if let Some(raw) = self.read_angle(board, now, reply)? {
                let delta = (raw - self.raw + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2;
                self.raw = raw;
                if self.mode == Mode::PosZero {
                    if !board.phases_low(false) {
                        return Err(Fault::Pwm);
                    }
                    self.pos_zero = Some(raw);
                    self.mode = Mode::Idle;
                    return Ok(Some("Position zero recorded, outputs disabled"));
                }
                if self.mode == Mode::Free {
                    if !board.phases_low(false) {
                        return Err(Fault::Pwm);
                    }
                    self.next_angle += ANGLE_PERIOD;
                    if let Some(damper) = &mut self.damper {
                        damper.update(raw, delta, self.direction);
                    }
                    if self.trace_pendulum_cycle(true) {
                        self.stop(board);
                        return Ok(Some("Free trace complete, outputs disabled"));
                    }
                    return Ok(None);
                }
                // EN 前、PWM 開始直前、運転中の各角度更新で確認。異常な周回を折り返さない。
                if let Some(swing) = &self.swing
                    && swing.at_boundary(raw, delta, self.direction)
                {
                    self.stop(board);
                    return Ok(Some("Swing angle limit, outputs disabled"));
                }
                if self.stage == Stage::Off {
                    self.begin_hold(board)?;
                    self.next_angle = self.ready_at;
                    return Ok(None);
                }
                self.next_angle += ANGLE_PERIOD;
                if self.stage == Stage::PhasesLow {
                    self.start_drive(board, self.next_angle)?;
                    self.next = self.start;
                    if self.mode == Mode::Align {
                        self.field =
                            crate::voltage::Field::start(self.start, 10, self.control.limit / 100);
                    }
                } else if self.in_trial() {
                    self.trial
                        .observe(now - self.start, delta * self.direction, self.target)?;
                } else if self.mode == Mode::Align && now - self.start >= SECOND {
                    self.align.travel += delta;
                    if self.field.angle == TURN
                        && let Some(travel) = self.align.check(now, self.pairs)?
                    {
                        // 正の回転磁界 1 周の実測から方向を決め、折返しを展開した保持角を平均。
                        let raw = (self.raw - self.align.travel + travel).rem_euclid(COUNTS);
                        self.stop(board);
                        if !board.phases_low(false) {
                            return Err(Fault::Pwm);
                        }
                        self.direction = travel.signum();
                        self.offset = Some(self.electrical_at(raw));
                        self.aligned = true;
                        return Ok(Some("Aligned, outputs disabled. See foc_info"));
                    }
                }
                // PWM 開始時の再取得を時刻 0 とし、以降は新しい機械角ごとに Iq を更新。
                if let Some(damper) = &mut self.damper {
                    self.target = damper.update(raw, delta, self.direction);
                } else if let Some(swing) = &mut self.swing {
                    let limit = if self.experiment {
                        10000
                    } else {
                        i64::from(self.sensors.trip - 1)
                    };
                    self.target = swing
                        .update(raw, delta, self.direction, self.pos_pd)
                        .clamp(-limit, limit) as i32;
                }
            }
        }
        if self.stage != Stage::Pwm || now < self.next {
            return Ok(None);
        }
        let deadline = self.next + step;
        if board.ticks() >= deadline {
            self.miss_current_cycle(board)?;
            return Ok(None);
        }
        if !board.pwm_ok(self.duty) {
            return Err(Fault::Pwm);
        }
        self.hold_polls = 0;
        let ma = self.sample_currents(board)?;
        if board.ticks() >= deadline {
            self.miss_current_cycle(board)?;
            return Ok(None);
        }
        // 孤立した異常値で積分器を動かさず、比較値を保持する。
        if !self.experiment && self.mode == Mode::Current && matches!(self.sum_errors, 1 | 2) {
            self.record_cycle(board.ticks(), deadline);
            self.trace_pendulum_cycle(false);
            return Ok(None);
        }
        if self.mode == Mode::Align {
            if self.next - self.start < SECOND {
                self.align.ramp(
                    ma[0],
                    self.target,
                    self.field.amp_bp,
                    (self.timing.sample_hz() / 100) as i32,
                );
            }
            self.dq = currents(self.field.angle, ma);
            self.field.advance(self.next, self.pairs as u32, true);
            self.field.amp_bp = self.field.amp_bp.min(self.align.amp_cap);
            // 電圧モードの sin 基準を +90° 進め、始点と終点を FOC の電気角 0 (+α) に合わせる。
            self.voltage = [self.field.amp_bp, 0];
            self.set_duty(crate::voltage::phases(
                self.field.angle + TURN / 4,
                self.field.amp_bp,
            ));
            self.finish_cycle(board, deadline)?;
            return Ok(None);
        }

        // 期限内に PWM を反映できなければ、指令ランプ、積分値、切替補間も進めない。
        let previous = (
            self.reference,
            self.control,
            self.handoff,
            self.voltage,
            self.duty,
            self.limited,
            self.tracking_errors,
        );
        // 短時間試験のランプと減速時の制限は従来どおり。
        let goal = if self.mode == Mode::Trial {
            self.trial.request(self.target)
        } else {
            self.target
        };
        // 1 mA 未満の端数だけ繰り越し、PWM 書き込み成功時に確定する。
        let (step_ma, remainder) = match self.ramp_ma_s {
            Some(rate) if self.mode == Mode::Current => {
                let hz = self.timing.control_hz();
                let total = rate + self.ramp_remainder;
                ((total / hz) as i32, total % hz)
            }
            _ => (1, 0),
        };
        self.reference[1] += (goal - self.reference[1]).clamp(-step_ma, step_ma);
        if self.mode == Mode::Trial && self.reference[1].abs() > goal.abs() {
            self.reference[1] = goal;
        }
        let theta = self.electrical();
        self.dq = currents(theta, ma);
        let command = self.reference[1];
        if (!self.experiment || self.in_trial())
            && command != 0
            && self.dq[1] * command.signum() * 4 < command.abs()
        {
            self.tracking_errors += 1;
            if self.tracking_errors >= self.timing.control_hz() / 4 {
                if self.experiment {
                    self.trial.tracking_max = self.trial.tracking_max.max(self.tracking_errors);
                } else {
                    return Err(Fault::Tracking);
                }
            }
        } else {
            self.tracking_errors = 0;
        }
        let old_duty = self.duty;
        self.step_current(theta);
        if board.write_phases_before(self.duty, old_duty, deadline) {
            self.ramp_remainder = remainder;
            self.record_cycle(board.ticks(), deadline);
            self.trace_pendulum_cycle(true);
            if self.damper.is_some() {
                // ダンパーでは区間末の集計時間も foc_info の最大処理時間に含める。
                let elapsed = board.ticks() - (deadline - step);
                self.max_cycle_us = self.max_cycle_us.max(elapsed / (SECOND / 1_000_000));
            }
        } else {
            (
                self.reference,
                self.control,
                self.handoff,
                self.voltage,
                self.duty,
                self.limited,
                self.tracking_errors,
            ) = previous;
            self.miss_current_cycle(board)?;
        }
        Ok(None)
    }

    fn miss_current_cycle(&mut self, board: &impl Board) -> Result<(), Fault> {
        let next = self.next + 2 * self.timing.step();
        let now = board.ticks();
        if !matches!(self.mode, Mode::Current | Mode::Trial) || self.current_missed || now >= next {
            return Err(Fault::Deadline);
        }
        if !board.pwm_ok(self.duty) {
            return Err(Fault::Pwm);
        }
        // 遅れた分を連続実行せず、次の周期境界まで最後の三相出力を維持する。
        self.record_cycle(now, next);
        self.trace_pendulum_cycle(false);
        self.current_missed = true;
        self.hold_polls = 0;
        Ok(())
    }

    fn set_duty(&mut self, duty: [u32; 3]) {
        (self.duty, self.limited) = low_side_pwm(duty);
        if self.experiment
            && self.timing == crate::Timing::Khz20
            && matches!(self.mode, Mode::OpenLoop | Mode::Current)
        {
            self.duty = crate::field::extend_low_window(self.duty);
        }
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
        self.record_cycle(end, deadline);
        Ok(())
    }

    fn record_cycle(&mut self, end: u64, deadline: u64) {
        self.current_missed = false;
        self.max_cycle_us = self
            .max_cycle_us
            .max((end - self.next) / (SECOND / 1_000_000));
        self.next = deadline;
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
        self.hold_polls = 0;
        self.duty = [crate::PERIOD / 2; 3];
        self.max_cycle_us = 0;
        self.start = board.ticks();
        // 三相 Low での通電前確認は運転中の統計・中央値に含めない。
        self.sample = None;
        self.ma = None;
        Ok(())
    }

    fn read_sample(&mut self, board: &mut impl Board) -> Result<[u16; 3], Fault> {
        self.sample = None;
        self.ma = None;
        let sample = if self.experiment && self.calibrated_drive() {
            let first = self.read_drive_scan(board)?;
            if self.stage != Stage::Pwm {
                // 通電前は従来の 8 回の中央値でゼロ点を確認する。
                first
            } else {
                // 20 kHz。3 回の CH3 を待つ間は PWM を更新しない。
                let second = self.read_drive_scan(board)?;
                let third = self.read_drive_scan(board)?;
                crate::current::median_adc([first, second, third])
            }
        } else {
            board.read_adc().map_err(Fault::Adc)?
        };
        self.sample = Some(sample);
        Ok(sample)
    }

    fn read_drive_scan(&mut self, board: &mut impl Board) -> Result<[u16; 3], Fault> {
        let raw = board.read_adc().map_err(Fault::Adc)?;
        let ma = self.sensors.measure(raw)?;
        let corrected = crate::current::drv8316_ma(ma);
        self.trace.observe_current(ma, corrected, self.sensors.trip);
        Ok(raw)
    }

    fn check_instant_current(&mut self, sample: [u16; 3]) -> Result<[i32; 3], Fault> {
        let ma = self.sensors.measure(sample)?;
        self.ma = Some(ma);
        if !(self.experiment && self.calibrated_drive())
            && ma.iter().any(|i| i.abs() >= self.sensors.trip)
        {
            return Err(Fault::Overcurrent);
        }
        Ok(ma)
    }

    fn calibrated_drive(&self) -> bool {
        self.sensors.zero.is_some() && matches!(self.mode, Mode::OpenLoop | Mode::Current)
    }

    fn sample_currents(&mut self, board: &mut impl Board) -> Result<[i32; 3], Fault> {
        let sample = self.read_sample(board)?;
        let drive = self.stage == Stage::Pwm && self.calibrated_drive();
        if drive {
            let status = board
                .sync_status()
                .filter(|s| s.valid())
                .ok_or(Fault::Adc("ADC sync flags mismatch"))?;
            self.trace.push(status, sample, self.duty, self.mode);
        }
        let ma = self.check_instant_current(sample)?;
        // 各相の中央値を換算してから行列補正。単発のスパイクを他相に波及させない。
        let feedback = if self.stage == Stage::Pwm
            && matches!(
                self.mode,
                Mode::OpenLoop | Mode::Align | Mode::Current | Mode::Trial | Mode::Ident
            ) {
            let corrected = crate::current::drv8316_ma(ma);
            if !(self.experiment && drive) && corrected.iter().any(|i| i.abs() >= self.sensors.trip)
            {
                return Err(Fault::Overcurrent);
            }
            corrected
        } else {
            ma
        };
        self.check_phase_sum(board, if drive { feedback } else { ma })?;
        if self.stage == Stage::Pwm && !matches!(self.mode, Mode::Test | Mode::Ident) {
            self.stats.add(sample);
        }
        Ok(feedback)
    }

    fn check_phase_sum(&mut self, board: &impl Board, ma: [i32; 3]) -> Result<(), Fault> {
        let imbalance = if self.mode == Mode::Test && self.stage == Stage::Pwm {
            // 診断時だけ極性が未知。最大の絶対値と残り 2 相の絶対値の和を比較する。
            let [a, b, c] = ma.map(i32::abs);
            (2 * a.max(b).max(c) - a - b - c).abs()
        } else {
            ma.iter().sum::<i32>().abs()
        };
        if imbalance > self.sensors.trip / 4 {
            if self.calibrated_drive() {
                // 通電前のゼロ点検査は PWM 中の連続回数に含めない。
                if self.stage != Stage::Pwm {
                    return if self.experiment {
                        Ok(())
                    } else {
                        Err(Fault::PhaseSum)
                    };
                }
                self.sum_errors = self.sum_errors.saturating_add(1);
                if self.sum_errors == 3 {
                    self.trace.freeze(Fault::PhaseSum);
                    if !self.experiment {
                        return Err(Fault::PhaseSum);
                    }
                }
            } else if self.experiment && self.identifying() {
                self.ident
                    .warn_sum(imbalance, self.stage == Stage::PhasesLow);
                if self.stage == Stage::PhasesLow {
                    self.record_preflight_warning(board.ticks())?;
                }
            } else if self.experiment
                && self.stage == Stage::Pwm
                && matches!(self.mode, Mode::Align | Mode::Trial | Mode::Test)
            {
                // 単発のノイズで PI を止めない。過電流は上で各サンプルを即時検査済み。
                self.sum_errors += 1;
                if self.sum_errors >= 3 {
                    return Err(Fault::PhaseSum);
                }
            } else {
                return Err(Fault::PhaseSum);
            }
        } else {
            self.sum_errors = 0;
        }
        Ok(())
    }

    // AS5600 の STATUS、RAW ANGLE 上位・下位を連続受信。
    fn read_angle(
        &mut self,
        board: &mut impl Board,
        now: u64,
        reply: Option<&mut I2cRead>,
    ) -> Result<Option<i32>, Fault> {
        let read = self.transfer.get_or_insert_with(|| {
            // ANGLE の要求時だけ次の STATUS からの連続読み取りを 2 バイト延長。
            let len = if reply.as_deref().is_some_and(I2cRead::needs_angle) {
                5
            } else {
                3
            };
            Transfer::new(Request::read(AS5600, STATUS, len).unwrap(), now as u32)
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
        if let Some(reply) = reply {
            reply.capture_encoder(bytes);
        }
        self.status = bytes[0];
        let raw = i32::from(u16::from_be_bytes([bytes[1], bytes[2]]) & 0x0fff);
        self.transfer = None;
        match self.status & 0x38 {
            0x20 => {}
            0x30 if self.identifying() => self.ident.weak = true,
            0x30 if self.experiment && self.mode == Mode::OpenLoop => {}
            // MD=1, ML=1, MH=0。実験モードでは弱磁界でも取得できた角度を使う。
            0x30 if self.experiment
                && matches!(
                    self.mode,
                    Mode::Current | Mode::Trial | Mode::Align | Mode::PosZero | Mode::Free
                ) =>
            {
                if !self.weak_seen {
                    self.weak_warning = true;
                    self.weak_seen = true;
                }
            }
            _ => return Err(Fault::Magnet),
        }
        Ok(Some(raw))
    }

    pub fn report(&self) -> Report {
        Report {
            part: 0,
            experiment: self.experiment,
            mode: self.mode,
            timing: self.timing,
            stage: self.stage,
            pairs: self.pairs,
            direction: self.direction,
            raw: self.raw,
            status: self.status,
            offset: self.offset.map(cdeg),
            wiring_ok: self.wiring_ok,
            aligned: self.aligned,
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
            limited: self.limited,
            pos_ff: self.pos_ff,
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
    experiment: bool,
    mode: Mode,
    timing: crate::Timing,
    stage: Stage,
    pairs: i32,
    direction: i32,
    raw: i32,
    status: u8,
    offset: Option<i32>,
    wiring_ok: bool,
    aligned: bool,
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
    limited: bool,
    pos_ff: [u32; 3],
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

fn write_ff(coefficients: [u32; 3], out: &mut impl Write) -> fmt::Result {
    out.write_str("foc_pos_ff")?;
    for n in coefficients {
        write!(out, " {}.{:06}", n / 1_000_000, n % 1_000_000)?;
    }
    out.write_str("\r\n")
}

impl Report {
    pub fn write_next(&mut self, out: &mut impl Write) -> Result<bool, fmt::Error> {
        if self.part == 0 && self.experiment {
            out.write_str("experiment on\r\n")?;
        }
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
            3 => {
                let feedback = if self.stage == Stage::Pwm
                    && matches!(
                        self.mode,
                        Mode::Align | Mode::Current | Mode::Trial | Mode::Ident
                    ) {
                    self.ma.map(crate::current::drv8316_ma)
                } else {
                    None
                };
                write!(
                    out,
                    "wiring_ok={} aligned={} corrected_mA={feedback:?}\r\n",
                    self.wiring_ok, self.aligned
                )?;
            }
            4 if self.pos_ff != [0; 3] => write_ff(self.pos_ff, out)?,
            _ if self.mode == Mode::OpenLoop => {
                write!(
                    out,
                    "compare_UVW={:?} voltage_limited={} pwm_Hz={} current_Hz={} field_Hz=1000 max_cycle_us={}\r\n",
                    self.duty,
                    self.limited,
                    self.timing.pwm_hz(),
                    self.timing.sample_hz(),
                    self.max_cycle_us
                )?;
                return Ok(true);
            }
            _ => {
                write!(
                    out,
                    "kp={} ki={} limit_bp={} pwm_Hz={} current_Hz={} encoder_Hz=1000 max_cycle_us={}\r\n",
                    self.kp,
                    self.ki,
                    self.limit,
                    self.timing.pwm_hz(),
                    self.timing.control_hz(),
                    self.max_cycle_us
                )?;
                return Ok(true);
            }
        }
        self.part += 1;
        Ok(false)
    }
}
