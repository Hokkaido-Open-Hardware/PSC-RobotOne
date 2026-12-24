//! 開ループ、電気角の校正、AS5600 を使った電圧モード FOC と往復運転。
use crate::commands::{Command, HELP};
use crate::field::{COUNTS, Field, TURN, cdeg, phases};
use crate::i2c::{self, Request, Transfer};
use crate::swing::{Swing, SwingSettings};
use crate::{Board, PERIOD, PwmReadback, SECOND};
use core::fmt::{self, Write};
use core::task::Poll;

// AS5600 STATUS (0x0B)。予約ビットは判定に使わない。
const MD: u8 = 1 << 5;
const ML: u8 = 1 << 4;
const MH: u8 = 1 << 3;

#[derive(Default, Debug, PartialEq, Copy, Clone)]
enum Mode {
    #[default]
    Idle,
    OpenLoop,
    Align,
    Torque,
    Swing,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fault {
    Pwm,
    Deadline,
    I2c(i2c::Error),
    MagnetMissing,
    MagnetStrong,
    MagnetWeak,
    Alignment,
    SwingRange,
    SwingTracking,
    SwingTimeout,
    Uart,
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

// 自動校正が成功したときの保持相。PWM を無効にする前の比較値を残す。
#[derive(Clone, Copy)]
struct Calibration {
    raw: i32,
    electrical: i32,
    compare: [u32; 3],
    timer: PwmReadback,
}

impl Calibration {
    fn info(&self, out: &mut impl Write) -> fmt::Result {
        write!(out, "align_hold electrical_cdeg={} ", cdeg(self.electrical))?;
        self.timer.info(out, self.electrical, self.compare)
    }
}

// 停止後の設定変更と切り離して、異常が発生した運転の条件を残す。
struct SwingFault {
    fault: Fault,
    start: u64,
    stopped: u64,
    swing: Option<Swing>,
    limit: i32,
    pairs: u32,
    direction: i32,
    offset: i32,
    electrical: i32,
    raw: i32,
    status: u8,
    reads: u64,
    hz: u32,
    calibration: Option<Calibration>,
    align_travel: i32,
    align_percent: i32,
    experiment: bool,
    weak_alignment: bool,
    weak_seen: bool,
    enabled: bool,
}

impl SwingFault {
    fn info(&self, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "pre_stop fault={:?} elapsed_us={} enabled={} rate_Hz={} reads={} status={:#04x} experiment={} weak_seen={}\r\n\
             pairs={} direction={} offset_cdeg={} ",
            self.fault,
            (self.stopped - self.start) / (SECOND / 1_000_000),
            self.enabled,
            self.hz,
            self.reads,
            self.status,
            self.experiment,
            self.weak_seen,
            self.pairs,
            self.direction,
            cdeg(self.offset)
        )?;
        if let Some(calibration) = &self.calibration {
            write!(
                out,
                "align_raw={} align_travel_counts={} align_percent={} weak_alignment={}\r\n",
                calibration.raw, self.align_travel, self.align_percent, self.weak_alignment
            )?;
            calibration.info(out)?;
        } else {
            out.write_str("offset_source=manual\r\n")?;
        }
        if let Some(swing) = &self.swing {
            write!(
                out,
                "last_valid_raw={} electrical_cdeg={}\r\n",
                self.raw,
                cdeg(self.electrical)
            )?;
            swing.info(out, self.start, self.limit)
        } else {
            out.write_str("no valid angle, last_pwm=none\r\n")
        }
    }
}

#[derive(Default)]
pub struct Motor {
    mode: Mode,
    pairs: u32,
    enabled: bool,
    duty: [u32; 3],
    field: Field,
    align: Alignment,
    calibration: Option<Calibration>,
    swing_fault: Option<SwingFault>,
    swing_settings: SwingSettings,
    swing: Option<Swing>,
    align_percent: i32,
    offset: i32,
    aligned: bool,
    direction: i32,
    torque: i32,
    limit: i32,
    travel: i64,
    hz: u32,
    raw: i32,
    valid: bool,
    transfer: Option<Transfer>,
    next: u64,
    read_start: u64,
    start: u64,
    reads: u64,
    status: u8,
    experiment: bool,
    weak_status: Option<u8>,
    weak_alignment: bool,
    measured_hz: u64,
    cycle_us: u64,
    i2c_us: u64,
    errors: u32,
    fault: Option<Fault>,
}

impl Motor {
    pub fn new() -> Self {
        Self {
            direction: 1,
            hz: 1000,
            limit: 2,
            align_percent: 20,
            experiment: true,
            ..Self::default()
        }
    }

    fn mechanical(&self) -> i32 {
        self.raw * (TURN / COUNTS)
    }

    fn electrical(&self) -> i32 {
        (self.direction * self.mechanical() * self.pairs as i32 - self.offset).rem_euclid(TURN)
    }

    fn uq_bp(&self) -> i32 {
        match &self.swing {
            Some(swing) => swing.uq_bp,
            None => self.torque * self.limit,
        }
    }

    pub fn diagnostics_ready(&self) -> bool {
        self.mode == Mode::Idle && self.transfer.is_none()
    }

    pub fn stop(&mut self, board: &mut impl Board) {
        board.disable();
        self.clear_drive();
    }

    fn clear_drive(&mut self) {
        self.mode = Mode::Idle;
        self.enabled = false;
        self.duty = [0; 3];
        self.field = Field::default();
        self.torque = 0;
        self.swing = None;
        // 進行中の I2C は poll で STOP・復旧まで進め、結果は捨てる。
    }

    pub fn fail(&mut self, board: &mut impl Board, fault: Fault) {
        // 先に EN を切る。記録の整形やレジスタ読み出しを停止処理の前に置かない。
        board.disable();
        if self.mode == Mode::Swing {
            self.swing_fault = Some(SwingFault {
                fault,
                start: self.start,
                stopped: board.ticks(),
                swing: self.swing.take(),
                limit: self.limit,
                pairs: self.pairs,
                direction: self.direction,
                offset: self.offset,
                electrical: self.electrical(),
                raw: self.raw,
                status: self.status,
                reads: self.reads,
                hz: self.hz,
                calibration: self.calibration,
                align_travel: self.align.travel,
                align_percent: self.align_percent,
                experiment: self.experiment,
                weak_alignment: self.weak_alignment,
                weak_seen: self.weak_status.is_some(),
                enabled: self.enabled,
            });
        }
        self.clear_drive();
        self.aligned = false;
        self.valid = false;
        self.fault = Some(fault);
        if matches!(fault, Fault::I2c(_)) {
            self.errors = self.errors.saturating_add(1);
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
            Help => return out.write_str(HELP),
            PwmInfo => return self.pwm_info(out),
            Info => return self.info(board, out),
            Stop => {
                self.stop(board);
                return out.write_str("Motor outputs disabled\r\n");
            }
            Amp(percent) if self.mode == Mode::OpenLoop => {
                self.field.set_amp(board.ticks(), percent);
                return write!(out, "target_amp={percent}%\r\n");
            }
            Amp(_) => return out.write_str("error: use foc_amp during foc_start\r\n"),
            Torque(n) if self.mode == Mode::Torque => {
                self.torque = n;
                return write!(out, "Uq={n}%\r\n");
            }
            _ if self.mode != Mode::Idle => return out.write_str("error: foc_stop first\r\n"),
            Direction(n) => {
                if self.direction != n {
                    self.aligned = false;
                }
                self.direction = n;
            }
            Rate(hz) => self.hz = hz,
            Limit(percent) => self.limit = percent,
            KpTenths(n) => self.swing_settings.kp_tenths = n,
            KdTenths(n) => self.swing_settings.kd_tenths = n,
            SwingSpeed(dps) => self.swing_settings.speed_dps = dps,
            Init(pairs) => {
                self.stop(board);
                self.aligned = false;
                self.valid = false;
                self.offset = 0;
                self.calibration = None;
                self.weak_alignment = false;
                if !board.pwm_init() {
                    self.fail(board, Fault::Pwm);
                    return out.write_str("error: PWM init failed, outputs disabled\r\n");
                }
                self.pairs = pairs;
                self.fault = None;
                return write!(
                    out,
                    "PWM ready, outputs disabled, pole_pairs={pairs} experiment={}\r\n",
                    self.experiment_label()
                );
            }
            // 実験モードは停止中だけ変更でき、PWM 再初期化では変更しない。
            Experiment(on) => {
                self.experiment = on;
                // ML を許可して取得した校正結果は通常モードに持ち込まない。
                if !on && self.weak_alignment && self.aligned {
                    self.aligned = false;
                    return out.write_str(
                        "experiment=off, weak-field alignment cleared. Run foc_align again.\r\n",
                    );
                }
                return self.experiment_info(out);
            }
            _ if self.pairs == 0 => return out.write_str("error: run pwm_init first\r\n"),
            Offset(n) => {
                self.calibration = None;
                self.weak_alignment = false;
                self.offset = (i64::from(n) * i64::from(TURN) / 36000) as i32;
                self.aligned = true;
            }
            Start(rpm, percent) => {
                if rpm * self.pairs > 3000 {
                    return out.write_str("error: rpm * pole_pairs must be <= 3000\r\n");
                }
                if !board.arm() {
                    self.fail(board, Fault::Pwm);
                    return out.write_str("error: PWM arm failed, outputs disabled\r\n");
                }
                self.enabled = true;
                self.duty = [PERIOD / 2; 3];
                self.fault = None;
                self.field = Field::start(board.ticks(), rpm, percent);
                self.mode = Mode::OpenLoop;
                return write!(
                    out,
                    "OpenLoop {rpm} rpm, target_amp={percent}%, foc_stop or Ctrl+C\r\n"
                );
            }
            Torque(0) => return out.write_str("Motor outputs disabled\r\n"),
            Torque(_) | Swing if !self.aligned => {
                return out.write_str("error: run foc_align first\r\n");
            }
            Align(_) | Torque(_) | Swing if self.transfer.is_some() => {
                return out.write_str("error: I2C cleanup in progress\r\n");
            }
            Swing => {
                self.swing_fault = None;
                self.begin_feedback(Mode::Swing, board.ticks());
                return write!(
                    out,
                    "Swing +/-45 deg from current position, experiment={}, foc_stop or Ctrl+C\r\n",
                    self.experiment_label()
                );
            }
            Align(percent) => {
                self.aligned = false;
                self.align = Alignment {
                    min: i32::MAX,
                    max: i32::MIN,
                    ..Alignment::default()
                };
                self.align_percent = percent;
                self.begin_feedback(Mode::Align, board.ticks());
                return write!(
                    out,
                    "Align 20 rpm, {percent}% bus, reading AS5600 on I2C1 at {} Hz, experiment={}, foc_stop or Ctrl+C\r\n",
                    self.hz,
                    self.experiment_label()
                );
            }
            Torque(n) => {
                self.torque = n;
                self.begin_feedback(Mode::Torque, board.ticks());
                return write!(
                    out,
                    "Torque Uq={n}%, experiment={}, foc_stop or Ctrl+C\r\n",
                    self.experiment_label()
                );
            }
        }
        out.write_str("OK\r\n")
    }

    fn begin_feedback(&mut self, mode: Mode, now: u64) {
        self.mode = mode;
        self.next = now;
        self.start = now;
        self.fault = None;
        self.valid = false;
        self.travel = 0;
        self.reads = 0;
        self.status = 0;
        self.weak_status = None;
        self.measured_hz = 0;
        self.cycle_us = 0;
        self.i2c_us = 0;
    }

    pub fn poll(&mut self, board: &mut impl Board) -> Result<bool, Fault> {
        let now = board.ticks();
        if matches!(self.mode, Mode::Idle | Mode::OpenLoop) {
            if let Some(read) = &mut self.transfer
                && read.poll(board.port(), now as u32).is_ready()
            {
                self.transfer = None;
            }
            if self.mode == Mode::OpenLoop {
                let dt = now - self.field.last;
                if dt > SECOND / 200 {
                    return Err(Fault::Deadline);
                }
                if dt >= SECOND / 1000 {
                    self.field.advance(now, self.pairs, false);
                    self.duty = phases(self.field.angle, self.field.amp_bp);
                    board.write_phases(self.duty);
                }
            }
            return Ok(false);
        }

        if now < self.next {
            return Ok(false);
        }
        let period = SECOND / u64::from(self.hz);
        let deadline = self.next + period;
        if now >= deadline {
            return Err(Fault::Deadline);
        }
        let Some(raw) = self.read_angle(board, now)? else {
            return Ok(false);
        };
        if board.ticks() >= deadline {
            return Err(Fault::Deadline);
        }
        let delta = (raw - self.raw + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2;
        self.raw = raw;
        self.valid = true;
        if self.mode == Mode::Swing {
            // 最初の正常な読み出しで原点を決め、EN を上げる前は Uq=0 とする。
            let swing = self
                .swing
                .get_or_insert_with(|| Swing::new(raw, now, self.swing_settings));
            swing.update(raw, self.direction, now, self.limit)?;
        }
        if !self.enabled {
            if !board.arm() {
                return Err(Fault::Pwm);
            }
            self.enabled = true;
            if self.mode == Mode::Align {
                self.field = Field::start(now, 20, self.align_percent);
            }
        } else if self.mode == Mode::Torque {
            self.travel += i64::from(self.direction * delta);
        } else if self.mode == Mode::Align && self.field.angle != 0 {
            self.align.travel += delta;
        }

        let electrical = self.electrical();
        self.duty = if self.mode == Mode::Align {
            self.field.advance(now, self.pairs, true);
            if self.field.angle == TURN
                && self.align.check(now, self.pairs as i32, self.direction)?
            {
                // 正弦波の位相 0 で電圧ベクトルは -β 方向。
                self.offset = (self.direction * self.mechanical() * self.pairs as i32 + TURN / 4)
                    .rem_euclid(TURN);
                self.calibration = Some(Calibration {
                    raw: self.raw,
                    electrical: self.electrical(),
                    compare: self.duty,
                    timer: board.pwm_readback(),
                });
                self.stop(board);
                self.weak_alignment = self.weak_status.is_some();
                self.aligned = true;
                return Ok(true);
            }
            phases(self.field.angle, self.field.amp_bp)
        } else {
            // Ud=0 の逆 Park・逆 Clarke は各相の -Uq sin(θ - 120°×相番号) と等価。
            phases(electrical, -self.uq_bp())
        };
        if board.ticks() >= deadline {
            return Err(Fault::Deadline);
        }
        board.write_phases(self.duty);
        if let Some(swing) = &mut self.swing {
            swing.record_drive(
                board.ticks(),
                electrical,
                self.duty,
                board.pwm_readback(),
                self.limit,
            );
        }
        let end = board.ticks();
        if end >= deadline {
            return Err(Fault::Deadline);
        }
        self.cycle_us = (end - self.read_start) / 27;
        let elapsed = self.read_start - self.start;
        self.measured_hz = ((self.reads - 1) * SECOND + elapsed / 2)
            .checked_div(elapsed)
            .unwrap_or(0);
        self.next = deadline;
        Ok(false)
    }

    // AS5600 の STATUS、RAW ANGLE 上位・下位を連続受信。最初の正常応答まで EN は Low。
    fn read_angle(&mut self, board: &mut impl Board, now: u64) -> Result<Option<i32>, Fault> {
        let read = self.transfer.get_or_insert_with(|| {
            self.read_start = now;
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
        self.reads += 1;
        let raw = i32::from(u16::from_be_bytes([bytes[1], bytes[2]]) & 0x0fff);
        self.transfer = None;
        self.i2c_us = (board.ticks() - self.read_start) / 27;
        self.check_magnet()?;
        Ok(Some(raw))
    }

    // Align、Torque、Swing の全サンプルに同じ判定を適用する。
    fn check_magnet(&mut self) -> Result<(), Fault> {
        let weak = self.status & ML != 0;
        if weak {
            // 一時的な磁界不足も停止後の foc_info から確認できるようにする。
            self.weak_status.get_or_insert(self.status);
        }
        // 磁石未検出・過大は ML 同時検出時も必ず停止する。
        if self.status & MD == 0 {
            return Err(Fault::MagnetMissing);
        }
        if self.status & MH != 0 {
            return Err(Fault::MagnetStrong);
        }
        if weak && !self.experiment {
            return Err(Fault::MagnetWeak);
        }
        Ok(())
    }

    fn experiment_label(&self) -> &'static str {
        if self.experiment { "on" } else { "off" }
    }

    pub fn experiment_info(&self, out: &mut impl Write) -> fmt::Result {
        let action = if self.experiment {
            "warning only"
        } else {
            "stop"
        };
        write!(
            out,
            "experiment={}, AS5600 ML=1 alone: {action}. MD=0, MH=1 and I2C errors still stop the motor.\r\n",
            self.experiment_label()
        )
    }

    pub fn weak_status(&self) -> Option<u8> {
        self.weak_status
    }

    pub fn alignment_result(&self, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "\r\nAligned, outputs disabled. raw={} offset_cdeg={} align_travel_counts={} i2c_reads={}\r\n",
            self.raw,
            cdeg(self.offset),
            self.align.travel,
            self.reads
        )
    }

    fn pwm_info(&self, out: &mut impl Write) -> fmt::Result {
        let f = &self.field;
        write!(
            out,
            "TIMER3 U=PB6 V=PB7 W=PB8 EN=PB9 20000 Hz PERIOD={PERIOD} enabled={} mode={:?} pole_pairs={}\r\n\
            target_rpm={} milli_rpm={} electrical_mHz={} angle_cdeg={} target_amp={}% current_amp_bp={} compare_UVW={:?}\r\n",
            self.enabled,
            self.mode,
            self.pairs,
            f.target_rpm,
            f.milli_rpm,
            f.milli_rpm * self.pairs / 60,
            cdeg(f.angle),
            f.target_percent,
            f.amp_bp,
            self.duty
        )
    }

    fn info(&self, board: &impl Board, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "FOC {:?} enabled={} aligned={} sensor_valid={} raw={} mechanical_cdeg={} electrical_cdeg={} offset_cdeg={} pairs={} direction={} align_travel_counts={}\r\n\
            Uq={}% limit_bus_bp={} uq_bus_bp={} torque_travel_counts={} align_bus_bp={} duty_UVW_bp={:?} target_Hz={} measured_Hz={} cycle_us={} i2c_us={} i2c_errors={} fault={:?}\r\nI2C1 AS5600 addr=0x36 status={:#04x} i2c_reads={}\r\n",
            self.mode,
            self.enabled,
            self.aligned,
            self.valid,
            self.raw,
            cdeg(self.mechanical()),
            cdeg(self.electrical()),
            cdeg(self.offset),
            self.pairs,
            self.direction,
            self.align.travel,
            self.uq_bp() / self.limit,
            self.limit * 100,
            self.uq_bp(),
            self.travel,
            self.align_percent * 100,
            self.duty.map(|v| v * 10000 / PERIOD),
            self.hz,
            self.measured_hz,
            self.cycle_us,
            self.i2c_us,
            self.errors,
            self.fault,
            self.status,
            self.reads
        )?;
        write!(
            out,
            "experiment={} MD={} ML={} MH={}",
            self.experiment_label(),
            u8::from(self.status & MD != 0),
            u8::from(self.status & ML != 0),
            u8::from(self.status & MH != 0),
        )?;
        if let Some(status) = self.weak_status {
            write!(out, " warning=WeakMagnet weak_status={status:#04x}")?;
        }
        write!(out, "\r\nSwingConfig {}\r\n", self.swing_settings)?;
        if self.mode == Mode::Idle
            && let Some(snapshot) = &self.swing_fault
        {
            return snapshot.info(out);
        }
        if self.aligned
            && let Some(calibration) = &self.calibration
        {
            calibration.info(out)?;
        }
        if let Some(swing) = &self.swing {
            swing.info(out, self.start, self.limit)?;
        } else if self.mode == Mode::Torque && self.enabled {
            board
                .pwm_readback()
                .info(out, self.electrical(), self.duty)?;
        }
        Ok(())
    }
}
