//! 開ループ、電気角の校正、AS5600 を使った電圧モード FOC。
use crate::commands::{Command, HELP};
use crate::field::{COUNTS, Field, TURN, cdeg, phases};
use crate::i2c::{self, Request, Transfer};
use crate::{Board, PERIOD, SECOND};
use core::fmt::{self, Write};
use core::task::Poll;

#[derive(Default, Debug, PartialEq, Copy, Clone)]
enum Mode {
    #[default]
    Idle,
    OpenLoop,
    Align,
    Torque,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fault {
    Pwm,
    Deadline,
    I2c(i2c::Error),
    Magnet,
    Alignment,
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

#[derive(Default)]
pub struct Motor {
    mode: Mode,
    pairs: u32,
    enabled: bool,
    duty: [u32; 3],
    field: Field,
    align: Alignment,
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
        self.torque * self.limit
    }

    pub fn diagnostics_ready(&self) -> bool {
        self.mode == Mode::Idle && self.transfer.is_none()
    }

    pub fn stop(&mut self, board: &mut impl Board) {
        board.disable();
        self.mode = Mode::Idle;
        self.enabled = false;
        self.duty = [0; 3];
        self.field = Field::default();
        self.torque = 0;
        // 進行中の I2C は poll で STOP・復旧まで進め、結果は捨てる。
    }

    pub fn fail(&mut self, board: &mut impl Board, fault: Fault) {
        self.stop(board);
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
            Info => return self.info(out),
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
            Init(pairs) => {
                self.stop(board);
                self.aligned = false;
                self.valid = false;
                self.offset = 0;
                if !board.pwm_init() {
                    self.fail(board, Fault::Pwm);
                    return out.write_str("error: PWM init failed, outputs disabled\r\n");
                }
                self.pairs = pairs;
                self.fault = None;
                return write!(out, "PWM ready, outputs disabled, pole_pairs={pairs}\r\n");
            }
            _ if self.pairs == 0 => return out.write_str("error: run pwm_init first\r\n"),
            Offset(n) => {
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
            Torque(_) if !self.aligned => return out.write_str("error: run foc_align first\r\n"),
            Align(_) | Torque(_) if self.transfer.is_some() => {
                return out.write_str("error: I2C cleanup in progress\r\n");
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
                    "Align 20 rpm, {percent}% bus, reading AS5600 on I2C1 at {} Hz, foc_stop or Ctrl+C\r\n",
                    self.hz
                );
            }
            Torque(n) => {
                self.torque = n;
                self.begin_feedback(Mode::Torque, board.ticks());
                return write!(out, "Torque Uq={n}%, foc_stop or Ctrl+C\r\n");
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
        } else if self.field.angle != 0 {
            self.align.travel += delta;
        }

        self.duty = if self.mode == Mode::Align {
            self.field.advance(now, self.pairs, true);
            if self.field.angle == TURN
                && self.align.check(now, self.pairs as i32, self.direction)?
            {
                // 正弦波の位相 0 で電圧ベクトルは -β 方向。
                self.offset = (self.direction * self.mechanical() * self.pairs as i32 + TURN / 4)
                    .rem_euclid(TURN);
                self.stop(board);
                self.aligned = true;
                return Ok(true);
            }
            phases(self.field.angle, self.field.amp_bp)
        } else {
            // Ud=0 の逆 Park・逆 Clarke は各相の -Uq sin(θ - 120°×相番号) と等価。
            phases(self.electrical(), -self.uq_bp())
        };
        if board.ticks() >= deadline {
            return Err(Fault::Deadline);
        }
        board.write_phases(self.duty);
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
        if self.status & 0x38 != 0x20 {
            // MD=1, ML=MH=0
            return Err(Fault::Magnet);
        }
        Ok(Some(raw))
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

    fn info(&self, out: &mut impl Write) -> fmt::Result {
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
            self.torque,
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
        )
    }
}
