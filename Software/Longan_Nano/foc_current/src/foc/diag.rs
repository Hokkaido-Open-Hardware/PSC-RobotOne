//! 電圧モード専用の受動診断。測定中に指令、ゲイン、遮断条件は変更しない。
mod wiring;

use super::{AS5600, Board, COUNTS, Mode, Motor, Request, SECOND, STATUS, Stage, TURN, Transfer};
use crate::field::sine;
use crate::i2c;
use core::fmt::{self, Write};
use core::task::Poll;

impl Motor {
    pub fn check_diag(&self) -> Result<(), &'static str> {
        if self.mode != Mode::OpenLoop || self.stage != Stage::Pwm {
            return Err("use foc_diag during foc_start");
        }
        if self.transfer.is_some() {
            return Err("I2C busy");
        }
        Ok(())
    }

    pub fn diag_output_ready(&self, now: u64) -> bool {
        self.transfer.is_none() && now + SECOND / 10_000 < self.next
    }
}

#[derive(Default)]
struct Wave {
    adc_min: i32,
    adc_max: i32,
    min: i32,
    max: i32,
    sum: i64,
    squares: i64,
    sin: i64,
    cos: i64,
}

impl Wave {
    fn add(&mut self, first: bool, adc: i32, value: i32, sin: i32, cos: i32) {
        if first {
            self.adc_min = adc;
            self.adc_max = adc;
            self.min = value;
            self.max = value;
        }
        self.adc_min = self.adc_min.min(adc);
        self.adc_max = self.adc_max.max(adc);
        self.min = self.min.min(value);
        self.max = self.max.max(value);
        self.sum += i64::from(value);
        self.squares += i64::from(value * value);
        self.sin += i64::from(value * sin);
        self.cos += i64::from(value * cos);
    }

    fn strong(&self) -> bool {
        self.adc_max - self.adc_min >= 12
    }

    fn span(&self) -> i32 {
        self.max - self.min
    }

    // 指令の基本波への射影。直流分を取り除き、交流電力の 70% 以上を説明できるか確認。
    fn phase(&self, n: i64, sin_sum: i64, cos_sum: i64) -> Option<i32> {
        let x = 2 * (self.sin - self.sum * sin_sum / n) / n;
        let y = 2 * (self.cos - self.sum * cos_sum / n) / n;
        let power = (self.squares - self.sum * self.sum / n) * 1_000_000 / n;
        if power <= 0 || (x * x + y * y) * 10 < 14 * power {
            return None;
        }
        // atan2 の 0～45 度を二次式で近似し、象限を戻す。
        let a = x.abs();
        let b = y.abs();
        let z = a.min(b) * 1000 / a.max(b);
        let mut deg = ((z * (60_000 - 15 * z) + 500_000) / 1_000_000) as i32;
        if b > a {
            deg = 90 - deg;
        }
        if x < 0 {
            deg = 180 - deg;
        }
        Some(if y < 0 { -deg } else { deg })
    }
}

enum EncoderError {
    I2c(i2c::Error),
    Invalid(&'static str),
}

#[derive(Default)]
struct Encoder {
    next: u64,
    start: u64,
    last: u64,
    raw: i32,
    travel: i32,
    field: i32,
    field_travel: i32,
    max_slip: i32,
    weak_status: Option<u8>,
    error: Option<EncoderError>,
}

impl Encoder {
    fn add(&mut self, motor: &Motor, now: u64, data: &[u8]) {
        const MD: u8 = 1 << 5;
        const ML: u8 = 1 << 4;
        const MH: u8 = 1 << 3;
        let status = data[0];
        if status & MD == 0 {
            self.error = Some(EncoderError::Invalid("magnet not detected"));
            return;
        }
        if status & MH != 0 {
            self.error = Some(EncoderError::Invalid("magnet too strong"));
            return;
        }
        // 電圧モードの診断に限り、磁石検出中の弱磁界は警告を残して測定を続ける。
        if status & ML != 0 {
            self.weak_status = Some(status);
        }
        let raw = i32::from(u16::from_be_bytes([data[1], data[2]]) & 0x0fff);
        if self.start == 0 {
            self.start = now;
        } else {
            let delta = (raw - self.raw + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2;
            // 最大 300 rpm で 5 ms に約 102 カウント。飛びや長い欠測を速度に含めない。
            if delta.abs() > 256 || now - self.last >= SECOND / 100 {
                self.error = Some(EncoderError::Invalid("angle jump or missing samples"));
                return;
            }
            self.travel += delta;
            self.field_travel += (motor.field.angle - self.field).rem_euclid(TURN);
            let actual = self.travel * motor.direction * motor.pairs * (TURN / COUNTS);
            self.max_slip = self.max_slip.max((self.field_travel - actual).abs());
        }
        self.raw = raw;
        self.field = motor.field.angle;
        self.last = now;
    }

    // 0.01 rpm。指令と比較する速度は絶対値、回転方向は別に判定する。
    fn rpm(&self) -> Option<u32> {
        if self.error.is_some() || self.last <= self.start {
            return None;
        }
        let divisor = (self.last - self.start) * COUNTS as u64;
        Some(
            ((u64::from(self.travel.unsigned_abs()) * SECOND * 6000 + divisor / 2) / divisor)
                as u32,
        )
    }
}

#[derive(Default)]
pub struct Diagnostic {
    target: u32,
    direction: i32,
    duration: u32,
    hz: u32,
    n: u32,
    calibrated: bool,
    full_turn: bool,
    driven: bool,
    rail: bool,
    last: [i32; 3],
    peak_sum: i32,
    waves: [Wave; 3],
    wiring: wiring::Wiring,
    sin_sum: i64,
    cos_sum: i64,
    phases: [Option<i32>; 3],
    encoder: Encoder,
    part: u8,
    failed: bool,
    uncertain: bool,
}

impl Diagnostic {
    // 加速と振幅ランプ完了後、原則 1 秒以上の整数電気周期、最長 10 秒。
    pub(super) fn sample(&mut self, motor: &Motor) {
        if self.n == 0 {
            let f = &motor.field;
            if f.milli_rpm != f.target_rpm * 1000 || f.amp_bp != f.target_percent * 100 {
                return;
            }
            self.target = f.target_rpm;
            self.direction = motor.direction;
            self.calibrated = motor.ma.is_some();
            self.driven = f.amp_bp != 0;
            let rate = self.target * motor.pairs as u32;
            let ms = (rate.div_ceil(60) * 60_000 + rate / 2) / rate;
            self.full_turn = ms <= 10_000;
            self.hz = motor.timing.sample_hz();
            self.duration = (ms.min(10_000) * self.hz).div_ceil(1000);
        }
        if self.n >= self.duration {
            return;
        }
        let raw = motor.sample.unwrap().map(i32::from);
        self.wiring.add(motor.duty, raw);
        self.last = motor.ma.unwrap_or(raw);
        self.peak_sum = self.peak_sum.max(self.last.iter().sum::<i32>().abs());
        let sin = sine(motor.field.angle);
        let cos = sine(motor.field.angle + TURN / 4);
        self.sin_sum += i64::from(sin);
        self.cos_sum += i64::from(cos);
        for (i, adc) in raw.into_iter().enumerate() {
            self.rail |= !(17..4079).contains(&adc);
            self.waves[i].add(self.n == 0, adc, self.last[i], sin, cos);
        }
        self.n += 1;
    }

    // 診断用 AS5600 は 200 Hz。通信失敗でも電圧モードの ADC・保護は継続。
    pub(super) fn poll_encoder(&mut self, motor: &mut Motor, board: &mut impl Board) {
        if self.n == 0 {
            return;
        }
        let now = board.ticks();
        let e = &mut self.encoder;
        if motor.transfer.is_none() && self.n < self.duration && e.error.is_none() && now >= e.next
        {
            motor.transfer = Some(Transfer::new(
                Request::read(AS5600, STATUS, 3).unwrap(),
                now as u32,
            ));
            e.next = now + SECOND / 200;
        }
        if let Some(t) = &mut motor.transfer
            && let Poll::Ready(result) = t.poll(board.port(), now as u32)
        {
            let t = motor.transfer.take().unwrap();
            match result {
                Ok(()) => e.add(motor, now, t.bytes()),
                Err(error) => e.error = Some(EncoderError::I2c(error)),
            }
        }
    }

    // 保護遮断は測定の完了を待たない。部分データで正常判定しない。
    pub fn aborted(fault: super::Fault, out: &mut impl Write) -> fmt::Result {
        use super::Fault;
        let reason = match fault {
            Fault::PhaseSum => "check zero, polarity, gain or sampling",
            Fault::AdcRail => "check CS wiring and ADC range",
            Fault::Overcurrent => "check load, wiring, gain and voltage",
            Fault::Pwm => "check timer and GPIO",
            Fault::Deadline => "control deadline missed",
            _ => "check foc_info",
        };
        write!(
            out,
            "Motor diagnostics\r\n{fault:?}: NG ({reason})\r\nResult           : FAIL\r\n"
        )
    }

    fn check(
        &mut self,
        out: &mut impl Write,
        name: &str,
        result: Option<bool>,
        cause: &str,
    ) -> fmt::Result {
        match result {
            Some(true) => write!(out, "{name:<17}: OK\r\n"),
            Some(false) => {
                self.failed = true;
                write!(out, "{name:<17}: NG ({cause})\r\n")
            }
            None => {
                self.uncertain = true;
                write!(out, "{name:<17}: 判定不能\r\n")
            }
        }
    }

    pub fn write_next(&mut self, out: &mut impl Write) -> Result<bool, fmt::Error> {
        if self.n == 0 || self.n < self.duration {
            return Ok(false);
        }
        let unit = if self.calibrated { "mA" } else { "ADC" };
        let rpm = self.encoder.rpm();
        let moving = self.encoder.travel.abs() >= 8;
        let spans = self.waves.each_ref().map(Wave::span);
        let max = *spans.iter().max().unwrap();
        let strong = self.waves.iter().all(Wave::strong);
        let signal = self.full_turn && self.driven && strong && !self.rail && max > 0;
        let valid_phase = signal && self.phases.iter().all(Option::is_some);
        let [u, v, w] = self.phases.map(Option::unwrap_or_default);
        let wrap = |x: i32| (x + 180).rem_euclid(360) - 180;
        let steps = [wrap(u - v), wrap(v - w), wrap(w - u)];
        let ordered = steps.iter().all(|&d| (d - 120).abs() <= 25);
        let offsets = [u, wrap(v + 120), wrap(w - 120)];
        let known = valid_phase && self.calibrated;
        match self.part {
            0 => write!(
                out,
                "Motor diagnostics\r\n------------------------------\r\nWindow           : {} ms\r\nTarget RPM       : {}.00\r\n",
                self.n * 1000 / self.hz,
                self.target
            )?,
            1 => match self.encoder.error {
                Some(EncoderError::I2c(error)) => {
                    self.failed = true;
                    write!(
                        out,
                        "I2C1             : NG ({error:?})\r\nEncoder          : NG (check I2C1 wiring and address)\r\n"
                    )?;
                }
                _ => {
                    out.write_str("I2C1             : OK\r\n")?;
                    match self.encoder.error {
                        Some(EncoderError::Invalid(reason)) => {
                            self.check(out, "Encoder", Some(false), reason)?
                        }
                        _ if rpm.is_none() => {
                            self.check(out, "Encoder", Some(false), "missing samples")?
                        }
                        _ if let Some(status) = self.encoder.weak_status => write!(
                            out,
                            "Encoder          : WARN (weak magnet, STATUS=0x{status:02X}, diagnostic only)\r\n"
                        )?,
                        _ => out.write_str("Encoder          : OK\r\n")?,
                    }
                }
            },
            2 => match rpm {
                Some(r) => {
                    let angle = (self.encoder.raw * 36000 + COUNTS / 2) / COUNTS;
                    write!(
                        out,
                        "Actual RPM       : {}.{:02}\r\nAS5600 raw       : {} ({}.{:02} deg)\r\n",
                        r / 100,
                        r % 100,
                        self.encoder.raw,
                        angle / 100,
                        angle % 100
                    )?;
                }
                None => out.write_str("Actual RPM       : N/A\r\n")?,
            },
            3 => {
                let rotation = if rpm.is_none() {
                    "N/A"
                } else if !moving {
                    "STOP"
                } else if self.encoder.travel > 0 {
                    "CW"
                } else {
                    "CCW"
                };
                write!(out, "Rotation         : {rotation}\r\n")?;
            }
            4 => self.check(
                out,
                "Direction",
                (rpm.is_some() && moving).then_some(self.encoder.travel.signum() == self.direction),
                "phase order or AS5600 DIR/foc_dir",
            )?,
            5 => self.check(
                out,
                "Speed",
                rpm.filter(|_| self.driven)
                    .map(|r| r.abs_diff(self.target * 100) <= self.target * 15),
                "stall, load or pole pairs",
            )?,
            6 => self.check(
                out,
                "PWM / angle",
                (rpm.is_some() && self.driven).then_some(self.encoder.max_slip <= TURN / 4),
                "slip, pole pairs or direction",
            )?,
            7 if !self.calibrated => write!(out, "\r\nLast CS1/CS2/CS3 : {:?} ADC\r\n", self.last)?,
            7 => write!(out, "\r\nLast UVW         : {:?} {unit}\r\n", self.last)?,
            8..=10 => {
                let i = usize::from(self.part - 8);
                self.phases[i] = self.waves[i].phase(i64::from(self.n), self.sin_sum, self.cos_sum);
                let name = if self.calibrated {
                    ["Phase U", "Phase V", "Phase W"][i]
                } else {
                    ["CS1", "CS2", "CS3"][i]
                };
                write!(out, "{name:<7} p-p      : {} {unit}\r\n", spans[i])?;
            }
            11 => {
                let wave = if self.rail {
                    Some(false)
                } else if self.driven && self.full_turn && self.waves.iter().any(Wave::strong) {
                    Some(valid_phase)
                } else {
                    None
                };
                self.check(
                    out,
                    "Waveform",
                    wave,
                    "rail, stuck input, distortion or noise",
                )?;
            }
            12 => self.check(
                out,
                "Phase balance",
                (signal && self.calibrated).then_some(*spans.iter().min().unwrap() * 4 >= 3 * max),
                "sensor gain or open phase",
            )?,
            13 => {
                let label = if self.calibrated {
                    "Phase UV/VW/WU"
                } else {
                    "CS 12/23/31"
                };
                if valid_phase {
                    write!(out, "{label:<17}: {steps:?} deg\r\n")?;
                } else {
                    write!(out, "{label:<17}: N/A\r\n")?;
                }
            }
            14 => self.check(
                out,
                "Phase spacing",
                known.then_some(steps.iter().all(|d| (d.abs() - 120).abs() <= 25)),
                "check gain signs or phase timing",
            )?,
            15 => self.check(
                out,
                "Phase sequence",
                known.then_some(ordered),
                "check U/V/W order and signs",
            )?,
            // 未校正の CS 番号や生 ADC の増減を、既知の相名・電流極性と混同しない。
            16..=19 if !self.calibrated => {}
            16 if known => write!(out, "UVW vs PWM       : {offsets:?} deg\r\n")?,
            16 => out.write_str("UVW vs PWM       : N/A\r\n")?,
            17 => {
                // 電流の遅れと配線違いは完全には分離できない。明確な入れ替えだけ報告。
                let order = if !known {
                    None
                } else if offsets.iter().all(|d| d.abs() <= 60 || d.abs() >= 150) {
                    Some(true)
                } else if offsets
                    .iter()
                    .filter(|d| (d.abs() - 120).abs() <= 25)
                    .count()
                    >= 2
                {
                    Some(false)
                } else {
                    None
                };
                self.check(out, "Sensor order", order, "check CS1/CS2/CS3 mapping")?;
            }
            18 => {
                let aligned = offsets.map(|d| d.abs() <= 60);
                let inverted = offsets.map(|d| d.abs() >= 150);
                let polarity = if !known {
                    None
                } else if aligned == [true; 3] {
                    Some(true)
                } else if (0..3).all(|i| aligned[i] || inverted[i]) {
                    Some(false)
                } else {
                    None
                };
                if known {
                    let [a, b, c] = offsets.map(|d| match d.abs() {
                        0..=60 => "OK",
                        150.. => "NG",
                        _ => "判定不能",
                    });
                    write!(out, "Polarity U/V/W   : {a} / {b} / {c}\r\n")?;
                }
                self.check(
                    out,
                    "Current polarity",
                    polarity,
                    "sensor polarity or gain sign, verify current_test",
                )?;
            }
            19 => self.check(
                out,
                "PWM / current",
                known.then_some(offsets.iter().all(|d| d.abs() <= 60)),
                "phase mapping, lag or back EMF",
            )?,
            20 if self.calibrated => write!(out, "Peak |U+V+W|     : {} mA\r\n", self.peak_sum)?,
            20 => out.write_str("Peak |U+V+W|     : N/A (uncalibrated)\r\n")?,
            21 => self.check(
                out,
                "Current sum",
                (signal && self.calibrated).then_some(self.peak_sum <= (max / 10).max(3)),
                "zero, gain, polarity or sampling",
            )?,
            22 => {
                if !self.wiring.write_next(out, self.n, valid_phase)? {
                    return Ok(false);
                }
            }
            _ => {
                let result = if self.failed {
                    "FAIL"
                } else if self.uncertain {
                    "判定不能"
                } else if self.encoder.weak_status.is_some() {
                    "WARN"
                } else {
                    "PASS"
                };
                write!(out, "\r\nResult           : {result}\r\n")?;
                return Ok(true);
            }
        }
        self.part += 1;
        Ok(false)
    }
}
