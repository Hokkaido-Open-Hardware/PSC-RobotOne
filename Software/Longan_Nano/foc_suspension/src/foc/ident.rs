//! 固定軸で U と V/W 間に正負の微小電圧を印加。計測中は UART を使わない。
use super::{ANGLE_PERIOD, Board, COUNTS, Fault, Mode, Motor, SECOND, Stage};
use crate::{PERIOD, Timing};
use core::fmt::{self, Write};

const BASE: u32 = PERIOD / 2;
const FREQUENCIES: [Timing; 3] = [Timing::Khz5, Timing::Khz10, Timing::Khz20];
// 0.25, 0.5, 0.75, 1.0 ポイントを最寄りカウントへ丸める。
const STEPS: [i32; 8] = [14, -14, 27, -27, 41, -41, 54, -54];
const PRE: usize = 3;
const ON: u64 = SECOND / 500;
const REST: u64 = SECOND / 20;
// 通電前の警告も各パルス最大 1 組。
const RECORDS: usize = STEPS.len()
    * ((PRE + 1) * FREQUENCIES.len()
        + 2 * (ON / Timing::Khz5.sample_step()
            + ON / Timing::Khz10.sample_step()
            + ON / Timing::Khz20.sample_step()) as usize);

#[derive(Clone, Copy, Default)]
struct Record {
    time_us: u32,
    raw: [u16; 3],
    angle: u16,
    compare: u16,
    khz: u16,
}

#[derive(Clone, Copy, Debug, Default)]
enum Phase {
    #[default]
    Prepare,
    Settling,
    Preflight,
    Baseline,
    Step,
    Decay,
    Rest,
}

struct Trip {
    fault: Fault,
    time_us: u32,
    duty: [u32; 3],
    fresh: bool,
}

pub(super) struct Identification {
    zero: [i32; 3],
    gain: [i32; 3],
    sum_limit: i32,
    sum_warnings: u32,
    max_sum: i32,
    preflight_warnings: u32,
    phase: Phase,
    timing: Timing,
    sampling: bool,
    stopped: Option<Trip>,
    records: [Record; RECORDS],
    len: usize,
    origin: u64,
    vbus: u32,
    pulse: usize,
    sample: usize,
    baseline_sum: [i32; 3],
    initial_angle: Option<i32>,
    pub(super) weak: bool,
}

impl Default for Identification {
    fn default() -> Self {
        Self {
            zero: [0; 3],
            gain: [0; 3],
            sum_limit: 0,
            sum_warnings: 0,
            max_sum: 0,
            preflight_warnings: 0,
            phase: Phase::Prepare,
            timing: FREQUENCIES[0],
            sampling: false,
            stopped: None,
            records: [Record::default(); RECORDS],
            len: 0,
            origin: 0,
            vbus: 0,
            pulse: 0,
            sample: 0,
            baseline_sum: [0; 3],
            initial_angle: None,
            weak: false,
        }
    }
}

impl Identification {
    pub(super) fn begin_preflight(&mut self) {
        self.phase = Phase::Preflight;
        self.sampling = true;
    }

    pub(super) fn write_baseline_fault(&self, trip: i32, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "Neutral PWM count={PRE} mean_mA={:?} limit_mA={} (trip/8)\r\n",
            self.baseline_sum.map(|v| v / PRE as i32),
            trip / 8
        )
    }

    pub(super) fn warn_sum(&mut self, abs_sum: i32, preflight: bool) {
        self.sum_warnings += 1;
        self.max_sum = self.max_sum.max(abs_sum);
        self.preflight_warnings += u32::from(preflight);
    }

    fn record(&mut self, now: u64, raw: [u16; 3], angle: i32, compare: u32) -> Result<(), Fault> {
        let record = self.records.get_mut(self.len).ok_or(Fault::Deadline)?;
        *record = Record {
            time_us: ((now - self.origin) / (SECOND / 1_000_000)) as u32,
            raw,
            angle: angle as u16,
            compare: compare as u16,
            khz: (self.timing.pwm_hz() / 1000) as u16,
        };
        self.len += 1;
        self.sampling = false;
        Ok(())
    }

    fn currents(&self, r: Record) -> Option<[i32; 3]> {
        crate::current::Sensors::convert(r.raw, self.zero, self.gain).ok()
    }

    fn step_mv(&self, compare: u32) -> i32 {
        if compare == 0 {
            return 0;
        } // PWM 無効の通電前検査
        let n = (compare as i32 - BASE as i32) * self.vbus as i32;
        (n + n.signum() * PERIOD as i32 / 2) / PERIOD as i32
    }
}

impl Motor {
    pub(super) fn record_preflight_warning(&mut self, now: u64) -> Result<(), Fault> {
        self.ident.record(now, self.sample.unwrap(), self.raw, 0)
    }

    // EN と PWM を切った直後、stop() が比較値を消す前に記録する。
    pub(super) fn ident_fault(&mut self, now: u64, fault: Fault) {
        let id = &mut self.ident;
        let fresh = if id.sampling {
            self.sample
                .is_some_and(|raw| id.record(now, raw, self.raw, self.duty[0]).is_ok())
        } else {
            // 三相同一指令の平均値チェックは記録直後に行う。
            ((matches!(id.phase, Phase::Baseline) && fault == Fault::ZeroDrift)
                || matches!(id.phase, Phase::Preflight))
                && self.sample.is_some()
                && id.len > 0
        };
        id.stopped = Some(Trip {
            fault,
            time_us: ((now - id.origin) / (SECOND / 1_000_000)) as u32,
            duty: self.duty,
            fresh,
        });
    }

    pub fn identifying(&self) -> bool {
        self.mode == Mode::Ident
    }

    pub(super) fn begin_ident(&mut self, board: &mut impl Board, vbus: u32) {
        self.stop(board);
        self.mode = Mode::Ident;
        let id = &mut self.ident;
        id.zero = self.sensors.zero.unwrap();
        id.gain = self.sensors.gain;
        id.sum_limit = self.sensors.trip / 4;
        id.sum_warnings = 0;
        id.preflight_warnings = 0;
        id.max_sum = 0;
        id.phase = Phase::Prepare;
        id.timing = FREQUENCIES[0];
        id.sampling = false;
        id.stopped = None;
        id.len = 0;
        id.origin = board.ticks();
        id.vbus = vbus;
        id.pulse = 0;
        id.initial_angle = None;
        id.weak = false;
        self.next = id.origin;
        self.next_angle = id.origin;
    }

    pub(super) fn poll_ident(
        &mut self,
        board: &mut impl Board,
        now: u64,
    ) -> Result<Option<&'static str>, Fault> {
        if self.stage == Stage::Off && now < self.next && self.transfer.is_none() {
            return Ok(None);
        }
        if self.stage == Stage::Pwm {
            self.hold_polls += 1;
            if self.hold_polls >= 4096 {
                return Err(Fault::Deadline);
            }
        }
        // 各パルスの EN 前、整定後、通電中 1 ms ごと。角度取得を待って電流監視を遅らせない。
        if now >= self.next_angle {
            if now >= self.next_angle + ANGLE_PERIOD {
                return Err(Fault::Deadline);
            }
            if let Some(raw) = self.read_angle(board, now, None)? {
                self.raw = raw;
                let origin = *self.ident.initial_angle.get_or_insert(raw);
                let delta = (raw - origin + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2;
                if delta.abs() > 8 {
                    return Err(Fault::Motion);
                }
                self.next_angle = now + ANGLE_PERIOD;
            } else if self.stage != Stage::Pwm {
                return Ok(None);
            }
        }

        if self.stage == Stage::Off && now < self.next {
            self.next_angle = self.next;
            return Ok(None);
        }
        if self.ident.pulse == FREQUENCIES.len() * STEPS.len() {
            self.stop(board);
            if self.pairs == 0 {
                return Err(Fault::Pwm);
            }
            return Ok(Some(if self.ident.weak {
                "WARN AS5600 weak magnet. Ident complete, outputs disabled"
            } else {
                "Ident complete, outputs disabled"
            }));
        }
        let timing = FREQUENCIES[self.ident.pulse / STEPS.len()];
        let step = timing.sample_step();
        match self.stage {
            Stage::Off => {
                self.ident.phase = Phase::Prepare;
                self.ident.timing = timing;
                if !board.phases_low(false) || !board.pwm_init(timing) {
                    return Err(Fault::Pwm);
                }
                self.ident.phase = Phase::Settling;
                self.begin_hold(board)?;
                self.next_angle = self.ready_at;
                return Ok(None);
            }
            Stage::PhasesLow => {
                self.start_drive(board, self.ready_at + ANGLE_PERIOD)?;
                self.ident.sampling = false;
                self.ident.phase = Phase::Baseline;
                self.ident.sample = 0;
                self.ident.baseline_sum = [0; 3];
                // CH3 より前に ADC を予約し、直前の比較一致を持ち越さない。
                self.next = self.start + step - timing.trigger_lead();
                return Ok(None);
            }
            Stage::Pwm => {}
        }
        if now < self.next {
            return Ok(None);
        }
        if now >= self.next + step {
            return Err(Fault::Deadline);
        }
        if !board.pwm_ok(self.duty) {
            return Err(Fault::Pwm);
        }
        self.hold_polls = 0;
        self.ident.sampling = true;
        self.sample_currents(board)?;
        let measured = board.ticks();
        if measured >= self.next + step {
            return Err(Fault::Deadline);
        }
        let id = &mut self.ident;
        id.record(measured, self.sample.unwrap(), self.raw, self.duty[0])?;
        id.sample += 1;
        let count = (ON / step) as usize;
        if id.sample <= PRE {
            for (total, ma) in id.baseline_sum.iter_mut().zip(self.ma.unwrap()) {
                *total += ma;
            }
        }
        if id.sample == PRE {
            // 三相 Low の通電前検査に加え、三相 50% でも同じゼロ点許容幅を確認。
            if id
                .baseline_sum
                .iter()
                .any(|sum| sum.abs() > (self.sensors.trip / 8) * PRE as i32)
            {
                return Err(Fault::ZeroDrift);
            }
            id.phase = Phase::Step;
            self.duty[0] = (BASE as i32 + STEPS[id.pulse % STEPS.len()]) as u32;
            board.write_phases(self.duty);
        } else if id.sample == PRE + count {
            // 三相同一指令で減衰を測る。EN Low では CSA の出力を使用できない。
            id.phase = Phase::Decay;
            self.duty = [BASE; 3];
            board.write_phases(self.duty);
        }
        self.next += step;
        if id.sample < PRE + 2 * count {
            return Ok(None);
        }
        board.disable();
        if !board.phases_low(false) {
            return Err(Fault::Pwm);
        }
        self.stage = Stage::Off;
        self.duty = [0; 3];
        id.phase = Phase::Rest;
        id.pulse += 1;
        self.next = measured + REST;
        // 未完了の I2C があれば休止中に検査してから次のパルスへ進む。
        if self.transfer.is_none() {
            self.next_angle = self.next;
        }
        Ok(None)
    }

    pub fn write_ident(&self, line: &mut usize, out: &mut impl Write) -> Result<bool, fmt::Error> {
        let id = &self.ident;
        if *line == 0 {
            if let Some(trip) = &id.stopped {
                write!(
                    out,
                    "Ident partial fault={:?} stage={:?} time_us={} pwm_hz={} compare_UVW={:?} u_step_mV={} rows={}\r\n",
                    trip.fault,
                    id.phase,
                    trip.time_us,
                    id.timing.pwm_hz(),
                    trip.duty,
                    id.step_mv(trip.duty[0]),
                    id.len
                )?;
                if !trip.fresh {
                    out.write_str("Fault ADC=N/A UVW_mA=N/A sum_mA=N/A\r\n")?;
                }
                if id.len != 0 {
                    let r = id.records[id.len - 1];
                    let source = if trip.fresh { "Fault" } else { "Last valid" };
                    write!(out, "{source} time_us={} ADC={:?} ", r.time_us, r.raw)?;
                    if let Some(ma) = id.currents(r) {
                        write!(out, "UVW_mA={ma:?} sum_mA={}\r\n", ma.iter().sum::<i32>())?;
                    } else {
                        out.write_str("UVW_mA=N/A sum_mA=N/A\r\n")?;
                    }
                }
            }
            if id.sum_warnings > 0 {
                write!(
                    out,
                    "WARN PhaseSum count={} preflight={} max_abs_mA={} limit_mA={}\r\n",
                    id.sum_warnings, id.preflight_warnings, id.max_sum, id.sum_limit
                )?;
            }
        } else if *line == 1 {
            out.write_str("time_us,pwm_hz,vbus_mV,duty_u,duty_v,duty_w,adc_u,adc_v,adc_w,iu_mA,iv_mA,iw_mA,angle_raw,u_step_mV,sum_mA,warning\r\n")?;
        } else {
            let r = id.records[*line - 2];
            let [u, v, w] = r.raw;
            let base = if r.compare == 0 { 0 } else { BASE };
            write!(
                out,
                "{},{},{},{},{base},{base},{u},{v},{w},",
                r.time_us,
                r.khz * 1000,
                id.vbus,
                r.compare
            )?;
            let mv = id.step_mv(u32::from(r.compare));
            if let Some(ma @ [a, b, c]) = id.currents(r) {
                let sum = ma.iter().sum::<i32>();
                write!(out, "{a},{b},{c},{},{mv},{sum},", r.angle)?;
                if let Some(trip) = &id.stopped
                    && trip.fresh
                    && *line == id.len + 1
                {
                    write!(out, "STOP_{:?}\r\n", trip.fault)?;
                } else if sum.abs() > id.sum_limit {
                    out.write_str("PhaseSum\r\n")?;
                } else {
                    out.write_str("-\r\n")?;
                }
            } else {
                write!(out, ",,,{},{mv},,STOP_AdcRail\r\n", r.angle)?;
            }
        }
        *line += 1;
        Ok(*line == id.len + 2)
    }
}
