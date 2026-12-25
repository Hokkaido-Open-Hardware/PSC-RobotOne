//! 通電中は履歴としきい値超過を記録する。UART 用の整形は EN 遮断後に行う。
use super::{Fault, Mode, Motor, SECOND};
use crate::current::{Sensors, drv8316_ma};
use crate::{AdcSyncStatus, PERIOD};
use core::fmt::{self, Write};

const HISTORY: usize = 32;

#[derive(Clone, Copy, Default)]
struct Frame {
    ticks: u64,
    dma_cnt: u16,
    raw: [u16; 3],
    duty: [u16; 3],
    current: bool,
}

#[derive(Default)]
pub(super) struct Trace {
    prior: [Frame; HISTORY],
    last: Option<Frame>,
    next: usize,
    len: usize,
    reason: Option<Fault>,
    over_scans: u64,
    peak_ma: i32,
    phase_sum: bool,
    zero: [i32; 3],
}

impl Trace {
    pub(super) fn begin(&mut self, zero: [i32; 3]) {
        self.next = 0;
        self.len = 0;
        self.last = None;
        self.reason = None;
        self.over_scans = 0;
        self.peak_ma = 0;
        self.phase_sum = false;
        self.zero = zero;
    }

    pub(super) fn observe_current(&mut self, ma: [i32; 3], corrected: [i32; 3], threshold: i32) {
        let mut peak = 0;
        for value in ma.into_iter().chain(corrected) {
            peak = peak.max(value.abs());
        }
        if peak >= threshold {
            self.over_scans = self.over_scans.saturating_add(1);
            self.peak_ma = self.peak_ma.max(peak);
        }
    }

    pub(super) fn push(
        &mut self,
        status: AdcSyncStatus,
        raw: [u16; 3],
        duty: [u32; 3],
        mode: Mode,
    ) {
        if self.reason.is_some() {
            return;
        }
        let frame = Frame {
            ticks: status.dma_ticks,
            dma_cnt: status.dma_cnt,
            raw,
            duty: duty.map(|v| v as u16),
            current: mode == Mode::Current,
        };
        if let Some(prev) = self.last.replace(frame) {
            self.prior[self.next] = prev;
            self.next = (self.next + 1) % HISTORY;
            self.len = (self.len + 1).min(HISTORY);
        }
        if self.over_scans > 0 {
            self.freeze(Fault::Overcurrent);
        }
    }

    pub(super) fn freeze(&mut self, reason: Fault) {
        if self.last.is_some() {
            self.phase_sum |= reason == Fault::PhaseSum;
            self.reason.get_or_insert(reason);
        }
    }

    pub(super) fn ready(&self) -> bool {
        self.reason.is_some()
    }
}

impl Motor {
    pub fn write_trace(&self, line: &mut usize, out: &mut impl Write) -> Result<bool, fmt::Error> {
        let t = &self.trace;
        let (Some(last), Some(reason)) = (t.last, t.reason) else {
            return Ok(true);
        };
        if *line == 0 {
            write!(
                out,
                "Current trace {:?} pwm_Hz={} trigger_cnt={} zero={:?} gain={:?} trip_mA={}\r\n",
                reason,
                self.timing.pwm_hz(),
                self.timing.sample_at(),
                t.zero,
                self.sensors.gain,
                self.sensors.trip
            )?;
            if t.over_scans > 0 {
                write!(
                    out,
                    "Overcurrent scans={} peak_mA={}\r\n",
                    t.over_scans, t.peak_ma
                )?;
            }
            if t.phase_sum && reason != Fault::PhaseSum {
                out.write_str("PhaseSum\r\n")?;
            }
            out.write_str("index,trigger_us,dma_cnt,quiet_cnt,mode,adc_u,adc_v,adc_w,iu_mA,iv_mA,iw_mA,sum_mA,cu_mA,cv_mA,cw_mA,corrected_sum_mA,pwm_u,pwm_v,pwm_w\r\n")?;
            *line = 1;
            return Ok(false);
        }
        let n = *line - 1;
        let f = if n == t.len {
            last
        } else {
            t.prior[(t.next + HISTORY - t.len + n) % HISTORY]
        };
        // DMA 完了検出時の CNT から CH3 一致時刻を逆算。20 kHz では CNT の折返しもあり得る。
        let elapsed = (u32::from(f.dma_cnt) + PERIOD - self.timing.sample_at()) % PERIOD;
        let ticks = f
            .ticks
            .saturating_sub(u64::from(elapsed * self.timing.divider()) / 4);
        let [u, v, w] = f.duty;
        let quiet = self
            .timing
            .sample_at()
            .saturating_sub(u32::from(u.max(v).max(w)));
        let [a, b, c] = f.raw;
        write!(
            out,
            "{},{},{},{},{},{a},{b},{c},",
            n as i32 - t.len as i32,
            ticks / (SECOND / 1_000_000),
            f.dma_cnt,
            quiet,
            if f.current { "Iq" } else { "V" }
        )?;
        if let Ok(ma) = Sensors::convert(f.raw, t.zero, self.sensors.gain) {
            let [i, j, k] = ma;
            let [x, y, z] = drv8316_ma(ma);
            write!(out, "{i},{j},{k},{},{x},{y},{z},{},", i + j + k, x + y + z)?;
        } else {
            out.write_str("NA,NA,NA,NA,NA,NA,NA,NA,")?;
        }
        write!(out, "{u},{v},{w}\r\n")?;
        *line += 1;
        Ok(n == t.len)
    }
}
