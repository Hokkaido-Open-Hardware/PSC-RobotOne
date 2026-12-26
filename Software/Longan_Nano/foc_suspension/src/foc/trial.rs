//! 無負荷での短時間の Iq 試験。速度は AS5600 の機械角から求める。
use super::{Board, COUNTS, Fault, Mode, Motor, SECOND};
use core::fmt::{self, Write};

pub(super) const DURATION: u64 = SECOND * 2;
const WINDOW: u64 = SECOND / 100;
const TRIAL_MAX_RPM: i32 = 60;

#[derive(Default)]
pub(super) struct Trial {
    window_start: u64,
    travel: i32,
    last_travel: i32,
    last_progress: u64,
    progress: i32,
    pub(super) tracking_max: u32,
    peak: i32,
    rpm: i32,
}

impl Trial {
    pub(super) fn observe(&mut self, elapsed: u64, delta: i32, target: i32) -> Result<(), Fault> {
        self.travel += delta;
        let forward = self.travel * target.signum();
        // 角度の量子化や静止時の揺れを許容し、往復運動で停止監視をリセットしない。
        if forward < self.progress - 8 {
            return Err(Fault::Reverse);
        }
        if forward >= self.progress + 8 {
            self.progress = forward;
            self.last_progress = elapsed;
        }
        if elapsed - self.last_progress >= SECOND / 2 {
            return Err(Fault::Stall);
        }
        let dt = elapsed - self.window_start;
        if dt >= WINDOW {
            let distance = self.travel - self.last_travel;
            self.last_travel = self.travel;
            self.window_start = elapsed;
            let n = i64::from(distance) * 60 * SECOND as i64;
            let den = i64::from(COUNTS) * dt as i64;
            self.rpm = ((n + n.signum() * den / 2) / den) as i32;
            if self.rpm.abs() > self.peak.abs() {
                self.peak = self.rpm;
            }
            // 表示用の整数 rpm へ丸める前に、正逆両方向を判定する。
            if n.abs() >= i64::from(TRIAL_MAX_RPM) * den {
                return Err(Fault::Overspeed);
            }
        }
        Ok(())
    }

    pub(super) fn request(&self, target: i32) -> i32 {
        // 10～20 rpm でトルク指令を絞る。能動的な逆転指令は出さない。
        target * (20 - self.rpm.abs()).clamp(0, 10) / 10
    }
}

impl Motor {
    pub fn in_trial(&self) -> bool {
        self.mode == Mode::Trial
    }

    pub(super) fn finish_trial(
        &mut self,
        board: &mut impl Board,
    ) -> Result<Option<&'static str>, Fault> {
        self.stop(board);
        if !board.phases_low(false) {
            return Err(Fault::Pwm);
        }
        Ok(Some("Trial complete, outputs disabled"))
    }

    pub fn write_trial_results(&self, out: &mut impl Write) -> fmt::Result {
        let t = &self.trial;
        if t.tracking_max > 0 {
            write!(
                out,
                "WARN Tracking max_ms={}\r\n",
                t.tracking_max * 1000 / self.timing.control_hz()
            )?;
        }
        write!(
            out,
            "Trial travel_counts={} last_rpm={} peak_rpm={} status=0x{:02x}\r\n",
            t.travel, t.rpm, t.peak, self.status
        )
    }
}
