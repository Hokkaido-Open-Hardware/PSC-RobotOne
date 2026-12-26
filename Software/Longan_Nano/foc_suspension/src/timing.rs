//! 周波数間で比較値の単位を統一。TIMER3 の PSC だけで周期を変更する。
use crate::{PERIOD, SYSCLK_HZ, TICKS_PER_SECOND};

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum Timing {
    Khz5,
    Khz10,
    #[default]
    Khz20,
}

impl Timing {
    pub const fn divider(self) -> u32 {
        match self {
            Self::Khz5 => 4,
            Self::Khz10 => 2,
            Self::Khz20 => 1,
        }
    }

    pub const fn pwm_hz(self) -> u32 {
        SYSCLK_HZ / self.divider() / PERIOD
    }

    pub const fn sample_hz(self) -> u32 {
        // 2、4、5 PWM 周期に 1 回。ADC 待ちが最長でも演算時間を残す。
        match self {
            Self::Khz5 | Self::Khz10 => 2500,
            Self::Khz20 => 4000,
        }
    }

    // 電圧運転・位置合わせ・測定試験の周期は維持する。
    pub const fn sample_step(self) -> u64 {
        TICKS_PER_SECOND / self.sample_hz() as u64
    }

    pub const fn control_hz(self) -> u32 {
        match self {
            Self::Khz20 => 2000, // 電流 PI は 10 PWM 周期ごと
            _ => self.sample_hz(),
        }
    }

    pub const fn step(self) -> u64 {
        TICKS_PER_SECOND / self.control_hz() as u64
    }

    // 通電前の同期測定直後を起点に、半周期早く次の比較一致を待ち始める。
    pub const fn trigger_lead(self) -> u64 {
        TICKS_PER_SECOND / self.pwm_hz() as u64 / 2
    }

    pub const fn counts_per_us(self) -> u32 {
        SYSCLK_HZ / 1_000_000 / self.divider()
    }

    pub const fn sample_us(self) -> u32 {
        // 5/10 kHz は最大 duty 70% からも 10 µs 整定。20 kHz は従来の 39 µs。
        match self {
            Self::Khz5 => 150,
            Self::Khz10 => 80,
            Self::Khz20 => 39,
        }
    }

    pub const fn sample_at(self) -> u32 {
        self.sample_us() * self.counts_per_us()
    }

    // CH3 が Low の間だけ同期を許可。比較直前の 2 µs は次周期を待つ。
    pub const fn trigger_window(self, cnt: u32) -> bool {
        cnt < self.sample_at() - 2 * self.counts_per_us()
    }

    pub const fn timeout_us(self) -> u32 {
        1_000_000 / self.pwm_hz() + 50
    }
}

// ADC0 は APB2/8、3ch 各 28.5 + 12.5 clocks。ここだけ SYSCLK 単位。
pub(crate) const SCAN_COUNTS: u32 = 3 * 41 * 8;
const _: () = {
    let us = SYSCLK_HZ / 1_000_000;
    let mut i = 0;
    while i < 3 {
        let t = [Timing::Khz5, Timing::Khz10, Timing::Khz20][i];
        assert!(t.pwm_hz().is_multiple_of(t.control_hz()));
        assert!(t.pwm_hz().is_multiple_of(t.sample_hz()));
        assert!(t.sample_at() >= crate::MAX_COMPARE + 4 * t.counts_per_us());
        assert!(t.sample_at() >= PERIOD * 60 / 100 + 9 * t.counts_per_us());
        assert!((PERIOD - t.sample_at()) * t.divider() >= SCAN_COUNTS + us);
        // 初回のトリガー待ちと、後続の PWM 周期を含めて演算時間を残す。
        let extra_scans = if matches!(t, Timing::Khz20) { 2 } else { 0 };
        let wait_us = t.timeout_us() + extra_scans * 1_000_000 / t.pwm_hz();
        assert!(wait_us + 50 <= 1_000_000 / t.control_hz());
        assert!(wait_us + 50 <= 1_000_000 / t.sample_hz());
        i += 1;
    }
};
