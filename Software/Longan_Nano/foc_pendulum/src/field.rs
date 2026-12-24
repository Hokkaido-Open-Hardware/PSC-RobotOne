//! 電気角と三相デューティ。1 周を 3 と AS5600 の 4096 分割で割り切れる単位にする。
use crate::{PERIOD, PwmReadback, SECOND};
use core::fmt::{self, Write};

pub const TURN: i32 = 3 * 65536;
pub const COUNTS: i32 = 4096;

pub fn cdeg(angle: i32) -> i32 {
    ((i64::from(angle) * 36000 + i64::from(TURN / 2)) / i64::from(TURN)) as i32 % 36000
}

// 0..90 度、3.75 度間隔。隣接点間は線形補間する。
const SINE: [i32; 25] = [
    0, 65, 131, 195, 259, 321, 383, 442, 500, 556, 609, 659, 707, 752, 793, 831, 866, 897, 924,
    947, 966, 981, 991, 998, 1000,
];

pub fn sine(angle: i32) -> i32 {
    let step = TURN / 96;
    let index = (angle / step) as usize;
    let sample = |i: usize| match i % 96 {
        n @ 0..=24 => SINE[n],
        n @ 25..=48 => SINE[48 - n],
        n @ 49..=72 => -SINE[n - 48],
        n => -SINE[96 - n],
    };
    sample(index) + (sample(index + 1) - sample(index)) * (angle % step) / step
}

// 100 bp = バス電圧の 1%。PWM mode 0 の比較値は High 時間。
pub fn phases(angle: i32, amplitude_bp: i32) -> [u32; 3] {
    [0, 2 * TURN / 3, TURN / 3].map(|offset| {
        let high = 5_000_000 + amplitude_bp * sine(angle + offset);
        ((u64::from(PERIOD) * high as u64 + 5_000_000) / 10_000_000) as u32
    })
}

impl PwmReadback {
    // TIMER3 の比較値を Clarke → Park 変換する。端子電圧や電流の測定値ではない。
    // 診断表示時だけ計算し、駆動指令には使用しない。
    fn dq_bp(&self, electrical: i32) -> (i64, i64) {
        let [u, v, w] = self.compare.map(i64::from);
        let alpha = (2 * u - v - w) * 1000;
        let beta = (v - w) * 1732;
        let sin = i64::from(sine(electrical));
        let cos = i64::from(sine(electrical + TURN / 4));
        // 3 相分と固定小数点の倍率を除き、バス電圧の 0.01% 単位に丸める。
        let divisor = 3 * i64::from(self.period) * 100;
        let bp = |n: i64| (n + n.signum() * divisor / 2) / divisor;
        (bp(alpha * cos + beta * sin), bp(-alpha * sin + beta * cos))
    }

    pub(crate) fn info(
        &self,
        out: &mut impl Write,
        electrical: i32,
        expected: [u32; 3],
    ) -> fmt::Result {
        if self.period == 0 {
            return out.write_str("TIMER3 period=0 register_match=false\r\n");
        }
        let duty = self
            .compare
            .map(|v| (v * 10000 + self.period / 2) / self.period);
        let (ud, uq) = self.dq_bp(electrical);
        write!(
            out,
            "TIMER3 EN={} CEN={} channels={:#05x} period={} CHCV_UVW={:?} duty_UVW_bp={:?} register_match={} pwm_ud_bp={ud} pwm_uq_bp={uq}\r\n",
            self.en,
            self.counter_on,
            self.channels,
            self.period,
            self.compare,
            duty,
            self.compare == expected && self.period == PERIOD
        )
    }
}

#[derive(Default)]
pub struct Field {
    pub angle: i32,
    pub target_rpm: u32,
    pub milli_rpm: u32,
    pub target_percent: i32,
    pub amp_bp: i32,
    pub last: u64,
    start: u64,
    remainder: u64,
    ramp_start: u64,
    ramp_ticks: u64,
    ramp_from: i32,
}

impl Field {
    pub fn start(now: u64, rpm: u32, percent: i32) -> Self {
        Self {
            start: now,
            last: now,
            ramp_start: now,
            ramp_ticks: SECOND,
            target_rpm: rpm,
            target_percent: percent,
            ..Self::default()
        }
    }

    pub fn set_amp(&mut self, now: u64, percent: i32) {
        self.ramp_start = now;
        self.ramp_ticks = SECOND / 4;
        self.ramp_from = self.amp_bp;
        self.target_percent = percent;
    }

    pub fn advance(&mut self, now: u64, pairs: u32, align: bool) {
        let dt = now - self.last;
        self.last = now;
        let progress = (now - self.ramp_start).min(self.ramp_ticks);
        let delta = self.target_percent * 100 - self.ramp_from;
        self.amp_bp =
            self.ramp_from + (i64::from(delta) * progress as i64 / self.ramp_ticks as i64) as i32;

        // 最初の 1 秒は静止。50 rpm/s で加速し、位相の端数を次回に繰り越す。
        let rotating = (now - self.start).saturating_sub(SECOND);
        self.milli_rpm =
            (rotating / (SECOND / 50_000)).min(u64::from(self.target_rpm) * 1000) as u32;
        let divisor = SECOND * 60_000;
        let advance = dt * u64::from(self.milli_rpm * pairs) * TURN as u64 + self.remainder;
        self.remainder = advance % divisor;
        let next = self.angle + (advance / divisor) as i32;
        self.angle = if align { next.min(TURN) } else { next % TURN };
    }
}
