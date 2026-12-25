//! 電気角と三相デューティ。1 周を 3 と AS5600 の 4096 分割で割り切れる単位にする。
use crate::{MAX_COMPARE, PERIOD};

pub use crate::voltage::{COUNTS, TURN, cdeg};

// 0..90 度、3.75 度間隔。隣接点間は線形補間する。
const SINE: [i32; 25] = [
    0, 65, 131, 195, 259, 321, 383, 442, 500, 556, 609, 659, 707, 752, 793, 831, 866, 897, 924,
    947, 966, 981, 991, 998, 1000,
];

pub(crate) fn sine(angle: i32) -> i32 {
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

// 3 相の共通成分を除いて Clarke → Park。sin、cos は 1000 倍。
// 実験運転では電流しきい値を超えた測定値も変換する。
pub fn currents(angle: i32, [u, v, w]: [i32; 3]) -> [i32; 2] {
    let alpha = i64::from(2 * u - v - w) * 1000;
    let beta = i64::from(v - w) * 1732;
    let sin = i64::from(sine(angle));
    let cos = i64::from(sine(angle + TURN / 4));
    [alpha * cos + beta * sin, beta * cos - alpha * sin]
        .map(|n| ((n + n.signum() * 1_500_000) / 3_000_000) as i32)
}

// 逆 Park と逆 Clarke を相ごとにまとめる。100 bp はバス電圧の 1%。
pub fn phases(angle: i32, [d, q]: [i32; 2]) -> [u32; 3] {
    [0, 2 * TURN / 3, TURN / 3].map(|shift| {
        let theta = angle + shift;
        let high = 5_000_000 + d * sine(theta + TURN / 4) - q * sine(theta);
        ((u64::from(PERIOD) * high as u64 + 5_000_000) / 10_000_000) as u32
    })
}

// PWM mode 0 の最後の立ち下がりを制限する。相ごとのクリップは行わない。
pub fn low_side_pwm(duty: [u32; 3]) -> ([u32; 3], bool) {
    let [u, v, w] = duty;
    let peak = u.max(v).max(w);
    let shift = peak.saturating_sub(MAX_COMPARE);
    let low = u.min(v).min(w);
    if shift <= low {
        // 同じカウント数だけ下げれば、丸め済みの線間指令をそのまま保てる。
        return (duty.map(|x| x - shift), false);
    }
    // 最小相を 0 にしても収まらないときだけ電圧ベクトル全体を縮小。
    let span = peak - low;
    let scaled = duty.map(|x| ((x - low) * MAX_COMPARE + span / 2) / span);
    (scaled, true)
}

// 実験用 20 kHz。最大 60% なら最後の立ち下がりから CH3 まで 9 µs。
// 共通モードだけを下げ、短い High パルスを新たに作らないよう 10% で止める。
pub fn extend_low_window(duty: [u32; 3]) -> [u32; 3] {
    let [u, v, w] = duty;
    let shift = u
        .max(v)
        .max(w)
        .saturating_sub(PERIOD * 60 / 100)
        .min(u.min(v).min(w).saturating_sub(PERIOD / 10));
    duty.map(|x| x - shift)
}
