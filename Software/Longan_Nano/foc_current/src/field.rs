//! 電気角と三相デューティ。1 周を 3 と AS5600 の 4096 分割で割り切れる単位にする。
use crate::PERIOD;

pub use crate::voltage::{COUNTS, TURN, cdeg};

// 0..90 度、3.75 度間隔。隣接点間は線形補間する。
const SINE: [i32; 25] = [
    0, 65, 131, 195, 259, 321, 383, 442, 500, 556, 609, 659, 707, 752, 793, 831, 866, 897, 924,
    947, 966, 981, 991, 998, 1000,
];

fn sine(angle: i32) -> i32 {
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
// 入力は過電流判定済み (各相 ±10000 mA 以内)。
pub fn currents(angle: i32, [u, v, w]: [i32; 3]) -> [i32; 2] {
    let alpha = (2 * u - v - w) * 1000;
    let beta = (v - w) * 1732;
    let sin = i64::from(sine(angle));
    let cos = i64::from(sine(angle + TURN / 4));
    let alpha = i64::from(alpha);
    let beta = i64::from(beta);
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
