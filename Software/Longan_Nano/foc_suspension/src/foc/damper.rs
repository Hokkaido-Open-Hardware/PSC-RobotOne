//! 粘性ダンパーと自由振動で同じ 1 kHz の機械角速度を使用する。
use super::{COUNTS, swing};

pub(super) struct Damper {
    zero: i32,
    kd: u32, // µA/(度/s)
    limit: i32,
    position: Option<i32>, // count
    velocity: i32,         // count/s
}

impl Damper {
    pub(super) fn new(zero: i32, kd: u32, limit: i32) -> Self {
        Self {
            zero,
            kd,
            limit,
            position: None,
            velocity: 0,
        }
    }

    pub(super) fn update(&mut self, raw: i32, delta: i32, direction: i32) -> i32 {
        // 通電前や手で持ち上げたときの変位を初速に含めない。
        self.position = Some(match self.position {
            None => swing::initial_position(self.zero, raw, direction),
            Some(position) => {
                let travel = direction * delta;
                self.velocity = swing::smooth_velocity(self.velocity, travel);
                position.saturating_add(travel)
            }
        });
        // 最大 2048 count/ms、Kd は u32。mA に丸めた後で符号対称に制限する。
        let numerator = -i64::from(self.velocity) * 360 * i64::from(self.kd);
        let scale = i64::from(COUNTS) * 1000;
        let iq = (numerator + numerator.signum() * (scale / 2)) / scale;
        let bound = i64::from(self.limit);
        iq.clamp(-bound, bound) as i32
    }

    pub(super) fn motion_mdeg(&self) -> [i32; 2] {
        [self.velocity, self.position.unwrap_or(0)].map(|counts| {
            let value = i64::from(counts) * 360_000 / i64::from(COUNTS);
            value.clamp(i32::MIN.into(), i32::MAX.into()) as i32
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn viscous_only_at_any_position_and_gain() {
        for direction in [-1, 1] {
            for initial in [0, 1024, 3072, 4095] {
                for (kd, expected) in [(0, 0), (500, 44), (1000, 88), (4000, 300)] {
                    let mut d = Damper::new(0, kd, 300);
                    assert_eq!(d.update(initial, initial, direction), 0);
                    assert_eq!(d.update(initial, 0, direction), 0);
                    // 16 count/ms → 初回平滑後 1000 count/s = 87.890625 度/s
                    assert_eq!(
                        d.update((initial + 16) % COUNTS, 16, direction),
                        -direction * expected
                    );
                    assert_eq!(d.motion_mdeg()[0], direction * 87890);
                    assert_eq!(
                        d.update((initial - 15).rem_euclid(COUNTS), -31, direction),
                        direction * expected
                    );
                    for _ in 0..150 {
                        d.update((initial - 15).rem_euclid(COUNTS), 0, direction);
                    }
                    assert_eq!(d.motion_mdeg()[0], 0);
                    assert_eq!(d.update(initial, 0, direction), 0);
                }
            }
        }
    }

    #[test]
    fn full_scale_gain_does_not_reverse_the_damping_sign() {
        for delta in [-2048i32, 2047] {
            let mut d = Damper::new(0, u32::MAX, 10000);
            d.update(0, 0, -1);
            for i in 1..=300 {
                assert_eq!(
                    d.update((i * delta).rem_euclid(COUNTS), delta, -1),
                    delta.signum() * 10000
                );
            }
        }
    }
}
