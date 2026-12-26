//! 振り子の機械角を 1 kHz で制御し、既存の電流 FOC に符号付き Iq を渡す。
use super::{ANGLE_PERIOD, COUNTS, SECOND, TURN};
use crate::field::sine;

const HZ: u64 = SECOND / ANGLE_PERIOD;

#[derive(Clone, Copy)]
pub(super) struct Gains {
    pub(super) kp: u32, // µA/度
    pub(super) kd: u32, // µA/(度/s)
}

impl Default for Gains {
    fn default() -> Self {
        Self { kp: 4000, kd: 200 }
    }
}

pub(super) struct Swing {
    zero: i32,
    amplitude_deg: i32,
    pub(super) period: u64, // 角度取得周期数
    samples: u64,
    position: i32, // 真下からの符号付きカウント
    velocity: i32, // count/s
    pub(super) angles_mdeg: [i32; 2],
}

impl Swing {
    pub(super) fn new(zero: i32, amplitude_deg: i32, seconds: u32) -> Self {
        Self {
            zero,
            amplitude_deg,
            period: u64::from(seconds) * HZ,
            samples: 0,
            position: 0,
            velocity: 0,
            angles_mdeg: [0; 2],
        }
    }

    pub(super) fn update(&mut self, raw: i32, delta: i32, direction: i32, gains: Gains) -> i64 {
        if self.samples == 0 {
            // 通電前の移動を速度に含めない。初回だけ真下からの最短差を使う。
            self.position =
                direction * ((raw - self.zero + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2);
        } else {
            // delta は AS5600 の 4095 ↔ 0 を補正済み。D 項には実測速度の一次遅れを使う。
            let travel = direction * delta;
            self.position = self.position.saturating_add(travel);
            self.velocity = (15 * self.velocity + travel * HZ as i32) / 16;
        }
        let phase = (self.samples % self.period) * TURN as u64 / self.period;
        self.samples += 1;
        // sine は 1000 倍。角度を 0.001 度、電流を µA で計算して最後に mA に丸める。
        let target = i64::from(self.amplitude_deg * sine(phase as i32));
        let position = i64::from(self.position) * 360_000 / i64::from(COUNTS);
        self.angles_mdeg = [
            target as i32,
            position.clamp(i32::MIN.into(), i32::MAX.into()) as i32,
        ];
        let speed = i64::from(self.velocity) * 360 / i64::from(COUNTS);
        // 大きな設定値でも Iq の上限適用前に符号を反転させない。
        let p = i64::from(gains.kp).saturating_mul(target - position) / 1000;
        let iq = p - i64::from(gains.kd) * speed;
        (iq + iq.signum() * 500) / 1000
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stationary_pendulum_follows_sine_in_iq_for_multiple_periods() {
        for (amplitude, seconds) in [(45, 4), (20, 3)] {
            let mut swing = Swing::new(123, amplitude, seconds);
            let period = seconds * HZ as u32;
            for tick in 0..=2 * period {
                let iq = swing.update(123, 0, 1, Gains::default());
                if tick % (period / 4) == 0 {
                    let sign = [0, 1, 0, -1][(tick / (period / 4)) as usize % 4];
                    assert_eq!(iq, i64::from(sign * amplitude * 4));
                }
            }
        }
    }

    #[test]
    fn measured_velocity_damps_motion_across_encoder_wrap_in_both_directions() {
        for direction in [-1, 1] {
            let mut swing = Swing::new(4095, 45, 4);
            let gains = Gains::default();
            assert_eq!(swing.update(4095, 0, direction, gains), 0);
            let moving = swing.update(7, 8, direction, gains);
            let mut still = Swing::new(4095, 45, 4);
            let stationary = still.update(7, 0, direction, gains);
            let sign = i64::from(direction);
            assert!(stationary * sign < 0);
            assert!(moving * sign < stationary * sign);
            assert!(swing.update(4094, -9, direction, gains) * sign > 0);
        }
    }
}
