//! 振り子の機械角を 1 kHz で制御し、既存の電流 FOC に符号付き Iq を渡す。
use super::{ANGLE_PERIOD, COUNTS, SECOND, TURN};
use crate::field::sine;

const HZ: u64 = SECOND / ANGLE_PERIOD;
// 真下から左右の水平まで。目標軌道や FF の有無から独立した出力遮断境界。
const TRAVEL_LIMIT_COUNTS: i32 = COUNTS / 4;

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

// モデルの角度・角速度・角加速度は µrad 系、電流は µA。浮動小数点は使わない。
const MICRO: i64 = 1_000_000;
const PI: i64 = 3_141_593;
const TAU: i64 = 6_283_185;

fn radians(counts: i32) -> i64 {
    i64::from(counts) * TAU / i64::from(COUNTS)
}

// ±π/2 に縮約した正弦の 11 次近似。係数は 10⁹ 倍、戻り値は 10⁶ 倍。
fn sin_micro(angle: i64) -> i64 {
    let mut x = (angle + PI).rem_euclid(TAU) - PI;
    if x.abs() > PI / 2 {
        x = x.signum() * PI - x;
    }
    let x2 = x * x / MICRO;
    let mut poly = -25;
    for c in [2756, -198413, 8333333, -166666667, 1000000000] {
        poly = c + poly * x2 / MICRO;
    }
    (x * poly + x.signum() * 500_000_000) / 1_000_000_000
}

struct Model {
    amplitude: i64,
    omega: i64,
    inertia: i64, // J/Kt   [µA s²/rad]
    damping: i64, // B/Kt   [µA s/rad]
    gravity: i64, // mgr/Kt [µA]
}

impl Model {
    fn trajectory(&self, phase: i64) -> [i64; 3] {
        let theta = self.amplitude * sin_micro(phase) / MICRO;
        let rate = self.amplitude * self.omega / MICRO * sin_micro(phase + PI / 2) / MICRO;
        let accel = -(theta * self.omega / MICRO) * self.omega / MICRO;
        [theta, rate, accel]
    }

    fn command(&self, [theta, rate, accel]: [i64; 3], x: i64, v: i64, gains: Gains) -> i64 {
        let ff =
            (self.inertia * accel + self.damping * rate + self.gravity * sin_micro(theta)) / MICRO;
        // UART は µA/度系。ゲインを µA/rad 系に変換し、最大速度でも積を i64 に収める。
        let feedback = |gain: u32, error: i64| {
            let per_rad = i64::from(gain) * 180 * MICRO / PI;
            per_rad * (error / MICRO) + per_rad * (error % MICRO) / MICRO
        };
        ff + feedback(gains.kp, theta - x)
            + feedback(gains.kd, rate - v)
            + self.braking_current(x, v)
    }

    fn braking_current(&self, x: i64, v: i64) -> i64 {
        // 制動仕事 |Kt I| Δθ = J v²/2。Δθ は実際の停止距離ではなく制動の強さを決める幅。
        // 中央で A/5、端点以遠で A/10。分母を連続に保ち、端点での発散を防ぐ。
        let remaining = (self.amplitude - x.abs()).max(0);
        let width = (self.amplitude + remaining) / 10;
        // (mrad/s)² / µrad で角加速度に換算。最大のエンコーダ差でも二乗は i64 に収まる。
        let speed = v / 1000;
        let current = self.inertia.saturating_mul(speed * speed) / (2 * width);
        -v.signum() * current
    }
}

// 初回だけ真下からの最短差を使う。以降は 4095↔0 補正済みの差分を積算する。
pub(super) fn initial_position(zero: i32, raw: i32, direction: i32) -> i32 {
    direction * ((raw - zero + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2)
}

pub(super) fn smooth_velocity(previous: i32, travel: i32) -> i32 {
    (15 * previous + travel * HZ as i32) / 16
}

pub(super) struct Swing {
    model: Option<Model>,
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
            model: None,
            zero,
            amplitude_deg,
            period: u64::from(seconds) * HZ,
            samples: 0,
            position: 0,
            velocity: 0,
            angles_mdeg: [0; 2],
        }
    }

    pub(super) fn set_model(&mut self, [j, b, g]: [u32; 3]) {
        self.model = ([j, b, g] != [0; 3]).then(|| Model {
            amplitude: (i64::from(self.amplitude_deg) * PI + 90) / 180,
            omega: (TAU * HZ as i64) / self.period as i64,
            inertia: j.into(),
            damping: b.into(),
            gravity: g.into(),
        });
    }

    fn next_position(&self, raw: i32, delta: i32, direction: i32) -> i32 {
        if self.samples == 0 {
            initial_position(self.zero, raw, direction)
        } else {
            self.position.saturating_add(direction * delta)
        }
    }

    pub(super) fn at_boundary(&self, raw: i32, delta: i32, direction: i32) -> bool {
        self.next_position(raw, delta, direction).abs() > TRAVEL_LIMIT_COUNTS
    }

    pub(super) fn update(&mut self, raw: i32, delta: i32, direction: i32, gains: Gains) -> i64 {
        self.position = self.next_position(raw, delta, direction);
        if self.samples != 0 {
            let travel = direction * delta;
            self.velocity = smooth_velocity(self.velocity, travel);
        }
        let phase = (self.samples % self.period) * TURN as u64 / self.period;
        self.samples += 1;
        if let Some(model) = &self.model {
            let trajectory = model.trajectory(phase as i64 * TAU / i64::from(TURN));
            let x = radians(self.position);
            let iq = model.command(trajectory, x, radians(self.velocity), gains);
            // 既存の CSV 出力だけは 0.001 度に戻す。
            self.angles_mdeg =
                [trajectory[0], x].map(|a| ((a * 180_000 + a.signum() * (PI / 2)) / PI) as i32);
            return (iq + iq.signum() * 500) / 1000;
        }
        // 全係数 0 のときは旧 PD の丸めと速度帰還をそのまま保つ。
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
    fn continuous_position_counts_turns_and_keeps_the_restoring_sign() {
        let gains = Gains { kp: 12000, kd: 400 };
        for direction in [-1, 1] {
            for delta in [-1, 1] {
                let mut swing = Swing::new(0, 45, 2);
                swing.update(0, 0, direction, gains);
                for i in 1..=2 * COUNTS {
                    let raw = (delta * i).rem_euclid(COUNTS);
                    let iq = swing.update(raw, delta, direction, gains);
                    assert_eq!(swing.position, direction * delta * i);
                    if raw == 0 {
                        let turns = direction * delta * (i / COUNTS);
                        assert_eq!(swing.angles_mdeg[1], turns * 360_000);
                        assert_eq!(iq.signum(), -i64::from(turns.signum()));
                    }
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

#[cfg(test)]
mod model_tests {
    extern crate std;
    use super::*;

    #[test]
    fn fixed_point_trajectory_and_current_match_si_equations() {
        use core::f64::consts::PI as PI_F;
        let mut swing = Swing::new(0, 45, 2);
        swing.set_model([6667, 2000, 600000]);
        let gains = Gains { kp: 12000, kd: 400 };
        for tick in 0..4000 {
            let phase = PI_F * f64::from(tick) / 1000.;
            let x = PI_F / 4. * phase.sin();
            let v = PI_F * PI_F / 4. * phase.cos();
            let a = -PI_F * PI_F * x;
            let expected = 0.006667 * a
                + 0.002 * v
                + 0.6 * x.sin()
                + 0.012 * x.to_degrees()
                + 0.0004 * v.to_degrees();
            let raw = (x * 4096. / (2. * PI_F)).round() as i32;
            let theta = swing
                .model
                .as_ref()
                .unwrap()
                .trajectory((phase * 1e6) as i64);
            for (value, exact) in theta.into_iter().zip([x, v, a]) {
                assert!((value as f64 / 1e6 - exact).abs() < 0.00005);
            }
            let mut stationary = Swing::new(0, 45, 2);
            stationary.set_model([6667, 2000, 600000]);
            stationary.samples = tick as u64;
            let cmd = stationary.update(0, 0, 1, gains);
            assert!((cmd as f64 - expected * 1000.).abs() < 0.6);
            // AS5600 を理想軌道に沿って動かしたときは端点で誤停止しない。
            let delta = raw - swing.position;
            assert!(!swing.at_boundary(raw.rem_euclid(COUNTS), delta, 1));
            swing.update(raw.rem_euclid(COUNTS), delta, 1, gains);
        }
    }

    #[test]
    fn travel_limit_is_independent_of_amplitude_and_model() {
        for amplitude in [1, 45, 90, 120, 180] {
            for coefficients in [[0; 3], [6667, 2000, 600000]] {
                let mut swing = Swing::new(0, amplitude, 2);
                swing.set_model(coefficients);
                for sign in [-1, 1] {
                    assert!(!swing.at_boundary(1024, 0, sign));
                    assert!(swing.at_boundary(1025, 0, sign));
                    assert!(swing.at_boundary(2048, 0, sign));
                }
            }
        }
    }

    #[test]
    fn kinetic_energy_damps_motion_smoothly_across_both_endpoints() {
        let mut swing = Swing::new(0, 45, 2);
        swing.set_model([6667, 0, 600000]);
        let m = swing.model.as_ref().unwrap();
        for sign in [-1, 1] {
            let x = sign * m.amplitude;
            let v = sign * 2_000_000;
            assert_eq!(m.braking_current(x, 0), 0);
            let brake = m.braking_current(x, v);
            assert_eq!(brake, -sign * (6667 * 4000000 / (2 * (m.amplitude / 10))));
            assert_eq!(m.braking_current(x, -v), -brake);
            assert_eq!(m.braking_current(x + sign, v), brake);
            assert!(m.braking_current(0, v).abs() < brake.abs());
            assert!((m.braking_current(x, v / 2) * 4 - brake).abs() <= 3);
            let gains = Gains { kp: 12000, kd: 400 };
            let target = [x, 0, -sign * 7_750_000];
            // 速度ゼロでも重力と慣性の FF を継続。移動時には D 項と制動が両方働く。
            let hold = m.command(target, x, 0, gains);
            assert!((hold - sign * 372600).abs() < 100);
            assert_eq!(
                m.command(target, x, v, gains),
                hold + brake - sign * 2 * (400 * 180 * MICRO / PI)
            );
        }
        swing.set_model([0, 0, 600000]);
        assert_eq!(
            swing
                .model
                .as_ref()
                .unwrap()
                .braking_current(700000, 4000000),
            0
        );
        swing.set_model([u32::MAX; 3]);
        let m = swing.model.as_ref().unwrap();
        assert!(m.braking_current(0, radians(-2048000)) > 0);
        assert!(
            m.command(
                m.trajectory(0),
                0,
                radians(-2048000),
                Gains {
                    kp: u32::MAX,
                    kd: u32::MAX
                }
            ) > 0
        );
    }
}
