//! 3 相電流センサーの校正、mA 換算と d/q 軸 PI 制御。
use crate::foc::Fault;

use crate::current_baseline::Baseline;
const RAIL: i32 = 16;

#[derive(Default)]
pub struct Sensors {
    pub gain: [i32; 3], // 符号付き mV/A
    pub trip: i32,      // 各相の電流しきい値 (mA)
    pub zero: Option<[i32; 3]>,
    pub baseline: Baseline,
}

impl Sensors {
    pub fn begin_zero(&mut self) {
        self.zero = None;
        self.baseline = Baseline::default();
    }

    pub fn zero_sample(&mut self, raw: [u16; 3], experiment: bool) -> Result<bool, Fault> {
        let done = self.baseline.add(raw);
        if experiment {
            Self::check_rails(raw)?;
        } else if self.baseline.unstable() {
            return Err(Fault::UnstableZero);
        }
        Ok(done)
    }

    pub fn finish_zero(&mut self, experiment: bool) -> Result<(), Fault> {
        let zero = self.baseline.zero(experiment)?;
        for (i, z) in zero.into_iter().enumerate() {
            // ±trip まで両方向に測れること、片側 16 カウント以上あること。
            let span = i64::from(self.trip) * i64::from(self.gain[i].abs()) * 4095;
            let room = z.min(4095 - z) - RAIL;
            if span < 16 * 3_300_000 || span >= i64::from(room) * 3_300_000 {
                return Err(Fault::SensorRange);
            }
        }
        self.zero = Some(zero);
        Ok(())
    }

    pub fn check_rails(raw: [u16; 3]) -> Result<(), Fault> {
        if raw
            .map(i32::from)
            .iter()
            .any(|&x| x <= RAIL || x >= 4095 - RAIL)
        {
            return Err(Fault::AdcRail);
        }
        Ok(())
    }

    pub fn measure(&self, raw: [u16; 3]) -> Result<[i32; 3], Fault> {
        let zero = self.zero.ok_or(Fault::SensorRange)?;
        Self::convert(raw, zero, self.gain)
    }

    pub fn convert(raw: [u16; 3], zero: [i32; 3], gain: [i32; 3]) -> Result<[i32; 3], Fault> {
        Self::check_rails(raw)?;
        let delta = core::array::from_fn(|i| 2 * (i32::from(raw[i]) - zero[i]));
        Ok(Self::from_delta_x2(delta, gain))
    }

    pub fn from_delta_x2(delta: [i32; 3], gain: [i32; 3]) -> [i32; 3] {
        core::array::from_fn(|i| {
            let n = i64::from(delta[i]) * 3_300_000;
            let den = i64::from(gain[i].abs()) * 4095 * 2;
            ((n + n.signum() * den / 2) / den) as i32 * gain[i].signum()
        })
    }
}

pub fn median_adc([a, b, c]: [[u16; 3]; 3]) -> [u16; 3] {
    core::array::from_fn(|i| c[i].clamp(a[i].min(b[i]), a[i].max(b[i])))
}

// DRV8316 Rev. B §8.3.11.2 式 (5)～(7)。A/B/C の順、ゼロ・極性補正済み。
// 3 式とも同じ入力を使う。三相和を強制的にゼロにしない。
pub fn drv8316_ma(sensed: [i32; 3]) -> [i32; 3] {
    const MATRIX: [[i64; 3]; 3] = [
        [995832, -28199, -14988],
        [37737, 1007723, -33757],
        [9226, 29805, 1003268],
    ];
    MATRIX.map(|row| {
        let n: i64 = row
            .into_iter()
            .zip(sensed)
            .map(|(k, x)| k * i64::from(x))
            .sum();
        ((n + n.signum() * 500_000) / 1_000_000) as i32
    })
}

#[derive(Clone, Copy)]
pub struct Controller {
    pub kp: i32,    // bp/A
    pub ki: i32,    // bp/(A·s)
    pub limit: i32, // |Ud| + |Uq| の上限 (bp)
    integral: [i64; 2],
}

impl Default for Controller {
    fn default() -> Self {
        Self {
            kp: 200,
            ki: 2000,
            limit: 200,
            integral: [0; 2],
        }
    }
}

impl Controller {
    pub fn experiment() -> Self {
        Self {
            kp: 1000,
            ki: 20000,
            limit: 2000,
            ..Self::default()
        }
    }

    pub fn reset(&mut self) {
        self.integral = [0; 2];
    }

    // 切替前の電圧から比例項を引いて積分器を初期化。上限を超えるときは
    // ベクトルの向きを保って縮小し、残りは切替中の補間で吸収する。
    pub fn preload(&mut self, voltage: [i32; 2], target: [i32; 2], actual: [i32; 2], hz: u32) {
        let norm = (voltage[0].abs() + voltage[1].abs()).max(self.limit);
        for i in 0..2 {
            let v = voltage[i] * self.limit / norm;
            let error = i64::from(target[i] - actual[i]);
            let integral = i64::from(v) * 1000 - i64::from(self.kp) * error;
            let bound = i64::from(self.limit) * 1000;
            self.integral[i] = integral.clamp(-bound, bound) * i64::from(hz);
        }
    }

    pub fn step(&mut self, target: [i32; 2], actual: [i32; 2], hz: u32) -> [i32; 2] {
        // 積分の端数を残す。d 軸に優先配分し、残りを q 軸に使う。
        let scale = 1000 * i64::from(hz);
        let mut room = i64::from(self.limit) * scale;
        let mut voltage = [0; 2];
        for i in 0..2 {
            let error = i64::from(target[i] - actual[i]);
            let p = error * i64::from(self.kp) * i64::from(hz);
            let delta = error * i64::from(self.ki);
            let candidate = self.integral[i] + delta;
            let sum = p + candidate;
            // 飽和を深める方向の積分だけを止める。
            if (sum.abs() <= room || sum.signum() != delta.signum())
                && candidate.abs() <= i64::from(self.limit) * scale
            {
                self.integral[i] = candidate;
            }
            let v = sum.clamp(-room, room);
            voltage[i] = ((v + v.signum() * scale / 2) / scale) as i32;
            room -= i64::from(voltage[i].abs()) * scale;
        }
        voltage
    }

    pub(crate) fn q_integral_bp(&self, hz: u32) -> i32 {
        let scale = 1000 * i64::from(hz);
        let q = self.integral[1];
        ((q + q.signum() * (scale / 2)) / scale) as i32
    }
}
