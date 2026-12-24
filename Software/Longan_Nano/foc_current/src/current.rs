//! 3 相電流センサーの校正、mA 換算と d/q 軸 PI 制御。
use crate::foc::Fault;

pub const HZ: u32 = 4000;
const ZERO_SAMPLES: u32 = 64;
const RAIL: i32 = 16;

#[derive(Default)]
pub struct Sensors {
    pub gain: [i32; 3], // 符号付き mV/A
    pub trip: i32,      // 各相の停止しきい値 (mA)
    pub zero: Option<[i32; 3]>,
    sum: [u32; 3],
    low: [u16; 3],
    high: [u16; 3],
    samples: u32,
}

impl Sensors {
    pub fn begin_zero(&mut self) {
        self.zero = None;
        self.sum = [0; 3];
        self.low = [4095; 3];
        self.high = [0; 3];
        self.samples = 0;
    }

    pub fn calibrate(&mut self, raw: [u16; 3]) -> Result<bool, Fault> {
        for (i, x) in raw.into_iter().enumerate() {
            self.low[i] = self.low[i].min(x);
            self.high[i] = self.high[i].max(x);
            if self.high[i] - self.low[i] > 32 {
                return Err(Fault::UnstableZero);
            }
            self.sum[i] += u32::from(x);
        }
        self.samples += 1;
        if self.samples < ZERO_SAMPLES {
            return Ok(false);
        }
        let zero = self
            .sum
            .map(|s| ((s + ZERO_SAMPLES / 2) / ZERO_SAMPLES) as i32);
        for (i, z) in zero.into_iter().enumerate() {
            // ±trip まで両方向に測れること、片側 16 カウント以上あること。
            let span = i64::from(self.trip) * i64::from(self.gain[i].abs()) * 4095;
            let room = z.min(4095 - z) - RAIL;
            if span < 16 * 3_300_000 || span >= i64::from(room) * 3_300_000 {
                return Err(Fault::SensorRange);
            }
        }
        self.zero = Some(zero);
        Ok(true)
    }

    pub fn measure(&self, raw: [u16; 3]) -> Result<[i32; 3], Fault> {
        let zero = self.zero.ok_or(Fault::SensorRange)?;
        let mut ma = [0; 3];
        for (i, x) in raw.map(i32::from).into_iter().enumerate() {
            if x <= RAIL || x >= 4095 - RAIL {
                return Err(Fault::AdcRail);
            }
            let n = i64::from(x - zero[i]) * 3_300_000;
            let den = i64::from(self.gain[i].abs()) * 4095;
            ma[i] = ((n + n.signum() * den / 2) / den) as i32 * self.gain[i].signum();
        }
        Ok(ma)
    }
}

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
    pub fn reset(&mut self) {
        self.integral = [0; 2];
    }

    pub fn step(&mut self, target: [i32; 2], actual: [i32; 2]) -> [i32; 2] {
        // 積分の端数を残す。d 軸に優先配分し、残りを q 軸に使う。
        const SCALE: i64 = 1000 * HZ as i64;
        let mut room = i64::from(self.limit) * SCALE;
        let mut voltage = [0; 2];
        for i in 0..2 {
            let error = i64::from(target[i] - actual[i]);
            let p = error * i64::from(self.kp) * i64::from(HZ);
            let delta = error * i64::from(self.ki);
            let candidate = self.integral[i] + delta;
            let sum = p + candidate;
            // 飽和を深める方向の積分だけを止める。
            if (sum.abs() <= room || sum.signum() != delta.signum())
                && candidate.abs() <= i64::from(self.limit) * SCALE
            {
                self.integral[i] = candidate;
            }
            let v = sum.clamp(-room, room);
            voltage[i] = ((v + v.signum() * SCALE / 2) / SCALE) as i32;
            room -= i64::from(voltage[i].abs()) * SCALE;
        }
        voltage
    }
}
