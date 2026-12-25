//! EN High・三相 Low でのゼロ点とノイズ。統計計算は EN 遮断後のみ。
use crate::foc::Fault;
use core::fmt::{self, Write};

const N: usize = 64;
const NORMAL_SPAN: u16 = 32;
// 実験用の仮設定（ADC count）。実測ログを比較するときはここで調整する。
const OUTLIER_DISTANCE: i32 = 16;
const MAX_OUTLIERS: usize = 2;
const MAX_STD: u64 = 5;
const MAX_MEAN_SHIFT: i32 = 3;

pub struct Baseline {
    data: [[u16; N]; 3],
    min: [u16; 3],
    max: [u16; 3],
    n: usize,
}

impl Default for Baseline {
    fn default() -> Self {
        Self {
            data: [[0; N]; 3],
            min: [4095; 3],
            max: [0; 3],
            n: 0,
        }
    }
}

#[derive(Default)]
struct Moments {
    n: u64,
    sum: u64,
    squares: u64,
}

impl Moments {
    fn add(&mut self, x: u16) {
        let x = u64::from(x);
        self.n += 1;
        self.sum += x;
        self.squares += x * x;
    }

    fn mean(&self) -> i32 {
        ((self.sum * 1000 + self.n / 2) / self.n) as i32
    }

    // 母標準偏差 × 1000。12 bit × 64 個の上限でも u64 に収まる。
    fn std(&self) -> u64 {
        let variance = self.n * self.squares - self.sum * self.sum;
        ((variance * 1_000_000).isqrt() + self.n / 2) / self.n
    }
}

struct Summary {
    all: Moments,
    kept: Moments,
    median: i32,
}

impl Baseline {
    pub fn add(&mut self, raw: [u16; 3]) -> bool {
        for (i, x) in raw.into_iter().enumerate() {
            self.data[i][self.n] = x;
            self.min[i] = self.min[i].min(x);
            self.max[i] = self.max[i].max(x);
        }
        self.n += 1;
        self.n == N
    }

    pub fn unstable(&self) -> bool {
        (0..3).any(|i| self.max[i] - self.min[i] > NORMAL_SPAN)
    }

    fn summary(&self, i: usize) -> Summary {
        let mut values = self.data[i];
        let sorted = &mut values[..self.n];
        sorted.sort_unstable();
        let median = (i32::from(sorted[(self.n - 1) / 2]) + i32::from(sorted[self.n / 2])) * 500;
        let mut all = Moments::default();
        let mut kept = Moments::default();
        for &x in sorted.iter() {
            all.add(x);
            if (i32::from(x) * 1000 - median).abs() <= OUTLIER_DISTANCE * 1000 {
                kept.add(x);
            }
        }
        Summary { all, kept, median }
    }

    pub fn zero(&self, experiment: bool) -> Result<[i32; 3], Fault> {
        if self.n != N || (!experiment && self.unstable()) {
            return Err(Fault::UnstableZero);
        }
        let mut result = [0; 3];
        for (i, z) in result.iter_mut().enumerate() {
            let s = self.summary(i);
            let selected = if experiment {
                if self.n - s.kept.n as usize > MAX_OUTLIERS
                    || s.kept.std() > MAX_STD * 1000
                    || (s.kept.mean() - s.median).abs() > MAX_MEAN_SHIFT * 1000
                {
                    return Err(Fault::UnstableZero);
                }
                s.kept
            } else {
                s.all
            };
            *z = ((selected.sum + selected.n / 2) / selected.n) as i32;
        }
        Ok(result)
    }

    pub fn write(&self, label: &str, out: &mut impl Write) -> fmt::Result {
        write!(out, "{label} count={} ADC counts\r\n", self.n)?;
        if self.n == 0 {
            return out.write_str("min/max/avg/std/pp/median=N/A\r\n");
        }
        for i in 0..3 {
            let s = self.summary(i);
            let mean = s.all.mean();
            let std = s.all.std();
            write!(
                out,
                "CS{} min={} max={} avg={}.{:03} std={}.{:03} pp={} median={}.{:03} outliers={}",
                i + 1,
                self.min[i],
                self.max[i],
                mean / 1000,
                mean % 1000,
                std / 1000,
                std % 1000,
                self.max[i] - self.min[i],
                s.median / 1000,
                s.median % 1000,
                self.n - s.kept.n as usize
            )?;
            if s.kept.n > 0 {
                let sd = s.kept.std();
                let avg = s.kept.mean();
                write!(
                    out,
                    " kept_avg={}.{:03} kept_std={}.{:03}",
                    avg / 1000,
                    avg % 1000,
                    sd / 1000,
                    sd % 1000
                )?;
            }
            out.write_str("\r\n")?;
        }
        Ok(())
    }
}
