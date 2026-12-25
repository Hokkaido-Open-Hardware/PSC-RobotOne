//! PWM 同期測定中の統計。UART 出力はコマンド受理時の値を分割して送る。
use crate::commands::print_sample;
use core::fmt::{self, Write};

#[derive(Default, Clone, Copy)]
pub struct AdcStats {
    count: u64,
    min: [u16; 3],
    max: [u16; 3],
    sum: [u64; 3],
}

impl AdcStats {
    pub fn add(&mut self, raw: [u16; 3]) {
        if self.count == 0 {
            self.min = raw;
        }
        for (i, value) in raw.into_iter().enumerate() {
            self.min[i] = self.min[i].min(value);
            self.max[i] = self.max[i].max(value);
            self.sum[i] += u64::from(value);
        }
        self.count += 1;
    }

    fn range(&self, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "count={} min={:?} max={:?}",
            self.count, self.min, self.max
        )
    }

    fn average(&self, out: &mut impl Write) -> fmt::Result {
        out.write_str("avg=[")?;
        for (i, sum) in self.sum.iter().enumerate() {
            if i != 0 {
                out.write_str(", ")?;
            }
            let milli = (sum * 1000 + self.count / 2) / self.count;
            write!(out, "{}.{:03}", milli / 1000, milli % 1000)?;
        }
        out.write_str("]\r\n")
    }

    pub fn write_test(&self, phase: &str, out: &mut impl Write) -> fmt::Result {
        write!(out, "{phase} ")?;
        if self.count == 0 {
            return out.write_str("count=0\r\n");
        }
        self.range(out)?;
        out.write_str(" ")?;
        self.average(out)
    }
}

// 受理後に制御周期が進んでも、出力の途中で別の測定値を参照しない。
pub enum AdcReport {
    Sample {
        raw: [u16; 3],
        zero: Option<[i32; 3]>,
        ma: Option<[i32; 3]>,
    },
    Converted {
        delta: [i32; 3],
        ma: Option<[i32; 3]>,
    },
    Corrected([i32; 3]),
    Stats(AdcStats),
    Average(AdcStats),
}

impl AdcReport {
    pub fn write_next(&mut self, out: &mut impl Write) -> Result<bool, fmt::Error> {
        match self {
            Self::Sample { raw, zero, ma } => {
                print_sample(out, ["PA0", " PA3", " PA4"], *raw)?;
                let Some(zero) = zero else {
                    out.write_str(
                        "CS1/CS2/CS3 delta=N/A UVW_mA=N/A sum_mA=N/A (uncalibrated)\r\n",
                    )?;
                    return Ok(true);
                };
                *self = Self::Converted {
                    delta: core::array::from_fn(|i| i32::from(raw[i]) - zero[i]),
                    ma: *ma,
                };
            }
            Self::Converted {
                delta: [a, b, c],
                ma,
            } => {
                write!(out, "CS1/CS2/CS3 delta=[{a:+}, {b:+}, {c:+}] ")?;
                if let Some(values) = ma {
                    write!(
                        out,
                        "UVW_mA={values:?} sum_mA={}\r\n",
                        values.iter().sum::<i32>()
                    )?;
                    *self = Self::Corrected(*values);
                } else {
                    out.write_str("UVW_mA=N/A (AdcRail) sum_mA=N/A\r\n")?;
                    return Ok(true);
                }
            }
            Self::Corrected(values) => {
                let corrected = crate::current::drv8316_ma(*values);
                write!(
                    out,
                    "corrected_mA={corrected:?} corrected_sum_mA={}\r\n",
                    corrected.iter().sum::<i32>()
                )?;
                return Ok(true);
            }
            Self::Stats(stats) => {
                if stats.count == 0 {
                    out.write_str("count=0\r\n")?;
                    return Ok(true);
                }
                stats.range(out)?;
                out.write_str("\r\n")?;
                *self = Self::Average(*stats);
            }
            Self::Average(stats) => {
                stats.average(out)?;
                return Ok(true);
            }
        }
        Ok(false)
    }
}
