//! 診断専用。PWM 各相と CS1～3 の相関から配線を推定する。設定には反映しない。
use core::fmt::{self, Write};

#[derive(Default)]
struct Signal {
    sum: i64,
    squares: i64,
}

impl Signal {
    fn add(&mut self, value: i32) {
        self.sum += i64::from(value);
        self.squares += i64::from(value * value);
    }

    // 最大 40,000 組。平均を引いた二乗和は PWM でも 7560² × 40000 以下。
    fn norm(&self, n: i64) -> i64 {
        (self.squares - self.sum * self.sum / n).isqrt()
    }
}

#[derive(Default)]
pub(super) struct Wiring {
    pwm: [Signal; 3],
    adc: [Signal; 3],
    products: [[i64; 3]; 3],
    correlations: [[i32; 3]; 3],
    next: usize,
}

impl Wiring {
    pub(super) fn add(&mut self, duty: [u32; 3], raw: [i32; 3]) {
        // 実際の比較値から瞬時の共通モードを除く。3 倍のまま丸めず集計する。
        let sum = duty.iter().sum::<u32>() as i32;
        for (adc, sample) in self.adc.iter_mut().zip(raw) {
            adc.add(sample);
        }
        for (phase, compare) in duty.into_iter().enumerate() {
            let pwm = 3 * compare as i32 - sum;
            self.pwm[phase].add(pwm);
            for (ch, sample) in raw.into_iter().enumerate() {
                self.products[phase][ch] += i64::from(pwm * sample);
            }
        }
    }

    // Pearson の相関係数を 1000 倍。ADC のゼロ点や感度の絶対値に依存しない。
    fn correlation(&self, phase: usize, ch: usize, n: i64) -> i32 {
        let x = &self.pwm[phase];
        let y = &self.adc[ch];
        let product = self.products[phase][ch] - x.sum * y.sum / n;
        let norm = x.norm(n) * y.norm(n);
        (product * 1000)
            .checked_div(norm)
            .unwrap_or(0)
            .clamp(-1000, 1000) as i32
    }

    // 各相の第一候補がすべて異なるときだけ採用。相関の符号は生 ADC の極性。
    fn estimate(&self) -> Result<([i32; 3], [i32; 3]), &'static str> {
        let mut mapping = [0; 3];
        let mut confidence = [0; 3];
        let mut used = [false; 3];
        for (phase, row) in self.correlations.iter().enumerate() {
            let ch = (0..3).max_by_key(|&i| row[i].abs()).unwrap();
            let best = row[ch].abs();
            let second = row[(ch + 1) % 3].abs().max(row[(ch + 2) % 3].abs());
            let gap = best - second;
            if best < 800 || gap < 100 {
                return Err("weak or ambiguous correlation");
            }
            if used[ch] {
                return Err("duplicate CS candidate");
            }
            used[ch] = true;
            mapping[phase] = (ch as i32 + 1) * row[ch].signum();
            // 理想的な三相正弦波は |r| が 1 と 0.5。差 0.5 を満点とする。
            confidence[phase] = (best.min(2 * gap) + 5) / 10;
        }
        Ok((mapping, confidence))
    }

    // 64 bit 除算と平方根を ADC 取得中には実行せず、測定後も 1 組ずつ処理。
    pub(super) fn write_next(
        &mut self,
        out: &mut impl Write,
        n: u32,
        valid: bool,
    ) -> Result<bool, fmt::Error> {
        if !valid {
            out.write_str(
                "Estimated        : 判定不能 (insufficient waveform)\r\nConfidence       : N/A\r\n",
            )?;
            return Ok(true);
        }
        if self.next < 9 {
            let (phase, ch) = (self.next / 3, self.next % 3);
            self.correlations[phase][ch] = self.correlation(phase, ch, i64::from(n));
            self.next += 1;
            return Ok(false);
        }
        match self.estimate() {
            Ok((mapping, [u, v, w])) => {
                out.write_str("Estimated")?;
                for (phase, sensor) in ["U", "V", "W"].into_iter().zip(mapping) {
                    let sign = if sensor > 0 { "+" } else { "-" };
                    write!(out, " {phase}=CS{}({sign})", sensor.abs())?;
                }
                write!(out, "\r\nConfidence U/V/W : {u}% / {v}% / {w}%\r\n")?;
            }
            Err(reason) => write!(
                out,
                "Estimated        : 判定不能 ({reason})\r\nConfidence       : LOW\r\n"
            )?,
        }
        Ok(true)
    }
}

#[cfg(test)]
#[test]
fn phase_lag_reduces_separation_before_candidates_tie() {
    extern crate std;
    use crate::{
        field::{TURN, low_side_pwm},
        voltage,
    };
    // 最長の測定期間で、直流成分・感度・極性の異なる ADC と実際の PWM を比較。
    const N: i32 = 40_000;
    for lag in [0, 15, 30] {
        let mut wiring = Wiring::default();
        for i in 0..N {
            let angle = (i % 4000) * TURN / 4000;
            let duty = low_side_pwm(voltage::phases(angle, 4000)).0;
            let delayed = (angle + TURN - lag * TURN / 360) % TURN;
            let [u, v, w] = voltage::phases(delayed, 4000).map(|x| x as i32 - 2700);
            wiring.add(duty, [3750 - w / 10, 900 + u / 4, 2100 - v / 2]);
        }
        let mut out = std::string::String::new();
        for _ in 0..9 {
            assert!(!wiring.write_next(&mut out, N as u32, true).unwrap());
        }
        assert!(wiring.write_next(&mut out, N as u32, true).unwrap());
        if lag == 30 {
            assert!(wiring.estimate().is_err());
        } else {
            let (mapping, confidence) = wiring.estimate().unwrap();
            assert_eq!(mapping, [2, -3, -1]);
            let range = if lag == 0 { 99..=100 } else { 50..=54 };
            assert!(
                confidence.iter().all(|c| range.contains(c)),
                "{confidence:?}"
            );
        }
    }
}
