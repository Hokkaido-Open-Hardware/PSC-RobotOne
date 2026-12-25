//! 電圧を固定し、各相への正方向の通電と CS1～3 の応答を対応付ける。
use super::{Board, Fault, Mode, Motor, SECOND, Stage};
use crate::PERIOD as PWM_PERIOD;
use core::fmt::{self, Write};

const PULSE: u64 = SECOND * 2 / 1000;
const REST: u64 = SECOND / 20;
const PHASES: [&str; 3] = ["U", "V", "W"];
const SCANS: usize = PULSE.div_ceil(crate::Timing::Khz20.sample_step()) as usize;

// 通電中は同期測定済みの 3ch を保存するだけ。集計と整形は遮断後に行う。
#[derive(Default)]
struct Pulse {
    started: bool,
    count: usize,
    raw: [[u16; 3]; SCANS],
}

impl Pulse {
    fn samples(&self) -> &[[u16; 3]] {
        &self.raw[..self.count]
    }

    fn write_stats(&self, phase: &str, out: &mut impl Write) -> fmt::Result {
        let mut stats = crate::adc_stats::AdcStats::default();
        for &raw in self.samples() {
            stats.add(raw);
        }
        stats.write_test(phase, out)
    }
}

#[derive(Default)]
pub(super) struct CurrentTest {
    phase: usize,
    selected: u32,
    zero: [i32; 3],
    pulses: [Pulse; 3],
    // 各相に対するセンサー番号 (1～3)。符号は正方向電流に対する ADC の増減。
    mapping: [i32; 3],
}

impl CurrentTest {
    fn delta(&self, raw: &[u16; 3]) -> [i32; 3] {
        core::array::from_fn(|i| i32::from(raw[i]) - self.zero[i])
    }

    // 5 回または 8 回の算術平均。符号と閾値を判定するまで 0.001 count 単位で保持。
    fn mean_delta(&self, pulse: &Pulse) -> [i32; 3] {
        core::array::from_fn(|i| {
            let sum: i32 = pulse
                .samples()
                .iter()
                .map(|x| i32::from(x[i]) - self.zero[i])
                .sum();
            sum * 1000 / pulse.count as i32
        })
    }

    // 小電流では同じセンサーの U/V/W 応答を比較する。感度の絶対値には依存しない。
    // 正負が入れ替わる 1 相と戻り 2 相を、3 count かつ平均差の標準誤差の 3 倍以上で分離。
    fn identify_small(&mut self) -> bool {
        let means = self.pulses.each_ref().map(|p| self.mean_delta(p));
        let mut mapping = [0; 3];
        for ch in [0, 1, 2] {
            let variance = core::array::from_fn::<_, 3, _>(|p| {
                let samples = self.pulses[p].samples();
                let n = samples.len() as i64;
                let sum_sq: i64 = samples
                    .iter()
                    .map(|x| {
                        let diff = i64::from(self.delta(x)[ch] * 1000 - means[p][ch]);
                        diff * diff
                    })
                    .sum();
                sum_sq / (n * (n - 1))
            });
            let Some(selected) = (0..3).find(|&p| {
                let peak = means[p][ch];
                let returns = means[(p + 1) % 3][ch].abs() + means[(p + 2) % 3][ch].abs();
                peak.abs() * 2 > returns
                    && (0..3).all(|q| {
                        if p == q {
                            return true;
                        }
                        let other = means[q][ch];
                        let gap = i64::from(peak - other);
                        other.signum() == -peak.signum()
                            && gap.abs() >= 3000
                            && gap * gap >= 9 * (variance[p] + variance[q])
                    })
            }) else {
                return false;
            };
            if mapping[selected] != 0 {
                return false;
            }
            mapping[selected] = (ch as i32 + 1) * means[selected][ch].signum();
        }
        self.mapping = mapping;
        true
    }

    // 対称な巻線で静止していれば、選択相と他の 2 相はおよそ 2 : -1 : -1。
    // 感度差を補正し、極性は ADC の差分から独立に決める。弱い応答は判定保留。
    fn identify(&mut self, gain: [i32; 3]) -> Result<bool, Fault> {
        let pulse = &self.pulses[self.phase];
        if pulse.count == 0 {
            return Err(Fault::TestSignal);
        }
        let delta = self.mean_delta(pulse);
        let amps: [i64; 3] =
            core::array::from_fn(|i| i64::from(delta[i].abs()) * 10000 / i64::from(gain[i].abs()));
        let ch = (0..3).max_by_key(|&i| amps[i]).unwrap();
        let peak = amps[ch];
        if delta[ch].abs() < 6000 {
            return Ok(false);
        }
        for i in 0..3 {
            if i != ch && (delta[i].abs() < 2000 || amps[i] * 4 < peak || amps[i] * 3 > peak * 2) {
                return Err(Fault::TestSignal);
            }
            // 単発のスパイクだけでは配線を確定しない。
            let agreeing = pulse
                .samples()
                .iter()
                .filter(|x| (i32::from(x[i]) - self.zero[i]).signum() == delta[i].signum())
                .count();
            if agreeing * 2 <= pulse.count {
                return Err(Fault::TestSignal);
            }
        }
        for p in 0..self.phase {
            let other = self.mean_delta(&self.pulses[p]);
            let prev = self.mapping[p].unsigned_abs() as usize - 1;
            if ch == prev {
                return Err(Fault::TestSignal);
            }
            for i in 0..3 {
                // そのセンサーに対応する相を選択したときだけ符号が反転する。
                if (other[i].signum() != delta[i].signum()) != (i == ch || i == prev) {
                    return Err(Fault::TestSignal);
                }
            }
        }
        self.mapping[self.phase] = (ch as i32 + 1) * delta[ch].signum();
        Ok(true)
    }
}

impl Motor {
    pub fn testing(&self) -> bool {
        self.mode == Mode::Test
    }

    pub(super) fn begin_test(
        &mut self,
        board: &mut impl Board,
        tenths: u32,
        out: &mut impl Write,
    ) -> fmt::Result {
        let base = PWM_PERIOD / 2;
        let selected = base + (PWM_PERIOD * tenths + 500) / 1000;
        self.stop(board);
        self.offset = None;
        self.aligned = false;
        write!(
            out,
            "Testing U/V/W, +{}.{}%, compare={selected}/{base}, 2 ms each, pwm_Hz={} edge_ns={}, foc_stop or Ctrl+C\r\n",
            tenths / 10,
            tenths % 10,
            self.timing.pwm_hz(),
            (selected - base) * 1000 / self.timing.counts_per_us()
        )?;
        self.test = CurrentTest {
            selected,
            zero: self.sensors.zero.unwrap(),
            ..CurrentTest::default()
        };
        self.mode = Mode::Test;
        self.next = board.ticks();
        Ok(())
    }

    pub(super) fn poll_test(
        &mut self,
        board: &mut impl Board,
        now: u64,
    ) -> Result<Option<&'static str>, Fault> {
        match self.stage {
            Stage::Off => {
                if !board.phases_low(false) {
                    return Err(Fault::Pwm);
                }
                if now >= self.next + self.timing.sample_step() {
                    return Err(Fault::Deadline);
                }
                if now >= self.next {
                    self.begin_hold(board)?;
                }
                return Ok(None);
            }
            Stage::PhasesLow => {
                // 共通の EN 整定待ちが終わってから同期測定し、通電前に遮断条件を確認。
                self.check_start_current(board)?;
                if board.ticks() >= self.ready_at + self.timing.sample_step() {
                    return Err(Fault::Deadline);
                }
                if !board.arm() {
                    return Err(Fault::Pwm);
                }
                self.stage = Stage::Pwm;
                self.test.pulses[self.test.phase].started = true;
                self.duty = [PWM_PERIOD / 2; 3];
                self.duty[self.test.phase] = self.test.selected;
                self.start = board.ticks();
                board.write_phases(self.duty);
                self.next = self.start + self.timing.sample_step() - self.timing.trigger_lead();
                self.hold_polls = 0;
                return Ok(None);
            }
            Stage::Pwm => {}
        }

        // 時刻カウンターが止まった場合にも固定電圧を出し続けない。
        self.hold_polls += 1;
        if self.hold_polls >= 4096 || now >= self.next + self.timing.sample_step() {
            return Err(Fault::Deadline);
        }
        if now < self.next {
            return Ok(None);
        }
        if !board.pwm_ok(self.duty) {
            return Err(Fault::Pwm);
        }
        self.hold_polls = 0;
        let result = self.sample_currents(board);
        // 過電流などの遮断原因も記録。ADC 失敗時は sample が None なので加算しない。
        if let Some(raw) = self.sample {
            let pulse = &mut self.test.pulses[self.test.phase];
            pulse.raw[pulse.count] = raw;
            pulse.count += 1;
        }
        result?;
        if board.ticks() >= self.next + self.timing.sample_step() {
            return Err(Fault::Deadline);
        }
        if self.next - self.start + self.timing.trigger_lead() < PULSE {
            self.next += self.timing.sample_step();
            return Ok(None);
        }

        // 判定と表示は必ず出力遮断後に行う。
        board.disable();
        self.stage = Stage::Off;
        self.duty = [0; 3];
        if !board.phases_low(false) {
            return Err(Fault::Pwm);
        }
        let verified = if self.experiment {
            // 各相ごとに遮断してから次へ進み、3 相分が揃って初めて確定する。
            self.test.phase < 2 || self.test.identify_small()
        } else {
            self.test.identify(self.sensors.gain)?
        };
        if !verified {
            self.stop(board);
            if self.wiring_ok {
                return Ok(Some(
                    "WARN TestSignal: inconclusive, outputs disabled, previous wiring and zero retained",
                ));
            }
            return Ok(Some(
                "WARN TestSignal: weak or inconsistent response, wiring unknown, outputs disabled, zero retained",
            ));
        }
        self.test.phase += 1;
        if self.test.phase < 3 {
            self.next = board.ticks() + REST;
            return Ok(None);
        }

        self.stop(board);
        for (i, &sensor) in self.test.mapping.iter().enumerate() {
            if sensor != (i as i32 + 1) * self.sensors.gain[i].signum() {
                return Err(Fault::TestWiring);
            }
        }
        self.wiring_ok = true;
        Ok(Some("Current test OK, outputs disabled"))
    }

    pub fn write_test_results(&self, out: &mut impl Write) -> fmt::Result {
        write!(out, "CS1/CS2/CS3 zero={:?}\r\n", self.test.zero)?;
        for (phase, pulse) in PHASES.iter().zip(&self.test.pulses) {
            if !pulse.started {
                continue;
            }
            if let Some(raw) = pulse.samples().last() {
                let [a, b, c] = self.test.delta(raw);
                write!(out, "{phase} raw={raw:?} delta=[{a:+}, {b:+}, {c:+}]\r\n")?;
            }
            pulse.write_stats(phase, out)?;
            if pulse.count > 0 {
                write!(
                    out,
                    "{phase} mean_delta_x1000={:?}\r\n",
                    self.test.mean_delta(pulse)
                )?;
            }
        }
        if self.test.phase == 3 {
            out.write_str("Estimated")?;
            for (phase, sensor) in PHASES.iter().zip(self.test.mapping) {
                let sign = if sensor > 0 { "+" } else { "-" };
                write!(out, " {phase}=CS{}({sign})", sensor.abs())?;
            }
            out.write_str("\r\n")?;
        }
        Ok(())
    }
}
