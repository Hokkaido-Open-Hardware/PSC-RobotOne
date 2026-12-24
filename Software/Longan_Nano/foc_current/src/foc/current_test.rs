//! 電圧を固定し、各相への正方向の通電と CS1～3 の応答を対応付ける。
use super::{Board, Fault, Mode, Motor, PERIOD, SECOND, Stage};
use crate::PERIOD as PWM_PERIOD;
use core::fmt::{self, Write};

const PULSE: u64 = SECOND * 2 / 1000;
const REST: u64 = SECOND / 20;
const PHASES: [&str; 3] = ["U", "V", "W"];
const SCANS: usize = PULSE.div_ceil(PERIOD) as usize;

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

    // 対称な巻線で静止していれば、選択相と他の 2 相はおよそ 2 : -1 : -1。
    // ゲインの絶対値で感度差を補正し、極性は ADC の差分から独立に決める。
    fn identify(&mut self, ma: [i32; 3]) -> Result<(), Fault> {
        let last = self.pulses[self.phase]
            .samples()
            .last()
            .ok_or(Fault::TestSignal)?;
        let delta = self.delta(last);
        let amps = ma.map(i32::abs);
        let ch = (0..3).max_by_key(|&i| amps[i]).unwrap();
        let peak = amps[ch];
        if delta[ch].abs() < 6 || peak == 0 {
            return Err(Fault::TestSignal);
        }
        for i in 0..3 {
            if i != ch && (delta[i].abs() < 2 || amps[i] * 4 < peak || amps[i] * 3 > peak * 2) {
                return Err(Fault::TestSignal);
            }
        }
        for p in 0..self.phase {
            let other = self.delta(self.pulses[p].samples().last().ok_or(Fault::TestSignal)?);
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
        Ok(())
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
        write!(
            out,
            "Testing U/V/W, +{}.{}%, compare={selected}/{base}, 2 ms each, foc_stop or Ctrl+C\r\n",
            tenths / 10,
            tenths % 10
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
                if now >= self.next + PERIOD {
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
                if board.ticks() >= self.ready_at + PERIOD {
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
                self.next = self.start + PERIOD;
                self.hold_polls = 0;
                return Ok(None);
            }
            Stage::Pwm => {}
        }

        // 時刻カウンターが止まった場合にも固定電圧を出し続けない。
        self.hold_polls += 1;
        if self.hold_polls >= 4096 || now >= self.next + PERIOD {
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
        let ma = result?;
        if board.ticks() >= self.next + PERIOD {
            return Err(Fault::Deadline);
        }
        if self.next - self.start < PULSE {
            self.next += PERIOD;
            return Ok(None);
        }

        // 判定と表示は必ず出力遮断後に行う。
        board.disable();
        self.stage = Stage::Off;
        self.duty = [0; 3];
        if !board.phases_low(false) {
            return Err(Fault::Pwm);
        }
        self.test.identify(ma)?;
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
