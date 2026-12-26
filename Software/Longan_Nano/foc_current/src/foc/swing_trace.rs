//! 手動要求から振り子 1 周期だけ集計する。PWM 反映後に記録し、CSV は停止後に送る。
use super::{ANGLE_PERIOD, Mode, Motor, SECOND, Stage};
use core::fmt::{self, Write};

const WINDOWS: usize = 100;

#[derive(Clone, Copy, Default)]
struct Window {
    // 指令は ±10000 mA、電圧は ±5000 bp 以内。実測値と誤差は i32 のまま保存。
    command: [i16; 2],
    feedback: [i32; 3],
    angles: [i32; 2],
    voltage: [i16; 3],
    samples: u64,
    at_limit: bool,
    pwm_scaled: bool,
}

pub(super) struct Capture {
    windows: [Window; WINDOWS],
    len: usize,
    width: u64,
    end: u64,
    sum: [i64; 10],
}

impl Default for Capture {
    fn default() -> Self {
        Self {
            windows: [Window::default(); WINDOWS],
            len: 0,
            width: 0,
            end: 0,
            sum: [0; 10],
        }
    }
}

impl Capture {
    pub(super) fn cancel(&mut self) {
        self.end = 0;
    }
}

impl Motor {
    pub fn begin_swing_trace(&mut self, out: &mut impl Write) -> fmt::Result {
        let Some(swing) = &self.swing else {
            return out.write_str("error: use during foc_swing\r\n");
        };
        if self.stage != Stage::Pwm || self.swing_trace.end != 0 {
            return out.write_str("error: starting or already recording\r\n");
        }
        let t = &mut self.swing_trace;
        // period は 1 kHz の標本数。長周期でも乗算前に割り切れる。
        t.width = swing.period / WINDOWS as u64 * ANGLE_PERIOD;
        t.end = self.next + t.width;
        t.len = 0;
        t.windows[0] = Window::default();
        t.sum = [0; 10];
        out.write_str("Recording one period, motor continues, foc_stop then foc_swing_log\r\n")
    }

    pub(super) fn trace_swing_cycle(&mut self, applied: bool) {
        let t = &mut self.swing_trace;
        if t.end == 0 {
            return;
        }
        let window = &mut t.windows[t.len];
        // 保留・期限超過で旧 PWM が残った周期は数えない。時間軸は制御予定時刻で進める。
        if applied && let Some(swing) = &self.swing {
            let [id, iq] = self.dq;
            let [ud, uq] = self.voltage;
            let reference = self.reference[1];
            let integral = self.control.q_integral_bp(self.timing.control_hz());
            let values = [
                self.target,
                reference,
                id,
                iq,
                (reference - iq).abs(),
                ud,
                uq,
                integral,
                swing.angles_mdeg[0],
                swing.angles_mdeg[1],
            ];
            for (sum, value) in t.sum.iter_mut().zip(values) {
                *sum += i64::from(value);
            }
            window.samples += 1;
            window.at_limit |= ud.abs() + uq.abs() == self.control.limit;
            window.pwm_scaled |= self.limited;
        }
        if self.next < t.end {
            return;
        }
        let n = window.samples as i64;
        if n != 0 {
            let [
                target,
                reference,
                id,
                iq,
                mae,
                ud,
                uq,
                integral,
                goal,
                position,
            ] = t.sum.map(|x| ((x + x.signum() * (n / 2)) / n) as i32);
            window.command = [target as i16, reference as i16];
            window.feedback = [id, iq, mae];
            window.angles = [goal, position];
            window.voltage = [ud as i16, uq as i16, integral as i16];
        }
        t.len += 1;
        if t.len == WINDOWS {
            t.cancel();
        } else {
            t.end += t.width;
            t.windows[t.len] = Window::default();
            t.sum = [0; 10];
        }
    }

    pub fn swing_log_ready(&self) -> bool {
        self.mode == Mode::Idle && self.stage == Stage::Off && self.swing_trace.len == WINDOWS
    }

    pub fn write_swing_log(
        &self,
        line: &mut usize,
        out: &mut impl Write,
    ) -> Result<bool, fmt::Error> {
        let t = &self.swing_trace;
        if *line == 0 {
            out.write_str("end_ms,n,target_mA,ref_q_mA,id_mA,iq_mA,mae_q_mA,ud_bp,uq_bp,i_term_q_bp,at_limit,pwm_scaled,target_mdeg,pos_mdeg\r\n")?;
        } else {
            let w = &t.windows[*line - 1];
            let ms = *line as u64 * (t.width / (SECOND / 1000));
            write!(out, "{ms},{}", w.samples)?;
            for value in w
                .command
                .map(i32::from)
                .into_iter()
                .chain(w.feedback)
                .chain(w.voltage.map(i32::from))
            {
                write!(out, ",{value}")?;
            }
            write!(
                out,
                ",{},{},{},{}\r\n",
                u8::from(w.at_limit),
                u8::from(w.pwm_scaled),
                w.angles[0],
                w.angles[1]
            )?;
        }
        *line += 1;
        Ok(*line > WINDOWS)
    }
}
