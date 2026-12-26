//! 振り子用の集計 RAM を共有。PWM 反映後（自由振動は角度更新後）に記録し、CSV は停止後に送る。
use super::{ANGLE_PERIOD, Board, Mode, Motor, SECOND, Stage, damper::Damper};
use core::fmt::{self, Write};

const SWING_WINDOWS: usize = 100;
const WINDOWS: usize = 160;
const WIDTH: u64 = 25 * ANGLE_PERIOD; // ダンパー・自由振動は 4 秒間

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Swing,
    Damper,
    Free,
}

#[derive(Clone, Copy, Default)]
struct Window {
    // 指令は ±10000 mA、電圧は ±5000 bp 以内。実測値と誤差は i32 のまま保存。
    command: [i16; 2],
    feedback: [i32; 3],
    motion: [i32; 2], // [目標角または実測速度, 実測角]、mdeg 系
    voltage: [i16; 3],
    samples: u64,
    iq_omega_sum: i64,
    positive: u8,
    flags: u8,
}

impl Window {
    // 48 byte/区間。パディングを避けて起動時に配列を一括ゼロ初期化できるようにする。
    const AT_LIMIT: u8 = 1;
    const PWM_SCALED: u8 = 2;
}

const _: () = assert!(core::mem::size_of::<Window>() == 48);

pub(super) struct Capture {
    kind: Kind,
    windows: [Window; WINDOWS],
    origin: u64,
    elapsed: u64,
    len: usize,
    width: u64,
    end: u64,
    sum: [i64; 10],
}

impl Default for Capture {
    fn default() -> Self {
        Self {
            kind: Kind::Swing,
            windows: [Window::default(); WINDOWS],
            origin: 0,
            elapsed: 0,
            len: 0,
            width: 0,
            end: 0,
            sum: [0; 10],
        }
    }
}

impl Capture {
    fn begin(&mut self, kind: Kind, start: u64, width: u64) {
        self.kind = kind;
        self.width = width;
        self.end = start + width;
        self.origin = start;
        self.elapsed = 0;
        self.len = 0;
        self.windows[0] = Window::default();
        self.sum = [0; 10];
    }

    pub(super) fn cancel(&mut self) {
        // ダンパーは手動・異常停止直前の短い区間も残す。
        if self.end != 0 && self.kind != Kind::Swing && self.windows[self.len].samples != 0 {
            self.finish_window();
        }
        self.end = 0;
    }
}

impl Motor {
    pub fn begin_swing_trace(&mut self, out: &mut impl Write) -> fmt::Result {
        let Some(swing) = &self.swing else {
            return out.write_str("error: use during foc_swing\r\n");
        };
        if self.stage != Stage::Pwm || self.pendulum_trace.end != 0 {
            return out.write_str("error: starting or already recording\r\n");
        }
        let t = &mut self.pendulum_trace;
        // period は 1 kHz の標本数。長周期でも乗算前に割り切れる。
        t.begin(
            Kind::Swing,
            self.next,
            swing.period / SWING_WINDOWS as u64 * ANGLE_PERIOD,
        );
        out.write_str("Recording one period, motor continues, foc_stop then foc_swing_log\r\n")
    }

    pub fn begin_damper_trace(&mut self, board: &impl Board, out: &mut impl Write) -> fmt::Result {
        if self.pendulum_trace.end != 0 {
            return out.write_str("error: already recording\r\n");
        }
        if self.mode == Mode::Idle && self.stage == Stage::Off && self.transfer.is_none() {
            let Some(zero) = self.pos_zero else {
                return out.write_str("error: run foc_pos_zero first\r\n");
            };
            if !board.phases_low(false) {
                return out.write_str("error: PWM or EN not low\r\n");
            }
            self.mode = Mode::Free;
            self.damper = Some(Damper::new(zero, 0, 0));
            self.next_angle = board.ticks();
            self.pendulum_trace
                .begin(Kind::Free, self.next_angle, WIDTH);
            return out.write_str("Recording free motion 4 s, outputs disabled\r\n");
        }
        if self.damper.is_none() || self.stage != Stage::Pwm {
            return out.write_str("error: use when stopped or during foc_damper PWM\r\n");
        }
        self.pendulum_trace.begin(Kind::Damper, self.next, WIDTH);
        out.write_str("Recording damper 4 s, motor continues, foc_stop then foc_damper_log\r\n")
    }

    // 戻り値は全区間の記録完了。駆動中の記録完了では停止しない。
    pub(super) fn trace_pendulum_cycle(&mut self, applied: bool) -> bool {
        let t = &mut self.pendulum_trace;
        if t.end == 0 {
            return false;
        }
        let next = if t.kind == Kind::Free {
            self.next_angle
        } else {
            self.next
        };
        t.elapsed = next - t.origin;
        let window = &mut t.windows[t.len];
        // 保留・期限超過で旧 PWM が残った周期は数えない。時間軸は制御予定時刻で進める。
        if applied {
            let [speed_or_goal, position] = match (&self.damper, &self.swing) {
                (Some(damper), _) => damper.motion_mdeg(),
                (_, Some(swing)) => swing.angles_mdeg,
                _ => return false,
            };
            let [id, iq] = if t.kind == Kind::Free {
                [0; 2]
            } else {
                self.dq
            };
            if t.kind == Kind::Damper {
                // 区間平均同士の積では反転付近の加速を見落とす。実測値を標本ごとに掛ける。
                let product = i64::from(iq) * i64::from(speed_or_goal);
                window.iq_omega_sum += product;
                window.positive += u8::from(product > 0);
            }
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
                speed_or_goal,
                position,
            ];
            for (sum, value) in t.sum.iter_mut().zip(values) {
                *sum += i64::from(value);
            }
            window.samples += 1;
            if ud.abs() + uq.abs() == self.control.limit {
                window.flags |= Window::AT_LIMIT;
            }
            if self.limited {
                window.flags |= Window::PWM_SCALED;
            }
        }
        if next < t.end {
            return false;
        }
        t.finish_window();
        t.end == 0
    }
}

impl Capture {
    fn finish_window(&mut self) {
        let window = &mut self.windows[self.len];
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
            ] = self.sum.map(|x| ((x + x.signum() * (n / 2)) / n) as i32);
            window.command = [target as i16, reference as i16];
            window.feedback = [id, iq, mae];
            window.motion = [goal, position];
            window.voltage = [ud as i16, uq as i16, integral as i16];
        }
        self.len += 1;
        let count = if self.kind == Kind::Swing {
            SWING_WINDOWS
        } else {
            WINDOWS
        };
        if self.len == count {
            self.end = 0;
        } else {
            self.end += self.width;
            self.windows[self.len] = Window::default();
            self.sum = [0; 10];
        }
    }
}

impl Motor {
    pub fn damper_log_ready(&self) -> bool {
        let t = &self.pendulum_trace;
        self.mode == Mode::Idle && self.stage == Stage::Off && t.kind != Kind::Swing && t.len != 0
    }

    pub fn write_damper_log(
        &self,
        line: &mut usize,
        out: &mut impl Write,
    ) -> Result<bool, fmt::Error> {
        let t = &self.pendulum_trace;
        if *line == 0 {
            out.write_str("end_us,n,drive,pos_mdeg,omega_mdeg_s,target_mA,ref_q_mA,id_mA,iq_mA,ud_bp,uq_bp,at_limit,pwm_scaled,i_term_q_bp,positive_n,iq_omega_sum_mA_mdeg_s\r\n")?;
        } else {
            let w = &t.windows[*line - 1];
            let us = (*line as u64 * t.width).min(t.elapsed) / (SECOND / 1_000_000);
            let drive = t.kind == Kind::Damper;
            write!(
                out,
                "{us},{},{},{},{}",
                w.samples,
                u8::from(drive),
                w.motion[1],
                w.motion[0]
            )?;
            if drive {
                for value in w
                    .command
                    .map(i32::from)
                    .into_iter()
                    .chain(w.feedback[..2].iter().copied())
                    .chain(w.voltage[..2].iter().copied().map(i32::from))
                {
                    write!(out, ",{value}")?;
                }
                write!(
                    out,
                    ",{},{},{},{},{}\r\n",
                    u8::from(w.flags & Window::AT_LIMIT != 0),
                    u8::from(w.flags & Window::PWM_SCALED != 0),
                    w.voltage[2],
                    w.positive,
                    w.iq_omega_sum
                )?;
            } else {
                out.write_str(",,,,,,,,,,,\r\n")?;
            }
        }
        *line += 1;
        Ok(*line > t.len)
    }

    pub fn swing_log_ready(&self) -> bool {
        self.mode == Mode::Idle
            && self.stage == Stage::Off
            && self.pendulum_trace.kind == Kind::Swing
            && self.pendulum_trace.len == SWING_WINDOWS
    }

    pub fn write_swing_log(
        &self,
        line: &mut usize,
        out: &mut impl Write,
    ) -> Result<bool, fmt::Error> {
        let t = &self.pendulum_trace;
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
                u8::from(w.flags & Window::AT_LIMIT != 0),
                u8::from(w.flags & Window::PWM_SCALED != 0),
                w.motion[0],
                w.motion[1]
            )?;
        }
        *line += 1;
        Ok(*line > SWING_WINDOWS)
    }
}
