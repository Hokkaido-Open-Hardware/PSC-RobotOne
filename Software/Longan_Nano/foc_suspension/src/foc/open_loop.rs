//! foc_basic の回転磁界と PWM 同期 ADC。校正済みのときだけ電流を監視する。
use super::{
    ANGLE_PERIOD, Board, COUNTS, Fault, Mode, Motor, SECOND, Stage, TURN, currents, phases,
};
use crate::PERIOD;
use crate::voltage;
use core::fmt::{self, Write};

#[derive(Clone, Copy, Default)]
pub(super) struct Handoff {
    pub(super) reading: bool,
    next_read: u64,
    anchor: i32,
    sum: i32,
    count: i32,
    previous: [i32; 2],
    remaining: u32,
}

fn difference(raw: i32, base: i32) -> i32 {
    (raw - base + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2
}

impl Motor {
    pub(super) fn observe_only(&self) -> bool {
        self.mode == Mode::OpenLoop && self.sensors.zero.is_none()
    }

    pub(super) fn begin_open_loop(
        &mut self,
        board: &mut impl Board,
        rpm: u32,
        percent: i32,
        out: &mut impl Write,
    ) -> fmt::Result {
        if rpm * self.pairs as u32 > 3000 {
            return out.write_str("error: rpm * pole_pairs must be <= 3000\r\n");
        }
        // 過電流遮断でゼロ点が無効になった直後の再始動で、保護を暗黙に外さない。
        if self.fault == Some(Fault::Overcurrent) {
            return out
                .write_str("error: overcurrent, check hardware then current_zero or pwm_init\r\n");
        }
        self.stop(board);
        self.stats = super::AdcStats::default();
        self.field = voltage::Field::start(board.ticks(), rpm, percent);
        self.mode = Mode::OpenLoop;
        if self.experiment && !self.observe_only() {
            self.offset = None;
            self.aligned = false;
        }
        self.fault = None;
        if self.observe_only() {
            out.write_str(
                "ADC monitor only, no mA trip. External overcurrent protection required.\r\n",
            )?;
        }
        write!(
            out,
            "OpenLoop {rpm} rpm, target_amp={percent}%, foc_stop or Ctrl+C\r\n"
        )
    }

    pub(super) fn poll_open_loop(
        &mut self,
        board: &mut impl Board,
        now: u64,
        diag: Option<&mut super::Diagnostic>,
    ) -> Result<(), Fault> {
        match self.stage {
            Stage::Off => return self.begin_hold(board),
            Stage::PhasesLow => {
                self.start_drive(board, self.ready_at + self.timing.sample_step())?;
                // 振幅の立上げ・加速時間に EN の整定待ちを含めない。
                self.field = voltage::Field::start(
                    self.start,
                    self.field.target_rpm,
                    self.field.target_percent,
                );
                if let Some(percent) = self.pending_amp.take() {
                    self.field.set_amp(self.start, percent);
                }
                self.next = self.start + self.timing.sample_step();
                self.next_angle = self.start + ANGLE_PERIOD;
                self.hold_polls = 0;
                return Ok(());
            }
            Stage::Pwm => {}
        }

        self.hold_polls += 1;
        let deadline = self.next + self.timing.sample_step();
        if self.hold_polls >= 4096 || now >= deadline {
            return Err(Fault::Deadline);
        }
        if now < self.next {
            return Ok(());
        }
        self.hold_polls = 0;
        if !board.pwm_ok(self.duty) {
            return Err(Fault::Pwm);
        }
        let observe_only = self.observe_only();
        if observe_only {
            let raw = self.read_sample(board)?;
            self.stats.add(raw);
        } else {
            self.sample_currents(board)?;
        }
        // 同期測定を、更新前の PWM に対応する電気角で集計する。
        if let Some(diag) = diag {
            diag.sample(self);
        }
        // 回転磁界の計算は foc_basic と同じ 1 kHz。
        if self.next >= self.next_angle {
            self.field.advance(board.ticks(), self.pairs as u32, false);
            self.set_duty(voltage::phases(self.field.angle, self.field.amp_bp));
            self.next_angle += ANGLE_PERIOD;
        }
        self.finish_cycle(board, deadline)
    }

    pub(super) fn request_current(&mut self, target: i32, out: &mut impl Write) -> fmt::Result {
        if self.observe_only() {
            return out.write_str("error: run current_zero before foc_start\r\n");
        }
        if self.field.milli_rpm == 0 || self.handoff.count == 0 {
            return out.write_str("error: no starting angle, still in voltage mode\r\n");
        }
        // 受理後も角度の再取得が完了するまで電圧 PWM を更新し続ける。
        self.target = target;
        write!(out, "Current {target} mA, foc_stop or Ctrl+C\r\n")
    }

    pub(super) fn poll_handoff(&mut self, board: &mut impl Board) -> Result<(), Fault> {
        if !self.experiment || self.observe_only() || self.stage != Stage::Pwm {
            return Ok(());
        }
        let now = board.ticks();
        let elapsed = now - self.start;
        let requested = self.target != 0;
        if !self.handoff.reading && !requested {
            if elapsed < SECOND * 9 / 10
                || now < self.handoff.next_read
                || self.offset.is_some()
                || (elapsed >= SECOND && self.handoff.count == 0)
            {
                return Ok(());
            }
            self.handoff.next_read = now + SECOND / 200;
        }
        // 通常の電圧運転はセンサーの通信成否に依存させない。
        let result = self.read_angle(board, now, None);
        self.handoff.reading = matches!(result, Ok(None));
        let raw = match result {
            Ok(Some(raw)) => raw,
            Ok(None) => return Ok(()),
            Err(fault) if requested => return Err(fault),
            Err(_) => return Ok(()),
        };
        self.raw = raw;
        let h = &mut self.handoff;
        if elapsed < SECOND {
            // 静止磁界末尾 100 ms。4095 → 0 をまたぐ場合も最初の角度を基準に平均。
            if self.field.amp_bp > 0 {
                if h.count == 0 {
                    h.anchor = raw;
                }
                h.sum += difference(raw, h.anchor);
                h.count += 1;
            }
            return Ok(());
        }
        if self.offset.is_none() {
            if h.count == 0 {
                return Ok(());
            }
            let base = (h.anchor + h.sum / h.count).rem_euclid(COUNTS);
            let delta = difference(raw, base);
            // 小さな揺れで方向を反転させない。切替時まで不明なら設定方向を使う。
            if delta.abs() >= 8 {
                self.direction = delta.signum();
            } else if !requested {
                return Ok(());
            }
            // voltage::phases(0) の磁界は -β。θ = 符号 × 機械角 × 極対数 - offset。
            self.offset = Some(
                (self.direction * base * (TURN / COUNTS) * self.pairs + TURN / 4).rem_euclid(TURN),
            );
        }
        if !requested {
            return Ok(());
        }
        self.aligned = true;
        self.mode = Mode::Current;
        self.start = now;
        self.next = now + self.timing.step();
        self.next_angle = now + ANGLE_PERIOD;
        h.remaining = self.timing.control_hz() / 50;
        Ok(())
    }

    pub(super) fn step_current(&mut self, theta: i32) {
        let hz = self.timing.control_hz();
        let steps = hz / 50; // 20 ms
        let h = &mut self.handoff;
        if h.remaining == steps {
            // 共通モード調整・飽和後の実際の比較値を dq 電圧 (bp) に戻す。
            let uvw = self
                .duty
                .map(|v| (v as i32 * 10000 + PERIOD as i32 / 2) / PERIOD as i32 - 5000);
            h.previous = currents(theta, uvw);
            self.control
                .preload(h.previous, self.reference, self.dq, hz);
            self.voltage = h.previous;
            h.remaining -= 1;
            return; // 初回は比較値を完全に維持。
        }
        self.voltage = self.control.step(self.reference, self.dq, hz);
        if h.remaining > 0 {
            for (v, prev) in self.voltage.iter_mut().zip(h.previous) {
                *v += (prev - *v) * h.remaining as i32 / steps as i32;
            }
            h.remaining -= 1;
        }
        self.set_duty(phases(theta, self.voltage));
    }
}
