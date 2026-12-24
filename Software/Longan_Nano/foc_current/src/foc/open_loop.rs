//! foc_basic の回転磁界と PWM 同期 ADC。校正済みのときだけ電流を監視する。
use super::{ANGLE_PERIOD, Board, Fault, Mode, Motor, PERIOD, Stage};
use crate::{PERIOD as PWM_PERIOD, voltage};
use core::fmt::{self, Write};

// 未校正時は foc_basic と同じ比較値。校正済みでは線間指令を保ちながら
// 全相 Low の時間を確保する。35% 以上では全電気角での 4 µs は保証できない。
fn open_loop_duty(angle: i32, amp_bp: i32, observe_only: bool) -> [u32; 3] {
    let mut duty = voltage::phases(angle, amp_bp);
    if observe_only {
        return duty;
    }
    let peak = duty[0].max(duty[1]).max(duty[2]);
    let lowest = duty[0].min(duty[1]).min(duty[2]);
    let shift = peak.saturating_sub(PWM_PERIOD * 60 / 100).min(lowest);
    for compare in &mut duty {
        *compare -= shift;
    }
    duty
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

    pub(super) fn poll_open_loop(&mut self, board: &mut impl Board, now: u64) -> Result<(), Fault> {
        match self.stage {
            Stage::Off => return self.begin_hold(board),
            Stage::PhasesLow => {
                self.start_drive(board, self.ready_at + PERIOD)?;
                // 振幅の立上げ・加速時間に EN の整定待ちを含めない。
                self.field = voltage::Field::start(
                    self.start,
                    self.field.target_rpm,
                    self.field.target_percent,
                );
                if let Some(percent) = self.pending_amp.take() {
                    self.field.set_amp(self.start, percent);
                }
                self.next = self.start + PERIOD;
                self.next_angle = self.start + ANGLE_PERIOD;
                self.hold_polls = 0;
                return Ok(());
            }
            Stage::Pwm => {}
        }

        self.hold_polls += 1;
        let deadline = self.next + PERIOD;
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
        // 同期 ADC は 4 kHz、回転磁界の計算は foc_basic と同じ 1 kHz。
        if self.next >= self.next_angle {
            self.field.advance(board.ticks(), self.pairs as u32, false);
            self.duty = open_loop_duty(self.field.angle, self.field.amp_bp, observe_only);
            self.next_angle += ANGLE_PERIOD;
        }
        self.finish_cycle(board, deadline)
    }
}

#[cfg(test)]
#[test]
fn voltage_preserves_basic_duty_or_line_voltage_across_full_range() {
    for amp in [0, 1000, 2000, 3400, 3500, 5000] {
        for angle in 0..voltage::TURN {
            let basic = voltage::phases(angle, amp);
            assert_eq!(open_loop_duty(angle, amp, true), basic);
            let duty = open_loop_duty(angle, amp, false);
            let shift = basic[0] - duty[0];
            for i in 0..3 {
                assert_eq!(basic[i] - duty[i], shift);
                assert!(duty[i] <= PWM_PERIOD);
                if amp <= 3400 {
                    assert!((1..=3240).contains(&duty[i]));
                }
            }
            if amp <= 1000 {
                assert_eq!(duty, basic);
            }
        }
    }
    assert_eq!(open_loop_duty(0, 2000, false), [2305, 1370, 3240]);
    assert_eq!(open_loop_duty(0, 2000, true), [2700, 1765, 3635]);
}
