//! 三相 GPIO Low のまま TIMER3 CH3 と同期。1 poll につき 1 組取得する。
use super::{Board, Fault, Mode, Motor, SECOND, Stage};
use crate::current::Sensors;
use core::fmt::{self, Write};

const N: usize = 8;

#[derive(Default)]
pub(super) struct StartCurrent {
    raw: [[u16; N]; 3],
    count: usize,
    zero: [i32; 3],
    median_x2: [i32; 3],
    median_ma: [i32; 3],
}

impl StartCurrent {
    pub(super) fn started(&self) -> bool {
        self.count > 0
    }

    fn add(&mut self, raw: [u16; 3]) {
        for (channel, v) in self.raw.iter_mut().zip(raw) {
            channel[self.count] = v;
        }
        self.count += 1;
    }

    fn check(&mut self, sensors: &Sensors) -> Result<(), Fault> {
        self.zero = sensors.zero.ok_or(Fault::SensorRange)?;
        // 中央 2 値を足し、0.5 count の端数を電流換算まで保持する。
        for (i, values) in self.raw.iter_mut().enumerate() {
            values.sort_unstable();
            self.median_x2[i] = i32::from(values[N / 2 - 1]) + i32::from(values[N / 2]);
        }
        let delta = core::array::from_fn(|i| self.median_x2[i] - 2 * self.zero[i]);
        self.median_ma = Sensors::from_delta_x2(delta, sensors.gain);
        if self.median_ma.iter().any(|i| i.abs() > sensors.trip / 8) {
            return Err(Fault::ZeroDrift);
        }
        Ok(())
    }

    fn write(&self, trip: i32, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "Preflight count={} zero={:?} median_adc=[",
            self.count, self.zero
        )?;
        for (i, x) in self.median_x2.iter().enumerate() {
            if i > 0 {
                out.write_str(", ")?;
            }
            write!(out, "{}.{}", x / 2, x % 2 * 5)?;
        }
        write!(
            out,
            "] median_mA={:?} limit_mA={} (trip/8) exceeded=",
            self.median_ma,
            trip / 8
        )?;
        for (name, value) in ["U", "V", "W"].into_iter().zip(self.median_ma) {
            if value.abs() > trip / 8 {
                out.write_str(name)?;
            }
        }
        out.write_str("\r\n")
    }
}

impl Motor {
    // 最初の 7 組を取得し、最後の 1 組は角度の再確認後、arm 直前に測る。
    pub(super) fn prepare_current(
        &mut self,
        board: &mut impl Board,
        now: u64,
    ) -> Result<bool, Fault> {
        if matches!(self.mode, Mode::Zero | Mode::Noise)
            || self.observe_only()
            || self.start_current.count == N - 1
        {
            return Ok(true);
        }
        if !self.start_current.started() {
            let budget = if matches!(self.mode, Mode::Test | Mode::OpenLoop) {
                self.timing.sample_step()
            } else {
                super::ANGLE_PERIOD
            };
            if now >= self.ready_at + budget {
                return Err(Fault::Deadline);
            }
            if self.identifying() {
                self.ident.begin_preflight();
            }
            if !board.start_timer(true) {
                return Err(Fault::Pwm);
            }
        }
        if now >= self.ready_at + SECOND / 200 {
            return Err(Fault::Deadline);
        }
        self.start_scan(board)?;
        if self.start_current.count == N - 1 {
            // 5 kHz では 7 周期だけで 1 ms を超える。測定後に角度を取り直す。
            self.ready_at = board.ticks();
            self.next_angle = self.ready_at;
        }
        Ok(false)
    }

    fn start_scan(&mut self, board: &mut impl Board) -> Result<(), Fault> {
        if !board.sync_only_ok(true) {
            return Err(Fault::Pwm);
        }
        let raw = self.read_sample(board)?;
        self.check_instant_current(raw)?;
        if !board.sync_only_ok(true) {
            return Err(Fault::Pwm);
        }
        self.start_current.add(raw);
        Ok(())
    }

    pub(super) fn check_start_current(&mut self, board: &mut impl Board) -> Result<(), Fault> {
        if self.observe_only() {
            if !board.start_timer(true) {
                return Err(Fault::Pwm);
            }
            self.read_sample(board)?;
            if !board.sync_only_ok(true) {
                return Err(Fault::Pwm);
            }
            return Ok(());
        }
        if self.start_current.count != N - 1 {
            return Err(Fault::Deadline);
        }
        self.start_scan(board)?;
        self.start_current.check(&self.sensors)?;
        self.check_phase_sum(board, self.start_current.median_ma)
    }

    // 停止処理でリセットする小さな状態だけを先に退避し、整形は遮断後に行う。
    pub fn fail_and_report(
        &mut self,
        board: &mut impl Board,
        fault: Fault,
        out: &mut impl Write,
    ) -> fmt::Result {
        let (mode, stage) = (self.mode, self.stage);
        self.fail(board, fault);
        write!(
            out,
            "\r\nerror: {fault:?}, outputs disabled. See foc_info\r\n"
        )?;
        if fault == Fault::ZeroDrift {
            if stage == Stage::PhasesLow {
                self.start_current.write(self.sensors.trip, out)?;
            } else if mode == Mode::Ident {
                self.ident.write_baseline_fault(self.sensors.trip, out)?;
            }
        }
        if mode != Mode::Align {
            return Ok(());
        }
        write!(
            out,
            "foc_align stage={stage:?} status=0x{:02X} raw={} ",
            self.status, self.raw
        )?;
        match fault {
            Fault::Alignment => {
                let a = &self.align;
                write!(
                    out,
                    "reason={} travel_counts={} hold_pp={} pairs={} direction={}\r\n",
                    a.reason.unwrap_or("rotor motion"),
                    a.travel,
                    a.max - a.min,
                    self.pairs,
                    self.direction
                )
            }
            Fault::Magnet => out.write_str(match self.status & 0x38 {
                0x30 => "reason=AS5600 magnet too weak\r\n",
                0x28 => "reason=AS5600 magnet too strong\r\n",
                0x38 => "reason=AS5600 conflicting magnet flags\r\n",
                _ => "reason=AS5600 magnet not detected\r\n",
            }),
            Fault::I2c(e) => write!(out, "reason=AS5600 read {e:?}\r\n"),
            Fault::PhaseSum if stage == Stage::PhasesLow => write!(
                out,
                "reason=median current sum exceeds {} mA median_mA={:?}\r\n",
                self.sensors.trip / 4,
                self.start_current.median_ma
            ),
            Fault::Overcurrent => write!(
                out,
                "reason=phase current reached {} mA UVW_mA={:?} corrected_mA={:?}\r\n",
                self.sensors.trip,
                self.ma,
                self.ma
                    .filter(|_| stage == Stage::Pwm)
                    .map(crate::current::drv8316_ma)
            ),
            _ => write!(
                out,
                "reason={fault:?} ADC={:?} UVW_mA={:?}\r\n",
                self.sample, self.ma
            ),
        }
    }
}
