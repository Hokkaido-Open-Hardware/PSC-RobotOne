extern crate std;

use super::*;
use foc::Fault;
use i2c::{Port, Reg, Speed};
const STEP: u64 = TICKS_PER_SECOND / current::HZ as u64;
#[derive(Default)]
struct Sensor {
    fault: Option<i2c::Fault>,
    raw: u16,
    status: u8,
    index: usize,
    register: u8,
    address_phase: bool,
    only_address: Option<u8>,
    writes: std::vec::Vec<u32>,
    reads: usize,
    stalled: bool,
    nack: bool,
    stopped: bool,
}

impl Port for Sensor {
    fn last_fault(&mut self) -> &mut Option<i2c::Fault> {
        &mut self.fault
    }
    fn gpio_config(&self) -> u8 {
        0xff
    }
    fn speed(&self) -> Speed {
        Speed::Fast
    }
    fn configure(&mut self, _: Speed) {}
    fn lines(&self) -> (bool, bool) {
        (true, true)
    }
    fn drive(&mut self, _: bool, _: bool) {}

    fn read(&mut self, reg: Reg) -> u32 {
        match reg {
            Reg::Stat0 if self.stalled => 0,
            Reg::Stat0 if self.nack => 1 << 10,
            Reg::Stat0 => 0xc7, // SBSEND, ADDSEND, BTC, RBNE, TBE
            Reg::Data => {
                let [hi, lo] = self.raw.to_be_bytes();
                let byte = match self.register.wrapping_add(self.index as u8) {
                    0x0b => self.status,
                    0x0c | 0x03 => hi,
                    0x0d | 0x04 => lo,
                    other => other,
                };
                self.index += 1;
                self.reads += 1;
                u32::from(byte)
            }
            _ => 0,
        }
    }

    fn write(&mut self, reg: Reg, value: u32) {
        match reg {
            Reg::Data => {
                self.writes.push(value);
                if self.address_phase {
                    self.address_phase = false;
                    self.nack = self
                        .only_address
                        .is_some_and(|addr| addr != value as u8 >> 1);
                } else {
                    self.register = value as u8;
                }
                self.index = 0;
            }
            Reg::Ctl0 if value & 0x100 != 0 => {
                self.stopped = false;
                self.address_phase = true;
            }
            Reg::Ctl0 if value & 0x200 != 0 => self.stopped = true,
            Reg::Stat0 => self.nack = false,
            _ => {}
        }
    }
}

use std::string::String;

#[derive(Default)]
struct MockBoard {
    sensor: Sensor,
    now: u64,
    active: bool,
    timer_running: bool,
    sync_scans: usize,
    sync_override: Option<AdcSyncStatus>,
    timer_failure: bool,
    pin_failure: bool,
    initialized: bool,
    arm_failure: bool,
    enables: usize,
    duty: [u32; 3],
    en: bool,
    en_at: u64,
    en_rises: usize,
    low_scans: usize,
    en_error: bool,
    low_failure: Option<usize>,

    rx: Option<Result<u8, RxError>>,
    output: String,
    blocked: bool,
    complete: bool,
    led: bool,
    rebooted: bool,
    scans: usize,
    sample: [u16; 3],
    fault: Option<&'static str>,
}

impl Board for MockBoard {
    fn receive(&mut self) -> Option<Result<u8, RxError>> {
        self.rx.take()
    }

    fn try_send(&mut self, byte: u8) -> bool {
        if self.blocked {
            return false;
        }
        self.output.push(char::from(byte));
        true
    }

    fn tx_complete(&self) -> bool {
        self.complete
    }

    fn led(&self) -> bool {
        self.led
    }

    fn set_led(&mut self, on: bool) {
        self.led = on;
    }

    fn uptime_seconds(&self) -> u64 {
        42
    }

    fn read_adc(&mut self) -> Result<[u16; 3], &'static str> {
        if self.timer_running && !self.en {
            assert!(self.sync_only_ok(false));
            self.sync_scans += 1;
        }
        if self.en {
            assert!(self.now - self.en_at >= TICKS_PER_SECOND / 200);
            if !self.timer_running {
                assert!(!self.active && self.duty == [0; 3]);
                self.low_scans += 1;
            }
        }
        self.scans += 1;
        match self.fault {
            Some(reason) => Err(reason),
            None => Ok(self.sample),
        }
    }

    fn phases_low(&self, en: bool) -> bool {
        !self.active
            && !self.timer_running
            && self.en == en
            && self.duty == [0; 3]
            && (en || self.low_failure != Some(self.en_rises))
    }

    fn enable_driver(&mut self) -> Result<(), &'static str> {
        assert!(self.phases_low(false));
        self.en_rises += 1;
        self.en = true;
        self.en_at = self.now;
        if self.en_error {
            Err("ADC test GPIO mismatch")
        } else {
            Ok(())
        }
    }

    fn wait_for_en(&mut self) -> Result<(), &'static str> {
        assert!(self.phases_low(true));
        self.now += EN_SETTLE_TICKS;
        Ok(())
    }

    fn ticks(&self) -> u64 {
        self.now
    }
    fn port(&mut self) -> &mut impl Port {
        &mut self.sensor
    }
    fn pwm_init(&mut self) -> bool {
        assert!(!self.active);
        self.initialized = true;
        true
    }
    fn start_timer(&mut self, en: bool) -> bool {
        assert!(self.initialized && self.phases_low(en));
        if en {
            assert!(self.now - self.en_at >= TICKS_PER_SECOND / 200);
        }
        self.timer_running = true;
        !self.timer_failure
    }
    fn sync_only_ok(&self, en: bool) -> bool {
        self.timer_running
            && !self.active
            && self.en == en
            && self.duty == [0; 3]
            && !(self.pin_failure && self.sync_scans != 0)
    }
    fn sync_status(&self) -> Option<AdcSyncStatus> {
        Some(self.sync_override.unwrap_or(AdcSyncStatus {
            compared: true,
            started: true,
            complete: true,
            ..AdcSyncStatus::default()
        }))
    }
    fn arm(&mut self) -> bool {
        assert!(self.timer_running && self.en && !self.active);
        self.enables += 1;
        self.active = true;
        self.duty = [PERIOD / 2; 3];
        !self.arm_failure
    }
    fn write_phases(&mut self, duty: [u32; 3]) {
        assert!(self.active && duty.iter().all(|&v| v <= PERIOD));
        self.duty = duty;
    }
    fn pwm_ok(&self, duty: [u32; 3]) -> bool {
        self.en && self.timer_running && self.active && self.duty == duty
    }
    fn disable(&mut self) {
        self.en = false;
        self.active = false;
        self.timer_running = false;
        self.duty = [0; 3];
    }
    fn reboot(&mut self) {
        self.rebooted = true;
    }
}

impl MockBoard {
    fn feed(&mut self, shell: &mut Shell, bytes: &[u8]) {
        for &byte in bytes {
            self.rx = Some(Ok(byte));
            let before = self.output.len();
            shell.poll(self);
            assert!(self.rx.is_none());
            assert!(self.output.len() <= before + 1);
        }
    }

    fn drain(&mut self, shell: &mut Shell) {
        for _ in 0..2048 {
            if shell.tx.len == 0 && shell.report.is_none() {
                return;
            }
            shell.poll(self);
        }
        panic!("出力が完了しません");
    }

    fn run(&mut self, shell: &mut Shell, bytes: &[u8]) -> String {
        self.feed(shell, bytes);
        self.drain(shell);
        core::mem::take(&mut self.output)
    }
}

#[test]
fn adc_read_triggers_one_scan_per_line() {
    let mut board = MockBoard {
        sample: [0, 2048, 4095],
        ..MockBoard::default()
    };
    let mut shell = Shell::new();
    assert_eq!(board.run(&mut shell, b"adc_read"), "PSC-MCU> adc_read");
    assert_eq!(board.scans, 0);
    assert_eq!(
        board.run(&mut shell, b"\r\n"),
        "\r\nPA0=0(0.000V) PA3=2048(1.650V) PA4=4095(3.300V)\r\nPSC-MCU> "
    );
    assert_eq!(board.scans, 1);
    board.sample = [4095, 1, 0];
    assert_eq!(
        board.run(&mut shell, b"adc_read\n"),
        "adc_read\r\nPA0=4095(3.300V) PA3=1(0.001V) PA4=0(0.000V)\r\nPSC-MCU> "
    );
    assert_eq!(board.scans, 2);
}

#[test]
fn invalid_input_does_not_trigger_adc() {
    let mut board = MockBoard::default();
    let mut shell = Shell::new();
    assert!(
        board
            .run(&mut shell, b"adc_read 1\r")
            .contains("expected no arguments")
    );
    assert!(
        board
            .run(&mut shell, b"adc_stat 1\r")
            .contains("expected no arguments")
    );
    board.run(&mut shell, b"adc_");
    board.rx = Some(Err(RxError(8)));
    shell.poll(&mut board);
    assert!(board.run(&mut shell, b"read\n").contains("UART error"));
    assert!(
        board
            .run(&mut shell, b"unknown_cmd 1\n")
            .contains("unknown command")
    );
    assert_eq!(board.scans, 0);
}

#[test]
fn adc_fault_returns_prompt_without_stale_data() {
    let mut board = MockBoard::default();
    let mut shell = Shell::new();
    assert!(board.run(&mut shell, b"adc_read\r").contains("PA0="));
    for reason in [
        "ADC calibration timeout",
        "ADC conversion timeout",
        "ADC DMA error",
    ] {
        board.fault = Some(reason);
        assert_eq!(
            board.run(&mut shell, b"adc_read\r"),
            std::format!("adc_read\r\nerror: {reason}\r\nPSC-MCU> ")
        );
    }
    assert!(board.run(&mut shell, b"info\r").contains("ADC0 12-bit"));
}

#[test]
fn queued_commands_do_not_mix_responses() {
    let mut board = MockBoard {
        blocked: true,
        ..MockBoard::default()
    };
    let mut shell = Shell::new();
    board.feed(&mut shell, b"help\radc_read\radc_read\r");
    assert_eq!(board.scans, 2);
    board.blocked = false;
    board.drain(&mut shell);
    assert!(
        board
            .output
            .lines()
            .any(|line| line.starts_with("adc_read "))
    );
    assert_eq!(board.output.matches("PSC-MCU> adc_read\r\nPA0=").count(), 2);
    assert_eq!(board.scans, 2);
}

#[test]
fn reboot_waits_for_last_stop_bit() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    assert_eq!(
        board.run(&mut shell, b"reboot\r"),
        "PSC-MCU> reboot\r\nrebooting...\r\n"
    );
    shell.poll(&mut board);
    assert!(!board.rebooted);
    board.complete = true;
    shell.poll(&mut board);
    assert!(board.rebooted);
}

impl MockBoard {
    fn step(&mut self, s: &mut Shell) {
        self.now += STEP;
        for _ in 0..20 {
            s.poll(self);
        }
    }

    fn settle(&mut self, s: &mut Shell) {
        for _ in 0..20 {
            self.step(s);
        }
    }

    fn zero(&mut self, s: &mut Shell) {
        self.run(s, b"current_zero\r");
        self.settle(s);
        for _ in 0..63 * 4 {
            self.step(s);
        }
        self.drain(s);
        assert!(self.output.contains("Zero calibrated"), "{}", self.output);
        assert!(!self.active);
        self.output.clear();
    }
}

fn configured() -> (Shell, MockBoard) {
    let mut b = MockBoard {
        sample: [2048; 3],
        ..MockBoard::default()
    };
    b.sensor.status = 0x20;
    let mut s = Shell::new();
    b.run(&mut s, b"pwm_init 7\rcurrent_config 806 806 806 1000\r");
    b.zero(&mut s);
    (s, b)
}

fn running() -> (Shell, MockBoard) {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_offset 0\rfoc_current 100\r");
    b.settle(&mut s);
    assert!(b.active);
    (s, b)
}

#[test]
fn startup_requires_explicit_settings_and_calibration() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    for line in [
        "pwm_init 33",
        "current_config 0 1 2 3",
        "current_config 1 1 1 -5",
        "foc_dir 0",
        "current_pi -1 1",
        "foc_limit 11",
        "foc_offset 36000",
        "foc_align -2",
        "foc_current 0 extra",
    ] {
        assert!(
            b.run(&mut s, std::format!("{line}\n").as_bytes())
                .contains("error:"),
            "{line}"
        );
    }
    assert!(b.run(&mut s, b"foc_current 5\r").contains("pwm_init first"));
    assert!(
        b.run(&mut s, b"pwm_init\rfoc_align 5\r")
            .contains("current_config first")
    );
    assert!(
        b.run(&mut s, b"current_config 806 806 806 500\rfoc_align 5\r")
            .contains("current_zero first")
    );
    b.sample = [2048; 3];
    b.zero(&mut s);
    assert!(
        b.run(&mut s, b"foc_current 100\r")
            .contains("foc_align first")
    );
    assert!(
        b.run(&mut s, b"foc_offset 0\rfoc_current -500\r")
            .contains("below trip")
    );
    assert!(
        b.run(&mut s, b"foc_dir -1\rfoc_current 100\r")
            .contains("foc_align first")
    );
    assert_eq!(b.enables, 0);
}

#[test]
fn sensor_polarity_zero_span_and_rails() {
    let mut sensors = current::Sensors::default();
    sensors.gain = [806, -403, 806];
    sensors.trip = 1000;
    sensors.begin_zero();
    for i in 0..64 {
        assert_eq!(sensors.calibrate([2000 + i % 3, 2300, 2100]), Ok(i == 63));
    }
    assert_eq!(sensors.zero, Some([2001, 2300, 2100]));
    assert_eq!(sensors.measure([2201, 2350, 2000]), Ok([200, -100, -100]));
    sensors.begin_zero();
    sensors.calibrate([2000; 3]).unwrap();
    assert_eq!(sensors.calibrate([2033; 3]), Err(Fault::UnstableZero));
    assert!(sensors.zero.is_none());
    for raw in [0, 30, 4095] {
        sensors.begin_zero();
        for _ in 0..63 {
            sensors.calibrate([raw; 3]).unwrap();
        }
        assert_eq!(sensors.calibrate([raw; 3]), Err(Fault::SensorRange));
    }
}

#[test]
fn park_and_inverse_agree_with_three_phase_sine() {
    for deg in 0..360 {
        let angle = deg * field::TURN / 360;
        let a = f64::from(angle) * core::f64::consts::TAU / f64::from(field::TURN);
        let signal = [0, 1, 2].map(|phase| {
            let theta = a - f64::from(phase) * core::f64::consts::TAU / 3.0;
            (300.0 * theta.cos() - 500.0 * theta.sin()).round() as i32
        });
        let [d, q] = field::currents(angle, signal);
        assert!((d - 300).abs() <= 3 && (q - 500).abs() <= 3);
        let pwm = field::phases(angle, [300, 500]);
        for i in 0..3 {
            let expected = 2700.0 + f64::from(signal[i]) * 0.54;
            assert!((f64::from(pwm[i]) - expected).abs() < 2.0);
        }
    }
}

#[test]
fn pi_limits_both_axes_and_resets() {
    let mut pi = current::Controller::default();
    for _ in 0..4000 {
        assert_eq!(pi.step([0, 3000], [0, 0]), [0, 200]);
    }
    assert_eq!(pi.step([0, 0], [0, 0]), [0, 0]);
    for _ in 0..400 {
        let [d, q] = pi.step([-500, 500], [0, 0]);
        assert!(d < 0 && q >= 0 && d.abs() + q.abs() <= 200);
    }
    assert_ne!(pi.step([0, 0], [0, 0]), [0, 0]);
    pi.reset();
    assert_eq!(pi.step([0, 0], [0, 0]), [0, 0]);
}

#[test]
fn current_feedback_tracks_positive_and_negative_on_locked_rotor() {
    // 静止した三相 RL 負荷の簡易モデル。各相 1 bp あたり定常 10 mA。
    for raw in [0, 1024, 3980] {
        let (mut s, mut b) = configured();
        b.sensor.raw = raw;
        b.run(&mut s, b"foc_offset 0\r");
        let mut ma = [0.0; 3];
        for target in [200, -200] {
            b.run(&mut s, std::format!("foc_current {target}\r").as_bytes());
            if target > 0 {
                b.settle(&mut s);
            }
            for _ in 0..3500 {
                let avg = f64::from(b.duty.iter().sum::<u32>()) / 3.0;
                for (x, compare) in ma.iter_mut().zip(b.duty) {
                    let steady = (f64::from(compare) - avg) * 100000.0 / f64::from(PERIOD);
                    *x += (steady - *x) * 0.1;
                }
                b.sample = ma.map(|x| (2048.0 + x).round() as u16);
                b.step(&mut s);
                assert!(b.active, "{}", b.output);
            }
            let [d, q] = field::currents(
                i32::from(raw) * 48 * 7 % field::TURN,
                b.sample.map(|v| i32::from(v) - 2048),
            );
            assert!(
                d.abs() < 15 && (q - target).abs() < 20,
                "raw={raw} d={d} q={q}"
            );
        }
        b.run(&mut s, b"foc_current 0\r");
        assert!(!b.active);
    }
}

#[test]
fn idle_adc_read_uses_fresh_sample_and_signed_calibration_without_updating_stats() {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: [2018, 2019, 2021],
        ..MockBoard::default()
    };
    b.run(&mut s, b"pwm_init\rcurrent_config 150 -150 300 200\r");
    b.zero(&mut s);
    let scans = b.scans;
    b.sample = [2028, 2014, 2016];
    let reply = b.run(&mut s, b"adc_read\r");
    assert!(reply.contains("PA0=2028(1.634V) PA3=2014(1.623V) PA4=2016(1.625V)"));
    assert!(
        reply.contains("delta=[+10, -5, -5] UVW_mA=[54, 27, -13]"),
        "{reply}"
    );
    assert!(!reply.contains("count="));
    b.sample = [0, 2019, 4095];
    let rail = b.run(&mut s, b"adc_read\r");
    assert!(rail.contains("delta=[-2018, +0, +2074] UVW_mA=N/A (AdcRail)"));
    assert_eq!(
        b.run(&mut s, b"adc_stat\r"),
        "adc_stat\r\ncount=0\r\nPSC-MCU> "
    );
    assert_eq!(b.scans, scans + 2);
    assert!(b.phases_low(false));
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("zero=Some([2018, 2019, 2021])")
    );
}

#[test]
fn adc_during_control_uses_last_sample_and_stop_never_waits_for_tx() {
    let (mut s, mut b) = running();
    b.sample = [2048, 2148, 1948];
    b.step(&mut s);
    let scans = b.scans;
    b.sample = [2048; 3];
    let reply = b.run(&mut s, b"adc_read\r");
    assert!(reply.contains("PA3=2148"));
    assert!(reply.contains("delta=[+0, +100, -100] UVW_mA=[0, 100, -100]"));
    assert!(!reply.contains("count="));
    assert!(
        b.run(&mut s, b"adc_stat\r")
            .contains("max=[2048, 2148, 2048]")
    );
    assert_eq!(scans, b.scans);
    assert!(b.run(&mut s, b"current_zero\r").contains("foc_stop first"));
    b.blocked = true;
    b.feed(&mut s, b"adc_stat\rfoc_info\rfoc_stop\r");
    assert!(!b.active);
    b.feed(&mut s, b"foc_current -10\r\x03");
    b.step(&mut s);
    assert!(!b.active);
    assert_eq!(b.enables, 1);
    b.blocked = false;
    assert!(b.run(&mut s, b"adc_read\r").contains("PA3=2048"));
}

#[test]
fn failures_before_arm_and_during_control_disable_outputs() {
    for (raw, reason) in [
        ([4095; 3], "AdcRail"),
        ([3048, 1548, 1548], "Overcurrent"),
        ([2200; 3], "PhaseSum"),
    ] {
        let (mut s, mut b) = running();
        b.sample = raw;
        b.step(&mut s);
        assert!(!b.active);
        assert!(b.run(&mut s, b"foc_info\r").contains(reason));
        assert!(
            b.run(&mut s, b"foc_current 10\r")
                .contains("current_zero first")
        );
    }
    for (status, raw) in [(0, 2048), (0x28, 2048), (0x20, 2198)] {
        let (mut s, mut b) = configured();
        b.sensor.status = status;
        b.sample = [raw, 2048, 2048];
        b.run(&mut s, b"foc_align 100\r");
        b.settle(&mut s);
        assert!(b.phases_low(false));
        assert_eq!(b.enables, 0);
    }
    for reason in [
        "ADC DMA error",
        "Pwm",
        "Magnet",
        "I2c",
        "Deadline",
        "UART",
        "Tracking",
    ] {
        let (mut s, mut b) = running();
        match reason {
            "ADC DMA error" => b.fault = Some("ADC DMA error"),
            "Pwm" => {
                b.run(&mut s, b"foc_stop\r");
                b.arm_failure = true;
                b.run(&mut s, b"foc_current 10\r");
                b.settle(&mut s);
            }
            "Magnet" => b.sensor.status = 0,
            "I2c" => b.sensor.nack = true,
            "Deadline" => b.now += STEP,
            "UART" => b.rx = Some(Err(RxError(8))),
            _ => {
                for _ in 0..1000 {
                    b.step(&mut s);
                }
            }
        }
        for _ in 0..5 {
            b.step(&mut s);
        }
        assert!(!b.active, "{reason}");
        assert!(b.run(&mut s, b"foc_info\r").contains(reason), "{reason}");
    }
}

#[test]
fn alignment_requires_current_and_correct_encoder_travel() {
    for (direction, motion, success) in [
        (1, 585, true),
        (-1, -585, true),
        (1, -585, false),
        (1, 0, false),
        (1, 512, false),
    ] {
        let (mut s, mut b) = configured();
        b.sensor.raw = 3900;
        if direction < 0 {
            b.run(&mut s, b"foc_dir -1\r");
        }
        b.run(&mut s, b"foc_align 200\r");
        b.settle(&mut s);
        assert!(b.active);
        for tick in 1..=10008 {
            let progress = (tick - 4000_i32).clamp(0, 4000);
            let angle = core::f64::consts::TAU * f64::from(progress) / 4000.0;
            let amplitude = 200.0 * f64::from(tick.min(4000)) / 4000.0;
            b.sample = [0, 1, 2].map(|phase| {
                let theta = angle - core::f64::consts::TAU * f64::from(phase) / 3.0;
                (2048.0 + amplitude * theta.cos()).round() as u16
            });
            b.sensor.raw = (3900 + motion * progress / 4000).rem_euclid(4096) as u16;
            b.step(&mut s);
        }
        assert!(!b.active && !b.timer_running);
        let info = b.run(&mut s, b"foc_info\r");
        assert_eq!(info.contains("offset_cdeg=Some("), success, "{info}");
        if success {
            let expected =
                field::cdeg((direction * i32::from(b.sensor.raw) * 48 * 7).rem_euclid(field::TURN));
            assert!(info.contains(&std::format!("offset_cdeg=Some({expected})")));
            b.sample = [2048; 3];
            b.run(&mut s, b"foc_current 25\r");
            b.settle(&mut s);
            assert!(b.active);
        } else {
            assert!(info.contains("Some(Alignment)"), "{info}");
        }
    }
}

#[test]
fn preflight_and_stalled_encoder_never_leave_outputs_on() {
    let (mut s, mut b) = configured();
    b.fault = Some("ADC conversion timeout");
    b.run(&mut s, b"foc_align 100\r");
    b.settle(&mut s);
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("ADC conversion timeout")
    );
    assert!(b.phases_low(false));
    assert_eq!(b.enables, 0);
    assert!(!b.timer_running);
    let (mut s, mut b) = running();
    b.sensor.stalled = true;
    for _ in 0..8 {
        b.step(&mut s);
    }
    assert!(!b.active);
    assert!(b.run(&mut s, b"foc_info\r").contains("Deadline"));
}

#[test]
fn overflow_and_reboot_stop_motor_even_with_uart_blocked() {
    for input in [b"help\rhelp\rhelp\r".as_slice(), b"reboot\r"] {
        let (mut s, mut b) = running();
        b.blocked = true;
        b.feed(&mut s, input);
        assert!(!b.active && !b.timer_running && !b.rebooted);
    }
}

#[test]
fn invalid_current_or_stop_command_never_keeps_old_target() {
    for command in [
        "foc_current 1000",
        "foc_current -10001",
        "foc_current 99999999999999",
        "foc_current -",
        "foc_current 1 2 3 4 5 6 7 8 9",
        "foc_stop extra",
    ] {
        let (mut s, mut b) = running();
        let reply = b.run(&mut s, std::format!("{command}\r").as_bytes());
        assert!(reply.contains("outputs disabled"), "{reply}");
        b.step(&mut s);
        assert!(!b.active && !b.timer_running);
    }
}

#[test]
fn overcurrent_report_contains_the_tripping_sample() {
    let (mut s, mut b) = running();
    b.sample = [3048, 1548, 1548];
    b.step(&mut s);
    let reply = b.run(&mut s, b"foc_info\r");
    assert!(reply.contains("fault=Some(Overcurrent)"));
    assert!(reply.contains("UVW_mA=Some([1000, -500, -500])"));
}

#[test]
fn adc_en_test_pulses_only_en_for_one_scan_even_with_tx_blocked() {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: [0, 2048, 4095],
        blocked: true,
        ..MockBoard::default()
    };
    b.feed(&mut s, b"adc_en_test\r\n");
    assert!(b.phases_low(false));
    assert_eq!((b.en_rises, b.low_scans, b.scans, b.enables), (1, 1, 1, 0));
    b.blocked = false;
    assert_eq!(
        b.run(&mut s, b""),
        "PSC-MCU> adc_en_test\r\nCS1=0(0.000V) CS2=2048(1.650V) CS3=4095(3.300V)\r\nPSC-MCU> "
    );
    assert!(b.run(&mut s, b"adc_read\r").contains("PA0=0"));
    assert_eq!((b.en_rises, b.low_scans, b.scans), (1, 1, 2));
}

#[test]
fn adc_en_test_errors_always_clear_en_and_suppress_samples() {
    for fault in [
        "ADC conversion timeout",
        "ADC DMA error",
        "ADC test GPIO mismatch",
    ] {
        let mut s = Shell::new();
        let mut b = MockBoard {
            en_error: fault == "ADC test GPIO mismatch",
            fault: Some(fault),
            ..MockBoard::default()
        };
        let reply = b.run(&mut s, b"adc_en_test\r");
        assert!(b.phases_low(false));
        assert_eq!(b.en_rises, 1);
        assert_eq!(b.low_scans, usize::from(!b.en_error));
        assert!(reply.contains(fault) && !reply.contains("CS1="));
    }
    for stage in [0, 1] {
        let mut s = Shell::new();
        let mut b = MockBoard {
            low_failure: Some(stage),
            ..MockBoard::default()
        };
        let reply = b.run(&mut s, b"adc_en_test\r");
        assert!(reply.contains("PWM or EN not low") && !reply.contains("CS1="));
        assert!(!b.en && !b.active && !b.timer_running);
        assert_eq!(b.en_rises, stage);
    }
}

#[test]
fn adc_en_test_rejects_arguments_and_busy_modes() {
    let (mut s, mut b) = configured();
    assert!(
        b.run(&mut s, b"adc_en_test 1\r")
            .contains("expected no arguments")
    );
    assert!(
        b.run(&mut s, b"current_zero\radc_en_test\r")
            .contains("foc_stop first")
    );
    assert_eq!(b.en_rises, 2);
    assert!(b.phases_low(true));
    for cmd in [
        b"foc_align 50\r".as_slice(),
        b"foc_offset 0\rfoc_current 50\r",
    ] {
        let (mut s, mut b) = configured();
        b.run(&mut s, cmd);
        b.settle(&mut s);
        let scans = b.scans;
        assert!(b.run(&mut s, b"adc_en_test\r").contains("foc_stop first"));
        assert!(b.active && b.timer_running);
        assert_eq!((b.en_rises, b.scans), (2, scans));
        b.run(&mut s, b"foc_stop\radc_en_test\r");
        assert!(b.phases_low(false));
        assert_eq!(b.low_scans, 65);
    }
}

#[test]
fn zero_uses_only_the_64_settled_samples_with_en_high() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    b.run(
        &mut s,
        b"pwm_init\rcurrent_config 806 806 806 1000\rcurrent_zero\r",
    );
    assert!(b.phases_low(true));
    b.now += TICKS_PER_SECOND / 200 - 1;
    assert!(b.run(&mut s, b"adc_read\r").contains("no current sample"));
    assert_eq!(b.scans, 0);
    b.now += 1;
    b.sample = [2100, 2200, 2300];
    for i in 1..=64 {
        assert!(b.phases_low(true));
        s.poll(&mut b);
        assert_eq!((b.scans, b.low_scans), (i, i));
        if i < 64 {
            b.now += TICKS_PER_SECOND / 1000 - 1;
            s.poll(&mut b);
            assert_eq!(b.scans, i);
            b.now += 1;
        }
    }
    assert!(b.phases_low(false));
    assert_eq!((b.en_rises, b.enables), (1, 0));
    let reply = b.run(&mut s, b"foc_info\r");
    assert!(reply.contains("Zero calibrated"));
    assert!(reply.contains("zero=Some([2100, 2200, 2300])"));
}

#[test]
fn each_drive_start_waits_five_ms_and_refreshes_the_encoder_before_pwm() {
    for cmd in [
        b"foc_align 100\r".as_slice(),
        b"foc_offset 0\rfoc_current 100\r",
    ] {
        let (mut s, mut b) = configured();
        b.sample = [0; 3]; // 整定前の無効なセンサー出力を制御に使わない。
        let scans = b.scans;
        b.run(&mut s, cmd);
        assert!(b.phases_low(true));
        let reads = b.sensor.reads;
        b.now += TICKS_PER_SECOND / 200 - 1;
        s.poll(&mut b);
        assert!(b.phases_low(true));
        assert_eq!(b.scans, scans);
        b.sample = [2048; 3];
        b.sensor.raw = 123;
        b.now += 1;
        for _ in 0..20 {
            s.poll(&mut b);
        }
        assert!(b.en && b.active && b.timer_running);
        assert_eq!((b.en_rises, b.enables), (2, 1));
        assert_eq!(b.sensor.reads, reads + 3);
        assert!(b.run(&mut s, b"foc_info\r").contains("raw=123 "));
        if cmd.starts_with(b"foc_offset") {
            b.run(&mut s, b"foc_current -50\r");
            assert_eq!(b.en_rises, 2);
            assert!(b.active);
        }
    }
}

#[test]
fn cancelling_or_faulting_during_settle_never_starts_pwm() {
    for cmd in [
        b"current_zero\r".as_slice(),
        b"foc_align 50\r",
        b"foc_offset 0\rfoc_current 50\r",
    ] {
        for stop in [
            b"foc_stop\r".as_slice(),
            b"\x03",
            b"foc_current 0\r",
            b"reboot\r",
        ] {
            let (mut s, mut b) = configured();
            b.run(&mut s, cmd);
            assert!(b.phases_low(true));
            b.now += STEP;
            b.blocked = true;
            b.feed(&mut s, stop);
            assert!(b.phases_low(false));
            b.settle(&mut s);
            assert!(b.phases_low(false));
            assert_eq!(b.enables, 0);
        }
        let (mut s, mut b) = configured();
        b.run(&mut s, cmd);
        b.en = false;
        assert!(b.run(&mut s, b"foc_info\r").contains("fault=Some(Pwm)"));
        assert!(b.phases_low(false));
    }
}

#[test]
fn zero_sample_errors_and_stop_discard_partial_offsets() {
    for error in ["unstable", "ADC", "stop", "late"] {
        let (mut s, mut b) = configured();
        b.run(&mut s, b"current_zero\r");
        b.settle(&mut s);
        assert!(b.phases_low(true));
        match error {
            "unstable" => b.sample[0] += 33,
            "ADC" => b.fault = Some("ADC DMA error"),
            "stop" => b.feed(&mut s, b"\x03"),
            _ => b.now += TICKS_PER_SECOND / 1000,
        }
        b.now += TICKS_PER_SECOND / 1000;
        s.poll(&mut b);
        assert!(b.phases_low(false));
        assert!(b.run(&mut s, b"foc_info\r").contains("zero=None"));
    }
}

#[test]
fn lost_magnet_during_settle_disables_en_before_pwm() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_align 100\r");
    assert!(b.phases_low(true));
    b.sensor.status = 0;
    b.settle(&mut s);
    assert!(b.phases_low(false));
    assert_eq!(b.enables, 0);
    assert!(b.run(&mut s, b"foc_info\r").contains("fault=Some(Magnet)"));
}

#[test]
fn foc_info_after_zero_matches_the_reported_sensor_setup() {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: [2018, 2019, 2021],
        ..MockBoard::default()
    };
    b.run(&mut s, b"pwm_init 7\r\ncurrent_config 150 150 150 200\r\n");
    b.zero(&mut s);
    let expected = concat!(
        "foc_info\r\n",
        "FOC Idle enabled=false stage=Off pairs=7 direction=1 raw=0 status=0x00 offset_cdeg=None fault=None\r\n",
        "mV_per_A=[150, 150, 150] trip_mA=200 zero=Some([2018, 2019, 2021]) adc=Some([2018, 2019, 2021]) UVW_mA=None\r\n",
        "target_mA=0 ref_dq_mA=[0, 0] dq_mA=[0, 0] Udq_bp=[0, 0] compare_UVW=[0, 0, 0]\r\n",
        "kp=200 ki=2000 limit_bp=200 current_Hz=4000 encoder_Hz=1000 max_cycle_us=0\r\n",
        "PSC-MCU> "
    );
    // リング末尾をまたぐ場合も改行・表示・次の入力エコーが混ざらない。
    for _ in 0..16 {
        assert_eq!(b.run(&mut s, b"foc_info\r\nfoc_info\n"), expected.repeat(2));
    }
    assert!(b.phases_low(false));
}

#[test]
fn idle_uart_errors_discard_the_entire_line_and_keep_calibration() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_offset 1234\r");
    for flags in [1, 2, 4, 8] {
        b.feed(&mut s, b"foc_");
        b.rx = Some(Err(RxError(flags)));
        s.poll(&mut b);
        let reply = b.run(&mut s, b"current 100\r\n");
        assert!(reply.contains("UART error") && reply.contains("input discarded"));
    }
    b.run(&mut s, b"\x1b[Afoc_current 100\r");
    b.run(&mut s, &[b' '; LINE_LEN + 1]);
    b.run(&mut s, b"foc_current 100\n");
    assert_eq!(b.en_rises, 1);
    assert!(b.phases_low(false));
    let r = b.run(&mut s, b"info\rfoc_info\r");
    assert!(
        r.contains(
            "rx_errors=4 last_flags=0x08 invalid_bytes=1 last_byte=0x1B long_lines=1 tx_overflows=0"
        ),
        "{r}"
    );
    assert!(r.contains("offset_cdeg=Some(1234) fault=None"));
    assert!(r.contains("zero=Some([2048, 2048, 2048])"));
}

#[test]
fn idle_uart_stop_requires_verified_low_outputs_to_keep_calibration() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_offset 1234\r");
    b.blocked = true;
    b.feed(&mut s, b"help\rhelp\rhelp\r");
    b.blocked = false;
    let reply = b.run(&mut s, b"\rinfo\rfoc_info\r");
    assert!(reply.contains("tx_overflows=1"));
    assert!(reply.contains("offset_cdeg=Some(1234) fault=None"));
    assert!(reply.contains("zero=Some([2048, 2048, 2048])"));

    // ソフト上は Idle でも、端子の読み返しが一致しなければ再校正が必要。
    b.low_failure = Some(b.en_rises);
    b.rx = Some(Err(RxError(8)));
    s.poll(&mut b);
    let reply = b.run(&mut s, b"\rfoc_info\r");
    assert!(reply.contains("offset_cdeg=None fault=Some(Uart)"));
    assert!(reply.contains("zero=None"));
    assert!(!b.en && !b.active);
}

#[test]
fn uart_shutdown_still_invalidates_calibration_from_start_until_stop() {
    for stage in ["zero", "probe", "settling", "align", "current"] {
        for error in ["Rx", "invalid", "long", "overflow"] {
            let (mut s, mut b) = configured();
            b.run(&mut s, b"foc_offset 0\r");
            match stage {
                "zero" => {
                    b.run(&mut s, b"current_zero\r");
                }
                "probe" => {
                    b.sensor.stalled = true;
                    b.run(&mut s, b"foc_current 10\r");
                }
                "settling" => {
                    b.run(&mut s, b"foc_align 50\r");
                }
                "align" => {
                    b.run(&mut s, b"foc_align 50\r");
                    b.settle(&mut s);
                }
                _ => {
                    b.run(&mut s, b"foc_current 10\r");
                    b.settle(&mut s);
                }
            }
            assert_eq!(b.en, stage != "probe");
            assert_eq!(b.active, matches!(stage, "align" | "current"));
            b.blocked = true;
            match error {
                "Rx" => {
                    b.rx = Some(Err(RxError(8)));
                    s.poll(&mut b);
                }
                "invalid" => b.feed(&mut s, b"\xff"),
                "long" => b.feed(&mut s, &[b'a'; LINE_LEN + 1]),
                _ => b.feed(&mut s, b"help\rhelp\rhelp\r"),
            }
            assert!(b.phases_low(false), "{stage} {error}");
            b.blocked = false;
            let response = b.run(&mut s, b"\rfoc_info\r");
            assert!(
                response.contains("offset_cdeg=None fault=Some(Uart)"),
                "{stage} {error}: {response}"
            );
            assert!(response.contains("zero=None"));
        }
    }
}

#[test]
fn idle_uart_fault_does_not_hide_motor_fault_or_overflow() {
    let (mut s, mut b) = running();
    b.sample = [3048, 1548, 1548];
    b.step(&mut s);
    b.blocked = true;
    b.feed(&mut s, b"help\rhelp\rhelp\r");
    b.blocked = false;
    let output = b.run(&mut s, b"\rinfo\rfoc_info\r");
    assert!(output.contains("tx_overflows=1"));
    assert!(output.contains("fault=Some(Overcurrent)"));
    assert!(b.phases_low(false));
}

#[test]
fn report_keeps_one_snapshot_and_ctrl_c_stops_immediately() {
    let (mut s, mut b) = running();
    b.feed(&mut s, b"foc_info\r");
    assert!(s.report.is_some());
    b.sample = [2048, 2148, 1948];
    b.step(&mut s);
    let reply = b.run(&mut s, b"");
    assert!(reply.contains("enabled=true stage=Pwm"));
    assert!(reply.contains("status=0x20"));
    assert!(reply.contains("adc=Some([2048, 2048, 2048])"));
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("adc=Some([2048, 2148, 1948])")
    );
    b.blocked = true;
    b.feed(&mut s, b"foc_info\r\x03");
    assert!(b.phases_low(false) && s.report.is_none());
    b.blocked = false;
    assert_eq!(
        b.run(&mut s, b""),
        "^C\r\nMotor outputs disabled\r\nPSC-MCU> "
    );
}

#[test]
fn current_test_requires_idle_pwm_config_and_zero() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    assert!(b.run(&mut s, b"help\r").contains("current_test"));
    assert!(b.run(&mut s, b"current_test\r").contains("pwm_init first"));
    b.run(&mut s, b"pwm_init 7\r");
    assert!(
        b.run(&mut s, b"current_test\r")
            .contains("current_config first")
    );
    b.run(&mut s, b"current_config 150 150 150 200\r");
    assert!(
        b.run(&mut s, b"current_test\r")
            .contains("current_zero first")
    );
    assert_eq!(b.en_rises, 0);
    b.sample = [2018, 2019, 2021];
    b.zero(&mut s);
    assert!(b.run(&mut s, b"current_test 10.1\r").contains("error:"));
    assert_eq!(b.en_rises, 1);
    let (mut s, mut b) = running();
    let duty = b.duty;
    assert!(b.run(&mut s, b"current_test\r").contains("foc_stop first"));
    assert!(b.active && b.duty == duty);
}

#[test]
fn current_test_reports_all_sensor_permutations_and_polarities() {
    let zero = [2018, 2019, 2021];
    for order in [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ] {
        for reversed in 0..8 {
            let mut s = Shell::new();
            let mut b = MockBoard {
                sample: zero,
                ..MockBoard::default()
            };
            b.run(&mut s, b"pwm_init 7\rcurrent_config 150 150 150 200\r");
            b.zero(&mut s);
            let scans = b.scans;
            b.run(&mut s, b"current_test\r\n");
            let mut expected = String::from("Estimated");
            for (p, name) in ["U", "V", "W"].into_iter().enumerate() {
                if p != 0 {
                    b.sample = zero;
                    b.now += TICKS_PER_SECOND / 20 - 1;
                    s.poll(&mut b);
                    assert!(b.phases_low(false));
                    b.now += 1;
                    s.poll(&mut b);
                }
                assert!(b.phases_low(true));
                b.settle(&mut s);
                let mut duty = [2700; 3];
                duty[p] = 2727;
                assert!(b.pwm_ok(duty));
                let ch = order[p];
                let sign = if reversed & (1 << ch) == 0 { "+" } else { "-" };
                expected.push_str(&std::format!(" {name}=CS{}({sign})", ch + 1));
                for (i, z) in zero.into_iter().enumerate() {
                    let delta = if i == ch { 20 } else { -10 };
                    let signed = if reversed & (1 << i) == 0 {
                        delta
                    } else {
                        -delta
                    };
                    b.sample[i] = (i32::from(z) + signed) as u16;
                }
                for _ in 0..7 {
                    b.step(&mut s);
                    assert!(b.pwm_ok(duty));
                }
                b.step(&mut s);
                assert!(b.phases_low(false));
            }
            assert_eq!(b.enables, 3);
            assert_eq!(b.scans - scans, 3 * (1 + 8));
            assert_eq!(b.sensor.reads, 0);
            let reply = b.run(&mut s, b"foc_info\r");
            assert!(reply.contains(&expected), "{reply}");
            assert!(reply.contains("CS1/CS2/CS3 zero=[2018, 2019, 2021]"));
            if order == [0, 1, 2] && reversed == 0 {
                assert!(reply.contains("Current test OK, outputs disabled"));
                assert!(reply.contains("U raw=[2038, 2009, 2011] delta=[+20, -10, -10]"));
                assert!(reply.contains("V raw=[2008, 2039, 2011] delta=[-10, +20, -10]"));
                assert!(reply.contains("W raw=[2008, 2009, 2041] delta=[-10, -10, +20]"));
                assert!(reply.contains("U count=8 min=[2038, 2009, 2011] max=[2038, 2009, 2011] avg=[2038.000, 2009.000, 2011.000]"));
                assert!(reply.contains("V count=8 min=[2008, 2039, 2011] max=[2008, 2039, 2011] avg=[2008.000, 2039.000, 2011.000]"));
                assert!(reply.contains("W count=8 min=[2008, 2009, 2041] max=[2008, 2009, 2041] avg=[2008.000, 2009.000, 2041.000]"));
                assert!(reply.contains("fault=None") && reply.contains("zero=Some("));
            } else {
                assert!(reply.contains("fault=Some(TestWiring)") && reply.contains("zero=None"));
            }
        }
    }
}

#[test]
fn current_test_weak_last_sample_preserves_all_eight_scans() {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: [2019, 2019, 2020],
        ..MockBoard::default()
    };
    b.run(&mut s, b"pwm_init 7\rcurrent_config 150 150 150 200\r");
    b.zero(&mut s);
    b.run(&mut s, b"current_test\r");
    let before = b.scans;
    b.settle(&mut s);
    assert_eq!(b.scans, before + 1); // 通電前の確認用 ADC は集計対象外。
    let start = b.now;
    b.blocked = true;
    for (i, sample) in [
        [2039, 2009, 2010],
        [2031, 2013, 2014],
        [2027, 2015, 2016],
        [2025, 2016, 2017],
        [2023, 2017, 2018],
        [2021, 2018, 2019],
        [2019, 2020, 2021],
        [2018, 2019, 2018],
    ]
    .into_iter()
    .enumerate()
    {
        b.sample = sample;
        b.now = start + (i as u64 + 1) * STEP - 1;
        s.poll(&mut b);
        assert_eq!(b.scans, before + 1 + i);
        assert!(b.pwm_ok([2727, 2700, 2700]));
        b.now += 1;
        s.poll(&mut b);
        assert_eq!(b.scans, before + 2 + i);
    }
    assert_eq!(b.now - start, TICKS_PER_SECOND * 2 / 1000);
    assert!(b.phases_low(false));
    b.blocked = false;
    let reply = b.run(&mut s, b"");
    assert!(reply.contains("error: TestSignal, outputs disabled"));
    assert!(reply.contains("U raw=[2018, 2019, 2018] delta=[-1, +0, -2]"));
    assert!(reply.contains("U count=8 min=[2018, 2009, 2010] max=[2039, 2020, 2021] avg=[2025.375, 2015.875, 2016.625]"), "{reply}");
    assert!(!reply.contains("V count=") && !reply.contains("W count="));
    assert_eq!(b.enables, 1);
}

#[test]
fn current_test_statistics_exclude_failed_scans_and_include_tripping_sample() {
    for adc_error in [true, false] {
        let (mut s, mut b) = configured();
        b.run(&mut s, b"current_test\r");
        b.settle(&mut s);
        for sample in [[2050, 2047, 2047], [2052, 2046, 2046]] {
            b.sample = sample;
            b.step(&mut s);
        }
        if adc_error {
            b.fault = Some("ADC conversion timeout");
        }
        b.sample = [3048, 1548, 1548];
        b.step(&mut s);
        assert!(b.phases_low(false));
        let r = b.run(&mut s, b"");
        if adc_error {
            assert!(r.contains("ADC conversion timeout"));
            assert!(r.contains("U raw=[2052, 2046, 2046]"));
            assert!(r.contains("U count=2 min=[2050, 2046, 2046] max=[2052, 2047, 2047] avg=[2051.000, 2046.500, 2046.500]"), "{r}");
        } else {
            assert!(r.contains("Overcurrent"));
            assert!(r.contains("U raw=[3048, 1548, 1548]"));
            assert!(r.contains("U count=3 min=[2050, 1548, 1548] max=[3048, 2047, 2047] avg=[2383.333, 1880.333, 1880.333]"), "{r}");
        }
    }
}

#[test]
fn current_test_corrects_for_configured_sensitivity_and_sign() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"current_config -403 806 -1612 500\r");
    b.zero(&mut s);
    b.run(&mut s, b"current_test\r");
    for sample in [[1998, 1998, 2148], [2073, 2148, 2148], [2073, 1998, 1848]] {
        b.settle(&mut s);
        b.sample = sample;
        for _ in 0..8 {
            b.step(&mut s);
        }
        assert!(b.phases_low(false));
        b.sample = [2048; 3];
        b.now += TICKS_PER_SECOND / 20;
        s.poll(&mut b);
    }
    let reply = b.run(&mut s, b"");
    assert!(
        reply.contains("Estimated U=CS1(-) V=CS2(+) W=CS3(-)"),
        "{reply}"
    );
    assert!(reply.contains("Current test OK"));
}

#[test]
fn current_test_cuts_power_on_fault_even_if_uart_is_blocked() {
    for fault in [
        "Adc",
        "AdcRail",
        "Overcurrent",
        "PhaseSum",
        "Pwm",
        "Deadline",
        "Uart",
        "TestSignal",
        "ZeroDrift",
    ] {
        let (mut s, mut b) = configured();
        b.run(&mut s, b"current_test\r");
        b.blocked = true;
        if fault == "ZeroDrift" {
            b.sample = [2248, 1948, 1948];
            b.settle(&mut s);
            assert_eq!(b.enables, 0);
        } else {
            b.settle(&mut s);
            assert!(b.active);
            match fault {
                "Adc" => b.fault = Some("ADC DMA error"),
                "AdcRail" => b.sample[0] = 4095,
                "Overcurrent" => b.sample = [3048, 1548, 1548],
                "PhaseSum" => b.sample[1] += 500,
                "Pwm" => b.duty[0] += 1,
                "Deadline" => b.now += STEP,
                "Uart" => b.rx = Some(Err(RxError(8))),
                "TestSignal" => {
                    for _ in 0..7 {
                        b.step(&mut s);
                    }
                }
                _ => unreachable!(),
            }
            b.step(&mut s);
        }
        assert!(b.phases_low(false), "{fault}");
        b.now += TICKS_PER_SECOND;
        b.blocked = false;
        let reply = b.run(&mut s, b"\rfoc_info\r");
        assert!(
            reply.contains(&std::format!("fault=Some({fault}")),
            "{reply}"
        );
        assert!(reply.contains("zero=None") && !reply.contains("Estimated"));
        if fault == "Overcurrent" {
            assert!(reply.contains("U raw=[3048, 1548, 1548] delta=[+1000, -500, -500]"));
        }
        if fault == "Adc" {
            assert!(reply.contains("U count=0") && !reply.contains("U raw="));
            assert!(!reply.contains("avg="));
        }
        assert_eq!(b.en_rises, 2);
    }
}

#[test]
fn current_test_stop_cancels_remaining_pulses() {
    for stage in ["settle", "pwm", "rest"] {
        for cmd in [
            b"\x03".as_slice(),
            b"foc_stop\r",
            b"foc_current 0\r",
            b"reboot\r",
        ] {
            let (mut s, mut b) = configured();
            b.run(&mut s, b"current_test\r");
            if stage != "settle" {
                b.settle(&mut s);
            }
            if stage == "rest" {
                b.sample = [2148, 1998, 1998];
                for _ in 0..8 {
                    b.step(&mut s);
                }
                assert!(b.phases_low(false));
            }
            assert!(s.motor.testing());
            b.blocked = true;
            b.feed(&mut s, cmd);
            assert!(!s.motor.testing() && b.phases_low(false));
            b.now += TICKS_PER_SECOND;
            s.poll(&mut b);
            assert_eq!(b.en_rises, 2);
        }
    }
}

#[test]
fn current_test_stalled_clock_cannot_hold_fixed_voltage() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"current_test\r");
    b.settle(&mut s);
    assert!(b.active);
    for _ in 0..4096 {
        s.poll(&mut b);
    }
    assert!(b.phases_low(false));
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("fault=Some(Deadline)")
    );
}

#[test]
fn current_test_rejects_ambiguous_or_inconsistent_signals_before_next_phase() {
    for second in [[2148, 1998, 1998], [1998, 2148, 2098], [1973, 2123, 2048]] {
        let (mut s, mut b) = configured();
        b.run(&mut s, b"current_test\r");
        for sample in [[2148, 1998, 1998], second] {
            b.settle(&mut s);
            assert!(b.active);
            b.sample = sample;
            for _ in 0..8 {
                b.step(&mut s);
            }
            assert!(b.phases_low(false));
            b.sample = [2048; 3];
            b.now += TICKS_PER_SECOND / 20;
            s.poll(&mut b);
        }
        assert!(b.phases_low(false));
        assert_eq!(b.enables, 2);
        let r = b.run(&mut s, b"foc_info\r");
        assert!(r.contains("fault=Some(TestSignal)") && !r.contains("Estimated"));
        assert!(r.contains("U raw=") && r.contains("V raw=") && !r.contains("W raw="));
    }
}

#[test]
fn adc_sync_test_runs_one_scan_with_all_outputs_low() {
    let mut s = Shell::new();
    let mut b = MockBoard {
        blocked: true,
        sample: [0, 2048, 4095],
        ..MockBoard::default()
    };
    b.feed(&mut s, b"adc_sync_test\r\n");
    assert_eq!((b.en_rises, b.enables, b.scans, b.sync_scans), (0, 0, 1, 1));
    assert!(b.phases_low(false));
    b.blocked = false;
    assert_eq!(
        b.run(&mut s, b""),
        concat!(
            "PSC-MCU> adc_sync_test\r\n",
            "TIMER3 CH3IF=1 ADC0 STRC=1 DMA0 CH0 FTF=1 ERR=0 remaining=0\r\n",
            "ADC sync OK, outputs disabled\r\n",
            "CS1=0(0.000V) CS2=2048(1.650V) CS3=4095(3.300V)\r\nPSC-MCU> "
        )
    );
    b.sample = [11, 12, 13];
    let reply = b.run(&mut s, b"adc_read\radc_sync_test\radc_read\r");
    assert_eq!(reply.matches("PA0=11").count(), 2);
    assert!(reply.contains("CS1=11"));
    assert_eq!((b.en_rises, b.enables, b.scans, b.sync_scans), (0, 0, 4, 2));
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"current_test\r").contains("pwm_init first"));
}

#[test]
fn adc_sync_test_rejects_bad_arguments_and_busy_states() {
    let (mut s, mut b) = configured();
    assert!(
        b.run(&mut s, b"adc_sync_test 1\r")
            .contains("expected no arguments")
    );
    b.run(&mut s, b"foc_offset 1234\r");
    let reply = b.run(&mut s, b"adc_sync_test\rfoc_info\r");
    assert!(reply.contains("offset_cdeg=Some(1234) fault=None"));
    assert!(reply.contains("zero=Some([2048, 2048, 2048])"));
    b.run(&mut s, b"current_test\r");
    assert!(b.run(&mut s, b"adc_sync_test\r").contains("foc_stop first"));
    assert!(b.phases_low(true));
    b.settle(&mut s);
    assert!(b.active);
    assert!(b.run(&mut s, b"adc_sync_test\r").contains("foc_stop first"));
    assert!(b.active);
    b.run(&mut s, b"foc_stop\rcurrent_zero\r");
    assert!(b.run(&mut s, b"adc_sync_test\r").contains("foc_stop first"));
    assert!(b.phases_low(true));
    assert_eq!(b.sync_scans, 1);
    let (mut s, mut b) = running();
    assert!(b.run(&mut s, b"adc_sync_test\r").contains("foc_stop first"));
    assert!(b.active && b.en && b.sync_scans == 0);
}

#[test]
fn adc_sync_test_rejects_incomplete_sync_and_always_stops_timer() {
    for failure in [
        "start", "pins", "compare", "trigger", "partial", "dma", "timeout",
    ] {
        let (mut s, mut b) = configured();
        let mut status = b.sync_status().unwrap();
        match failure {
            "start" => b.timer_failure = true,
            "pins" => b.pin_failure = true,
            "compare" => status.compared = false,
            "trigger" => status.started = false,
            "partial" => status.remaining = 1,
            "dma" => status.dma_error = true,
            _ => {
                status.complete = false;
                status.remaining = 2;
                b.fault = Some("ADC DMA completion timeout");
            }
        }
        b.sync_override = Some(status);
        b.blocked = true;
        b.feed(&mut s, b"adc_sync_test\r");
        assert!(b.phases_low(false), "{failure}");
        assert_eq!((b.en_rises, b.enables), (1, 0));
        b.blocked = false;
        let reply = b.run(&mut s, b"foc_info\r");
        assert!(
            reply.contains("error:") && reply.contains("zero=None"),
            "{reply}"
        );
        assert!(!reply.contains("CS1=") && !reply.contains("sync OK"));
        if matches!(failure, "start" | "pins") {
            assert!(reply.contains("fault=Some(Pwm)"));
        } else {
            assert!(reply.contains("fault=Some(Adc") && reply.contains("CH3IF="));
        }
        if failure == "timeout" {
            assert!(reply.contains("FTF=0 ERR=0 remaining=2"));
            assert!(reply.contains("ADC DMA completion timeout"));
        }
    }
}

#[test]
fn sync_timeout_in_current_test_never_arms_pwm_or_retries() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"current_test\r");
    b.fault = Some("ADC external trigger timeout");
    b.settle(&mut s);
    assert!(b.phases_low(false));
    b.now += TICKS_PER_SECOND;
    let reply = b.run(&mut s, b"foc_info\r");
    assert!(reply.contains("ADC external trigger timeout") && reply.contains("zero=None"));
    assert_eq!((b.en_rises, b.enables), (2, 0));
}

#[test]
fn current_test_delta_is_per_run_and_never_extends_pulses() {
    let (mut s, mut b) = configured();
    for arg in [
        "0",
        "-1",
        "10.1",
        "20",
        "1.23",
        "1.",
        "1 2",
        "1e1",
        "999999999999",
    ] {
        let line = std::format!("current_test {arg}\r");
        assert!(b.run(&mut s, line.as_bytes()).contains("error:"));
        assert_eq!(b.en_rises, 1);
    }
    for (arg, selected) in [
        ("0.1", 2705),
        ("0.5", 2727),
        ("1", 2754),
        ("1.5", 2781),
        ("10", 3240),
        ("", 2727),
    ] {
        let line = std::format!("current_test {arg}\r");
        let reply = b.run(&mut s, line.as_bytes());
        assert!(
            reply.contains(&std::format!("compare={selected}/2700")),
            "{reply}"
        );
        b.settle(&mut s);
        assert!(
            b.run(&mut s, b"current_test 2\r")
                .contains("foc_stop first")
        );
        let start = b.now;
        b.sample = [2148, 1998, 1998];
        for _ in 0..8 {
            assert!(b.pwm_ok([selected, 2700, 2700]));
            b.step(&mut s);
        }
        assert_eq!(b.now - start, TICKS_PER_SECOND * 2 / 1000);
        assert!(b.phases_low(false));
        b.run(&mut s, b"foc_stop\r");
        b.sample = [2048; 3];
    }
    b.run(&mut s, b"current_test 10\r");
    b.settle(&mut s);
    b.sample = [3048, 1548, 1548];
    b.step(&mut s);
    assert!(b.phases_low(false));
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("fault=Some(Overcurrent)")
    );
}

#[test]
fn voltage_requires_pwm_init_and_valid_parameters() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    assert!(b.run(&mut s, b"foc_start 20\r").contains("pwm_init first"));
    b.run(&mut s, b"pwm_init 12\r");
    for args in ["0", "301", "251", "20 51", "20 -1", "20 2 3", "20 2.5"] {
        let line = std::format!("foc_start {args}\r");
        assert!(b.run(&mut s, line.as_bytes()).contains("error:"));
        assert_eq!(b.en_rises, 0);
    }
    assert!(b.run(&mut s, b"foc_start 250\r").contains("target_amp=2%"));
    assert!(b.phases_low(true));
    assert!(b.run(&mut s, b"adc_read\r").contains("no current sample"));
    assert!(b.run(&mut s, b"foc_current 5\r").contains("foc_stop first"));
    b.feed(&mut s, b"\x03");
    b.settle(&mut s);
    assert!(b.phases_low(false) && b.enables == 0);
}

fn voltage_running() -> (Shell, MockBoard) {
    let (mut s, mut b) = configured();
    b.sensor.status = 0;
    let before = b.scans;
    assert!(b.run(&mut s, b"foc_start 20 20\r").contains("OpenLoop"));
    assert!(b.phases_low(true));
    b.settle(&mut s);
    assert!(b.pwm_ok([2700; 3]));
    assert_eq!(b.scans, before + 1);
    assert_eq!(b.sensor.reads, 0);
    (s, b)
}

#[test]
fn voltage_ramps_rotates_and_monitors_all_cycles_without_encoder() {
    let (mut s, mut b) = voltage_running();
    let scans = b.scans;
    for _ in 0..4000 {
        b.step(&mut s);
    }
    assert_eq!(b.scans - scans, 4000);
    assert!(b.pwm_ok([2305, 1370, 3240]));
    assert!(b.run(&mut s, b"foc_amp 34\r").contains("target_amp=34%"));
    for _ in 0..500 {
        b.step(&mut s);
    }
    assert!(b.run(&mut s, b"foc_info\r").contains("current_amp_bp=2700"));
    let prev = b.duty;
    for _ in 0..500 {
        b.step(&mut s);
    }
    assert_ne!(prev, b.duty);
    let reply = b.run(&mut s, b"foc_info\r");
    assert!(
        reply.contains("OpenLoop enabled=true stage=Pwm")
            && reply.contains("target_rpm=20 target_amp=34% current_amp_bp=3400"),
        "{reply}"
    );
    b.run(&mut s, b"foc_amp 0\r");
    for _ in 0..1000 {
        b.step(&mut s);
    }
    assert!(b.pwm_ok([2700; 3]));
    assert_eq!(b.sensor.reads, 0);
    assert_eq!(b.scans - scans, 6000);
    b.run(&mut s, b"foc_stop\r");
    assert!(b.phases_low(false));
}

#[test]
fn voltage_adc_read_and_stat_take_independent_snapshots_without_extra_conversions() {
    let (mut s, mut b) = voltage_running();
    assert!(b.run(&mut s, b"adc_read\r").contains("no current sample"));
    assert!(b.run(&mut s, b"adc_stat\r").contains("count=0\r\n"));
    let scans = b.scans;
    for sample in [[2098, 2023, 2023], [1998, 2073, 2073], [2048, 2148, 1948]] {
        b.sample = sample;
        b.step(&mut s);
    }
    b.feed(&mut s, b"adc_stat\r");
    assert_eq!(b.scans, scans + 3);
    b.sample = [2048; 3];
    b.step(&mut s);
    let reply = b.run(&mut s, b"");
    assert!(reply.contains("count=3 min=[1998, 2023, 1948] max=[2098, 2148, 2073]"));
    assert!(reply.contains("avg=[2048.000, 2081.333, 2014.667]"));
    assert!(!reply.contains("PA0=") && !reply.contains("delta=") && !reply.contains("mA"));
    b.sample = [2048, 2148, 1948];
    b.step(&mut s);
    b.feed(&mut s, b"adc_read\r");
    b.sample = [2048; 3];
    b.step(&mut s);
    let reply = b.run(&mut s, b"");
    assert!(
        reply.contains("PA0=2048(1.650V) PA3=2148(1.731V) PA4=1948(1.570V)"),
        "{reply}"
    );
    assert!(reply.contains("delta=[+0, +100, -100] UVW_mA=[0, 100, -100]"));
    assert!(!reply.contains("count=") && !reply.contains("avg="));
    let stats = b.run(&mut s, b"adc_stat\r");
    assert!(stats.contains("count=6"));
    b.run(&mut s, b"foc_stop\r");
    assert_eq!(b.run(&mut s, b"adc_stat\r"), stats);
    assert_eq!(b.scans, scans + 6);
    b.run(&mut s, b"foc_start 20\r");
    assert!(b.run(&mut s, b"adc_stat\r").contains("count=0\r\n"));
    b.settle(&mut s);
    b.step(&mut s);
    assert!(
        b.run(&mut s, b"adc_stat\r")
            .contains("count=1 min=[2048, 2048, 2048]")
    );
}

#[test]
fn voltage_and_current_modes_require_stop_in_both_directions() {
    let (mut s, mut b) = running();
    let duty = b.duty;
    assert!(
        b.run(&mut s, b"foc_start 20 20\r")
            .contains("foc_stop first")
    );
    assert!(b.run(&mut s, b"foc_amp 20\r").contains("error:"));
    assert!(b.pwm_ok(duty));
    assert!(b.run(&mut s, b"adc_read\r").contains("CS1/CS2/CS3 delta="));
    b.run(&mut s, b"foc_stop\rfoc_start 20 20\r");
    b.settle(&mut s);
    for line in [
        "current_test",
        "current_zero",
        "foc_start 22",
        "foc_current 40",
        "foc_align 50",
        "pwm_init",
    ] {
        let cmd = std::format!("{line}\r");
        assert!(b.run(&mut s, cmd.as_bytes()).contains("foc_stop first"));
        assert!(b.active);
    }
    b.run(&mut s, b"foc_stop\rfoc_current 40\r");
    b.settle(&mut s);
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("FOC Current enabled=true")
    );
}

#[test]
fn voltage_safety_never_waits_for_uart() {
    for reason in [
        "AdcRail",
        "Overcurrent",
        "PhaseSum",
        "Adc",
        "Pwm",
        "Deadline",
        "Uart",
        "CtrlC",
        "stop",
        "invalid",
        "reboot",
    ] {
        let (mut s, mut b) = voltage_running();
        b.step(&mut s);
        b.blocked = true;
        b.feed(&mut s, b"adc_read\r");
        match reason {
            "AdcRail" => b.sample[2] = 4095,
            "Overcurrent" => b.sample = [3048, 1548, 1548],
            "PhaseSum" => b.sample = [2200; 3],
            "Adc" => b.fault = Some("ADC DMA error"),
            "Pwm" => b.duty[0] += 1,
            "Deadline" => b.now += STEP,
            "Uart" => b.rx = Some(Err(RxError(8))),
            "CtrlC" => b.feed(&mut s, b"\x03"),
            "stop" => b.feed(&mut s, b"foc_stop\r"),
            "invalid" => b.feed(&mut s, b"foc_amp 51\r"),
            "reboot" => b.feed(&mut s, b"reboot\r"),
            _ => unreachable!(),
        }
        b.step(&mut s);
        assert!(b.phases_low(false), "{reason}");
        if !matches!(reason, "CtrlC" | "stop" | "invalid" | "reboot") {
            b.blocked = false;
            let reply = b.run(&mut s, b"\rfoc_info\r");
            assert!(
                reply.contains(&std::format!("fault=Some({reason}")) && reply.contains("zero=None"),
                "{reply}"
            );
        }
    }
}

#[test]
fn open_loop_must_pass_settled_sync_check_before_arming() {
    for fault in ["Adc", "ZeroDrift", "Overcurrent", "Pwm", "Deadline"] {
        let (mut s, mut b) = configured();
        let scans = b.scans;
        b.run(&mut s, b"foc_start 20 20\r");
        b.now += EN_SETTLE_TICKS - 1;
        s.poll(&mut b);
        assert!(b.phases_low(true));
        assert_eq!(b.scans, scans);
        match fault {
            "Adc" => b.fault = Some("ADC conversion timeout"),
            "ZeroDrift" => b.sample = [2248, 1948, 1948],
            "Overcurrent" => b.sample = [3048, 1548, 1548],
            "Pwm" => b.timer_failure = true,
            "Deadline" => b.now += STEP,
            _ => unreachable!(),
        }
        b.now += 1;
        s.poll(&mut b);
        assert!(b.phases_low(false));
        assert_eq!(b.enables, 0);
        let reply = b.run(&mut s, b"foc_info\r");
        assert!(
            reply.contains(&std::format!("fault=Some({fault}")) && reply.contains("zero=None"),
            "{reply}"
        );
    }
}

#[test]
fn basic_voltage_commands_need_no_current_configuration() {
    for config in [false, true] {
        let mut s = Shell::new();
        let mut b = MockBoard {
            // 未接続や不平衡な生値も観測可能。ゼロ点を仮定しない。
            sample: [0, 1300, 4095],
            ..MockBoard::default()
        };
        b.run(&mut s, b"pwm_init 7\r");
        if config {
            b.run(&mut s, b"current_config 150 150 150 200\r");
        }
        let reply = b.run(&mut s, b"foc_start 20 20\r");
        assert!(reply.contains("ADC monitor only") && reply.contains("OpenLoop 20 rpm"));
        assert!(b.phases_low(true));
        b.settle(&mut s);
        assert_eq!(b.scans, 1);
        assert!(b.pwm_ok([2700; 3]));
        b.sample = [0, 2048, 4095];
        b.step(&mut s);
        b.sample = [4095, 2048, 0];
        b.step(&mut s);
        let reply = b.run(&mut s, b"adc_read\r");
        assert!(
            reply.contains("PA0=4095(3.300V) PA3=2048(1.650V) PA4=0(0.000V)"),
            "{reply}"
        );
        assert!(!reply.contains("delta=") && !reply.contains("mA"));
        assert!(!reply.contains("count=") && !reply.contains("avg="));
        let stats = b.run(&mut s, b"adc_stat\r");
        assert!(stats.contains("count=2 min=[0, 2048, 0] max=[4095, 2048, 4095]"));
        assert!(stats.contains("avg=[2047.500, 2048.000, 2047.500]"));
        assert_eq!(b.scans, 3);
        for _ in 2..4000 {
            b.step(&mut s);
        }
        assert!(b.pwm_ok(voltage::phases(0, 2000)));
        assert!(b.run(&mut s, b"foc_amp 50\r").contains("target_amp=50%"));
        for _ in 0..1000 {
            b.step(&mut s);
        }
        let reply = b.run(&mut s, b"pwm_info\r");
        assert!(
            reply.contains("target_amp=50% current_amp_bp=5000")
                && reply.contains("current_sense=monitor_only"),
            "{reply}"
        );
        assert!(reply.contains("milli_rpm=12500") && reply.contains("UVW_mA=None"));
        assert!(reply.contains("zero=None") && reply.contains("fault=None"));
        assert!(b.duty.iter().any(|&v| v > 3240));
        assert_eq!(b.scans, 5001);
        assert_eq!(b.sensor.reads, 0);
        for line in [
            "foc_current 5",
            "current_zero",
            "current_config 150 150 150 200",
            "foc_align 5",
            "foc_start 20",
        ] {
            assert!(
                b.run(&mut s, std::format!("{line}\r").as_bytes())
                    .contains("foc_stop first")
            );
            assert!(b.active);
        }
        b.run(&mut s, b"foc_amp 0\r");
        for _ in 0..1000 {
            b.step(&mut s);
        }
        assert!(b.pwm_ok([2700; 3]));
        b.run(&mut s, b"foc_stop\r");
        assert!(b.phases_low(false));
        let need = if config {
            "current_zero first"
        } else {
            "current_config first"
        };
        for cmd in ["foc_current 5", "foc_align 5", "current_test"] {
            assert!(
                b.run(&mut s, std::format!("{cmd}\r").as_bytes())
                    .contains(need)
            );
            assert!(b.phases_low(false));
        }
    }
}

#[test]
fn voltage_foc_amp_during_settling_ramps_after_pwm_start() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    let r = b.run(&mut s, b"pwm_init\rfoc_start 300 50\rfoc_amp 20\r");
    assert!(r.contains("OpenLoop 300 rpm, target_amp=50%") && r.contains("target_amp=20%"));
    assert!(b.phases_low(true));
    b.settle(&mut s);
    for _ in 0..500 {
        b.step(&mut s);
    }
    assert!(b.pwm_ok(voltage::phases(0, 1000)));
    for _ in 0..500 {
        b.step(&mut s);
    }
    assert!(b.pwm_ok(voltage::phases(0, 2000)));
    b.run(&mut s, b"foc_current 0\r");
    assert!(b.phases_low(false));
}

#[test]
fn uncalibrated_voltage_still_shuts_down_on_fault_or_stop() {
    for event in [
        "sync", "ADC", "PWM", "Deadline", "UART", "overflow", "Ctrl+C", "stop", "invalid", "reboot",
    ] {
        let (mut s, mut b) = (Shell::new(), MockBoard::default());
        b.run(&mut s, b"pwm_init 7\rfoc_start 20 50\r");
        if event == "sync" {
            b.fault = Some("ADC external trigger timeout");
        }
        b.settle(&mut s);
        if event == "sync" {
            assert!(b.phases_low(false) && b.enables == 0);
            continue;
        }
        b.step(&mut s);
        assert!(b.active);
        b.blocked = true;
        b.feed(&mut s, b"adc_read\r");
        match event {
            "ADC" => b.fault = Some("ADC DMA error"),
            "PWM" => b.duty[0] += 1,
            "Deadline" => b.now += STEP,
            "UART" => b.rx = Some(Err(RxError(8))),
            "overflow" => b.feed(&mut s, b"help\rhelp\r"),
            "Ctrl+C" => b.feed(&mut s, b"\x03"),
            "stop" => b.feed(&mut s, b"foc_stop\r"),
            "invalid" => b.feed(&mut s, b"foc_amp 51\r"),
            "reboot" => b.feed(&mut s, b"reboot\r"),
            _ => unreachable!(),
        }
        b.step(&mut s);
        assert!(b.phases_low(false), "{event}");
    }
}

#[test]
fn calibrated_voltage_full_amplitude_keeps_trip_and_does_not_silently_restart() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_start 20 50\r");
    b.settle(&mut s);
    for _ in 0..4000 {
        b.step(&mut s);
    }
    assert!(b.active);
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("current_sense=calibrated")
    );
    b.sample = [3048, 1548, 1548];
    b.step(&mut s);
    assert!(b.phases_low(false));
    assert!(
        b.run(&mut s, b"foc_start 20\r")
            .contains("error: overcurrent")
    );
    assert!(b.phases_low(false));
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("fault=Some(Overcurrent)")
    );
}
