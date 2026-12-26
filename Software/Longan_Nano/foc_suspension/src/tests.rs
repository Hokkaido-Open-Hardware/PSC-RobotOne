extern crate std;

use super::*;
use foc::Fault;
use i2c::{Port, Reg, Speed};
const STEP: u64 = Timing::Khz20.sample_step();
const CURRENT_STEP: u64 = Timing::Khz20.step();
#[derive(Default)]
struct Sensor {
    fault: Option<i2c::Fault>,
    raw: u16,
    angle: u16,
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
                    0x0e => self.angle.to_be_bytes()[0],
                    0x0f => self.angle.to_be_bytes()[1],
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
    timing: Timing,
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
    scan_sequence: Option<[[u16; 3]; 3]>,
    scan_index: usize,
    pwm_delay: u64,
    trigger_ticks: Option<std::vec::Vec<u64>>,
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
        if self.active
            && let Some(edges) = &mut self.trigger_ticks
        {
            // 20 kHz 時の次の CH3 と 3ch 変換時間を再現。CPU 処理時間は含めない。
            assert_eq!(self.timing, Timing::Khz20);
            let period = SECOND / u64::from(self.timing.pwm_hz());
            let cnt = (self.now % period) as u32 * 4;
            let mut edge = self.now - self.now % period + u64::from(self.timing.sample_at() / 4);
            if !self.timing.trigger_window(cnt) {
                edge += period;
            }
            edges.push(edge);
            self.now = edge + u64::from(timing::SCAN_COUNTS / 4);
        }
        self.scans += 1;
        match self.fault {
            Some(reason) => Err(reason),
            None => {
                if let Some(scans) = self.scan_sequence {
                    let raw = scans[self.scan_index % 3];
                    self.scan_index += 1;
                    Ok(raw)
                } else {
                    Ok(self.sample)
                }
            }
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
    fn pwm_init(&mut self, timing: Timing) -> bool {
        self.timing = timing;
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
            dma_ticks: self.now,
            dma_cnt: ((self.timing.sample_at() + timing::SCAN_COUNTS / self.timing.divider())
                % PERIOD) as u16,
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
        assert!(self.active && duty.iter().all(|&v| v <= MAX_COMPARE));
        self.duty = duty;
    }
    fn write_phases_before(&mut self, duty: [u32; 3], previous: [u32; 3], deadline: u64) -> bool {
        assert_eq!(self.duty, previous);
        self.now += core::mem::take(&mut self.pwm_delay);
        if self.now >= deadline {
            return false;
        }
        self.write_phases(duty);
        true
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
        for _ in 0..8192 {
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
        "\r\nPA0=0(0.000V) PA3=2048(1.650V) PA4=4095(3.300V)\r\nCS1/CS2/CS3 delta=N/A UVW_mA=N/A sum_mA=N/A (uncalibrated)\r\nPSC-MCU> "
    );
    assert_eq!(board.scans, 1);
    board.sample = [4095, 1, 0];
    assert_eq!(
        board.run(&mut shell, b"adc_read\n"),
        "adc_read\r\nPA0=4095(3.300V) PA3=1(0.001V) PA4=0(0.000V)\r\nCS1/CS2/CS3 delta=N/A UVW_mA=N/A sum_mA=N/A (uncalibrated)\r\nPSC-MCU> "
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

    fn current_step(&mut self, s: &mut Shell) {
        self.advance_us(s, 500);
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
        "foc_limit 0",
        "foc_limit 51",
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
    let mut sensors = current::Sensors {
        gain: [806, -403, 806],
        trip: 1000,
        ..Default::default()
    };
    sensors.begin_zero();
    for i in 0..64 {
        assert_eq!(
            sensors.zero_sample([2000 + i % 3, 2300, 2100], false),
            Ok(i == 63)
        );
    }
    sensors.finish_zero(false).unwrap();
    assert_eq!(sensors.zero, Some([2001, 2300, 2100]));
    assert_eq!(sensors.measure([2201, 2350, 2000]), Ok([200, -100, -100]));
    sensors.begin_zero();
    sensors.zero_sample([2000; 3], false).unwrap();
    assert_eq!(
        sensors.zero_sample([2033; 3], false),
        Err(Fault::UnstableZero)
    );
    assert!(sensors.zero.is_none());
    for raw in [0, 30, 4095] {
        sensors.begin_zero();
        for _ in 0..63 {
            sensors.zero_sample([raw; 3], false).unwrap();
        }
        assert!(sensors.zero_sample([raw; 3], false).unwrap());
        assert_eq!(sensors.finish_zero(false), Err(Fault::SensorRange));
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
        assert_eq!(pi.step([0, 3000], [0, 0], 4000), [0, 200]);
    }
    assert_eq!(pi.step([0, 0], [0, 0], 4000), [0, 0]);
    for _ in 0..400 {
        let [d, q] = pi.step([-500, 500], [0, 0], 4000);
        assert!(d < 0 && q >= 0 && d.abs() + q.abs() <= 200);
    }
    assert_ne!(pi.step([0, 0], [0, 0], 4000), [0, 0]);
    pi.reset();
    assert_eq!(pi.step([0, 0], [0, 0], 4000), [0, 0]);
}

#[test]
fn foc_limit_accepts_one_through_fifty_and_preserves_per_mode_settings() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    for (mode, default) in [("off", 200), ("on", 2000)] {
        let r = b.run(
            &mut s,
            std::format!("experiment {mode}\rpwm_init\rfoc_info\r").as_bytes(),
        );
        assert!(r.contains(&std::format!("limit_bp={default} ")), "{r}");
        for pct in 1..=50 {
            let r = b.run(
                &mut s,
                std::format!("foc_limit {pct}\rfoc_info\r").as_bytes(),
            );
            assert!(
                !r.contains("error:") && r.contains(&std::format!("limit_bp={} ", pct * 100)),
                "{r}"
            );
        }
        for invalid in ["0", "51", "-1", "1.5"] {
            let r = b.run(
                &mut s,
                std::format!("foc_limit {invalid}\rfoc_info\r").as_bytes(),
            );
            assert!(r.contains("error:") && r.contains("limit_bp=5000 "), "{r}");
        }
    }
    let r = b.run(&mut s, b"foc_limit 20\rexperiment off\rfoc_info\r");
    assert!(r.contains("limit_bp=5000 "), "{r}");
    assert!(b.phases_low(false));
}

#[test]
fn fifty_percent_pi_limit_keeps_pwm_inside_low_side_window() {
    let mut pi = current::Controller::experiment();
    pi.limit = 5000;
    let hz = Timing::Khz20.control_hz();
    for sign in [-1, 1] {
        let voltage = pi.step([0, sign * 6000], [0; 2], hz);
        assert_eq!(voltage, [0, sign * 5000]);
        for angle in (0..field::TURN).step_by(128) {
            let duty = field::phases(angle, voltage);
            assert!(duty.iter().all(|&x| x <= PERIOD));
            let (pwm, _) = field::low_side_pwm(duty);
            assert!(pwm.iter().all(|&x| x <= MAX_COMPARE));
        }
    }
}

#[test]
fn pi_preload_compensates_proportional_voltage_and_limits_both_axes() {
    let mut pi = current::Controller::experiment();
    pi.ki = 0;
    for hz in [2000, 2500, 4000] {
        for (prior, expected) in [
            ([300, -200], [300, -200]),
            ([1200, -800], [1200, -800]),
            ([2400, -1600], [1200, -800]),
        ] {
            pi.preload(prior, [0, 1], [110, -20], hz);
            assert_eq!(pi.step([0, 1], [110, -20], hz), expected);
        }
    }
}

#[test]
fn current_pi_runs_twice_per_encoder_period_and_integrates_at_two_khz() {
    let (mut s, mut b) = configured();
    b.run(
        &mut s,
        b"current_pi 1 20000\rfoc_offset 0\rfoc_current 100\r",
    );
    b.settle(&mut s);
    let (scans, reads) = (b.scans, b.sensor.reads);
    for _ in 0..200 {
        b.step(&mut s); // 250 µs ごとにポーリング、通算 50 ms
    }
    assert_eq!(b.timing.pwm_hz(), 20000);
    assert_eq!(CURRENT_STEP, SECOND / 2000);
    assert_eq!(b.scans - scans, 100);
    assert_eq!(b.sensor.reads - reads, 50 * 3);
    // 初回の 1 mA から 100 mA までの和 5050、以降 1 回は 100 mA。
    // Ki * 5150 / (1000 * 2000) = 51.5 bp。比例項は 0.1 bp。
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        r.contains("Udq_bp=[0, 52]") && r.contains("current_Hz=2000 encoder_Hz=1000"),
        "{r}"
    );
}

#[test]
fn single_current_deadline_holds_pwm_and_pi_then_recovers_without_catch_up() {
    let us = SECOND / 1_000_000;
    let experiment = || {
        let (mut s, mut b) = verified(Timing::Khz20);
        b.run(&mut s, b"experiment on\rfoc_current 100\r");
        b.settle(&mut s);
        for _ in 0..40 {
            b.current_step(&mut s);
        }
        (s, b)
    };
    let (mut s, mut b) = experiment();
    let (mut reference, mut normal) = experiment();
    let starts = (b.en_rises, b.enables);
    for cause in ["entry", "adc", "write", "entry"] {
        let due = b.now + CURRENT_STEP;
        let previous = b.duty;
        let before = b.run(&mut s, b"foc_info\r");
        let state = before
            .lines()
            .find(|line| line.starts_with("target_mA="))
            .unwrap();
        match cause {
            "entry" => b.now = due + CURRENT_STEP,
            "adc" => {
                b.trigger_ticks = Some(std::vec::Vec::new());
                b.now = due + 400 * us;
            }
            _ => {
                b.now = due;
                b.pwm_delay = CURRENT_STEP;
            }
        }
        for _ in 0..20 {
            s.poll(&mut b);
        }
        b.trigger_ticks = None;
        let r = b.run(&mut s, b"foc_info\r");
        assert!(
            b.pwm_ok(previous) && r.contains(state) && r.contains("fault=None"),
            "{cause}: {r}"
        );
        b.now = due + 2 * CURRENT_STEP - 1;
        s.poll(&mut b);
        assert!(b.pwm_ok(previous));
        b.now += 1;
        for _ in 0..20 {
            s.poll(&mut b);
        }
        normal.current_step(&mut reference);
        let r = b.run(&mut s, b"foc_info\r");
        let baseline = normal.run(&mut reference, b"foc_info\r");
        let expected = baseline
            .lines()
            .find(|line| line.starts_with("target_mA="))
            .unwrap();
        assert!(
            b.pwm_ok(normal.duty) && r.contains(expected),
            "{cause}: {r}"
        );
        assert_eq!((b.en_rises, b.enables), starts);
    }
}

#[test]
fn a_second_consecutive_current_deadline_stops_and_manual_stop_still_works() {
    for stop in [b"".as_slice(), b"foc_stop\r", b"foc_current 0\r", b"\x03"] {
        let (mut s, mut b) = running();
        let old = b.duty;
        b.advance_us(&mut s, 1000);
        assert!(b.pwm_ok(old));
        if stop.is_empty() {
            b.advance_us(&mut s, 1000);
            assert!(
                b.run(&mut s, b"foc_info\r")
                    .contains("fault=Some(Deadline)")
            );
        } else {
            b.run(&mut s, stop);
        }
        assert!(b.phases_low(false));
    }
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
        reply.contains("delta=[+10, -5, -5] UVW_mA=[54, 27, -13] sum_mA=68"),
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
    b.current_step(&mut s);
    let scans = b.scans;
    b.sample = [2048; 3];
    let reply = b.run(&mut s, b"adc_read\r");
    assert!(reply.contains("PA3=2148"));
    assert!(reply.contains("delta=[+0, +100, -100] UVW_mA=[0, 100, -100] sum_mA=0"));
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
    b.current_step(&mut s);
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
        if reason == "PhaseSum" {
            for _ in 0..2 {
                b.current_step(&mut s);
                assert!(b.active);
            }
        }
        b.current_step(&mut s);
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
            "Deadline" => b.now += 3 * CURRENT_STEP,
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
fn voltage_alignment_uses_configured_pairs_without_pi_tracking() {
    for (direction, motion, success) in [
        (1, 585, true),
        (-1, -585, true),
        (1, -585, true),
        // 旧判定で 8 極対相当、または移動量の許容範囲外でも 7 極対で始動する。
        (1, 512, true),
        (1, -450, true),
        (1, 700, true),
        (1, 0, false),
    ] {
        let (mut s, mut b) = configured();
        b.sensor.raw = 3900;
        if direction < 0 {
            b.run(&mut s, b"foc_dir -1\r");
        }
        b.run(&mut s, b"current_pi 1 0\rfoc_align 200\r");
        b.settle(&mut s);
        assert!(b.active);
        for tick in 1..=10008 {
            let progress = (tick - 4000_i32).clamp(0, 4000);
            // 電流応答がゼロでも電圧波形は生成される。開始・終了時は +α に固定。
            if tick == 2001 || tick == 9001 {
                let amp = if tick == 2001 { 100 } else { 200 };
                assert_eq!(b.duty, field::phases(0, [amp, 0]));
            }
            b.sensor.raw = (3900 + motion * progress / 4000).rem_euclid(4096) as u16;
            b.step(&mut s);
        }
        assert!(!b.active && !b.timer_running);
        let info = b.run(&mut s, b"foc_info\r");
        assert_eq!(info.contains("offset_cdeg=Some("), success, "{info}");
        if success {
            let expected = field::cdeg(
                (motion.signum() * i32::from(b.sensor.raw) * 48 * 7).rem_euclid(field::TURN),
            );
            assert!(info.contains(&std::format!("offset_cdeg=Some({expected})")));
            b.sample = [2048; 3];
            b.run(&mut s, b"foc_current 100\r");
            b.settle(&mut s);
            assert!(b.active);
        } else {
            assert!(
                info.contains("Some(Alignment)") && info.contains("zero=Some("),
                "{info}"
            );
            assert!(info.contains("no rotor movement"), "{info}");
        }
    }
}

#[test]
fn alignment_holds_ramp_voltage_but_trips_on_one_overcurrent_sample() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_limit 8\rfoc_align 100\r");
    b.settle(&mut s);
    for _ in 0..1000 {
        b.step(&mut s);
    }
    b.sample = [2168, 1988, 1988];
    for _ in 0..80 {
        b.step(&mut s);
    }
    let duty = b.duty;
    assert!(duty[0] > PERIOD / 2 && duty[0] < field::phases(0, [300, 0])[0]);
    b.sample = [2048; 3];
    for _ in 0..2000 {
        b.step(&mut s);
    }
    assert_eq!(b.duty, duty);
    b.sample = [3048, 1548, 1548];
    b.step(&mut s);
    assert!(b.phases_low(false));
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        r.contains("Overcurrent") && r.contains("offset_cdeg=None"),
        "{r}"
    );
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
    b.current_step(&mut s);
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
        "wiring_ok=false aligned=false corrected_mA=None\r\n",
        "kp=200 ki=2000 limit_bp=200 pwm_Hz=20000 current_Hz=2000 encoder_Hz=1000 max_cycle_us=0\r\n",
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
    b.current_step(&mut s);
    b.drain(&mut s);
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
    b.current_step(&mut s);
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
            assert_eq!(b.scans - scans, 3 * (8 + 8));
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
    assert_eq!(b.scans, before + 8); // 通電前の確認用 ADC は集計対象外。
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
        b.now = start + (i as u64 + 1) * STEP - b.timing.trigger_lead() - 1;
        s.poll(&mut b);
        assert_eq!(b.scans, before + 8 + i);
        assert!(b.pwm_ok([2727, 2700, 2700]));
        b.now += 1;
        s.poll(&mut b);
        assert_eq!(b.scans, before + 9 + i);
    }
    assert_eq!(
        b.now - start + b.timing.trigger_lead(),
        TICKS_PER_SECOND * 2 / 1000
    );
    assert!(b.phases_low(false));
    b.blocked = false;
    // 最終サンプルは弱くても U 平均は十分。次相の試験を継続する。
    b.sample = [2019, 2019, 2020];
    b.now += TICKS_PER_SECOND / 20;
    s.poll(&mut b);
    b.settle(&mut s);
    assert!(b.pwm_ok([2700, 2727, 2700]));
    for _ in 0..8 {
        b.step(&mut s);
    }
    let reply = b.run(&mut s, b"foc_info\r");
    assert!(reply.contains("WARN TestSignal") && reply.contains("zero=Some("));
    assert!(reply.contains("U mean_delta_x1000=[6375, -3125, -3375]"));
    assert!(reply.contains("U raw=[2018, 2019, 2018] delta=[-1, +0, -2]"));
    assert!(reply.contains("U count=8 min=[2018, 2009, 2010] max=[2039, 2020, 2021] avg=[2025.375, 2015.875, 2016.625]"), "{reply}");
    assert!(reply.contains("V count=8") && !reply.contains("W count="));
    assert_eq!(b.enables, 2);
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
                    b.sample = [2148, 1948, 2048]; // 主相応答あり、1ch が欠落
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
    assert_eq!(b.scans, before + 8);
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
    assert!(b.pwm_ok([2700, 1765, 3635]));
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
    assert!(reply.contains("delta=[+0, +100, -100] UVW_mA=[0, 100, -100] sum_mA=0"));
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
        "foc_trial 30",
        "motor_ident",
        "pwm_init 7 5",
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
            "PhaseSum" => {
                b.sample = [2200; 3];
                b.step(&mut s);
                b.step(&mut s);
                assert!(b.active);
            }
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
        b.advance_us(&mut s, 0);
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
        assert!(reply.contains("delta=N/A UVW_mA=N/A sum_mA=N/A (uncalibrated)"));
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
        assert!(reply.contains("voltage_limited=true"));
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

#[test]
fn pwm_scan_fits_and_line_voltages_are_preserved_until_saturation() {
    assert_eq!(
        (MAX_COMPARE, Timing::Khz20.sample_at(), timing::SCAN_COUNTS),
        (3780, 4212, 984)
    );
    for amp in [0, 1000, 2000, 3400, 4000, 4100, 5000] {
        for angle in 0..field::TURN {
            let basic = voltage::phases(angle, amp);
            let (duty, limited) = field::low_side_pwm(basic);
            let extended = field::extend_low_window(duty);
            let peak = *basic.iter().max().unwrap();
            let span = peak - basic.iter().min().unwrap();
            assert_eq!(limited, span > MAX_COMPARE);
            if amp <= 4000 {
                assert!(!limited);
            }
            for i in 0..3 {
                assert!(duty[i] + 4 * Timing::Khz20.counts_per_us() <= Timing::Khz20.sample_at());
                let j = (i + 1) % 3;
                assert_eq!(duty[i] - extended[i], duty[j] - extended[j]);
                assert!(extended[i] >= duty[i].min(PERIOD / 10));
                if amp <= 2000 {
                    assert!(
                        extended[i] + 9 * Timing::Khz20.counts_per_us()
                            <= Timing::Khz20.sample_at()
                    );
                }
                let original = basic[i] as i32 - basic[j] as i32;
                let actual = duty[i] as i32 - duty[j] as i32;
                if limited {
                    assert!(
                        (actual * span as i32 - original * MAX_COMPARE as i32).abs() <= span as i32
                    );
                } else {
                    assert_eq!(actual, original);
                }
            }
        }
    }
}

#[test]
fn voltage_40_preserves_line_voltage_and_reports_real_sum() {
    for calibrated in [true, false] {
        let (mut s, mut b) = configured();
        if !calibrated {
            b.run(&mut s, b"pwm_init\r");
        }
        b.run(&mut s, b"foc_start 5\rfoc_amp 40\r");
        b.settle(&mut s);
        for _ in 0..1000 {
            b.step(&mut s);
        }
        assert_eq!(b.duty, field::low_side_pwm(voltage::phases(0, 4000)).0);
        assert_eq!(b.duty[2], MAX_COMPARE);
        assert!(
            b.run(&mut s, b"pwm_info\r")
                .contains("voltage_limited=false")
        );
        b.sample = [2150, 2000, 1998];
        b.step(&mut s);
        let n = b.scans;
        let reply = b.run(&mut s, b"adc_read\r");
        assert!(reply.contains(if calibrated {
            "delta=[+102, -48, -50] UVW_mA=[102, -48, -50] sum_mA=4"
        } else {
            "delta=N/A UVW_mA=N/A sum_mA=N/A (uncalibrated)"
        }));
        assert_eq!(n, b.scans);
    }
}

#[test]
fn i2c_read_validates_arguments_and_decodes_as5600_during_voltage_drive() {
    let (mut s, mut b) = voltage_running();
    for args in [
        "0 54 12 2",
        "1 128 0 1",
        "1 54 256 1",
        "1 54 0 0",
        "1 54 0 33",
        "1 54 12 2 extra",
    ] {
        assert!(
            b.run(&mut s, std::format!("i2c_read {args}\r").as_bytes())
                .contains("error:")
        );
    }
    assert!(b.sensor.writes.is_empty());
    b.sensor.raw = 1024;
    b.sensor.angle = 2048;
    let reply = b.run(&mut s, b"i2c_read 1 0x36 0X0C 2\r");
    assert!(reply.contains("I2C1: 04 00\r\nAS5600 RAW_ANGLE=1024 90.000 deg"));
    assert_eq!(b.sensor.writes, [0x6c, 0x0c, 0x6d]);
    assert!(
        b.run(&mut s, b"i2c_read 1 54 14 2\r")
            .contains("ANGLE=2048 180.000 deg")
    );
    b.sensor.only_address = Some(0x36);
    assert!(b.run(&mut s, b"i2c_read 1 55 0 1\r").contains("Nack"));
    assert!(
        b.run(&mut s, b"i2c_read 1 54 32 32\r")
            .contains("3D 3E 3F\r\n")
    );
    b.sensor.stalled = true;
    b.feed(&mut s, b"i2c_read 1 54 12 2\r");
    let scans = b.scans;
    for _ in 0..16 {
        b.step(&mut s);
    }
    assert_eq!(b.scans, scans + 16);
    assert!(b.run(&mut s, b"").contains("Timeout"));
    assert!(b.active);
    b.feed(&mut s, b"i2c_read 1 54 12 2\r\x03");
    assert!(b.phases_low(false));
}

#[test]
fn current_i2c_reads_share_control_transfer_and_keep_pwm_checks() {
    let (mut s, mut b) = running();
    b.sensor.raw = 1024;
    b.sensor.angle = 3072;
    for _ in 0..4 {
        b.step(&mut s);
    }
    let reads = b.sensor.reads;
    assert!(
        b.run(&mut s, b"i2c_read 1 54 11 3\r")
            .contains("I2C1: 20 04 00")
    );
    assert!(
        b.run(&mut s, b"i2c_read 1 54 12 2\r")
            .contains("RAW_ANGLE=1024")
    );
    assert!(b.run(&mut s, b"i2c_read 1 55 12 2\r").contains("error:"));
    assert_eq!(reads, b.sensor.reads);
    b.feed(&mut s, b"i2c_read 1 54 14 2\r");
    for _ in 0..4 {
        b.step(&mut s);
    }
    assert!(b.run(&mut s, b"").contains("ANGLE=3072 270.000 deg"));
    assert_eq!(reads + 5, b.sensor.reads);
    assert!(b.active);
    b.duty[0] += 1;
    b.current_step(&mut s);
    assert!(b.phases_low(false));
}

// PWM 比較値に比例する三相電流と、4095→0 をまたぐ機械角を模擬する。
fn diagnose(fault: &str) -> String {
    let (mut s, mut b) = configured();
    if fault == "uncalibrated" {
        b.run(&mut s, b"pwm_init 7\r");
    }
    b.run(&mut s, b"foc_start 5 40\r");
    b.settle(&mut s);
    for _ in 0..4500 {
        b.step(&mut s);
    }
    if fault == "missing" {
        b.sensor.only_address = Some(0x37);
    }
    match fault {
        "magnet" => b.sensor.status = 0x13, // ML=1 でも MD=0 は未検出
        "strong" => b.sensor.status = 0x2b,
        "timeout" => b.sensor.stalled = true,
        _ => {}
    }
    b.output.clear();
    b.feed(&mut s, b"foc_diag\r");
    let scans = b.scans;
    for tick in 0..7200 {
        let mean = b.duty.iter().sum::<u32>() as i32 / 3;
        let mut ma = b.duty.map(|p| (p as i32 - mean) * 160 / 2160);
        let mut travel = tick * 4096 / 48000;
        match fault {
            "reverse" => travel = -travel,
            "stall" => travel = 0,
            "swap" => ma.swap(1, 2),
            "cyclic" => ma.rotate_left(1),
            "slip" if (1600..3600).contains(&tick) => travel += 160,
            "invert" => ma[1] = -ma[1] / 2, // 既存の PhaseSum 遮断値未満
            "sum" => ma[0] += 50,
            "weak" => ma = [0; 3],
            "stuck" => ma[1] = 0,
            _ => {}
        }
        b.sample = ma.map(|i| (2048 + i) as u16);
        b.sensor.raw = (4000 + travel) as u16 & 4095;
        b.step(&mut s);
    }
    assert_eq!(b.scans - scans, 7200);
    assert!(b.active);
    assert!(s.report.is_none());
    assert!(!b.output.contains("overflow"));
    // MockBoard は送信 1 バイトを 1 文字に保存するため UTF-8 に戻す。
    String::from_utf8(b.run(&mut s, b"").chars().map(|c| c as u8).collect()).unwrap()
}

#[test]
fn diag_measures_one_electrical_turn_at_five_rpm() {
    let summary = diagnose("ok");
    for expected in [
        "Motor diagnostics",
        "Window           : 1714 ms",
        "Target RPM       : 5.00",
        "Actual RPM       : 4.99",
        "Encoder          : OK",
        "Rotation         : CW",
        "Direction        : OK",
        "Phase U p-p      : 320 mA",
        "Phase sequence   : OK",
        "Phase balance    : OK",
        "Current polarity : OK",
        "Current sum      : OK",
        "Result           : PASS",
    ] {
        assert!(summary.contains(expected), "{expected}\n{summary}");
    }
}

#[test]
fn diag_rejects_motion_sensor_and_wiring_faults_and_marks_unknowns() {
    for (fault, line) in [
        ("missing", "I2C1             : NG (Nack)"),
        ("timeout", "I2C1             : NG (Timeout)"),
        ("magnet", "Encoder          : NG (magnet not detected)"),
        ("strong", "Encoder          : NG (magnet too strong)"),
        ("reverse", "Direction        : NG"),
        ("stall", "Speed            : NG"),
        ("swap", "Phase sequence   : NG"),
        ("cyclic", "Sensor order     : NG"),
        ("slip", "PWM / angle      : NG"),
        ("invert", "Current polarity : NG"),
        ("sum", "Current sum      : NG"),
        ("stuck", "Waveform         : NG"),
        ("weak", "Current polarity : 判定不能"),
        ("uncalibrated", "Current sum      : 判定不能"),
    ] {
        let summary = diagnose(fault);
        assert!(summary.contains(line), "{fault}\n{summary}");
        if fault == "uncalibrated" || fault == "weak" {
            assert!(summary.contains("Result           : 判定不能"), "{summary}");
        } else {
            assert!(summary.contains("Result           : FAIL"), "{summary}");
        }
        if matches!(fault, "missing" | "timeout" | "magnet" | "strong") {
            assert!(summary.contains("Actual RPM       : N/A") && !summary.contains("AS5600 raw"));
            assert_eq!(
                summary.contains("I2C1             : OK"),
                matches!(fault, "magnet" | "strong")
            );
        }
        if fault == "invert" {
            assert!(summary.contains("Polarity U/V/W   : OK / NG / OK"));
        }
        if fault == "uncalibrated" {
            assert!(summary.contains("320 ADC") && !summary.contains(" mA"));
        }
    }
}

#[test]
fn diag_is_passive_cancellable_and_does_not_bypass_protection() {
    let (mut s, mut b) = configured();
    assert!(b.run(&mut s, b"foc_diag\r").contains("error:"));
    assert!(b.run(&mut s, b"foc_diag 1\r").contains("error:"));
    assert!(b.phases_low(false));
    for event in ["stop", "trip"] {
        b.run(&mut s, b"foc_start 5\r");
        b.settle(&mut s);
        b.blocked = true;
        b.feed(&mut s, b"foc_diag\r");
        b.sensor.stalled = true;
        for _ in 0..4450 {
            b.step(&mut s);
        }
        assert!(b.active);
        if event == "stop" {
            b.feed(&mut s, b"\x03");
        } else {
            b.sample = [3048, 1548, 1548];
            b.step(&mut s);
        }
        assert!(b.phases_low(false));
        assert!(if event == "trip" {
            matches!(s.report, Some(Reply::CurrentTrace(_)))
        } else {
            s.report.is_none()
        });
        b.blocked = false;
        b.drain(&mut s);
        b.sensor.stalled = false;
        for _ in 0..20 {
            b.step(&mut s);
        }
    }
    let reply = b.run(&mut s, b"foc_info\r");
    assert!(reply.contains("fault=Some(Overcurrent)"));
    assert!(reply.contains("Overcurrent: NG") && reply.contains("Result           : FAIL"));
}

#[test]
fn diag_low_speed_times_out_without_guessing_and_defers_output_if_uart_is_full() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"pwm_init 1\rfoc_start 1 10\r");
    b.settle(&mut s);
    b.blocked = true;
    b.feed(&mut s, b"foc_diag\r");
    // 残り 128 バイト。既存の送信データを保持し、診断の整形だけを先送りする。
    while s.tx.len < TX_LEN - 128 {
        s.tx.write_str("x").unwrap();
    }
    let scans = b.scans;
    for tick in 0..45_000 {
        b.sensor.raw = (tick * 4096 / 240_000) as u16;
        b.sample = b.duty.map(|d| (d / 3 + 1024) as u16);
        b.step(&mut s);
    }
    assert_eq!(b.scans, scans + 45_000);
    assert!(b.active && s.report.is_some());
    assert_eq!(s.tx.len, TX_LEN - 128);
    b.blocked = false;
    for _ in 0..200 {
        b.step(&mut s);
    }
    assert!(b.active && s.report.is_none());
    assert_eq!(s.uart.tx_overflows, 0);
    let summary = String::from_utf8(b.output.chars().map(|c| c as u8).collect()).unwrap();
    assert!(summary.contains("Window           : 10000 ms"));
    assert!(summary.contains("Phase sequence   : 判定不能"));
    assert!(summary.contains("Result           : 判定不能"));
    assert!(b.run(&mut s, b"adc_stat\r").contains("count=45200 "));
}

#[test]
fn diag_weak_magnet_keeps_angle_and_rpm_at_fifty_rpm() {
    let (mut s, mut b) = configured();
    b.sensor.status = 0x33;
    b.run(&mut s, b"foc_start 50\rfoc_amp 20\r");
    b.settle(&mut s);
    for _ in 0..8100 {
        b.step(&mut s);
    }
    b.sensor.raw = 4000;
    assert!(
        b.run(&mut s, b"i2c_read 1 0x36 0x0B 3\r")
            .contains("I2C1: 33 0F A0")
    );
    b.feed(&mut s, b"foc_diag\r");
    let reads = b.sensor.reads;
    for tick in 0..4400 {
        let mean = b.duty.iter().sum::<u32>() as i32 / 3;
        b.sample = b
            .duty
            .map(|p| (2048 + (p as i32 - mean) * 160 / 1080) as u16);
        b.sensor.raw = (4000 + tick * 4096 / 4800) as u16 & 4095;
        b.step(&mut s);
    }
    let summary = b.run(&mut s, b"");
    assert!(b.active && b.sensor.reads - reads >= 200 * 3);
    for expected in [
        "I2C1             : OK",
        "Encoder          : WARN (weak magnet, STATUS=0x33",
        "AS5600 raw       : ",
        "Rotation         : CW",
        "Speed            : OK",
        "Result           : WARN",
    ] {
        assert!(summary.contains(expected), "{expected}\n{summary}");
    }
    let rpm: f32 = summary
        .lines()
        .find_map(|line| line.strip_prefix("Actual RPM       : "))
        .unwrap()
        .parse()
        .unwrap();
    assert!((rpm - 50.0).abs() < 0.05, "{summary}");
}

#[test]
fn weak_magnet_still_blocks_alignment_and_stops_current_foc() {
    let (mut s, mut b) = configured();
    b.sensor.status = 0x33;
    b.run(&mut s, b"foc_align 100\r");
    b.settle(&mut s);
    assert!(b.phases_low(false) && b.enables == 0);
    assert!(b.run(&mut s, b"foc_info\r").contains("fault=Some(Magnet)"));

    let (mut s, mut b) = running();
    b.sensor.status = 0x33;
    for _ in 0..4 {
        b.step(&mut s);
    }
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"foc_info\r").contains("fault=Some(Magnet)"));
}

#[test]
fn diag_estimates_all_uncalibrated_sensor_permutations_and_signs() {
    for order in [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ] {
        for reversed in 0..8 {
            let (mut s, mut b) = (Shell::new(), MockBoard::default());
            b.sensor.status = 0x33;
            b.run(&mut s, b"pwm_init 7\rfoc_start 50\rfoc_amp 40\r");
            b.settle(&mut s);
            for _ in 0..8000 {
                b.step(&mut s);
            }
            let mut expected = String::from("Estimated");
            for (phase, ch) in ["U", "V", "W"].into_iter().zip(order) {
                let sign = if reversed & (1 << ch) == 0 { "+" } else { "-" };
                expected.push_str(&std::format!(" {phase}=CS{}({sign})", ch + 1));
            }
            b.feed(&mut s, b"foc_diag\r");
            let scans = b.scans;
            for tick in 0..4400 {
                // 共通モードが変化する PWM。CS ごとにゼロ点と感度を変え、微小な雑音を加える。
                let total = b.duty.iter().sum::<u32>() as i32;
                for (p, ch) in order.into_iter().enumerate() {
                    let phase = 3 * b.duty[p] as i32 - total;
                    let value = phase / [31, 53, 69][ch];
                    let sign = if reversed & (1 << ch) == 0 { 1 } else { -1 };
                    b.sample[ch] = ([1250, 2050, 2750][ch] + value * sign + tick % 5 - 2) as u16;
                }
                b.sensor.raw = (4000 + tick * 4096 / 4800) as u16 & 4095;
                b.step(&mut s);
            }
            assert!(b.active && s.report.is_none());
            assert_eq!(b.scans, scans + 4400);
            let reply = b.run(&mut s, b"");
            assert!(reply.contains(&expected), "{expected}\n{reply}");
            assert!(
                reply.contains("Confidence U/V/W : 100% / 100% / 100%"),
                "{reply}"
            );
            assert!(reply.contains("Encoder          : WARN"));
            assert!(b.run(&mut s, b"adc_read\r").contains("UVW_mA=N/A"));
            assert!(b.run(&mut s, b"foc_info\r").contains("zero=None"));
            assert!(b.active);
        }
    }
}

#[test]
fn diag_rejects_ambiguous_duplicate_and_invalid_uncalibrated_inputs() {
    for fault in ["tie", "duplicate", "rail", "flat", "zero pwm"] {
        let (mut s, mut b) = (Shell::new(), MockBoard::default());
        b.sensor.status = 0x20;
        b.run(&mut s, b"pwm_init 7\rfoc_start 50 20\r");
        if fault == "zero pwm" {
            b.run(&mut s, b"foc_amp 0\r");
        }
        b.settle(&mut s);
        for _ in 0..8000 {
            b.step(&mut s);
        }
        b.feed(&mut s, b"foc_diag\r");
        for tick in 0..4400 {
            let [u, v, w] = b.duty.map(|x| (x as i32 - 2700) / 8);
            let delta = match fault {
                // 線間波形は 2 相に対する相関の絶対値が等しい。
                "tie" => [u - v, v - w, w - u],
                "duplicate" => [u, u, w],
                "rail" => [u, -2048, w],
                "flat" => [u, 0, w],
                _ => [u, v, w],
            };
            b.sample = delta.map(|x| (2048 + x) as u16);
            b.sensor.raw = (tick * 4096 / 4800) as u16;
            b.step(&mut s);
        }
        assert!(b.active && s.report.is_none());
        let reply = b.run(&mut s, b"");
        assert!(!reply.contains("U=CS"), "{fault}\n{reply}");
        let confidence = if matches!(fault, "tie" | "duplicate") {
            "LOW"
        } else {
            "N/A"
        };
        assert!(
            reply.contains(&std::format!("Confidence       : {confidence}")),
            "{fault}\n{reply}"
        );
    }
}

#[test]
fn weak_means_from_reported_measurements_keep_zero_and_never_arm_next_phase() {
    // 提示された min/max/avg と最終値を再現する合成系列。
    for (cmd, zero, delta, expected) in [
        (
            "0.5",
            [2017, 2018, 2019],
            [
                [-6, 2, -1, 0, -1, 0, 0, 0],
                [1, -4, -4, -4, -4, -4, -3, -5],
                [-5, 2, 1, 0, 0, 0, 0, 0],
            ],
            "[-750, -3375, -250]",
        ),
        (
            "1.0",
            [2017, 2019, 2019],
            [
                [2, -2, -1, -1, -1, -1, -1, -7],
                [2, -1, -1, -1, -1, 0, 0, -5],
                [10, -2, 1, 1, 1, 1, 0, 0],
            ],
            "[-1500, -875, 1500]",
        ),
    ] {
        let mut s = Shell::new();
        let mut b = MockBoard {
            sample: zero,
            ..MockBoard::default()
        };
        b.run(&mut s, b"pwm_init 7 20\rcurrent_config 150 150 150 300\r");
        b.zero(&mut s);
        b.run(&mut s, std::format!("current_test {cmd}\r").as_bytes());
        b.settle(&mut s);
        for (n, _) in delta[0].iter().enumerate() {
            b.sample = core::array::from_fn(|i| (i32::from(zero[i]) + delta[i][n]) as u16);
            b.step(&mut s);
        }
        b.now += SECOND;
        let r = b.run(&mut s, b"foc_info\rfoc_trial 30\r");
        assert!(r.contains("WARN TestSignal") && r.contains(expected), "{r}");
        assert!(r.contains("zero=Some(") && r.contains("pass current_test first"));
        assert!(b.phases_low(false) && b.enables == 1);
    }
}

#[test]
fn ti_current_matrix_uses_original_inputs_and_keeps_both_trip_checks() {
    assert_eq!(current::drv8316_ma([1000, -500, -500]), [1017, -449, -507]);
    assert_eq!(current::drv8316_ma([-1000, 500, 500]), [-1017, 449, 507]);
    for delta in [[990, -495, -495], [-120, -881, 1001]] {
        let (mut s, mut b) = running();
        b.sample = delta.map(|v| (2048 + v) as u16);
        b.current_step(&mut s);
        assert!(b.phases_low(false));
        assert!(b.run(&mut s, b"foc_info\r").contains("Some(Overcurrent)"));
    }
}

impl MockBoard {
    fn advance_us(&mut self, s: &mut Shell, us: u64) {
        self.now += (SECOND / 1_000_000) * us;
        for _ in 0..20 {
            s.poll(self);
        }
    }
}

fn verified(timing: Timing) -> (Shell, MockBoard) {
    let (mut s, mut b) = configured();
    let khz = timing.pwm_hz() / 1000;
    let r = b.run(
        &mut s,
        std::format!("pwm_init 7 {khz}\radc_sync_test\rcurrent_config 150 150 150 300\r")
            .as_bytes(),
    );
    assert!(
        r.contains("ADC sync OK") && b.timing == timing && b.phases_low(false),
        "{r}"
    );
    b.zero(&mut s);
    let r = b.run(&mut s, b"current_test 0.5\r");
    assert!(r.contains(&std::format!("edge_ns={}", 5000 / khz)), "{r}");
    let us = 1_000_000 / u64::from(timing.sample_hz());
    for phase in 0..3 {
        if phase != 0 {
            b.advance_us(&mut s, 50000);
        }
        b.settle(&mut s);
        assert!(b.active && b.duty[phase] == 2727);
        b.sample = [2042; 3];
        b.sample[phase] = 2060;
        for _ in 0..2000 / us {
            b.advance_us(&mut s, us);
        }
        assert!(b.phases_low(false));
        b.sample = [2048; 3];
    }
    let r = b.run(&mut s, b"foc_info\rfoc_trial 30\r");
    assert!(
        r.contains("Current test OK")
            && r.contains("wiring_ok=true aligned=false")
            && r.contains("run foc_align first"),
        "{r}"
    );
    b.sensor.raw = 3500;
    b.run(&mut s, b"foc_align 100\r");
    b.settle(&mut s);
    for tick in 1..=2502 {
        let progress = (tick - 1000_i32).clamp(0, 1000);
        b.sensor.raw = (3500 + 585 * progress / 1000) as u16;
        let theta = core::f64::consts::TAU * f64::from(progress) / 1000.0;
        b.sample = [0, 1, 2].map(|i| {
            (2048.0
                + 18.6 * f64::from(tick.min(1000)) / 1000.0
                    * (theta - core::f64::consts::TAU * f64::from(i) / 3.0).cos())
            .round() as u16
        });
        for _ in 0..5 {
            b.advance_us(&mut s, 200);
        }
    }
    let r = b.run(&mut s, b"foc_info\r");
    assert!(r.contains("aligned=true") && b.phases_low(false), "{r}");
    b.sample = [2048; 3];
    (s, b)
}

#[test]
fn three_rates_same_pulse_and_bidirectional_trials_with_encoder_wrap() {
    for timing in [Timing::Khz5, Timing::Khz10, Timing::Khz20] {
        let (mut s, mut b) = verified(timing);
        for sign in [1, -1] {
            b.run(&mut s, std::format!("foc_trial {}\r", sign * 30).as_bytes());
            b.settle(&mut s);
            assert!(b.active);
            let start = i32::from(b.sensor.raw);
            for ms in 1..=2000 {
                b.sensor.raw = (start + sign * ms / 2).rem_euclid(4096) as u16;
                let theta =
                    core::f64::consts::TAU * f64::from(i32::from(b.sensor.raw) - 4085) * 7.0
                        / 4096.0;
                b.sample = [0, 1, 2].map(|i| {
                    (2048.0
                        - 5.58
                            * f64::from(sign)
                            * (theta - core::f64::consts::TAU * f64::from(i) / 3.0).sin())
                    .round() as u16
                });
                for _ in 0..5 {
                    b.advance_us(&mut s, 200);
                }
                if ms == 200 {
                    let r = b.run(&mut s, b"foc_info\r");
                    assert!(
                        r.contains("corrected_mA=Some")
                            && r.contains(&std::format!("ref_dq_mA=[0, {}]", sign * 30)),
                        "{r}"
                    );
                }
            }
            let r = b.run(&mut s, b"");
            assert!(
                b.phases_low(false)
                    && r.contains("Trial complete")
                    && r.contains(&std::format!("peak_rpm={}", sign * 7)),
                "{r}"
            );
            b.sample = [2048; 3];
        }
    }
}

#[test]
fn trial_stops_on_abnormal_feedback_and_emergency() {
    for fault in [
        "Overspeed",
        "Reverse",
        "Stall",
        "Magnet",
        "Overcurrent",
        "ADC DMA error",
        "^C",
    ] {
        let (mut s, mut b) = verified(Timing::Khz5);
        if fault == "Magnet" {
            b.sensor.status = 0x33;
        }
        let mut r = b.run(&mut s, b"foc_trial 30\r");
        b.settle(&mut s);
        if fault == "Magnet" {
            assert!(b.phases_low(false));
        }
        b.sample = [2048, 2053, 2043];
        match fault {
            "Overspeed" => b.sensor.raw = 50,
            "Reverse" => b.sensor.raw -= 12,
            "Overcurrent" => b.sample = [2104, 2020, 2020],
            "ADC DMA error" => b.fault = Some("ADC DMA error"),
            "^C" => b.rx = Some(Ok(3)),
            _ => {}
        }
        for _ in 0..2600 {
            b.advance_us(&mut s, 200);
            if !b.active {
                break;
            }
        }
        r += &b.run(&mut s, b"foc_info\r");
        assert!(b.phases_low(false) && r.contains(fault), "{fault} {r}");
    }
}

#[test]
fn ident_records_bipolar_voltage_and_only_prints_after_all_pulses() {
    let (mut s, mut b) = configured();
    b.sensor.raw = 4094;
    b.sensor.status = 0x33;
    b.feed(&mut s, b"motor_ident 8970\r\n");
    let watermark = b.output.len();
    for _ in 0..32000 {
        if !s.motor.identifying() {
            break;
        }
        assert_eq!(b.output.len(), watermark);
        b.sensor.raw = if b.en { 1 } else { 4094 };
        let step = if b.active { b.duty[0] as i32 - 2700 } else { 0 };
        b.sample = [step * 2, -step, -step].map(|v| (2048 + v) as u16);
        b.advance_us(&mut s, 50);
    }
    assert!(b.phases_low(false) && !s.motor.identifying());
    assert_eq!(b.enables, 24, "{}", b.output);
    assert_eq!(b.timing, Timing::Khz20);
    b.blocked = true;
    for _ in 0..1000 {
        s.poll(&mut b);
    }
    assert_eq!(s.uart.tx_overflows, 0);
    b.blocked = false;
    for _ in 0..50000 {
        s.poll(&mut b);
        if s.tx.len == 0 && s.report.is_none() {
            break;
        }
    }
    assert!(b.output.contains("WARN AS5600 weak magnet") && b.output.ends_with(PROMPT));
    let mut lines = b.output.lines().skip_while(|r| !r.starts_with("time_us,"));
    assert_eq!(
        lines.next(),
        Some(
            "time_us,pwm_hz,vbus_mV,duty_u,duty_v,duty_w,adc_u,adc_v,adc_w,iu_mA,iv_mA,iw_mA,angle_raw,u_step_mV,sum_mA,warning"
        )
    );
    let mut last = 0;
    for (hz, n, us) in [(5000, 5, 400), (10000, 5, 400), (20000, 8, 250)] {
        for step in [14, -14, 27, -27, 41, -41, 54, -54] {
            for i in 0..3 + 2 * n {
                let line = lines.next().unwrap();
                let row: std::vec::Vec<i32> = line
                    .strip_suffix(",-")
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert!(row[0] > last);
                if i > 0 {
                    assert_eq!(row[0] - last, us);
                }
                last = row[0];
                let d: i32 = if (3..3 + n).contains(&i) { step } else { 0 };
                assert_eq!(
                    &row[1..],
                    &[
                        hz,
                        8970,
                        2700 + d,
                        2700,
                        2700,
                        2048 + 2 * d,
                        2048 - d,
                        2048 - d,
                        2 * d,
                        -d,
                        -d,
                        1,
                        (d * 8970 + d.signum() * 2700) / 5400,
                        0
                    ]
                );
            }
        }
    }
    assert_eq!(lines.next(), Some(PROMPT));
    assert!(b.run(&mut s, b"foc_info\r").contains("zero=Some("));
}

#[test]
fn ident_rejects_uncalibrated_and_aborts_even_when_uart_is_blocked() {
    let mut s = Shell::new();
    let mut b = MockBoard::default();
    assert!(
        b.run(
            &mut s,
            b"pwm_init 7 10\rcurrent_config 150 150 150 300\rmotor_ident\r"
        )
        .contains("current_zero first")
    );
    assert!(b.phases_low(false));
    for fault in [
        "^C",
        "cancelled",
        "Overcurrent",
        "ADC DMA error",
        "PhaseSum",
        "Motion",
        "Magnet",
        "I2c",
        "Deadline",
        "Pwm",
        "ZeroDrift",
    ] {
        let (mut s, mut b) = configured();
        b.blocked = true;
        b.feed(&mut s, b"motor_ident\r");
        if fault == "ZeroDrift" {
            b.sample = [2248, 1948, 1948];
        }
        for _ in 0..130 {
            b.advance_us(&mut s, 50);
        }
        if fault != "ZeroDrift" {
            assert!(b.active && b.duty[0] > 2700);
        }
        match fault {
            "^C" => b.rx = Some(Ok(3)),
            "cancelled" => b.feed(&mut s, b"foc_stop\r"),
            "Overcurrent" => b.sample = [3048, 1548, 1548],
            "PhaseSum" => b.sample = [2048, 2448, 2048],
            "Motion" => b.sensor.raw = 9,
            "Magnet" => b.sensor.status = 0,
            "I2c" => b.sensor.nack = true,
            "ADC DMA error" => b.fault = Some("ADC DMA error"),
            "Deadline" => b.now += SECOND / 1000,
            "Pwm" => b.duty[0] += 1,
            _ => {}
        }
        for _ in 0..30 {
            b.advance_us(&mut s, 50);
        }
        assert!(b.phases_low(false) && b.timing == Timing::Khz20, "{fault}");
        b.blocked = false;
        let r = b.run(&mut s, b"foc_info\r");
        assert!(r.contains(fault), "{fault} {r}");
        if matches!(fault, "^C" | "cancelled") {
            assert!(!r.contains("time_us,"));
            continue;
        }
        assert!(
            r.contains("zero=None") && r.contains("Ident partial") && r.contains("time_us,pwm_hz"),
            "{fault} {r}"
        );
        match fault {
            "PhaseSum" => {
                assert!(
                    r.contains("stage=Step")
                        && r.contains(
                            "pwm_hz=5000 compare_UVW=[2714, 2700, 2700] u_step_mV=23 rows=4"
                        )
                );
                assert!(r.contains("ADC=[2048, 2448, 2048] UVW_mA=[0, 400, 0] sum_mA=400"));
                assert!(r.contains(",2048,2448,2048,0,400,0,0,23,400,STOP_PhaseSum"));
            }
            "ADC DMA error" => assert!(r.contains("rows=3") && r.contains("Fault ADC=N/A")),
            "ZeroDrift" => assert!(
                r.contains("stage=Preflight")
                    && r.contains(",0,0,0,2248,1948,1948,200,-100,-100,0,0,0,STOP_ZeroDrift")
            ),
            "Overcurrent" => {
                assert!(r.contains(",3048,1548,1548,1000,-500,-500,0,23,0,STOP_Overcurrent"))
            }
            _ => {}
        }
    }
}

#[test]
fn ident_checks_neutral_pwm_baseline_before_applying_the_step() {
    let (mut s, mut b) = configured();
    b.feed(&mut s, b"motor_ident\r");
    b.advance_us(&mut s, 0);
    b.settle(&mut s);
    assert!(b.pwm_ok([2700; 3]));
    b.sample = [2248, 1948, 1948];
    for _ in 0..30 {
        b.advance_us(&mut s, 50);
        assert!(b.duty == [2700; 3] || b.phases_low(false));
    }
    assert!(b.phases_low(false));
    let r = b.run(&mut s, b"foc_info\r");
    assert!(r.contains("ZeroDrift") && r.contains("zero=None"));
}

#[test]
fn open_loop_always_uses_twenty_khz_after_diagnostic_rates() {
    for (khz, timeout) in [(5, 250), (10, 150), (20, 100)] {
        let (mut s, mut b) = configured();
        let r = b.run(
            &mut s,
            std::format!("pwm_init 7 {khz}\rfoc_start 20 20\r").as_bytes(),
        );
        assert!(r.contains(&std::format!("timeout_us={timeout}")));
        assert_eq!(b.timing, Timing::Khz20);
        b.settle(&mut s);
        for _ in 0..1000 {
            b.advance_us(&mut s, 100);
        }
        assert!(b.active && b.duty.iter().all(|&v| v <= MAX_COMPARE));
        let r = b.run(&mut s, b"adc_stat\rfoc_stop\rpwm_init 7 15\r");
        assert!(r.contains("count=400 ") && r.contains("error:"));
        assert!(b.phases_low(false));
        assert_eq!(b.timing, Timing::Khz20);
    }
}

// PWM 比較値を三相電圧に戻し、RL・逆起電力・慣性・粘性摩擦を積分する。
// 定数は回帰試験用の仮定。実測済みのモーター定数ではない。
#[derive(Default)]
struct Rotor {
    position: f64,
    speed: f64,
    amps: [f64; 3],
    dead_counts: u32,
    gravity_nm: f64,
}

impl Rotor {
    fn run(&mut self, s: &mut Shell, b: &mut MockBoard, ms: usize) {
        self.run_with_resistance(s, b, ms, 2.0);
    }

    fn run_with_resistance(&mut self, s: &mut Shell, b: &mut MockBoard, ms: usize, ohms: f64) {
        use core::f64::consts::TAU;
        const DT: f64 = 0.0001;
        for _ in 0..ms * 10 {
            let neutral = f64::from(b.duty.iter().sum::<u32>()) / 3.0;
            let span = b.duty.iter().max().unwrap() - b.duty.iter().min().unwrap();
            let scale = f64::from(span.saturating_sub(self.dead_counts)) / f64::from(span.max(1));
            let mut torque = -self.gravity_nm * self.position.sin();
            for (i, a) in self.amps.iter_mut().enumerate() {
                let v = 9.0 * scale * (f64::from(b.duty[i]) - neutral) / 5400.0;
                let k = -0.05 * (7.0 * self.position - TAU * i as f64 / 3.0).sin();
                if b.active {
                    *a += (v - ohms * *a - k * self.speed) * DT / 0.002;
                } else {
                    *a = 0.0;
                }
                torque += k * *a;
                b.sample[i] = (2048.0 + *a * 0.150 * 4095.0 / 3.3).round() as u16;
            }
            self.speed += (torque - 0.00015 * self.speed) * DT / 0.00001;
            self.position += self.speed * DT;
            b.sensor.raw = (151.0 - self.position * 4096.0 / TAU)
                .round()
                .rem_euclid(4096.0) as u16;
            b.advance_us(s, 100);
        }
    }
}

#[test]
fn swing_zero_is_passive_and_separate_from_electrical_alignment() {
    let (mut s, mut b) = configured();
    let en = b.en_rises;
    b.sensor.raw = 4094;
    assert!(
        b.run(&mut s, b"foc_pos_zero\r")
            .contains("Position zero recorded")
    );
    assert!(b.run(&mut s, b"foc_swing 45 4\r").contains("foc_offset"));
    b.run(&mut s, b"foc_dir -1\rfoc_offset 1234\rfoc_pos_zero\r");
    let info = b.run(&mut s, b"foc_info\r");
    assert!(
        info.contains("raw=4094") && info.contains("offset_cdeg=Some(1234)"),
        "{info}"
    );
    for args in ["", "0 4", "181 4", "45 0", "-45 4", "45 -4", "45 4 extra"] {
        let result = b.run(&mut s, std::format!("foc_swing {args}\r").as_bytes());
        assert!(result.contains("error:"), "{result}");
    }
    assert_eq!(b.en_rises, en);
    assert!(b.phases_low(false));

    b.sensor.raw = 2;
    b.run(&mut s, b"foc_swing 45 4\r");
    assert!(b.en && !b.active);
    b.settle(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    // 方向 -1、折り返して -4 count。D 項は 0 から開始。
    assert!(info.contains("target_mA=1 ref_dq_mA=[0, 1]"), "{info}");
    for cmd in [
        "foc_pos_zero",
        "foc_start 20",
        "foc_current 20",
        "foc_swing 30 2",
    ] {
        assert!(
            b.run(&mut s, std::format!("{cmd}\r").as_bytes())
                .contains("foc_stop first")
        );
    }
    b.run(&mut s, b"foc_stop\rfoc_swing 45 4\r");
    assert!(b.en && !b.active);
    b.feed(&mut s, &[3]);
    assert!(b.phases_low(false));
    b.sensor.status = 0;
    assert!(b.run(&mut s, b"foc_pos_zero\r").contains("Magnet"));
    assert!(b.phases_low(false));
}

#[test]
fn swing_wrap_one_count_and_return_keep_the_restoring_sign() {
    for direction in [-1, 1] {
        for delta in [-1, 1] {
            let (mut s, mut b) = configured();
            let zero = if delta == 1 { 4095 } else { 0 };
            b.sensor.raw = zero;
            b.run(
                &mut s,
                std::format!(
                    "experiment on\rfoc_dir {direction}\rfoc_offset 32634\rfoc_pos_zero\r\
                     foc_pos_pd 12 0.4\rfoc_swing 45 100\r"
                )
                .as_bytes(),
            );
            b.settle(&mut s);
            // 1 ms 時点の目標は 0。1 count の P は 1.044 mA、D は 2 mA。
            b.sensor.raw = 4095 - zero;
            b.current_step(&mut s);
            b.current_step(&mut s);
            let info = b.run(&mut s, b"foc_info\r");
            let expected = -3 * direction * delta;
            assert!(
                info.contains(&std::format!("target_mA={expected} ")),
                "{info}"
            );
            b.sensor.raw = zero;
            b.current_step(&mut s);
            b.current_step(&mut s);
            let info = b.run(&mut s, b"foc_info\r");
            assert!(b.active && info.contains("target_mA=0 "), "{info}");
            b.run(&mut s, b"foc_stop\r");
            assert!(b.phases_low(false));
        }
    }
}

#[test]
fn foc_pos_pd_updates_swing_without_changing_current_foc() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"experiment on\rfoc_offset 0\rfoc_pos_zero\r");
    b.sensor.raw = 512; // 真下から +45 度。最初の 1 ms は目標が 0.001 度単位で 0。
    b.run(&mut s, b"foc_swing 1 100\r");
    b.settle(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    assert!(info.contains("target_mA=-180 "), "{info}");

    let reply = b.run(&mut s, b"foc_pos_pd 8 0.2\r");
    assert!(reply.contains("pos_kp=8.000 pos_kd=0.200"), "{reply}");
    b.current_step(&mut s);
    b.current_step(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    assert!(b.active && info.contains("target_mA=-360 "), "{info}");
    assert!(
        info.contains(
            "kp=1000 ki=20000 limit_bp=2000 pwm_Hz=20000 current_Hz=2000 encoder_Hz=1000"
        ),
        "{info}"
    );

    b.run(&mut s, b"foc_stop\rfoc_pos_pd 4.5 0.125\r");
    for args in [
        "8",
        "-1 0",
        "8 -1",
        "8 0.0001",
        "8 0.2x",
        "8 0.2 extra",
        "4294967.296 0",
    ] {
        let reply = b.run(&mut s, std::format!("foc_pos_pd {args}\r").as_bytes());
        assert!(reply.contains("error:"), "{reply}");
    }
    assert!(b.phases_low(false));
    b.run(&mut s, b"foc_swing 1 100\r");
    b.settle(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    assert!(info.contains("target_mA=-203 "), "{info}");
    // 8 count の移動でフィルター後は 43 度/s。D 項は -5.375 mA。
    b.sensor.raw += 8;
    b.current_step(&mut s);
    b.current_step(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    assert!(info.contains("target_mA=-211 "), "{info}");
    b.run(&mut s, b"foc_stop\r");
    assert!(b.phases_low(false));
}

#[test]
fn experiment_swing_accepts_manual_offset_without_alignment() {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: [2048; 3],
        ..MockBoard::default()
    };
    b.sensor.status = 0x33;
    b.sensor.raw = 151;
    b.run(
        &mut s,
        b"experiment on\rpwm_init 7 20\rcurrent_config 150 150 150 300\r",
    );
    assert!(
        b.run(&mut s, b"foc_swing 45 4\r")
            .contains("current_zero first")
    );
    b.zero(&mut s);
    b.run(&mut s, b"foc_dir -1\rfoc_offset 1234\r");
    assert!(
        b.run(&mut s, b"foc_swing 45 4\r")
            .contains("foc_pos_zero first")
    );
    b.run(&mut s, b"foc_pos_zero\r");
    assert!(b.phases_low(false));

    let start = b.run(&mut s, b"foc_swing 45 4\r");
    assert!(b.en && !b.active, "{start}");
    b.settle(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    assert!(
        b.active && info.contains("FOC Current enabled=true stage=Pwm"),
        "{info}"
    );
    assert!(
        info.contains("direction=-1") && info.contains("offset_cdeg=Some(1234)"),
        "{info}"
    );
    assert!(info.contains("target_mA=0 ref_dq_mA=[0, 0]"), "{info}");
    b.run(&mut s, b"foc_stop\r");
    // 手動設定を許可するのは振り子運転だけ。方向変更後はオフセットを再設定する。
    assert!(
        b.run(&mut s, b"foc_current 100\r")
            .contains("foc_align first")
    );
    assert!(
        b.run(&mut s, b"foc_dir 1\rfoc_swing 45 4\r")
            .contains("foc_offset")
    );
    assert!(b.phases_low(false));
}

#[test]
fn swing_starts_in_current_foc_and_repeats_from_rest() {
    let (mut s, mut b) = configured();
    b.sensor.status = 0x33;
    b.run(
        &mut s,
        b"experiment on\rpwm_init 7 20\rcurrent_config 150 150 150 300\r",
    );
    b.zero(&mut s);
    let mut motor = Rotor::default();
    b.run(&mut s, b"foc_align\r");
    motor.run(&mut s, &mut b, 2700);
    assert!(b.phases_low(false));
    assert!(
        b.run(&mut s, b"foc_swing 45 4\r")
            .contains("foc_pos_zero first")
    );

    // 取り付け後、真下で静止。逆向きの AS5600 は正側で 0 をまたぐ。
    motor = Rotor {
        gravity_nm: 0.0005,
        ..Rotor::default()
    };
    motor.run(&mut s, &mut b, 1);
    let rises = b.en_rises;
    let zero = b.run(&mut s, b"foc_pos_zero\r");
    assert!(zero.contains("Position zero recorded"), "{zero}");
    assert_eq!(b.en_rises, rises);
    b.run(&mut s, b"foc_swing 45 4\r");
    assert!(b.en && !b.active);
    b.settle(&mut s);
    let info = b.run(&mut s, b"foc_info\r");
    assert!(
        info.contains("FOC Current enabled=true stage=Pwm") && info.contains("direction=-1"),
        "{info}"
    );
    assert!(
        info.contains("target_mA=0 ref_dq_mA=[0, 0]") && info.contains("Udq_bp=[0, 0]"),
        "{info}"
    );
    assert!(
        info.contains(
            "kp=1000 ki=20000 limit_bp=2000 pwm_Hz=20000 current_Hz=2000 encoder_Hz=1000"
        ),
        "{info}"
    );
    for expected in [45.0, 0.0, -45.0, 0.0, 45.0, 0.0, -45.0, 0.0] {
        motor.run(&mut s, &mut b, 1000);
        let info = b.run(&mut s, b"foc_info\r");
        let degrees = motor.position.to_degrees();
        assert!(
            b.active && (degrees - expected).abs() < 10.0,
            "{degrees} vs {expected}: {info}"
        );
    }
    assert_eq!(b.en_rises, rises + 1);
    b.run(&mut s, b"foc_stop\r");
    assert!(b.phases_low(false));
    let info = b.run(&mut s, b"foc_current 30\rfoc_info\r");
    assert!(info.contains("target_mA=30"), "{info}");
    b.run(&mut s, b"foc_current 0\r");
    assert!(b.phases_low(false));
}

fn voltage_start_for_handoff() -> (Shell, MockBoard) {
    let (mut s, mut b) = (
        Shell::new(),
        MockBoard {
            sample: [2048; 3],
            ..MockBoard::default()
        },
    );
    b.sensor.status = 0x33;
    b.run(
        &mut s,
        b"experiment on\rpwm_init\rcurrent_config 150 150 150 300\r",
    );
    b.zero(&mut s);
    b.run(&mut s, b"foc_start 20\r");
    b.settle(&mut s);
    (s, b)
}

#[test]
fn voltage_to_current_keeps_running_and_uses_the_starting_field() {
    let (mut s, mut b) = voltage_start_for_handoff();
    // 20% の静止磁界で 300 mA 未満となる模擬負荷。センサーは逆方向。
    let mut rotor = Rotor::default();
    rotor.run_with_resistance(&mut s, &mut b, 1800, 8.0);
    assert!(b.active && rotor.speed > 1.0, "{}", b.output);
    let before = b.run(&mut s, b"foc_info\r");
    assert!(
        before.contains("FOC OpenLoop enabled=true")
            && before.contains("offset_cdeg=Some(")
            && before.contains("pwm_Hz=20000 current_Hz=4000"),
        "{before}"
    );
    let (en, arms, duty) = (b.en_rises, b.enables, b.duty);
    let start = b.run(&mut s, b"foc_current 100\r");
    assert!(!start.contains("error:"), "{start}");
    assert!(b.pwm_ok(duty));
    b.current_step(&mut s);
    assert!(b.pwm_ok(duty));
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        r.contains("FOC Current enabled=true")
            && r.contains("pwm_Hz=20000 current_Hz=2000")
            && r.contains("direction=-1")
            && r.contains("aligned=true"),
        "{r}"
    );
    let offset = r
        .split("offset_cdeg=Some(")
        .nth(1)
        .unwrap()
        .split(')')
        .next()
        .unwrap()
        .parse::<i32>()
        .unwrap();
    let expected = field::cdeg((-151 * 7 * 48_i32).rem_euclid(field::TURN));
    assert!((offset - expected).abs() < 500, "{r}");
    rotor.run_with_resistance(&mut s, &mut b, 1000, 8.0);
    assert!(b.active && rotor.speed > 1.0, "{}", b.output);
    assert_eq!((b.en_rises, b.enables), (en, arms));
    rotor.run_with_resistance(&mut s, &mut b, 1000, 8.0);
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        b.active && r.contains("target_mA=100 ref_dq_mA=[0, 100]") && r.contains("aligned=true"),
        "{r}"
    );
    b.run(&mut s, b"foc_current -100\r");
    rotor.run_with_resistance(&mut s, &mut b, 1000, 8.0);
    assert!(b.active && rotor.speed < -1.0, "{}", b.output);
    assert_eq!((b.en_rises, b.enables), (en, arms));
    b.run(&mut s, b"foc_stop\r");
    assert!(b.phases_low(false));
}

#[test]
fn handoff_needs_static_and_live_angles_and_keeps_logging_and_stop() {
    for case in [
        "no base", "magnet", "nack", "trip", "stop", "ctrl-c", "blend",
    ] {
        let (mut s, mut b) = voltage_start_for_handoff();
        if case == "no base" {
            b.sensor.status = 0x13;
        }
        for tick in 0..6400 {
            b.sensor.raw = if tick < 4000 {
                if tick % 2 == 0 { 4095 } else { 1 }
            } else {
                300
            };
            b.step(&mut s);
        }
        assert!(b.active);
        b.sensor.status = if case == "magnet" { 0x13 } else { 0x33 };
        b.sensor.nack = case == "nack";
        let mut prior = b.duty;
        let mut r = b.run(&mut s, b"foc_current 100\r");
        if case == "no base" {
            assert!(r.contains("no starting angle") && b.active, "{r}");
            continue;
        }
        if matches!(case, "magnet" | "nack") {
            r += &b.run(&mut s, b"foc_info\r");
            assert!(
                b.phases_low(false)
                    && r.contains("offset_cdeg=None")
                    && !r.contains("FOC Current enabled=true"),
                "{case} {r}"
            );
            continue;
        }
        b.current_step(&mut s);
        assert!(b.pwm_ok(prior));
        match case {
            "trip" => {
                b.sample = [2104, 2020, 2020];
                b.current_step(&mut s);
                assert!(b.active);
                assert!(
                    b.run(&mut s, b"foc_stop\r")
                        .contains("Current trace Overcurrent")
                );
            }
            "stop" => b.feed(&mut s, b"foc_stop\r"),
            "ctrl-c" => b.feed(&mut s, b"\x03"),
            "blend" => {
                for _ in 0..40 {
                    b.current_step(&mut s);
                    for (v, last) in b.duty.into_iter().zip(prior) {
                        assert!(v.abs_diff(last) < 45, "{prior:?} -> {:?}", b.duty);
                    }
                    prior = b.duty;
                }
                assert!(b.active && b.duty.iter().all(|&v| v <= MAX_COMPARE));
                let span = b.duty.iter().max().unwrap() - b.duty.iter().min().unwrap();
                assert!(span > PERIOD / 5 && span <= PERIOD * 35 / 100, "{prior:?}");
                continue;
            }
            _ => unreachable!(),
        }
        assert!(b.phases_low(false));
    }
}

#[test]
fn experiment_current_drives_free_rotor_both_ways_from_pwm_feedback() {
    for khz in [5, 10, 20] {
        let mut s = Shell::new();
        let mut b = MockBoard {
            sample: [2048; 3],
            ..MockBoard::default()
        };
        b.sensor.status = 0x33;
        let mut motor = Rotor {
            position: 0.27,
            dead_counts: 14,
            ..Rotor::default()
        };
        b.run(
            &mut s,
            std::format!("experiment on\rpwm_init 7 {khz}\rcurrent_config 150 150 150 300\r")
                .as_bytes(),
        );
        b.zero(&mut s);
        // 実機で配線確認済み。リセット後の配線テストや再校正を挟まない。
        let begin = b.run(&mut s, b"foc_align\r");
        assert!(begin.contains("Align 150 mA"), "{begin}");
        motor.run(&mut s, &mut b, 2700);
        let report = b.run(&mut s, b"foc_info\r");
        assert!(
            report.contains("aligned=true")
                && report.contains("direction=-1")
                && report.contains("limit_bp=2000")
                && begin.contains("WARN AS5600"),
            "{report}"
        );
        assert!(
            b.phases_low(false) && report.contains("Aligned, outputs disabled"),
            "{report}"
        );
        assert!(!report.contains("Tracking"), "{report}");
        for sign in [1, -1] {
            let before = motor.position;
            let start = b.run(
                &mut s,
                std::format!("foc_current {}\r", sign * 30).as_bytes(),
            );
            assert!(!start.contains("WARN AS5600"));
            motor.run(&mut s, &mut b, 1000);
            let report = b.run(&mut s, b"foc_info\r");
            assert!(
                b.active && report.contains("FOC Current enabled=true"),
                "{report}"
            );
            assert!(motor.speed * f64::from(sign) > 0.1, "{report}");
            motor.run(&mut s, &mut b, 1300);
            let report = b.run(&mut s, b"foc_info\r");
            assert!(
                b.active
                    && report.contains("FOC Current enabled=true")
                    && !report.contains("Trial complete"),
                "{report}"
            );
            assert!(
                (motor.position - before) * f64::from(sign) > 0.5,
                "{report}"
            );
        }
    }
}

#[test]
fn experiment_defaults_ramp_and_allow_explicit_overrides() {
    let (mut s, mut b) = (Shell::new(), MockBoard::default());
    let r = b.run(&mut s, b"experiment on\rpwm_init\rfoc_info\r");
    assert!(b.phases_low(false) && b.timing == Timing::Khz20);
    assert!(
        r.contains("kp=1000 ki=20000 limit_bp=2000 pwm_Hz=20000"),
        "{r}"
    );
    assert!(b.run(&mut s, b"foc_start 20\r").contains("target_amp=20%"));
    b.settle(&mut s);
    assert!(b.pwm_ok([2700; 3]));
    for amp in [1000, 2000] {
        for _ in 0..2000 {
            b.step(&mut s);
        }
        assert!(b.pwm_ok(field::extend_low_window(voltage::phases(0, amp))));
    }
    b.run(
        &mut s,
        b"foc_stop\rpwm_init 7 10\rcurrent_pi 500 6000\rfoc_limit 8\r",
    );
    let r = b.run(&mut s, b"experiment on\rfoc_info\rfoc_start 20 3\r");
    assert!(
        r.contains("kp=500 ki=6000 limit_bp=800 pwm_Hz=10000") && r.contains("target_amp=3%"),
        "{r}"
    );
    let r = b.run(
        &mut s,
        b"foc_stop\rexperiment off\rpwm_init\rfoc_info\rfoc_start 20\r",
    );
    assert!(
        r.contains("kp=200 ki=2000 limit_bp=200 pwm_Hz=20000") && r.contains("target_amp=2%"),
        "{r}"
    );
}

#[test]
fn phase_sum_uses_corrected_consecutive_samples_and_keeps_overcurrent_log() {
    for trip in [[2104, 2020, 2020], [2103, 2021, 2020]] {
        let (mut s, mut b) = voltage_start_for_handoff();
        // 補正前 81 mA、補正後 65 mA は 75 mA 以内。連続判定を解除する。
        for _ in 0..5 {
            b.sample = [2023, 2048, 2088];
            b.step(&mut s);
        }
        // 補正前 70 mA、補正後 84 mA。2 回で戻れば記録しない。
        for _ in 0..2 {
            b.sample = [2085, 2048, 2024];
            b.step(&mut s);
            b.step(&mut s);
            b.sample = [2023, 2048, 2088];
            b.step(&mut s);
        }
        assert!(b.active);
        // 一方は補正前、他方は補正後だけ 300 mA 以上。
        b.sample = trip;
        b.step(&mut s);
        assert!(b.active);
        let r = b.run(&mut s, b"foc_stop\r");
        assert!(
            r.contains("Current trace Overcurrent")
                && r.contains("scans=3 ")
                && !r.contains("PhaseSum"),
            "{r}"
        );
    }
}

#[test]
fn measured_phase_sum_records_history_without_interrupting_voltage_to_current() {
    let (mut s, mut b) = voltage_start_for_handoff();
    b.run(&mut s, b"foc_amp 10\r");
    for n in 0..6400 {
        b.sensor.raw = if n < 4000 { 3900 } else { 300 };
        b.step(&mut s);
    }
    let mut duties = std::vec::Vec::new();
    for i in 0..33 {
        duties.push(b.duty);
        b.sample = if i < 30 {
            [2048, 2048 + i, 2048 - i]
        } else {
            [2085, 2046, 2047]
        };
        b.step(&mut s);
    }
    let r = b.run(&mut s, b"adc_read\r");
    assert!(
        r.contains("UVW_mA=[199, -11, -5] sum_mA=183")
            && r.contains("corrected_mA=[199, -3, -4] corrected_sum_mA=192"),
        "{r}"
    );
    let starts = b.en_rises;
    b.run(&mut s, b"foc_current 100\r");
    for _ in 0..300 {
        b.step(&mut s);
    }
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        b.active
            && b.en_rises == starts
            && r.contains("FOC Current enabled=true")
            && !r.contains("Current trace")
            && !r.contains("PhaseSum"),
        "{r}"
    );
    b.blocked = true;
    b.feed(&mut s, b"foc_stop\r");
    for _ in 0..100 {
        s.poll(&mut b);
    }
    assert!(b.phases_low(false) && s.uart.tx_overflows == 0);
    b.blocked = false;
    let report = b.run(&mut s, b"");
    assert!(
        report.contains("Current trace PhaseSum pwm_Hz=20000 trigger_cnt=4212"),
        "{report}"
    );
    let rows: std::vec::Vec<_> = report
        .lines()
        .skip_while(|l| !l.starts_with("index,"))
        .skip(1)
        .take_while(|l| l.contains(','))
        .collect();
    assert_eq!(rows.len(), 33, "{report}");
    let mut previous = 0;
    for (i, row) in rows.iter().enumerate() {
        let fields: std::vec::Vec<_> = row.split(',').collect();
        assert_eq!(fields.len(), 19);
        assert_eq!(fields[0].parse::<i32>().unwrap(), i as i32 - 32);
        let time = fields[1].parse::<u64>().unwrap();
        if i > 0 {
            assert_eq!(time - previous, 250);
        }
        previous = time;
        assert_eq!(fields[2], "5196");
        assert!(fields[3].parse::<u32>().unwrap() >= 972);
        assert_eq!(fields[4], "V");
        assert_eq!(
            fields[6].parse::<usize>().unwrap(),
            if i < 30 { 2048 + i } else { 2046 }
        );
        for k in 0..3 {
            assert_eq!(fields[16 + k].parse::<u32>().unwrap(), duties[i][k]);
        }
    }
    assert!(rows[32].contains(",2085,2046,2047,199,-11,-5,183,199,-3,-4,192,"));
    assert!(report.ends_with(PROMPT));
}

#[test]
fn incomplete_or_stale_dma_data_never_reaches_feedback() {
    let valid = [2085, 2046, 2047];
    assert_eq!(decode_adc_dma(valid, 0), Some([2085, 2046, 2047]));
    assert_eq!(decode_adc_dma(valid, 1), None);
    for i in 0..3 {
        let mut partial = valid;
        partial[i] = u32::MAX;
        assert_eq!(decode_adc_dma(partial, 0), None);
    }
    let (mut s, mut b) = voltage_start_for_handoff();
    let mut status = b.sync_status().unwrap();
    status.remaining = 1;
    b.sync_override = Some(status);
    b.step(&mut s);
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"").contains("ADC sync flags mismatch"));
}

#[test]
fn corrected_sum_alone_triggers_a_trace_on_the_third_scan() {
    let (mut s, mut b) = voltage_start_for_handoff();
    // 補正前 70 mA、補正後 84 mA。
    b.sample = [2085, 2048, 2024];
    for _ in 0..3 {
        b.step(&mut s);
    }
    assert!(b.active);
    let r = b.run(&mut s, b"\x03");
    assert!(
        b.phases_low(false)
            && r.contains("Current trace PhaseSum")
            && r.contains(",70,200,12,-128,84,"),
        "{r}"
    );
}

#[test]
fn continuous_current_holds_target_above_300_rpm_changes_sign_and_stops_on_request() {
    for stop in [b"foc_stop\r".as_slice(), b"foc_current 0\r", b"\x03"] {
        let (mut s, mut b) = verified(Timing::Khz20);
        b.sensor.status = 0x33;
        // 連続運転中に AS5600 通信の時刻カウンター下位 32 bit をまたぐ。
        b.now = (1_u64 << 32) - TICKS_PER_SECOND;
        let reply = b.run(&mut s, b"experiment on\rfoc_current 100\r");
        assert!(!reply.contains("2 s max"));
        b.settle(&mut s);
        let starts = (b.en_rises, b.enables);
        for (target, delta) in [(100, 24), (-350, -24)] {
            if target < 0 {
                let r = b.run(&mut s, b"foc_current -350\r");
                assert!(r.contains("Iq=-350 mA"), "{r}");
                b.sample = [2104, 2020, 2020];
            }
            // 最初の 1 秒は 73 rpm、以降は正逆それぞれ約 352 rpm。
            for ms in 0..3500 {
                let step = if ms < 1000 && target > 0 { 5 } else { delta };
                b.sensor.raw = (i32::from(b.sensor.raw) + step).rem_euclid(4096) as u16;
                for _ in 0..4 {
                    b.step(&mut s);
                }
                assert!(b.active, "{}", b.output);
            }
            let r = b.run(&mut s, b"foc_info\r");
            assert!(
                r.contains(&std::format!("target_mA={target} ref_dq_mA=[0, {target}]"))
                    && r.contains("fault=None")
                    && !r.contains("Trial complete"),
                "{r}"
            );
            assert_eq!((b.en_rises, b.enables), starts);
        }
        let mut r = b.run(&mut s, stop);
        assert!(b.phases_low(false));
        r += &b.run(&mut s, b"foc_info\r");
        assert!(
            r.contains("Overcurrent scans=")
                && r.contains("zero=Some([2048, 2048, 2048])")
                && r.contains("aligned=true")
                && !r.contains("error:"),
            "{r}"
        );
    }
}

#[test]
fn twenty_khz_adc_spans_three_pwm_cycles_inside_one_control_step() {
    let (mut s, mut b) = voltage_start_for_handoff();
    for tick in 0..6400 {
        b.sensor.raw = if tick < 4000 { 0 } else { 300 };
        b.step(&mut s);
    }
    let us = SECOND / 1_000_000;
    let period = 50 * us;
    let mut due = b.now;
    let en = (b.en_rises, b.enables);
    b.trigger_ticks = Some(std::vec::Vec::new());
    for current in [false, true] {
        if current {
            b.run(&mut s, b"foc_current 100\r");
            due = b.now;
        }
        // 制御開始を PWM 一周期分ずらし、CH3 の直前・直後を含む全位相を試す。
        for delay in 0..period {
            let step = if current { CURRENT_STEP } else { STEP };
            due += step;
            b.now = due + delay;
            b.trigger_ticks.as_mut().unwrap().clear();
            for _ in 0..20 {
                s.poll(&mut b);
            }
            let edges = b.trigger_ticks.as_ref().unwrap();
            assert_eq!(edges.len(), 3);
            assert_eq!(edges[0] % period, 39 * us);
            assert_eq!(edges[1] - edges[0], period);
            assert_eq!(edges[2] - edges[1], period);
            assert!(b.now + 50 * us <= due + step);
            assert!(b.active && (b.en_rises, b.enables) == en);
        }
        let mode = if current {
            "FOC Current"
        } else {
            "FOC OpenLoop"
        };
        let r = b.run(&mut s, b"foc_info\r");
        assert!(
            r.contains(mode)
                && r.contains(if current {
                    "pwm_Hz=20000 current_Hz=2000"
                } else {
                    "pwm_Hz=20000 current_Hz=4000"
                }),
            "{r}"
        );
    }
}

#[test]
fn current_foc_uses_twenty_khz_after_diagnostic_rates() {
    for timing in [Timing::Khz5, Timing::Khz10] {
        let (mut s, mut b) = verified(timing);
        b.run(&mut s, b"experiment on\rfoc_current 100\r");
        b.settle(&mut s);
        assert_eq!(b.timing, Timing::Khz20);
        let before = b.scans;
        b.current_step(&mut s);
        assert!(b.active);
        assert_eq!(b.scans, before + 3);
    }
}

#[test]
fn three_pwm_triggers_supply_phase_medians_to_pi_and_log_individual_spikes() {
    let (mut s, mut b) = verified(Timing::Khz20);
    b.run(&mut s, b"experiment on\rfoc_current 100\r");
    b.settle(&mut s);
    let initial = b.scans;
    for i in 0..3 {
        let mut scans = [[2048; 3]; 3];
        scans[i] = [2104, 2020, 2020];
        b.scan_sequence = Some(scans);
        b.current_step(&mut s);
        let r = b.run(&mut s, b"foc_info\radc_read\r");
        assert!(
            b.active && r.contains("] dq_mA=[0, 0]") && r.contains("UVW_mA=[0, 0, 0]"),
            "{r}"
        );
    }
    assert_eq!(b.scans, initial + 9);
    b.scan_sequence = Some([[2104, 2048, 2048], [2048, 2104, 2048], [2048, 2048, 2104]]);
    b.current_step(&mut s);
    assert!(b.active && b.run(&mut s, b"adc_read\r").contains("UVW_mA=[0, 0, 0]"));
    let r = b.run(&mut s, b"foc_current 0\r");
    assert!(
        b.phases_low(false) && r.contains("Overcurrent scans=6 "),
        "{r}"
    );
}

#[test]
fn two_of_three_over_threshold_and_persistent_sum_do_not_block_handoff() {
    let (mut s, mut b) = voltage_start_for_handoff();
    let starts = (b.en_rises, b.enables);
    b.scan_sequence = Some([[2104, 2048, 2048], [2048; 3], [2104, 2048, 2048]]);
    for tick in 0..6400 {
        b.sensor.raw = if tick < 4000 { 0 } else { 300 };
        b.step(&mut s);
    }
    b.run(&mut s, b"foc_current 100\r");
    for _ in 0..500 {
        b.step(&mut s);
    }
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        b.active && r.contains("FOC Current enabled=true") && r.contains("ref_dq_mA=[0, 100]"),
        "{r}"
    );
    assert_eq!((b.en_rises, b.enables), starts);
    let r = b.run(&mut s, b"foc_stop\r");
    assert!(
        b.phases_low(false)
            && r.contains("Overcurrent scans=13300 ")
            && r.contains("PhaseSum")
            && !r.contains("error:"),
        "{r}"
    );
}

#[test]
fn experimental_current_logs_imbalance_and_overcurrent_and_keeps_other_stops() {
    for fault in [
        "Overcurrent",
        "AdcRail",
        "ADC DMA error",
        "Magnet",
        "I2c",
        "Pwm",
        "^C",
        "foc_stop",
        "PhaseSum",
    ] {
        let (mut s, mut b) = verified(Timing::Khz20);
        b.sensor.status = 0x33;
        b.run(&mut s, b"experiment on\rfoc_current 30\r");
        b.settle(&mut s);
        assert!(b.active);
        let mut reply = String::new();
        match fault {
            "Overcurrent" => b.sample = [2104, 2020, 2020],
            "AdcRail" => b.sample[0] = 4095,
            "ADC DMA error" => b.fault = Some("ADC DMA error"),
            "Pwm" => b.duty[1] += 1,
            "Magnet" => b.sensor.status = 0x13,
            "I2c" => b.sensor.nack = true,
            "^C" => b.rx = Some(Ok(3)),
            "foc_stop" => reply = b.run(&mut s, b"foc_stop\r"),
            "PhaseSum" => {
                b.sample = [2054; 3];
                b.current_step(&mut s);
                b.sample = [2048; 3];
                b.current_step(&mut s);
                b.sample = [2054; 3];
                b.current_step(&mut s);
                b.current_step(&mut s);
                assert!(b.active);
            }
            _ => unreachable!(),
        }
        b.current_step(&mut s);
        if matches!(fault, "Magnet" | "I2c") {
            for _ in 0..4 {
                b.advance_us(&mut s, 200);
            }
        }
        if matches!(fault, "PhaseSum" | "Overcurrent") {
            assert!(b.active);
            reply += &b.run(&mut s, b"foc_stop\r");
            assert!(
                reply.contains(&std::format!("Current trace {fault}")) && !reply.contains("error:"),
                "{reply}"
            );
        }
        assert!(b.phases_low(false), "{fault}");
        reply += &b.run(&mut s, b"foc_info\r");
        assert!(reply.contains(fault), "{fault} {reply}");
    }
}

#[test]
fn experiment_zero_rejects_sustained_noise_and_does_not_grant_wiring() {
    let (mut s, mut b) = configured();
    for sustained in [true, false] {
        b.run(&mut s, b"experiment on\rcurrent_zero\r");
        b.sample = [2048; 3];
        b.settle(&mut s);
        for i in 1..64 {
            b.sample[0] = if i == 4 {
                2095
            } else if sustained && i % 2 == 1 {
                2062
            } else {
                2048
            };
            b.advance_us(&mut s, 1000);
        }
        let r = b.run(&mut s, b"foc_info\rfoc_current 30\r");
        assert!(
            b.phases_low(false) && r.contains("current_zero count=64"),
            "{r}"
        );
        if sustained {
            assert!(r.contains("UnstableZero") && r.contains("zero=None"), "{r}");
        } else {
            assert!(
                r.contains("outliers=1")
                    && r.contains("zero=Some([2048, 2048, 2048])")
                    && r.contains("wiring_ok=false")
                    && r.contains("run foc_align first"),
                "{r}"
            );
        }
    }
    let r = b.run(&mut s, b"experiment off\rfoc_info\r");
    assert!(r.contains("zero=None"));
}

#[test]
fn experiment_wiring_requires_consistent_polarity_at_low_current() {
    for (gain, expected) in [
        ("150 -150 150", "Current test OK"),
        ("150 150 150", "TestWiring"),
    ] {
        let (mut s, mut b) = configured();
        b.run(
            &mut s,
            std::format!("experiment on\rpwm_init 7 5\rcurrent_config {gain} 300\r").as_bytes(),
        );
        b.zero(&mut s);
        b.run(&mut s, b"current_test 1.0\r");
        for p in 0..3 {
            if p != 0 {
                b.advance_us(&mut s, 50000);
            }
            b.settle(&mut s);
            b.sample = core::array::from_fn(|i| {
                let d = if i == p { 4 } else { -2 };
                (2048 + if i == 1 { -d } else { d }) as u16
            });
            for _ in 0..5 {
                b.advance_us(&mut s, 400);
            }
            b.sample = [2048; 3];
        }
        let r = b.run(&mut s, b"foc_info\r");
        assert!(
            r.contains(expected) && r.contains("Estimated U=CS1(+) V=CS2(-) W=CS3(+)"),
            "{r}"
        );
        assert!(b.phases_low(false));
    }
}

#[test]
fn zero_and_noise_samples_include_the_triggering_scan_after_shutdown() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"current_zero\r");
    b.settle(&mut s);
    b.sample = [2082, 2038, 2050];
    b.advance_us(&mut s, 1000);
    assert!(b.phases_low(false));
    let r = b.run(&mut s, b"");
    assert!(r.contains("UnstableZero") && r.contains("current_zero count=2"));
    assert!(r.contains("CS1 min=2048 max=2082 avg=2065.000 std=17.000 pp=34"));
    assert!(r.contains("CS3 min=2048 max=2050 avg=2049.000"));
    b.run(&mut s, b"adc_noise_test\r");
    b.settle(&mut s);
    for i in 1..64 {
        b.sample = [if i % 2 == 0 { 2082 } else { 2014 }, 2038, 2050];
        b.advance_us(&mut s, 1000);
    }
    assert!(b.phases_low(false) && b.enables == 0);
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        r.contains("adc_noise_test count=64")
            && r.contains("avg=2048.000 std=34.000 pp=68")
            && r.contains("zero=None")
    );
}

#[test]
fn experiment_ident_keeps_phase_sum_then_trips_on_overcurrent() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"experiment on\r");
    b.feed(&mut s, b"motor_ident 9000\r");
    for _ in 0..130 {
        b.advance_us(&mut s, 50);
    }
    b.sample = [2048, 2448, 2048];
    for _ in 0..25 {
        b.advance_us(&mut s, 50);
    }
    assert!(b.active);
    b.sample = [3048, 1548, 1548];
    for _ in 0..8 {
        b.advance_us(&mut s, 50);
    }
    assert!(b.phases_low(false));
    let r = b.run(&mut s, b"");
    assert!(
        r.contains("WARN PhaseSum") && r.contains("400,PhaseSum") && r.contains("STOP_Overcurrent"),
        "{r}"
    );
}

const REAL_ZERO: [u16; 3] = [2015, 2019, 2022];

fn preflight_test() -> (Shell, MockBoard) {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: REAL_ZERO,
        ..MockBoard::default()
    };
    b.sensor.status = 0x33;
    b.run(
        &mut s,
        b"experiment on\rpwm_init 7 5\rcurrent_config 150 150 150 300\r",
    );
    b.zero(&mut s);
    b.run(&mut s, b"current_test 1.0\r");
    b.now += EN_SETTLE_TICKS;
    (s, b)
}

#[test]
fn median_start_ignores_one_spike_but_overcurrent_always_stops() {
    for spike in 0..8 {
        for amplitude in [22, 56] {
            let (mut s, mut b) = preflight_test();
            let scans = b.scans;
            for (i, noise) in [-4, 2, 3, -1, 0, 4, -3, 1].into_iter().enumerate() {
                assert!(!b.active && b.en);
                b.sample = REAL_ZERO.map(|v| (i32::from(v) + noise) as u16);
                if i == spike {
                    b.sample[0] = REAL_ZERO[0] + amplitude;
                }
                s.poll(&mut b);
                assert_eq!(b.scans, scans + i + 1);
                if i == spike && amplitude == 56 {
                    assert!(b.phases_low(false) && b.enables == 0);
                    let r = b.run(&mut s, b"foc_info\r");
                    assert!(r.contains("Overcurrent") && r.contains("zero=None"), "{r}");
                    break;
                }
                assert_eq!(b.active, i == 7);
                // 実機の 5 kHz での比較一致間隔を模擬。
                b.now += SECOND / 5000;
            }
            if amplitude == 22 {
                let r = b.run(&mut s, b"foc_stop\rfoc_info\r");
                assert!(
                    r.contains("zero=Some([2015, 2019, 2022])") && r.contains("fault=None"),
                    "{r}"
                );
            }
        }
    }
}

#[test]
fn sustained_zero_drift_reports_the_median_and_preserves_verified_wiring() {
    let (mut s, mut b) = verified(Timing::Khz5);
    b.sample = REAL_ZERO;
    b.zero(&mut s);
    let r = b.run(&mut s, b"experiment on\rfoc_limit 8\rfoc_align 100\r");
    assert!(!r.contains("current_test first"));
    let enables = b.enables;
    b.now += EN_SETTLE_TICKS;
    for delta in [0, 8, 8, 9, 9, 10, 10, 7] {
        b.sample = [2015, 2019 + delta, 2022];
        for _ in 0..20 {
            let before = b.scans;
            s.poll(&mut b);
            if b.scans > before {
                break;
            }
        }
        b.now += SECOND / 5000;
    }
    assert!(b.phases_low(false) && b.enables == enables);
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        r.contains("ZeroDrift") && r.contains("foc_align stage=PhasesLow"),
        "{r}"
    );
    assert!(
        r.contains("count=8 zero=[2015, 2019, 2022] median_adc=[2015.0, 2027.5, 2022.0]"),
        "{r}"
    );
    assert!(
        r.contains("median_mA=[0, 46, 0] limit_mA=37 (trip/8) exceeded=V"),
        "{r}"
    );
    assert!(
        r.contains("wiring_ok=true") && r.contains("zero=None"),
        "{r}"
    );
    b.sample = REAL_ZERO;
    b.run(&mut s, b"current_config 150 150 150 300\r");
    b.zero(&mut s);
    let r = b.run(&mut s, b"foc_info\rfoc_align 100\r");
    assert!(
        r.contains("wiring_ok=true") && !r.contains("current_test first"),
        "{r}"
    );
    b.settle(&mut s);
    assert!(b.active);
    b.run(&mut s, b"foc_stop\rcurrent_config -150 150 150 300\r");
    b.zero(&mut s);
    let r = b.run(&mut s, b"foc_info\rfoc_align 100\r");
    assert!(r.contains("wiring_ok=false") && !r.contains("current_test first"));
}

#[test]
fn stop_and_adc_fault_interrupt_preflight_before_pwm() {
    for reason in ["^C", "foc_stop", "ADC DMA error", "AdcRail"] {
        let (mut s, mut b) = preflight_test();
        if reason == "foc_stop" {
            b.now -= 1;
            b.feed(&mut s, b"foc_stop");
            b.now += 1;
        }
        for _ in 0..4 {
            s.poll(&mut b);
        }
        assert!(b.sync_only_ok(true));
        let mut r = String::new();
        match reason {
            "^C" => b.rx = Some(Ok(3)),
            "foc_stop" => r = b.run(&mut s, b"\r"),
            "ADC DMA error" => b.fault = Some("ADC DMA error"),
            "AdcRail" => b.sample[0] = 4095,
            _ => unreachable!(),
        }
        s.poll(&mut b);
        r += &b.run(&mut s, b"");
        assert!(b.phases_low(false) && r.contains(reason), "{r}");
        assert_eq!(b.enables, 0);
    }
}

#[test]
fn swing_pi_snapshot_can_follow_an_unsaturated_reversal() {
    let mut pi = current::Controller::experiment();
    pi.limit = 5000;
    let hz = Timing::Khz20.control_hz();
    assert_eq!(hz, 2000);
    // 合成入力例。実機の過去の電流を推定したものではない。
    // +173 mA の偏差が 72 回で +124.56 bp。±173 mA のランプ部分の総和は 0。
    for _ in 0..72 {
        pi.step([0, 174], [-85, 1], hz);
    }
    for q in (-173..=173).rev() {
        pi.step([0, q], [0, 0], hz);
    }
    // -177 mA で P=-177 bp、I=124.56-1.77=122.79 bp。
    assert_eq!(pi.step([0, -174], [1, 3], hz), [60, -54]);
    for _ in 0..69 {
        pi.step([0, -174], [1, 3], hz);
    }
    assert_eq!(pi.step([0, -174], [1, 3], hz)[1], -178);
}

#[test]
fn swing_pi_stops_windup_and_releases_in_both_directions() {
    let hz = Timing::Khz20.control_hz();
    for sign in [-1, 1] {
        let mut pi = current::Controller::experiment();
        pi.limit = 5000;
        // P=400 bp、I は 4 bp/周期。1150 周期で上限に達した後は増えない。
        for _ in 0..2000 {
            pi.step([0, sign * 400], [0; 2], hz);
        }
        assert_eq!(pi.step([0; 2], [0; 2], hz)[1], sign * 4600);
        assert_eq!(pi.step([0, -sign * 400], [0; 2], hz)[1], sign * 4196);
        for _ in 1..1150 {
            pi.step([0, -sign * 400], [0; 2], hz);
        }
        assert_eq!(pi.step([0; 2], [0; 2], hz), [0; 2]);
    }
}

#[test]
fn swing_snapshot_voltage_survives_pwm_rounding_at_every_electrical_angle() {
    // 実測ログの RAW ANGLE、方向、電気角オフセット、電流ゼロ点と ADC を再計算。
    let offset = ((32634 * i64::from(field::TURN) + 18000) / 36000) as i32;
    let theta = (-3963 * (field::TURN / field::COUNTS) * 7 - offset).rem_euclid(field::TURN);
    let ma = current::Sensors::convert([2015, 2019, 2022], [2015, 2018, 2021], [150; 3]).unwrap();
    assert_eq!(field::currents(theta, current::drv8316_ma(ma)), [1, 3]);
    assert_eq!(field::phases(theta, [60, -54]), [2712, 2730, 2658]);
    let mut min_span = PERIOD;
    let mut max_span = 0;
    for angle in 0..field::TURN {
        let duty = field::phases(angle, [60, -54]);
        let (pwm, scaled) = field::low_side_pwm(duty);
        assert!(!scaled);
        assert_eq!(field::extend_low_window(pwm), duty);
        let span = duty.iter().max().unwrap() - duty.iter().min().unwrap();
        min_span = min_span.min(span);
        max_span = max_span.max(span);
    }
    assert_eq!((min_span, max_span), (66, 76));
}

#[test]
fn swing_trace_one_period_does_not_change_pwm_or_wait_for_uart() {
    let start = || {
        let (mut s, mut b) = configured();
        b.run(
            &mut s,
            b"experiment on\rpwm_init 7 20\rcurrent_config 150 150 150 300\rfoc_limit 50\r",
        );
        b.zero(&mut s);
        b.run(
            &mut s,
            b"foc_dir -1\rfoc_offset 32634\rfoc_pos_pd 12 0.4\rfoc_pos_zero\r",
        );
        b.run(&mut s, b"foc_swing 30 4\r");
        b.settle(&mut s);
        (s, b)
    };
    let (mut s, mut b) = start();
    let (mut control, mut other) = start();
    b.blocked = true;
    b.feed(&mut s, b"foc_swing_trace\r");
    for _ in 0..8100 {
        b.current_step(&mut s);
        other.current_step(&mut control);
        assert!(b.active && b.duty == other.duty);
    }
    assert_eq!((b.scans, b.sensor.reads), (other.scans, other.sensor.reads));
    assert!(b.output.is_empty());
    b.feed(&mut s, b"foc_stop\r");
    assert!(b.phases_low(false));
    b.blocked = false;
    let result = b.run(&mut s, b"foc_swing_log\r");
    let mut rows = result
        .lines()
        .skip_while(|line| !line.starts_with("end_ms,"))
        .skip(1);
    for i in 1..=100 {
        let row = rows.next().unwrap();
        let v: std::vec::Vec<i32> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 14);
        assert_eq!(v[13], 0);
        if i == 25 || i == 75 {
            assert!((v[12] - if i == 25 { 30000 } else { -30000 }).abs() < 100);
        }
        assert_eq!(&v[..2], &[40 * i, 80]);
        assert_eq!(&v[4..6], &[0, 0]);
        assert!(v[6] >= v[3].abs());
        if v[10] == 0 {
            assert!((v[8] - v[9] - v[3]).abs() <= 1, "{row}");
        }
    }
    assert_eq!(rows.next(), Some("PSC-MCU> "));
    b.run(&mut s, b"foc_swing 30 4\r");
    b.settle(&mut s);
    b.run(&mut s, b"foc_swing_trace\r");
    b.current_step(&mut s);
    b.feed(&mut s, &[3]);
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"foc_swing_log\r").contains("error:"));
}

#[test]
fn swing_trace_does_not_count_a_missed_update_or_extend_the_period() {
    let (mut s, mut b) = configured();
    assert!(b.run(&mut s, b"foc_swing_trace\r").contains("error:"));
    b.run(&mut s, b"experiment on\rfoc_offset 0\rfoc_pos_zero\r");
    b.run(&mut s, b"foc_swing 1 1\r");
    b.settle(&mut s);
    b.run(&mut s, b"foc_swing_trace\r");
    b.sample = [2048, 2058, 2038];
    let feedback = field::currents(0, current::drv8316_ma([0, 10, -10]));
    b.advance_us(&mut s, 1000); // 一度の期限超過で次の境界まで旧 PWM を維持
    for _ in 2..2000 {
        b.current_step(&mut s);
    }
    assert!(b.active);
    assert!(b.run(&mut s, b"foc_swing_log\r").contains("error:"));
    b.run(&mut s, b"foc_stop\r");
    let result = b.run(&mut s, b"foc_swing_log\r");
    let mut rows = result
        .lines()
        .filter(|line| line.starts_with(|c: char| c.is_ascii_digit()));
    let first = rows.next().unwrap();
    assert!(first.starts_with("10,18,"), "{first}");
    let values: std::vec::Vec<i32> = first.split(',').map(|x| x.parse().unwrap()).collect();
    assert_eq!(&values[4..6], &feedback);
    assert!(rows.next_back().unwrap().starts_with("1000,20,"));
}

#[test]
fn swing_feedforward_uart_and_zero_restore() {
    let (mut s, mut b) = configured();
    b.run(
        &mut s,
        b"experiment on\rfoc_offset 0\rfoc_pos_zero\rfoc_pos_pd 12 0.4\r",
    );
    for (setting, expected) in [
        ("", 0),
        ("foc_pos_ff 0 0 0.6\r", 57),
        ("foc_pos_ff 0.006667 0.002 0.6\r", 61),
        ("foc_pos_ff 0 0 0\r", 0),
    ] {
        let reply = b.run(&mut s, setting.as_bytes());
        assert!(!reply.contains("error:"));
        if expected == 61 {
            assert!(reply.contains("foc_pos_ff 0.006667 0.002000 0.600000"));
        }
        for invalid in [
            "-1 0 0",
            "0 1 0.0000001",
            "1 2",
            "0 0 4294.967296",
            "1 2 3 4",
        ] {
            let r = b.run(&mut s, std::format!("foc_pos_ff {invalid}\r").as_bytes());
            assert!(r.contains("error:"));
        }
        assert!(b.phases_low(false));
        b.run(&mut s, b"foc_swing 45 2\r");
        b.settle(&mut s);
        let r = b.run(&mut s, b"foc_info\r");
        assert!(r.contains(&std::format!("target_mA={expected} ")), "{r}");
        assert!(
            b.run(&mut s, b"foc_pos_ff 1 1 1\r")
                .contains("foc_stop first")
        );
        b.run(&mut s, b"foc_stop\r");
        assert!(b.phases_low(false));
    }
}

#[test]
fn swing_range_check_precedes_en_arm_and_next_current_output() {
    for sign in [-1, 1] {
        let (mut s, mut b) = configured();
        b.run(
            &mut s,
            b"experiment on\rfoc_dir -1\rfoc_offset 32634\rfoc_pos_zero\rfoc_pos_ff 0 0 0.6\r",
        );
        let outside = (sign * 1025_i32).rem_euclid(4096) as u16;
        b.sensor.raw = outside;
        let rises = b.en_rises;
        let r = b.run(&mut s, b"foc_swing 45 2\r");
        assert!(
            r.contains("Swing angle limit") && b.phases_low(false),
            "{r}"
        );
        assert_eq!(b.en_rises, rises);
        b.sensor.raw = 0;
        b.run(&mut s, b"foc_swing 45 2\r");
        assert!(b.en);
        b.sensor.raw = outside;
        b.settle(&mut s);
        assert!(b.phases_low(false));
        assert_eq!(b.enables, 0);
        for setting in [
            "foc_pos_ff 0 0 0.6\r",
            "foc_pos_ff 0.006667 0.002 0.6\r",
            "foc_pos_ff 0 0 0\r",
        ] {
            b.sensor.raw = 0;
            b.run(&mut s, setting.as_bytes());
            b.run(&mut s, b"foc_swing 45 2\r");
            b.settle(&mut s);
            assert!(b.active);
            // 旧エネルギー停止条件、目標端点、目標超過、復路を通過しても通電を継続する。
            let enables = b.enables;
            for count in [100, 500, 512, 513, 550, 512, 300, 0] {
                b.sensor.raw = (sign * count).rem_euclid(4096) as u16;
                b.current_step(&mut s);
                b.current_step(&mut s);
                assert!(
                    b.active && b.en && b.enables == enables,
                    "{setting} {count}"
                );
            }
            b.sensor.raw = outside;
            for _ in 0..8 {
                b.current_step(&mut s);
            }
            let r = b.run(&mut s, b"foc_info\r");
            assert!(
                b.phases_low(false) && r.contains("Swing angle limit"),
                "{r}"
            );
            assert!(r.contains("ref_dq_mA=[0, 0]") && r.contains("Udq_bp=[0, 0]"));
        }
    }
}

#[test]
fn swing_feedforward_trace_keeps_csv_and_update_rates() {
    let (mut s, mut b) = configured();
    b.run(&mut s,b"experiment on\rfoc_offset 0\rfoc_pos_zero\rfoc_pos_pd 0 0\rfoc_pos_ff 0.006667 0.002 0.6\rfoc_swing 45 2\r");
    b.settle(&mut s);
    assert!(
        b.run(&mut s, b"foc_info\r")
            .contains("foc_pos_ff 0.006667 0.002000 0.600000")
    );
    let scans = b.scans;
    let reads = b.sensor.reads;
    b.run(&mut s, b"foc_swing_trace\r");
    for _ in 0..4000 {
        b.current_step(&mut s);
    }
    assert_eq!(b.scans - scans, 3 * 4000);
    assert_eq!(b.sensor.reads - reads, 3 * 2000);
    assert!(b.active && b.timing.pwm_hz() == 20000);
    b.feed(&mut s, &[3]);
    assert!(b.phases_low(false));
    let log = b.run(&mut s, b"foc_swing_log\r");
    let rows: std::vec::Vec<_> = log
        .lines()
        .filter(|line| line.starts_with(|c: char| c.is_ascii_digit()))
        .collect();
    assert_eq!(rows.len(), 100);
    for (i, sign) in [(24, 1), (74, -1)] {
        let v: std::vec::Vec<i32> = rows[i].split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 14);
        assert_eq!(v[1], 40);
        // 頂点で 600 sin(π/4) − 6.667 π³/4 ≈ 373 mA。PD はゼロ。
        assert!((v[2] - sign * 373).abs() <= 1);
        assert!((v[12] - sign * 45000).abs() < 50);
    }
}

#[test]
fn current_ramp_changes_only_the_slew_and_never_passes_the_goal() {
    let (mut s, mut b) = configured();
    for bad in ["0", "-1", "4000.5", "4000 1", "2147483648"] {
        let r = b.run(&mut s, std::format!("current_ramp {bad}\r").as_bytes());
        assert!(r.contains("error:") && b.phases_low(false), "{r}");
    }
    assert!(
        b.run(&mut s, b"current_ramp 4000\r")
            .contains("current_ramp=4000 mA/s")
    );
    b.run(&mut s, b"foc_offset 0\rfoc_current 5\r");
    b.settle(&mut s);
    assert!(
        b.run(&mut s, b"current_ramp 2000\r")
            .contains("foc_stop first")
    );
    for (i, expected) in [2, 4, 5, 5, 3, 1, -1, -3, -5, -5].into_iter().enumerate() {
        let r = b.run(&mut s, b"foc_info\r");
        assert!(
            b.active && r.contains(&std::format!("ref_dq_mA=[0, {expected}]")),
            "{r}"
        );
        if i == 3 {
            b.run(&mut s, b"foc_current -5\r");
        }
        b.current_step(&mut s);
    }
    b.run(&mut s, b"foc_current 0\r");
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"foc_current 10001\r").contains("error:"));
    assert!(b.phases_low(false));
}

#[test]
fn fractional_current_ramp_counts_only_applied_updates_and_restarts_at_zero() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_offset 0\rcurrent_ramp 1000\r");
    for _ in 0..2 {
        b.run(&mut s, b"foc_current -100\r");
        b.settle(&mut s);
        assert!(b.run(&mut s, b"foc_info\r").contains("ref_dq_mA=[0, 0]"));
        b.pwm_delay = CURRENT_STEP;
        b.current_step(&mut s);
        // 期限超過では端数を消費しない。次の成功が累計 2 回目になる。
        for expected in [0, -1, -1, -2] {
            let r = b.run(&mut s, b"foc_info\r");
            assert!(
                b.active && r.contains(&std::format!("ref_dq_mA=[0, {expected}]")),
                "{r}"
            );
            b.current_step(&mut s);
        }
        b.run(&mut s, b"foc_stop\r");
        assert!(b.phases_low(false));
    }
}

#[test]
fn swing_default_and_explicit_ramp_match_and_only_the_reference_changes_first() {
    let capture = |setting: &[u8]| {
        let (mut s, mut b) = configured();
        b.run(
            &mut s,
            b"experiment on\rpwm_init 7 20\rcurrent_config 150 150 150 300\rfoc_limit 50\r",
        );
        b.zero(&mut s);
        b.run(&mut s,b"foc_dir -1\rfoc_offset 32634\rfoc_pos_zero\rcurrent_pi 1000 20000\rfoc_pos_pd 12 0.4\rfoc_pos_ff 0.0072 0.012 0.565\r");
        b.run(&mut s, setting);
        b.run(&mut s, b"foc_swing 45 2\r");
        b.settle(&mut s);
        b.run(&mut s, b"foc_swing_trace\r");
        let mut duty = std::vec::Vec::new();
        for _ in 0..4000 {
            b.current_step(&mut s);
            assert!(b.active);
            duty.push(b.duty);
        }
        b.run(&mut s, b"foc_stop\r");
        let log = b.run(&mut s, b"foc_swing_log\r");
        let rows: std::vec::Vec<_> = log
            .lines()
            .filter(|line| line.starts_with(|c: char| c.is_ascii_digit()))
            .map(|line| {
                line.split(',')
                    .map(|x| x.parse::<i32>().unwrap())
                    .collect::<std::vec::Vec<_>>()
            })
            .collect();
        assert_eq!(rows.len(), 100);
        (duty, rows)
    };
    let normal = capture(b"");
    assert_eq!(normal, capture(b"current_ramp 2000\r"));
    let fast = capture(b"current_ramp 4000\r");
    // 模擬エンコーダは固定。位置制御の指令は同一、ランプ後だけが異なる。
    for (a, b) in normal.1.iter().zip(&fast.1) {
        assert_eq!(&a[..3], &b[..3]);
        assert_eq!(a[1], 40);
        assert_eq!(&a[12..], &b[12..]);
    }
    assert!(fast.1[0][3] > normal.1[0][3]);
}

mod damper;
