extern crate std;

use super::*;
use commands::{Command, parse};
use field::{TURN, phases};
use i2c::{Port, Reg, Speed};
use std::string::String;

const MS: u64 = SECOND / 1000;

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

#[derive(Default)]
struct Mock {
    now: u64,
    sensor: Sensor,
    input: Option<Result<u8, RxError>>,
    output: String,
    blocked: bool,
    initialized: bool,
    arm_failure: bool,
    enables: usize,
    active: bool,
    duty: [u32; 3],
    readback: Option<PwmReadback>,
}

impl Board for Mock {
    fn receive(&mut self) -> Option<Result<u8, RxError>> {
        self.input.take()
    }
    fn try_send(&mut self, byte: u8) -> bool {
        if self.blocked {
            return false;
        }
        self.output.push(char::from(byte));
        true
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
    fn arm(&mut self) -> bool {
        assert!(self.initialized && !self.active);
        self.enables += 1;
        self.active = true;
        self.duty = [PERIOD / 2; 3];
        !self.arm_failure
    }
    fn write_phases(&mut self, duty: [u32; 3]) {
        assert!(self.active && duty.iter().all(|&v| v <= PERIOD));
        self.duty = duty;
    }
    fn pwm_readback(&self) -> PwmReadback {
        self.readback.unwrap_or(PwmReadback {
            period: PERIOD,
            compare: self.duty,
            counter_on: self.active,
            channels: if self.active { 0x111 } else { 0 },
            en: self.active,
        })
    }
    fn disable(&mut self) {
        self.active = false;
        self.duty = [0; 3];
    }
}

impl Mock {
    fn feed(&mut self, shell: &mut Shell, line: &str) {
        for byte in line.bytes() {
            self.input = Some(Ok(byte));
            shell.poll(self);
        }
    }

    fn command(&mut self, shell: &mut Shell, line: &str) -> String {
        self.feed(shell, line);
        self.feed(shell, "\r\n");
        for _ in 0..TX_LEN {
            shell.poll(self);
        }
        assert_eq!(shell.tx.len, 0);
        core::mem::take(&mut self.output)
    }

    fn step(&mut self, shell: &mut Shell) {
        self.now += MS;
        for _ in 0..16 {
            shell.poll(self);
        }
    }
}

#[test]
fn arguments_and_defaults() {
    use Command::*;
    for (line, cmd) in [
        ("pwm_init", Init(7)),
        ("pwm_init 32", Init(32)),
        ("pwm_info", PwmInfo),
        ("foc_start 300", Start(300, 2)),
        ("foc_start 1 0", Start(1, 0)),
        ("foc_amp 50", Amp(50)),
        ("foc_stop", Stop),
        ("foc_align", Align(20)),
        ("foc_align 1", Align(1)),
        ("foc_torque -100", Torque(-100)),
        ("foc_torque 100", Torque(100)),
        ("foc_info", Info),
        ("foc_dir -1", Direction(-1)),
        ("foc_offset 35999", Offset(35999)),
        ("foc_rate 100", Rate(100)),
        ("foc_rate 1000", Rate(1000)),
        ("foc_limit 1", Limit(1)),
        ("foc_limit 50", Limit(50)),
        ("foc_kp 0", KpTenths(0)),
        ("foc_kp 24", KpTenths(240)),
        ("foc_kp 100.0", KpTenths(1000)),
        ("foc_kd 0.8", KdTenths(8)),
        ("foc_kd 0", KdTenths(0)),
        ("foc_kd 10", KdTenths(100)),
        ("foc_swing_speed 1", SwingSpeed(1)),
        ("foc_swing_speed 180", SwingSpeed(180)),
    ] {
        assert_eq!(parse(line), Some(cmd));
    }
    for line in [
        "pwm_init 0",
        "pwm_init 33",
        "pwm_info 0",
        "foc_start",
        "foc_start 0",
        "foc_start -10",
        "foc_start 301",
        "foc_start 10 51",
        "foc_start 1 1 1",
        "foc_amp -1",
        "foc_amp 51",
        "foc_stop extra",
        "foc_align 0",
        "foc_align 21",
        "foc_torque -101",
        "foc_torque 101",
        "foc_info x",
        "foc_dir 0",
        "foc_dir 2",
        "foc_offset -1",
        "foc_offset 36000",
        "foc_rate 99",
        "foc_rate 1001",
        "foc_limit 0",
        "foc_limit 51",
        "foc_limit 999999999999",
        "foc_kp",
        "foc_kp -1",
        "foc_kp 100.1",
        "foc_kp 999999999999",
        "foc_kp 2 3",
        "foc_kd -0.1",
        "foc_kd 10.1",
        "foc_kd 1.25",
        "foc_kd 1.",
        "foc_kd 1.2.3",
        "foc_kd nan",
        "foc_swing_speed 0",
        "foc_swing_speed 181",
        "foc_swing_speed 2.5",
        "foc_dir -1 1",
    ] {
        assert_eq!(parse(line), None, "{line}");
    }
}

#[test]
fn no_output_before_initialization_or_alignment() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    let help = b.command(&mut s, "help");
    assert!(help.starts_with("experiment=on") && help.contains("warning only"));
    assert!(help.contains("\r\nPSC-MCU> help\r\n"));
    assert!(help.contains("foc_experiment on|off") && help.contains("default on"));
    for cmd in ["foc_align", "foc_torque 10", "foc_start 1", "foc_offset 0"] {
        assert!(b.command(&mut s, cmd).contains("pwm_init first"));
    }
    b.command(&mut s, "pwm_init 32");
    assert!(b.command(&mut s, "foc_start 94").contains("<= 3000"));
    assert!(
        b.command(&mut s, "foc_torque 10")
            .contains("foc_align first")
    );
    b.command(&mut s, "foc_offset 35999");
    assert!(b.command(&mut s, "foc_info").contains("offset_cdeg=35999"));
    b.command(&mut s, "foc_dir -1");
    assert!(b.command(&mut s, "foc_info").contains("aligned=false"));
    assert_eq!(b.enables, 0);
}

#[test]
fn open_loop_ramps_and_stop_during_tx() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.command(&mut s, "pwm_init");
    b.command(&mut s, "foc_start 30");
    assert_eq!(b.duty, [2700; 3]);
    for _ in 0..1000 {
        b.step(&mut s);
    }
    assert_eq!(b.duty, phases(0, 200));
    b.command(&mut s, "foc_amp 10");
    for _ in 0..125 {
        b.step(&mut s);
    }
    assert!(b.command(&mut s, "pwm_info").contains("current_amp_bp=600"));
    for _ in 0..475 {
        b.step(&mut s);
    }
    let info = b.command(&mut s, "pwm_info");
    assert!(info.contains("milli_rpm=30000 electrical_mHz=3500"));
    assert!(info.contains("current_amp_bp=1000"));
    assert!(b.command(&mut s, "pwm_init").contains("foc_stop first"));
    b.blocked = true;
    b.feed(&mut s, "pwm_info\rfoc_stop\r");
    assert!(!b.active);
    b.feed(&mut s, "foc_start 1\r");
    assert!(b.active);
    b.feed(&mut s, "foc_am\x03");
    assert!(!b.active);
    b.blocked = false;
    assert!(b.command(&mut s, "").contains("outputs disabled"));
}

#[test]
fn three_phase_waveform_and_torque_polarity() {
    for angle in 0..TURN {
        let pos = phases(angle, 5000);
        let neg = phases(angle, -5000);
        for i in 0..3 {
            assert!(pos[i] <= PERIOD && neg[i] <= PERIOD);
            assert!(PERIOD.abs_diff(pos[i] + neg[i]) <= 1);
            let phase = f64::from(angle) / f64::from(TURN) - i as f64 / 3.0;
            let expected = 2700.0 * (1.0 + (phase * core::f64::consts::TAU).sin());
            assert!((f64::from(pos[i]) - expected).abs() < 8.0);
        }
    }
}

#[test]
fn torque_uses_angle_limit_direction_and_wrap() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    b.now = u64::from(u32::MAX) - MS / 2;
    for cmd in [
        "pwm_init 1",
        "foc_dir -1",
        "foc_limit 50",
        "foc_offset 27000",
        "foc_torque 100",
    ] {
        b.command(&mut s, cmd);
    }
    assert!(b.active);
    assert_eq!(b.duty, [0, 4050, 4050]);
    b.command(&mut s, "foc_torque -100");
    b.step(&mut s);
    assert_eq!(b.duty, [5400, 1350, 1350]);
    b.sensor.raw = 4095;
    b.step(&mut s);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("uq_bus_bp=-5000 torque_travel_counts=1"));
    assert!(info.contains("measured_Hz=1000"));
    b.command(&mut s, "foc_torque 0");
    b.step(&mut s);
    assert_eq!(b.duty, [2700; 3]);
    b.command(&mut s, "foc_stop");
    assert!(!b.active);
}

#[test]
fn alignment_checks_travel_direction_and_settling() {
    for (direction, motion, jitter, success) in [
        (1, 585, false, true),
        (-1, -585, false, true),
        (1, 0, false, false),
        (-1, 585, false, false),
        (1, 512, false, false),
        (1, 585, true, false),
    ] {
        let (mut s, mut b) = (Shell::new(), Mock::default());
        b.sensor.status = 0x20;
        b.sensor.raw = 3900;
        b.command(&mut s, "pwm_init");
        if direction < 0 {
            b.command(&mut s, "foc_dir -1");
        }
        b.command(&mut s, "foc_rate 100");
        b.command(&mut s, "foc_align 2");
        assert!(b.active);
        for ms in 1..=2300 {
            let travel = motion * (ms - 1010_i32).clamp(0, 600) / 600;
            let shake = if jitter && (2050..2080).contains(&ms) {
                30
            } else {
                0
            };
            b.sensor.raw = (3900 + travel + shake).rem_euclid(4096) as u16;
            b.step(&mut s);
        }
        assert!(!b.active);
        let info = b.command(&mut s, "foc_info");
        assert_eq!(info.contains("aligned=true"), success, "{info}");
        if success {
            assert!(info.contains("electrical_cdeg=27000"));
            b.command(&mut s, "foc_torque 10");
            assert!(b.active);
        } else {
            assert!(info.contains("fault=Some(Alignment)"));
        }
    }
}

#[test]
fn sensor_probe_and_faults_disable_gate() {
    for status in [0, 0x28, 0x30] {
        let (mut s, mut b) = (Shell::new(), Mock::default());
        b.sensor.status = status;
        b.command(&mut s, "foc_experiment off");
        b.command(&mut s, "pwm_init");
        assert!(b.command(&mut s, "foc_align").contains("Magnet"));
        assert_eq!(b.enables, 0);
    }
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    b.command(&mut s, "pwm_init");
    b.command(&mut s, "foc_offset 0");
    b.command(&mut s, "foc_torque 50");
    b.sensor.nack = true;
    b.now += MS;
    s.poll(&mut b);
    assert!(!b.active);
    assert!(b.sensor.stopped);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("i2c_errors=1 fault=Some(I2c(Nack))"));
    assert!(info.contains("aligned=false"));
    b.command(&mut s, "foc_align");
    assert!(b.active);
    b.sensor.stalled = true;
    b.step(&mut s);
    b.step(&mut s);
    assert!(!b.active);
    assert!(b.command(&mut s, "foc_info").contains("Deadline"));
}

#[test]
fn stop_before_probe_finishes_cannot_rearm() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    b.command(&mut s, "pwm_init");
    b.feed(&mut s, "foc_align\r\x03");
    b.step(&mut s);
    assert!(b.sensor.stopped);
    assert_eq!(b.enables, 0);
}

#[test]
fn pwm_failure_overrun_and_corrupt_input() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.command(&mut s, "pwm_init");
    b.arm_failure = true;
    b.command(&mut s, "foc_start 10");
    assert!(!b.active);
    b.arm_failure = false;
    assert!(b.command(&mut s, "foc_start 10").contains("pwm_init first"));
    b.command(&mut s, "pwm_init");
    b.command(&mut s, "foc_start 10");
    b.now += MS * 6;
    s.poll(&mut b);
    assert!(!b.active);
    b.command(&mut s, "foc_start 10");
    assert!(b.active);
    b.input = Some(Err(RxError));
    s.poll(&mut b);
    b.command(&mut s, "foc_start 10");
    assert!(!b.active);
    b.feed(&mut s, &" ".repeat(97));
    b.command(&mut s, "foc_start 10");
    assert!(!b.active);
}

#[test]
fn align_reads_as5600_before_enable_then_every_period() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    b.sensor.raw = 0xabc;
    b.command(&mut s, "pwm_init");
    assert!(b.sensor.writes.is_empty());
    b.feed(&mut s, "foc_align\r");
    for _ in 0..16 {
        if b.sensor.reads == 3 {
            break;
        }
        assert!(!b.active);
        s.poll(&mut b);
    }
    assert_eq!(b.sensor.writes, [0x6c, 0x0b, 0x6d]);
    assert_eq!(b.sensor.reads, 3);
    assert!(b.sensor.stopped && !b.active);
    s.poll(&mut b);
    assert!(b.active);
    assert!(b.command(&mut s, "foc_info").contains("raw=2748"));
    b.sensor.raw = 1;
    for _ in 0..10 {
        b.step(&mut s);
    }
    assert_eq!(b.sensor.writes, [0x6c, 0x0b, 0x6d].repeat(11));
    assert_eq!(b.sensor.reads, 3 * 11);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("raw=1 "));
    assert!(info.contains("status=0x20 i2c_reads=11"));
    b.command(&mut s, "foc_stop");
    b.step(&mut s);
    assert_eq!(b.sensor.reads, 3 * 11);
}

#[test]
fn nack_on_first_align_read_never_enables_pwm() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.command(&mut s, "pwm_init");
    b.feed(&mut s, "foc_align\r");
    s.poll(&mut b);
    assert_eq!(b.sensor.writes, [0x6c]);
    b.sensor.nack = true;
    s.poll(&mut b);
    assert!(b.sensor.stopped);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("I2c(Nack)"));
    assert!(info.contains("i2c_reads=0"));
    assert_eq!(b.enables, 0);
}

#[test]
fn scan_and_read_as5600_without_pwm_init() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.only_address = Some(0x36);
    b.sensor.status = 0x20;
    b.sensor.raw = 0x800;
    let scan = b.command(&mut s, "i2c_scan 1");
    assert!(scan.ends_with("I2C1: 0x36\r\nPSC-MCU> "), "{scan}");
    assert_eq!(b.sensor.writes.len(), 113);
    assert_eq!(b.sensor.writes[..2], [0x0c, 0x10]);
    assert_eq!(b.sensor.writes.last(), Some(&0xee));
    b.sensor.writes.clear();
    assert!(
        b.command(&mut s, "i2c_read 1 0x36 0x0B 3")
            .contains("I2C1: 20 08 00")
    );
    assert_eq!(b.sensor.writes, [0x6c, 0x0b, 0x6d]);
    assert!(
        b.command(&mut s, "i2c_read 1 54 12 2")
            .contains("I2C1: 08 00")
    );
    assert!(
        b.command(&mut s, "encoder_read 1 as5600")
            .contains("raw=2048 angle=180.000 deg")
    );
    assert!(
        b.command(&mut s, "i2c_read 1 0X36 0x20 32")
            .contains("3D 3E 3F\r\n")
    );
    assert!(!b.initialized && !b.active && b.sensor.stopped);
    assert_eq!(b.enables, 0);
}

#[test]
fn mt6701_reads_two_registers_and_scan_handles_missing_sensors() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.only_address = Some(6);
    b.sensor.raw = 0x4000;
    assert!(
        b.command(&mut s, "encoder_read 1 mt6701")
            .contains("raw=4096 angle=90.000 deg")
    );
    assert_eq!(b.sensor.writes, [0x0c, 3, 0x0d, 0x0c, 4, 0x0d]);
    assert!(b.command(&mut s, "i2c_scan 1").contains("I2C1: 0x06\r\n"));
    b.sensor.only_address = Some(0);
    assert!(
        b.command(&mut s, "i2c_scan 1")
            .contains("no devices (NACK)")
    );
    assert!(
        b.command(&mut s, "encoder_read 1 as5600")
            .contains("I2C1 NACK")
    );
    assert_eq!(b.enables, 0);
}

#[test]
fn reject_invalid_diagnostics_before_bus_access() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    for cmd in [
        "i2c_scan",
        "i2c_scan 0",
        "i2c_scan 1 extra",
        "i2c_read 0 0x36 1 2",
        "i2c_read 1 128 0 1",
        "i2c_read 1 0x36 0x100 1",
        "i2c_read 1 54 12 0",
        "i2c_read 1 54 12 33",
        "i2c_read 1 0xzz 1 2",
        "encoder_read 1",
        "encoder_read 0 as5600",
        "encoder_read 1 as5601",
        "encoder_stream 1 as5600 0",
        "encoder_stream 1 as5600 201",
        "encoder_stream 1 as5600 10 extra",
        "encoder_stop 1",
    ] {
        assert!(b.command(&mut s, cmd).contains("error:"), "{cmd}");
    }
    assert!(b.sensor.writes.is_empty());
    assert_eq!(b.enables, 0);
}

#[test]
fn stream_obeys_period_skips_late_slots_and_locks_motor_until_stop() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.command(&mut s, "pwm_init");
    let start = b.command(&mut s, "encoder_stream 1 as5600 100");
    assert!(start.contains("stream: 100 Hz") && start.contains("raw=0"));
    b.sensor.raw = 1024;
    for _ in 0..9 {
        b.step(&mut s);
    }
    assert_eq!(b.sensor.reads, 2);
    b.step(&mut s);
    assert_eq!(b.sensor.reads, 4);
    for cmd in ["foc_align", "foc_start 10", "foc_torque 10", "i2c_scan 1"] {
        assert!(b.command(&mut s, cmd).contains("I2C1 busy"));
    }
    assert_eq!(b.enables, 0);
    b.now += 30 * MS;
    let sample = b.command(&mut s, "");
    assert!(sample.contains("raw=1024 angle=90.000 deg"));
    assert_eq!(b.sensor.reads, 6);
    let stop = b.command(&mut s, "encoder_stop");
    assert!(stop.ends_with("stopped: 2 dropped\r\nPSC-MCU> "), "{stop}");
    b.now += SECOND;
    b.step(&mut s);
    assert_eq!(b.sensor.reads, 6);
    b.command(&mut s, "foc_start 10");
    assert!(b.active);
    b.command(&mut s, "foc_stop");
}

#[test]
fn no_diagnostics_during_feedback_or_cleanup() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    b.command(&mut s, "pwm_init");
    b.command(&mut s, "foc_align 1");
    for cmd in [
        "i2c_scan 1",
        "i2c_read 1 54 11 3",
        "encoder_read 1 as5600",
        "encoder_stream 1 as5600 1",
    ] {
        assert!(b.command(&mut s, cmd).contains("foc_stop first"));
    }
    assert!(b.active);
    assert_eq!(b.sensor.writes, [0x6c, 0x0b, 0x6d]);
    b.sensor.stalled = true;
    b.step(&mut s);
    b.command(&mut s, "foc_stop");
    assert!(
        b.command(&mut s, "i2c_scan 1")
            .contains("wait for I2C1 idle")
    );
    b.sensor.stalled = false;
    assert!(b.command(&mut s, "encoder_read 1 as5600").contains("raw=0"));
    assert!(!b.active);
}

#[test]
fn stream_error_and_ctrl_c_release_i2c() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.only_address = Some(6);
    let error = b.command(&mut s, "encoder_stream 1 as5600 200");
    assert!(error.contains("I2C1 NACK") && error.ends_with(PROMPT));
    assert!(!s.diagnostics.busy());
    b.sensor.only_address = Some(0x36);
    b.command(&mut s, "encoder_stream 1 as5600 200");
    b.now += MS * 5;
    s.poll(&mut b);
    assert!(!b.sensor.stopped);
    b.feed(&mut s, "\x03");
    assert!(s.diagnostics.busy());
    for _ in 0..20 {
        s.poll(&mut b);
    }
    assert!(b.sensor.stopped && !s.diagnostics.busy());
    assert!(
        b.command(&mut s, "encoder_read 1 as5600")
            .contains("angle=0.000 deg")
    );
    assert_eq!(b.enables, 0);
}

#[test]
fn swing_requires_calibration_and_a_fresh_valid_sample() {
    assert_eq!(parse("foc_swing"), Some(Command::Swing));
    assert_eq!(parse("foc_swing 45"), None);
    let (mut s, mut b) = (Shell::new(), Mock::default());
    assert!(b.command(&mut s, "help").contains("foc_swing"));
    assert!(b.command(&mut s, "foc_swing").contains("pwm_init first"));
    b.command(&mut s, "pwm_init");
    assert!(b.command(&mut s, "foc_swing").contains("foc_align first"));
    b.command(&mut s, "foc_offset 12000");
    b.feed(&mut s, "foc_swing\r");
    assert_eq!(b.enables, 0);
    assert!(b.command(&mut s, "").contains("Magnet"));
    assert_eq!(b.enables, 0);
    b.command(&mut s, "foc_offset 12000");
    b.sensor.status = 0x20;
    b.sensor.raw = 4090;
    b.command(&mut s, "foc_swing");
    assert_eq!(b.duty, [PERIOD / 2; 3]);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("zero_raw=4090 position_cdeg=0 target_cdeg=0"));
    assert!(info.contains("offset_cdeg=12000"));
    assert!(
        b.command(&mut s, "foc_torque 50")
            .contains("foc_stop first")
    );
    assert!(b.command(&mut s, "i2c_scan 1").contains("foc_stop first"));
    b.sensor.raw = 6;
    b.step(&mut s);
    assert!(b.command(&mut s, "foc_info").contains("position_cdeg=105 "));
    b.command(&mut s, "foc_stop");
    assert!(!b.active);
    b.sensor.raw = 1111;
    b.command(&mut s, "foc_swing");
    assert!(
        b.command(&mut s, "foc_info")
            .contains("zero_raw=1111 position_cdeg=0")
    );
    b.feed(&mut s, "\x03");
    assert!(!b.active);
}

#[test]
fn swing_tracks_both_endpoints_using_mechanical_angle_and_reverses() {
    // 簡易モデルで実際の三相比較値から q 軸電圧を逆算し、慣性と粘性のある軸に加える。
    // 7 極対、センサーの順方向・逆方向、両端の更新周波数で原点をまたぐ。
    for (direction, rate, experiment, limit) in [
        (1, 1000, false, 2),
        (-1, 100, false, 2),
        (1, 1000, true, 2),
        (1, 1000, true, 20),
        (-1, 1000, true, 20),
    ] {
        let (mut s, mut b) = (Shell::new(), Mock::default());
        b.sensor.status = if experiment { 0x33 } else { 0x20 };
        b.sensor.raw = 4090;
        b.command(&mut s, "pwm_init 7");
        if !experiment {
            b.command(&mut s, "foc_experiment off");
        }
        if direction < 0 {
            b.command(&mut s, "foc_dir -1");
        }
        if rate == 100 {
            b.command(&mut s, "foc_rate 100");
        }
        if limit == 20 {
            b.command(&mut s, "foc_limit 20");
        }
        b.command(&mut s, "foc_offset 9000");
        b.command(&mut s, "foc_swing");
        let mut position = 0.0_f64;
        let mut speed = 0.0;
        let mut reached = 0;
        for _ in 0..8000 {
            assert!(b.active, "position={position} {}", b.output);
            let electrical =
                (position * 7.0 + 4090.0 * f64::from(direction) * 360.0 * 7.0 / 4096.0 - 90.0)
                    .to_radians();
            let mut uq = 0.0;
            for (i, duty) in b.duty.iter().enumerate() {
                let phase = electrical - i as f64 * core::f64::consts::TAU / 3.0;
                let bp = (f64::from(*duty) / f64::from(PERIOD) - 0.5) * 10000.0;
                assert!(bp.abs() <= f64::from(limit * 100 + 1));
                uq -= bp * phase.sin() * 2.0 / 3.0;
            }
            speed += (40.0 * uq - 12.0 * speed) * 0.001;
            position += speed * 0.001;
            assert!(position.abs() < 46.0);
            if (reached % 2 == 0 && position >= 44.0) || (reached % 2 == 1 && position <= -44.0) {
                reached += 1;
            }
            let counts = (position * 4096.0 / 360.0).round() as i32;
            b.sensor.raw = (4090 + direction * counts).rem_euclid(4096) as u16;
            b.step(&mut s);
        }
        assert!(reached >= 4, "endpoints={reached}, position={position}");
        b.command(&mut s, "foc_stop");
        assert!(!b.active);
    }
}

#[test]
fn swing_faults_disable_outputs_and_prevent_restart() {
    for fault in [
        "SwingRange",
        "SwingTracking",
        "I2c(Nack)",
        "Deadline",
        "Magnet",
    ] {
        let (mut s, mut b) = (Shell::new(), Mock::default());
        b.sensor.status = 0x20;
        b.command(&mut s, "pwm_init");
        b.command(&mut s, "foc_offset 0");
        b.command(&mut s, "foc_limit 1");
        b.command(&mut s, "foc_swing");
        assert!(b.active);
        match fault {
            "SwingRange" => b.sensor.raw = 550,
            "I2c(Nack)" => b.sensor.nack = true,
            "Deadline" => b.now += MS * 2,
            "Magnet" => b.sensor.status = 0,
            _ => {} // 軸を静止したままにする。
        }
        for _ in 0..700 {
            b.step(&mut s);
            if !b.active {
                break;
            }
            assert!(b.duty.iter().all(|d| d.abs_diff(PERIOD / 2) <= 54));
        }
        assert!(!b.active, "{fault}");
        assert_eq!(b.duty, [0; 3]);
        let info = b.command(&mut s, "foc_info");
        assert!(info.contains(fault), "{info}");
        assert!(b.command(&mut s, "foc_swing").contains("foc_align first"));
    }
}

#[test]
fn swing_settings_change_pd_and_speed_but_preserve_limits_and_fault_record() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    let defaults = "kp_bp_per_deg=24.0 kd_bp_per_dps=0.8 swing_speed_deg_s=45";
    let changed = "kp_bp_per_deg=12.5 kd_bp_per_dps=1.2 swing_speed_deg_s=15";
    assert!(b.command(&mut s, "foc_info").contains(defaults));
    for cmd in ["foc_kp 12.5", "foc_kd 1.2", "foc_swing_speed 15"] {
        assert!(b.command(&mut s, cmd).contains("OK"));
    }
    b.command(&mut s, "pwm_init");
    assert!(b.command(&mut s, "foc_info").contains(changed));
    assert_eq!(b.enables, 0);
    b.command(&mut s, "foc_offset 0");
    b.command(&mut s, "foc_limit 1");
    b.command(&mut s, "foc_swing");
    let reset = ["foc_kp 24", "foc_kd 0.8", "foc_swing_speed 45"];
    for cmd in reset {
        assert!(b.command(&mut s, cmd).contains("foc_stop first"));
    }
    for _ in 0..999 {
        b.step(&mut s);
        assert!(b.active);
        assert!(b.duty.iter().all(|d| d.abs_diff(PERIOD / 2) <= 54));
    }
    assert_eq!(b.duty, phases(0, -100));
    b.sensor.raw = 10;
    b.step(&mut s);
    let live = b.command(&mut s, "foc_info");
    assert!(live.contains("position_cdeg=88 target_cdeg=1125"));
    assert!(
        live.contains("p_bp=129 d_bp=-50 uq_calc_bp=79 limit_bp=100"),
        "{live}"
    );
    assert!(live.contains("uq_written_bp=79 clipped=false"));
    assert!(live.contains(changed));
    for _ in 0..500 {
        b.step(&mut s);
        if !b.active {
            break;
        }
    }
    assert!(!b.active);
    assert_eq!(b.duty, [0; 3]);
    for cmd in reset {
        assert!(b.command(&mut s, cmd).contains("OK"));
    }
    let info = b.command(&mut s, "foc_info");
    let (current, saved) = info.split_once("pre_stop fault=SwingTracking").unwrap();
    assert!(current.contains(defaults));
    assert!(saved.contains(changed) && saved.contains("lag_ms=200 trip_cdeg=1200 trip_ms=200"));
    assert!(saved.contains("uq_written_bp=100 clipped=true"));
}

#[test]
fn swing_speed_sets_both_leg_durations_without_changing_settle_time() {
    use crate::swing::{Swing, SwingSettings};
    for speed_dps in [1, 15, 45, 180] {
        let settings = SwingSettings {
            speed_dps,
            ..Default::default()
        };
        let mut swing = Swing::new(0, 0, settings);
        let leg = 45000 / u64::from(speed_dps);
        let reverse = leg + 150;
        for ms in (0..=reverse + 2 * leg).step_by(5) {
            let raw = (swing.target * 4096 + swing.target.signum() * 18000) / 36000;
            swing.update(raw.rem_euclid(4096), 1, ms * MS, 2).unwrap();
            assert_eq!(swing.endpoint, if ms < reverse { 4500 } else { -4500 });
            if ms == leg / 2 {
                assert_eq!(swing.target, 2250);
            } else if ms == leg {
                assert_eq!(swing.target, 4500);
            } else if ms == reverse + leg {
                assert_eq!(swing.target, 0);
            } else if ms == reverse + 2 * leg {
                assert_eq!(swing.target, -4500);
            }
        }
    }
}

#[test]
fn swing_does_not_reverse_without_settling() {
    let mut swing = crate::swing::Swing::new(0, 0, Default::default());
    let mut result = Ok(());
    for ms in 0..=3000 {
        // 実測値は目標に追従するが 40 度で頭打ちになる。
        let raw = (swing.target.min(4000) * 4096 + 18000) / 36000;
        result = swing.update(raw, 1, ms * MS, 2);
        assert_eq!(swing.endpoint, 4500);
    }
    assert_eq!(result, Err(Fault::SwingTimeout));
}

#[test]
fn experiment_switch_is_idle_only_and_normal_mode_stops_on_weak_field() {
    assert_eq!(parse("foc_experiment on"), Some(Command::Experiment(true)));
    assert_eq!(
        parse("foc_experiment off"),
        Some(Command::Experiment(false))
    );
    for line in [
        "foc_experiment",
        "foc_experiment 1",
        "foc_experiment on extra",
    ] {
        assert_eq!(parse(line), None);
    }
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.command(&mut s, "foc_experiment off");
    assert!(b.command(&mut s, "foc_info").contains("experiment=off"));
    assert!(b.command(&mut s, "pwm_init").contains("experiment=off"));
    assert_eq!(b.enables, 0);
    b.sensor.status = 0x33;
    let blocked = b.command(&mut s, "foc_align");
    assert!(blocked.contains("MagnetWeak") && blocked.contains("experiment=off"));
    assert!(!blocked.contains("warning: AS5600"));
    assert!(b.command(&mut s, "foc_swing").contains("foc_align first"));
    assert_eq!(b.enables, 0);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("status=0x33") && info.contains("experiment=off"));
    assert!(info.contains("warning=WeakMagnet"));
    b.sensor.status = 0x23;
    b.command(&mut s, "foc_align 2");
    assert!(b.active);
    assert!(
        b.command(&mut s, "foc_experiment on")
            .contains("foc_stop first")
    );
    b.sensor.status = 0x33;
    b.step(&mut s);
    assert!(!b.active);
    assert!(
        b.command(&mut s, "foc_info")
            .contains("fault=Some(MagnetWeak)")
    );
}

#[test]
fn pwm_init_preserves_experiment_setting_without_enabling_outputs() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x33;
    assert!(b.command(&mut s, "foc_info").contains("experiment=on MD="));
    assert!(b.command(&mut s, "foc_align").contains("pwm_init first"));
    assert!(b.command(&mut s, "pwm_init").contains("experiment=on"));
    assert!(b.command(&mut s, "pwm_init 7").contains("experiment=on"));
    assert_eq!(b.enables, 0);
    let start = b.command(&mut s, "foc_align");
    assert!(start.contains("experiment=on") && start.contains("warning: AS5600"));
    assert!(b.active && !start.contains("MagnetWeak"));
    b.command(&mut s, "foc_stop");
    b.command(&mut s, "foc_experiment off");
    assert!(b.command(&mut s, "pwm_init").contains("experiment=off"));
    assert!(b.command(&mut s, "foc_align").contains("MagnetWeak"));
    assert!(!b.active);
    b.command(&mut s, "foc_experiment on");
    assert!(b.command(&mut s, "pwm_init").contains("experiment=on"));
    assert!(!b.active);
}

#[test]
fn experiment_accepts_only_weak_field_on_all_three_feedback_commands() {
    for cmd in ["foc_align 2", "foc_torque 10", "foc_swing"] {
        for experiment in [false, true] {
            for bits in 0..8 {
                let (mut s, mut b) = (Shell::new(), Mock::default());
                b.sensor.status = (bits << 3) | 3;
                b.command(&mut s, "pwm_init");
                if !experiment {
                    b.command(&mut s, "foc_experiment off");
                }
                b.command(&mut s, "foc_offset 0");
                let response = b.command(&mut s, cmd);
                let allowed = b.sensor.status == 0x23 || (experiment && b.sensor.status == 0x33);
                assert_eq!(b.active, allowed, "{cmd} {experiment} {bits} {response}");
                assert_eq!(b.enables, usize::from(allowed));
                assert!(response.contains(if experiment {
                    "experiment=on"
                } else {
                    "experiment=off"
                }));
                assert_eq!(
                    response.contains("warning: AS5600"),
                    experiment && b.sensor.status == 0x33
                );
                assert_eq!(
                    response.contains("MagnetWeak"),
                    !experiment && b.sensor.status == 0x33
                );
                if bits & 4 == 0 {
                    assert!(response.contains("MagnetMissing"));
                } else if bits & 1 != 0 {
                    assert!(response.contains("MagnetStrong"));
                }
            }
        }
    }
}

#[test]
fn experiment_latches_warning_and_stops_on_fatal_faults_during_motion() {
    for cmd in ["foc_align 2", "foc_torque 10", "foc_swing"] {
        for fault in ["MagnetMissing", "MagnetStrong", "I2c(Nack)", "Deadline"] {
            let (mut s, mut b) = (Shell::new(), Mock::default());
            b.sensor.status = 0x23;
            b.command(&mut s, "pwm_init");
            b.command(&mut s, "foc_experiment on");
            b.command(&mut s, "foc_offset 0");
            b.command(&mut s, cmd);
            assert!(b.active);
            assert!(
                b.command(&mut s, "foc_experiment off")
                    .contains("foc_stop first")
            );
            for status in [0x33, 0x33, 0x23, 0x33, 0x23] {
                b.sensor.status = status;
                b.step(&mut s);
                assert!(b.active);
            }
            let info = b.command(&mut s, "foc_info");
            assert_eq!(info.matches("warning: AS5600").count(), 1, "{info}");
            assert!(info.contains("status=0x23"));
            assert!(info.contains("experiment=on MD=1 ML=0 MH=0"));
            assert!(info.contains("warning=WeakMagnet weak_status=0x33"));
            match fault {
                "MagnetMissing" => b.sensor.status = 0x13,
                "MagnetStrong" => b.sensor.status = 0x3b,
                "I2c(Nack)" => b.sensor.nack = true,
                _ => b.sensor.stalled = true,
            }
            b.step(&mut s);
            b.step(&mut s);
            assert!(!b.active);
            let info = b.command(&mut s, "foc_info");
            assert!(
                info.contains(fault) && info.contains("aligned=false"),
                "{info}"
            );
            assert!(info.contains("warning=WeakMagnet weak_status=0x33"));
        }
    }
}

#[test]
fn experimental_alignment_cannot_bypass_normal_protection() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x33;
    b.command(&mut s, "pwm_init 7");
    b.command(&mut s, "foc_align 2");
    for ms in 1..=2300 {
        b.sensor.raw = (585 * (ms - 1010_i32).clamp(0, 600) / 600) as u16;
        b.step(&mut s);
    }
    assert!(!b.active);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("aligned=true") && info.contains("warning=WeakMagnet"));
    b.command(&mut s, "foc_torque 10");
    for _ in 0..10000 {
        b.step(&mut s);
        assert!(b.active);
    }
    b.command(&mut s, "foc_stop");
    b.command(&mut s, "foc_swing");
    assert!(b.active);
    b.command(&mut s, "foc_stop");
    assert!(
        b.command(&mut s, "foc_experiment off")
            .contains("alignment cleared")
    );
    b.sensor.status = 0x23;
    assert!(b.command(&mut s, "foc_swing").contains("foc_align first"));
    assert!(!b.active);
}

#[test]
fn stationary_swing_reaches_limit_then_trips_at_original_deadline() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x23;
    for cmd in ["pwm_init 7", "foc_offset 0", "foc_swing"] {
        b.command(&mut s, cmd);
    }
    let mut clipped = None;
    for ms in 1..=545 {
        b.step(&mut s);
        assert!(b.active);
        if b.duty == phases(0, -200) && clipped.is_none() {
            clipped = Some(ms);
        }
    }
    assert_eq!(clipped, Some(284));
    assert_eq!(b.duty, [2700, 2794, 2606]);
    b.step(&mut s);
    assert!(!b.active);
    let info = b.command(&mut s, "foc_info");
    std::println!("{info}");
    for field in [
        "FOC Idle enabled=false aligned=false",
        "duty_UVW_bp=[0, 0, 0]",
        "pre_stop fault=SwingTracking elapsed_us=546000 enabled=true",
        "position_cdeg=0 target_cdeg=2574 endpoint_cdeg=4500 error_cdeg=2574",
        "lag_ms=200 trip_cdeg=1200 trip_ms=200",
        "min_cdeg=0 max_cdeg=0 clipped_writes=261",
        "p_bp=617 d_bp=0 uq_calc_bp=617 limit_bp=200",
        "last_pwm elapsed_us=545000 target_cdeg=2567 position_cdeg=0",
        "uq_request_bp=616 uq_written_bp=200 clipped=true",
        "CHCV_UVW=[2700, 2794, 2606] duty_UVW_bp=[5000, 5174, 4826] register_match=true",
    ] {
        assert!(info.contains(field), "{field}: {info}");
    }
    assert!(info.ends_with(PROMPT));
    b.command(&mut s, "foc_stop");
    b.command(&mut s, "foc_limit 1");
    b.command(&mut s, "foc_dir -1");
    let saved = b.command(&mut s, "foc_info");
    assert_eq!(
        info.split_once("pre_stop").unwrap().1,
        saved.split_once("pre_stop").unwrap().1
    );
    b.command(&mut s, "foc_offset 0");
    b.command(&mut s, "foc_swing");
    b.command(&mut s, "foc_stop");
    assert!(!b.command(&mut s, "foc_info").contains("pre_stop"));
}

#[test]
fn calibrated_pwm_axes_and_tracking_with_twenty_percent_limit() {
    // 比較値から浮動小数点の Clarke 変換で検算。生成側の正弦表や電気角は使わない。
    let vector = |compare: [u32; 3]| {
        let [u, v, w] = compare.map(|c| 10000.0 * f64::from(c) / f64::from(PERIOD));
        ((2.0 * u - v - w) / 3.0, (v - w) / 3.0_f64.sqrt())
    };
    for direction in [-1, 1] {
        let (mut s, mut b) = (Shell::new(), Mock::default());
        b.sensor.status = 0x33;
        b.sensor.raw = 3900;
        b.command(&mut s, "pwm_init 7");
        if direction < 0 {
            b.command(&mut s, "foc_dir -1");
        }
        b.command(&mut s, "foc_limit 20");
        b.command(&mut s, "foc_align");
        // 理想的に磁界に追従する軸。実際に書かれた三相の向きから次周期の RAW を決める。
        let mut unwrapped = -90.0;
        let mut hold = [0; 3];
        for ms in 1..=2300 {
            if ms > 1000 && b.active {
                hold = b.duty;
                let (alpha, beta) = vector(hold);
                let angle = beta.atan2(alpha).to_degrees();
                let delta = (angle - unwrapped + 180.0).rem_euclid(360.0) - 180.0;
                assert!((-0.1..1.1).contains(&delta));
                unwrapped += delta;
                let counts = ((unwrapped + 90.0) * 4096.0 / (7.0 * 360.0)).round() as i32;
                b.sensor.raw = (3900 + direction * counts).rem_euclid(4096) as u16;
            }
            b.step(&mut s);
        }
        let aligned = b.command(&mut s, "foc_info");
        assert!(aligned.contains("aligned=true") && aligned.contains("electrical_cdeg=27000"));
        assert!(!b.active);
        assert_eq!(hold, [2700, 1765, 3635]);
        let (alpha, beta) = vector(hold);
        assert!(alpha.abs() < 1.0 && (beta + 2000.0).abs() < 1.0);
        assert!(aligned.contains("align_hold electrical_cdeg=27000 TIMER3"));
        assert!(aligned.contains("pwm_ud_bp=1999 pwm_uq_bp=0"));

        // 同じ校正値で、境界をまたぐ電気角 1 周分を正負の Uq で検証する。
        let origin = i32::from(b.sensor.raw);
        for (command, uq) in [("foc_torque 31", 620), ("foc_torque -31", -620)] {
            b.command(&mut s, command);
            assert_eq!(
                b.duty,
                if uq > 0 {
                    [3035, 2533, 2533]
                } else {
                    [2365, 2867, 2867]
                }
            );
            let torque = b.command(&mut s, "foc_info");
            assert!(
                torque.contains(&std::format!("pwm_ud_bp=0 pwm_uq_bp={uq}")),
                "{torque}"
            );
            for step in 0..=585 {
                b.sensor.raw = (origin + direction * step).rem_euclid(4096) as u16;
                b.step(&mut s);
                assert!(b.active);
                let theta = (f64::from(step * 7) / 4096.0 - 0.25) * core::f64::consts::TAU;
                let (alpha, beta) = vector(b.duty);
                let ud = alpha * theta.cos() + beta * theta.sin();
                let q = -alpha * theta.sin() + beta * theta.cos();
                assert!(ud.abs() < 3.0 && (q - f64::from(uq)).abs() < 3.0);
            }
            assert!(
                b.command(&mut s, "foc_info")
                    .contains("torque_travel_counts=585")
            );
            b.command(&mut s, "foc_stop");
            b.sensor.raw = origin as u16;
        }

        // 校正位置のまま静止。最後の書き込みと異常を検出した周期は異なる。
        b.command(&mut s, "foc_swing");
        for _ in 0..545 {
            b.step(&mut s);
            assert!(b.active);
        }
        let (alpha, beta) = vector(b.duty);
        assert!((alpha - 616.0).abs() < 1.0 && beta.abs() < 1.0);
        assert_eq!(b.duty, [3033, 2534, 2534]);
        b.step(&mut s);
        assert!(!b.active);
        let info = b.command(&mut s, "foc_info");
        std::println!("{info}");
        for field in [
            "pre_stop fault=SwingTracking elapsed_us=546000",
            "align_hold electrical_cdeg=27000 TIMER3",
            "pwm_ud_bp=1999 pwm_uq_bp=0",
            "clipped_writes=0",
            "p_bp=617 d_bp=0 uq_calc_bp=617 limit_bp=2000",
            "last_pwm elapsed_us=545000 target_cdeg=2567 position_cdeg=0",
            "electrical_cdeg=27000 uq_request_bp=616 uq_written_bp=616 clipped=false",
            "CHCV_UVW=[3033, 2534, 2534] duty_UVW_bp=[5617, 4693, 4693] register_match=true",
            "pwm_ud_bp=0 pwm_uq_bp=616",
        ] {
            assert!(info.contains(field), "{field}: {info}");
        }
        assert!(
            b.command(&mut s, "foc_torque 31")
                .contains("foc_align first")
        );
    }
}

#[test]
fn calibrated_stall_keeps_direction_and_last_register_values() {
    for direction in [-1, 1] {
        let (mut s, mut b) = (Shell::new(), Mock::default());
        b.sensor.status = 0x33;
        b.sensor.raw = 3900;
        b.command(&mut s, "pwm_init 7");
        b.command(&mut s, "foc_experiment on");
        if direction < 0 {
            b.command(&mut s, "foc_dir -1");
        }
        b.command(&mut s, "foc_align 2");
        for ms in 1..=2300 {
            let travel = direction * 585 * (ms - 1010_i32).clamp(0, 600) / 600;
            b.sensor.raw = (3900 + travel).rem_euclid(4096) as u16;
            b.step(&mut s);
        }
        assert!(b.command(&mut s, "foc_info").contains("aligned=true"));
        let raw = i32::from(b.sensor.raw);
        let offset = (direction * raw * 7 * 36000 + 9000 * 4096).rem_euclid(4096 * 36000);
        let offset = ((offset + 2048) / 4096) % 36000;
        b.command(&mut s, "foc_swing");
        for _ in 0..545 {
            b.step(&mut s);
        }
        assert_eq!(b.duty, [2808, 2646, 2646]);
        b.step(&mut s);
        assert!(!b.active);
        let info = b.command(&mut s, "foc_info");
        std::println!("{info}");
        assert!(
            info.contains(&std::format!(
                "direction={direction} offset_cdeg={offset} align_raw={raw} align_travel_counts={}",
                direction * 585
            )),
            "{info}"
        );
        assert!(info.contains("align_percent=2 weak_alignment=true"));
        assert!(info.contains("electrical_cdeg=27000 uq_request_bp=616 uq_written_bp=200"));
        assert!(info.contains("CHCV_UVW=[2808, 2646, 2646] duty_UVW_bp=[5200, 4900, 4900]"));
        assert!(info.ends_with(PROMPT));
    }
}

#[test]
fn torque_readback_distinguishes_phase_swap_and_quarter_turn_error() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x20;
    for cmd in ["pwm_init", "foc_offset 0", "foc_torque 100"] {
        b.command(&mut s, cmd);
    }
    // θ=0 では正の q 軸は +β。レジスタ値だけを入れ替え、指令値とは別に診断する。
    let mut readback = b.pwm_readback();
    assert!(
        b.command(&mut s, "foc_info")
            .contains("register_match=true pwm_ud_bp=0 pwm_uq_bp=201")
    );
    readback.compare.swap(1, 2);
    b.readback = Some(readback);
    assert!(
        b.command(&mut s, "foc_info")
            .contains("register_match=false pwm_ud_bp=0 pwm_uq_bp=-201")
    );
    readback.compare = [2808, 2646, 2646];
    b.readback = Some(readback);
    assert!(
        b.command(&mut s, "foc_info")
            .contains("register_match=false pwm_ud_bp=200 pwm_uq_bp=0")
    );
    assert_eq!(b.duty, [2700, 2794, 2606]);
    b.command(&mut s, "foc_stop");
    assert!(!b.active);
}

#[test]
fn pwm_readback_is_independent_of_command_and_preserved_on_i2c_fault() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x23;
    b.readback = Some(PwmReadback {
        period: 5400,
        compare: [2700; 3],
        counter_on: true,
        channels: 0x111,
        en: false,
    });
    for cmd in ["pwm_init", "foc_offset 0", "foc_limit 4", "foc_swing"] {
        b.command(&mut s, cmd);
    }
    for _ in 0..500 {
        b.step(&mut s);
    }
    let live = b.command(&mut s, "foc_info");
    b.sensor.nack = true;
    b.step(&mut s);
    assert!(!b.active);
    b.readback = None;
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("pre_stop fault=I2c(Nack)"));
    for snapshot in [&live, &info] {
        assert!(
            snapshot.contains("uq_written_bp=400 clipped=true compare_UVW=[2700, 2887, 2513]"),
            "{snapshot}"
        );
        assert!(snapshot.contains("TIMER3 EN=false CEN=true channels=0x111"));
        assert!(snapshot.contains("duty_UVW_bp=[5000, 5000, 5000] register_match=false"));
        assert!(snapshot.contains("pwm_ud_bp=0 pwm_uq_bp=0"));
    }
}

#[test]
fn tracking_requires_continuous_error_and_history_includes_motion() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    b.sensor.status = 0x23;
    for cmd in ["pwm_init", "foc_offset 0", "foc_swing"] {
        b.command(&mut s, cmd);
    }
    for _ in 1..500 {
        b.step(&mut s);
    }
    b.sensor.raw = 256; // 500 ms で目標の +22.5° に追いついて時間計測をリセット
    b.step(&mut s);
    assert!(b.command(&mut s, "foc_info").contains("lag_ms=0 "));
    b.sensor.raw = 0;
    for _ in 501..=700 {
        b.step(&mut s);
    }
    assert!(b.active);
    b.step(&mut s);
    assert!(!b.active);
    let info = b.command(&mut s, "foc_info");
    assert!(info.contains("pre_stop fault=SwingTracking elapsed_us=701000"));
    assert!(info.contains("min_cdeg=0 max_cdeg=2250"));
}
