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
        "foc_dir -1 1",
    ] {
        assert_eq!(parse(line), None, "{line}");
    }
}

#[test]
fn no_output_before_initialization_or_alignment() {
    let (mut s, mut b) = (Shell::new(), Mock::default());
    assert!(b.command(&mut s, "help").starts_with(PROMPT));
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
