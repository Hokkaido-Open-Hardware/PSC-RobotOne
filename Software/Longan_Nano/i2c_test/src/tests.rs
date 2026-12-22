extern crate std;

use super::*;
use encoder::Sensor;
use i2c::{Port, Reg, Speed};
use std::{string::String, vec::Vec};

#[derive(Default)]
struct MockBoard {
    ports: [MockPort; 2],
    now: u64,
    overlapping: usize,
    rx: Option<Result<u8, RxError>>,
    output: String,
    blocked: bool,
    complete: bool,
    led: bool,
    rebooted: bool,
}

impl Board for MockBoard {
    fn receive(&mut self) -> Option<Result<u8, RxError>> {
        self.now += 270;
        if self.ports.iter().all(|p| p.busy) {
            self.overlapping += 1;
        }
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

    fn ticks(&self) -> u64 {
        42 * TICKS_PER_SECOND + self.now
    }

    fn cycles(&self) -> u32 {
        (self.now * 4) as u32
    }

    fn port(&mut self, bus: Bus) -> &mut impl Port {
        &mut self.ports[bus as usize]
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
        for _ in 0..200_000 {
            if shell.pending == 0 && shell.tx.pos == shell.tx.len && shell.job.is_none() {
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
fn prompt_echo_edit_and_line_endings() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    assert_eq!(board.run(&mut shell, b""), "PSC-MCU> ");
    assert_eq!(
        board.run(&mut shell, b"\x08lex\x08y\x7fd\r\n\n\r"),
        "lex\x08 \x08y\x08 \x08d\r\nled: off\r\nPSC-MCU> \r\nPSC-MCU> \r\nPSC-MCU> "
    );
}

#[test]
fn commands_while_tx_is_busy() {
    let mut shell = Shell::new();
    let mut board = MockBoard {
        blocked: true,
        ..MockBoard::default()
    };
    board.feed(&mut shell, b"help\r\ninfo\nuptime\r");
    assert!(board.output.is_empty());
    board.blocked = false;
    board.drain(&mut shell);
    assert!(board.output.starts_with("PSC-MCU> help\r\n"));
    for command in ["help", "info", "led", "uptime", "reboot"] {
        assert!(board.output.lines().any(|line| line.starts_with(command)));
    }
    assert!(board.output.contains("PSC-MCU> info\r\nLongan Nano"));
    assert!(
        board
            .output
            .ends_with("PSC-MCU> uptime\r\nuptime: 42 s\r\nPSC-MCU> ")
    );
}

#[test]
fn led_arguments_and_whitespace() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    assert!(board.run(&mut shell, b"  led\t on  \n").contains("led: on"));
    assert!(board.led);
    assert!(board.run(&mut shell, b"led off on\n").contains("usage:"));
    assert!(board.led);
    assert!(board.run(&mut shell, b"led toggle\n").contains("led: off"));
    assert!(!board.led);
    board.run(&mut shell, b"led on\nled off\n");
    assert!(!board.led);
}

#[test]
fn reject_bad_commands_without_side_effects() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    assert!(board.run(&mut shell, b"bad\n").contains("unknown command"));
    assert!(
        board
            .run(&mut shell, b"reboot now\n")
            .contains("expected no arguments")
    );
    assert!(
        board
            .run(&mut shell, b"led on 2 3 4 5 6 7 8 9\n")
            .contains("too many arguments")
    );
    assert!(
        board
            .run(&mut shell, b"led \xffon\n")
            .contains("invalid character")
    );
    assert!(!board.led && !shell.reboot);
}

#[test]
fn reject_overlong_line_instead_of_executing_prefix() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    board.run(&mut shell, b"led on");
    board.run(&mut shell, &[b' '; LINE_LEN - 6]);
    assert!(
        board
            .run(&mut shell, b"x\x08\r\nled\n")
            .contains("line too long")
    );
    assert!(!board.led);
    board.run(&mut shell, &[b' '; LINE_LEN - 6]);
    board.run(&mut shell, b"led on\n");
    assert!(board.led);
}

#[test]
fn discard_damaged_line_and_recover() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    board.run(&mut shell, b"led ");
    board.rx = Some(Err(RxError));
    shell.poll(&mut board);
    assert!(board.run(&mut shell, b"on\n").contains("UART error"));
    assert!(!board.led);

    board.blocked = true;
    board.feed(&mut shell, &[b' '; RX_LEN + 2]);
    board.blocked = false;
    assert!(
        board
            .run(&mut shell, b"led on\nled\n")
            .contains("input overflow")
    );
    assert!(!board.led);
    board.run(&mut shell, b"led on\n");
    assert!(board.led);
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

// STATUS と DATA を分け、ADDSEND のクリア時点での ACK と POAP も記録する。
#[derive(Default)]
struct MockPort {
    last_fault: Option<i2c::Fault>,
    stat0_read: bool,
    stall_at: Option<u32>,
    delay_tbe: bool,
    before_restart: Vec<u32>,
    events: Vec<(Reg, u32)>,
    fast: bool,
    addr: Option<u8>,
    data: [u8; 2],
    index: usize,
    busy: bool,
    flags: u32,
    ctl: u32,
    receiving: bool,
    stalled: bool,
    scl_low: bool,
    sda_low: bool,
    resets: usize,
    writes: Vec<u8>,
    clocks: Vec<(bool, bool)>,
    ack: Vec<u32>,
    stops: usize,
    reads: usize,
}

impl Port for MockPort {
    fn last_fault(&mut self) -> &mut Option<i2c::Fault> {
        &mut self.last_fault
    }
    fn gpio_config(&self) -> u8 {
        0xff
    }

    fn speed(&self) -> Speed {
        if self.fast {
            Speed::Fast
        } else {
            Speed::Standard
        }
    }

    fn configure(&mut self, speed: Speed) {
        self.fast = speed == Speed::Fast;
        self.busy = false;
        self.flags = 0;
        self.resets += 1;
    }

    fn read(&mut self, reg: Reg) -> u32 {
        let prior_stat0 = self.stat0_read;
        self.stat0_read = reg == Reg::Stat0;
        match reg {
            Reg::Ctl1 => 54,
            Reg::Saddr0 => 0,
            Reg::Ckcfg => {
                if self.fast {
                    0x802d
                } else {
                    270
                }
            }
            Reg::Rt => {
                if self.fast {
                    17
                } else {
                    55
                }
            }
            Reg::Stat0 if self.stalled => 0,
            Reg::Stat0 if self.stall_at == Some(self.flags) => self.flags & 0x40,
            Reg::Stat0 if self.delay_tbe && self.flags == 0x80 => {
                self.delay_tbe = false;
                0
            }
            Reg::Stat0 => self.flags,
            Reg::Stat1 => {
                if self.flags == 2 {
                    assert!(prior_stat0, "ADDSEND のクリア直前に STAT0 が必要");
                    if self.receiving {
                        self.ack.push(self.ctl & 0xc00);
                        self.flags = 0x44;
                        self.reads += 1;
                    } else {
                        self.flags = 0x80;
                    }
                }
                if self.busy { 2 } else { 0 }
            }
            Reg::Ctl0 => self.ctl,
            Reg::Data => {
                self.events.push((Reg::Data, self.ctl));
                let byte = self.data[self.index % 2];
                self.index += 1;
                u32::from(byte)
            }
        }
    }

    fn write(&mut self, reg: Reg, value: u32) {
        self.stat0_read = false;
        match reg {
            Reg::Ctl1 | Reg::Ckcfg | Reg::Saddr0 | Reg::Rt => panic!(),
            Reg::Stat0 => self.flags &= value,
            Reg::Stat1 => panic!(),
            Reg::Ctl0 => {
                self.events.push((Reg::Ctl0, value));
                if self.busy && value & 0x100 != 0 {
                    assert_eq!(self.flags, 0x84);
                    self.before_restart.push(self.ctl & 0xc00);
                }
                self.ctl = value;
                if value & 0x100 != 0 {
                    self.busy = true;
                    self.ctl &= !0x100;
                    self.flags = 1;
                }
                if value & 0x200 != 0 {
                    self.busy = false;
                    self.stops += 1;
                    self.ctl &= !0x200;
                    // 1 バイト受信では STOP 要求後に RBNE が立つ。
                    self.flags = if self.receiving { 0x40 } else { 0 };
                }
            }
            Reg::Data => {
                let byte = value as u8;
                self.writes.push(byte);
                if self.flags == 1 {
                    self.receiving = byte & 1 != 0;
                    self.flags = if self.addr == Some(byte >> 1) {
                        2
                    } else {
                        0x400
                    };
                } else {
                    assert!(!self.delay_tbe);
                    assert_eq!(self.flags, 0x80);
                    self.index = usize::from(byte == 4);
                    self.flags = 0x84;
                }
            }
        }
    }

    fn lines(&self) -> (bool, bool) {
        (!self.scl_low, !self.sda_low)
    }
    fn drive(&mut self, scl: bool, sda: bool) {
        self.clocks.push((scl, sda));
    }
}

#[test]
fn sensor_bits_and_rounding() {
    for (s, bytes, raw, md) in [
        (Sensor::As5600, [0xf0, 0], 0, 0),
        (Sensor::As5600, [0xff, 0xff], 4095, 359912),
        (Sensor::Mt6701, [0, 3], 0, 0),
        (Sensor::Mt6701, [0xff, 0xff], 16383, 359978),
        (Sensor::Mt6701, [0x80, 0x07], 8193, 180022),
    ] {
        let angle = s.decode(bytes);
        assert_eq!((angle.raw, angle.millidegrees), (raw, md));
    }
}

#[test]
fn independent_speed_and_same_address() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[0].addr = Some(0x36);
    b.ports[1].addr = Some(0x36);
    b.ports[0].data = [4, 0];
    b.ports[1].data = [8, 0];
    let out = b.run(
        &mut shell,
        b"i2c_speed 0 400\ninfo\nencoder_read 0 as5600\nencoder_read 1 as5600\n",
    );
    assert!(out.contains("I2C0 400 kHz 7-bit SCL/SDA PB6/PB7"));
    assert!(out.contains("I2C1 100 kHz 7-bit SCL/SDA PB10/PB11"));
    assert!(out.contains("I2C0 raw=1024 angle=90.000 deg"));
    assert!(out.contains("I2C1 raw=2048 angle=180.000 deg"));
    for port in b.ports {
        assert_eq!(port.writes, [0x6c, 0x0c, 0x6d]);
        assert_eq!(port.ack, [0x800]);
        assert_eq!(port.stops, 1);
    }
}

#[test]
fn scan_mt6701_and_read_high_first() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[1].addr = Some(6);
    b.ports[1].data = [0x80, 7];
    let out = b.run(&mut shell, b"i2c_scan 0\ni2c_scan 1\n");
    assert!(out.contains("I2C0: no devices (NACK)"));
    assert!(out.contains("I2C1: 0x06\r\n"));
    assert_eq!(b.ports[1].writes.len(), 113);
    b.ports[1].writes.clear();
    let out = b.run(&mut shell, b"encoder_read 1 mt6701\n");
    assert!(out.contains("I2C1 raw=8193 angle=180.022 deg"));
    assert_eq!(b.ports[1].writes, [12, 3, 13, 12, 4, 13]);
    assert_eq!(b.ports[1].ack, [0, 0]);
}

#[test]
fn arbitrary_lengths_and_address_limits() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[0].addr = Some(127);
    b.ports[0].data = [0xab, 0xcd];
    for len in 1..=32 {
        let cmd = std::format!("i2c_read 0 0x7f 255 {len}\n");
        let out = b.run(&mut shell, cmd.as_bytes());
        let data = out.lines().find(|s| s.starts_with("I2C0:")).unwrap();
        assert_eq!(data.split_whitespace().count(), len + 1);
        assert!(data.starts_with("I2C0: AB"));
        assert_eq!(b.ports[0].index, len);
        assert_eq!(
            b.ports[0].ack[len - 1],
            match len {
                1 => 0,
                2 => 0x800,
                _ => 0x400,
            }
        );
    }
    assert_eq!(b.ports[0].stops, 32);
}

#[test]
fn reject_bad_i2c_requests() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    for cmd in [
        "i2c_speed 0 401",
        "i2c_scan 2",
        "i2c_read 0 128 0 2",
        "i2c_read 0 0 256 1",
        "i2c_read 0 1 0 0",
        "i2c_bench 1 0 0 33",
        "encoder_read 1 unknown",
        "encoder_stream 1 as5600 0",
        "encoder_stream 0 mt6701 201",
        "i2c_bench_dual as5600",
    ] {
        assert!(
            b.run(&mut shell, std::format!("{cmd}\n").as_bytes())
                .contains("invalid arguments")
        );
    }
    assert!(b.ports.iter().all(|p| p.writes.is_empty() && p.resets == 0));
}

#[test]
fn busy_timeout_recovery_nack_and_next_command() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[0].sda_low = true;
    let out = b.run(&mut shell, b"i2c_speed 0 400\ni2c_scan 0\nuptime\n");
    assert!(out.contains("Bus Busy") && out.contains("uptime: 42"));
    assert_eq!(
        b.ports[0]
            .clocks
            .iter()
            .filter(|p| **p == (false, true))
            .count(),
        10
    ); // 9 clocks + STOP
    assert!(
        b.ports[0]
            .clocks
            .ends_with(&[(false, false), (true, false), (true, true)])
    );
    assert_eq!(b.ports[0].resets, 2);
    assert!(b.ports[0].fast);
    b.ports[0].sda_low = false;
    b.ports[0].stalled = true;
    assert!(
        b.run(&mut shell, b"encoder_read 0 as5600\n")
            .contains("timeout")
    );
    b.ports[0].stalled = false;
    b.ports[0].scl_low = true;
    assert!(b.run(&mut shell, b"i2c_scan 0\n").contains("Bus Busy"));
    b.ports[0].scl_low = false;
    assert!(
        b.run(&mut shell, b"i2c_read 0 0x36 0x0E 2\n")
            .contains("NACK")
    );
    b.ports[0].addr = Some(54);
    assert!(
        b.run(&mut shell, b"i2c_read 0 0x36 0x0E 2\n")
            .contains("I2C0: 00 00")
    );
    assert_eq!(b.ports[1].resets, 0);
}

#[test]
fn stream_stop_and_fault() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[0].addr = Some(54);
    b.run(&mut shell, b"encoder_stream 0 as5600 100\r\n");
    shell.poll(&mut b);
    assert!(b.run(&mut shell, b"").contains("raw=0"));
    b.now += TICKS_PER_SECOND / 10;
    shell.poll(&mut b);
    let out = b.run(&mut shell, b"encoder_stop\n");
    assert!(out.contains("stopped: 9 dropped") && out.ends_with(PROMPT));
    b.run(&mut shell, b"encoder_stream 1 mt6701 1\n");
    shell.poll(&mut b);
    assert!(b.run(&mut shell, b"").contains("I2C1 NACK"));
    assert!(shell.stream.is_none());
}

#[test]
fn dual_bench_waits_for_uart_and_overlaps_only_parallel_samples() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[0].addr = Some(0x36);
    b.ports[1].addr = Some(6);
    b.feed(&mut shell, b"i2c_bench_dual\n");
    for _ in 0..500 {
        shell.poll(&mut b);
    }
    assert!(b.ports.iter().all(|p| p.writes.is_empty()));
    b.complete = true;
    let before = b.output.len();
    for _ in 0..100_000 {
        if b.ports[0].reads == 2048 {
            break;
        }
        shell.poll(&mut b);
    }
    assert_eq!(b.ports[0].reads, 2048);
    assert_eq!(b.overlapping, 0);
    assert_eq!(b.output.len(), before);
    let out = b.run(&mut shell, b"");
    assert!(out.contains("n=1024 I2C0 100 kHz As5600 I2C1 100 kHz Mt6701"));
    assert!(out.contains("sequential avg/min/max cycles="));
    assert!(out.contains("parallel avg/min/max cycles="));
    assert_eq!(out.matches(" Hz\r\n").count(), 4);
    assert_eq!(b.ports[0].reads, 3 * 1024);
    assert_eq!(b.ports[1].reads, 6 * 1024);
    assert!(b.overlapping >= 1024);
}

#[test]
fn single_bench_and_dual_nack() {
    let mut shell = Shell::new();
    let mut b = MockBoard {
        complete: true,
        ..MockBoard::default()
    };
    b.ports[1].addr = Some(0x36);
    let out = b.run(&mut shell, b"i2c_bench 1 0x36 0x0e 2\n");
    assert!(out.contains("n=1024 I2C1 100 kHz"));
    assert_eq!(b.ports[1].reads, 1024);
    assert_eq!(b.ports[0].reads, 0);
    let out = b.run(&mut shell, b"i2c_bench_dual as5600 as5600\nled\n");
    assert!(out.contains("I2C0 NACK") && out.contains("led: off"));
}

#[test]
fn fault_visible_before_recovery_across_timer_wrap() {
    let mut p = MockPort {
        busy: true,
        ..MockPort::default()
    };
    let start = u32::MAX - 100;
    let mut t = Sensor::As5600.read(start);
    assert!(t.poll(&mut p, start).is_pending());
    assert_eq!(t.fault(), None);
    let deadline = start.wrapping_add(54_000);
    assert!(t.poll(&mut p, deadline).is_pending());
    assert_eq!(t.fault(), Some(i2c::Error::Busy));
    assert!(p.clocks.is_empty());
    for n in 1..=10 {
        if let core::task::Poll::Ready(result) = t.poll(&mut p, deadline + n * 270) {
            assert_eq!(result, Err(i2c::Error::Busy));
            assert_eq!(p.resets, 1);
            return;
        }
    }
    panic!("復旧が完了しません");
}

#[test]
fn bench_missing_second_sensor_fails_before_timing() {
    let mut shell = Shell::new();
    let mut b = MockBoard {
        complete: true,
        ..MockBoard::default()
    };
    b.ports[0].addr = Some(0x36);
    let out = b.run(&mut shell, b"i2c_bench_dual\n");
    assert!(out.contains("I2C1 NACK") && out.ends_with(PROMPT));
    assert_eq!(b.ports[0].reads, 0);
    assert_eq!(b.ports[1].writes, [0x6c, 0x0c]);
}

#[test]
fn parallel_fault_finishes_other_port_before_returning() {
    let mut shell = Shell::new();
    let mut b = MockBoard {
        complete: true,
        ..MockBoard::default()
    };
    for p in &mut b.ports {
        p.addr = Some(0x36);
    }
    b.feed(&mut shell, b"i2c_bench_dual as5600 as5600\n");
    for _ in 0..100_000 {
        if b.ports.iter().all(|p| p.busy) {
            b.ports[0].addr = None;
            break;
        }
        shell.poll(&mut b);
    }
    let out = b.run(&mut shell, b"");
    assert!(out.contains("I2C0 NACK") && out.ends_with(PROMPT));
    assert_eq!(b.ports[1].reads, 2049);
    assert!(b.ports.iter().all(|p| !p.busy));
}

#[test]
fn tbe_restart_ack_and_stop_order() {
    for len in 1..=4 {
        let mut b = MockBoard::default();
        b.ports[0].addr = Some(0x36);
        b.ports[0].delay_tbe = true;
        let out = b.run(
            &mut Shell::new(),
            std::format!("i2c_read 0 0x36 0x0E {len}\n").as_bytes(),
        );
        assert!(!out.contains("error:"));
        let p = &b.ports[0];
        assert_eq!(p.writes, [0x6c, 0x0e, 0x6d]);
        assert_eq!(p.before_restart, [if len == 2 { 0xc00 } else { 0x400 }]);
        assert_eq!(
            p.ack,
            [match len {
                1 => 0,
                2 => 0x800,
                _ => 0x400,
            }]
        );
        // DATA の読み出し時点での CTL0 とその直前の ACK/STOP 操作を検査。
        use Reg::{Ctl0, Data};
        let expected: &[(Reg, u32)] = match len {
            1 => &[(Ctl0, 1), (Ctl0, 0x201), (Data, 1), (Ctl0, 0x401)],
            2 => &[
                (Ctl0, 0x801),
                (Ctl0, 0xa01),
                (Data, 0x801),
                (Data, 0x801),
                (Ctl0, 0x401),
            ],
            3 => &[
                (Ctl0, 1),
                (Data, 1),
                (Ctl0, 0x201),
                (Data, 1),
                (Data, 1),
                (Ctl0, 0x401),
            ],
            _ => &[
                (Data, 0x401),
                (Ctl0, 1),
                (Data, 1),
                (Ctl0, 0x201),
                (Data, 1),
                (Data, 1),
                (Ctl0, 0x401),
            ],
        };
        assert!(p.events.ends_with(expected), "{:?}", p.events);
    }
}

#[test]
fn status_distinguishes_busy_flag_from_low_lines() {
    let mut shell = Shell::new();
    let mut b = MockBoard::default();
    b.ports[1].busy = true;
    let out = b.run(
        &mut shell,
        b"i2c_status 1\ni2c_scan 1\ni2c_status 1\ni2c_status 0\n",
    );
    assert!(out.contains("PB10/PB11 SCL=1 SDA=1 BUSY=1 GPIOB_CTL1[15:8]=0xFF"));
    assert!(out.contains("I2C1 Bus Busy wait=idle.I2CBSY=0"));
    assert!(out.contains("PB10/PB11 SCL=1 SDA=1 BUSY=0"));
    assert!(out.contains("last fault: Busy wait=idle.I2CBSY=0"));
    assert!(out.contains("PB6/PB7 SCL=1 SDA=1 BUSY=0 GPIOB_CTL0[31:24]=0xFF"));
    assert!(out.contains("last fault: none"));
    b.ports[1].scl_low = true;
    let out = b.run(&mut shell, b"i2c_scan 1\n");
    assert!(out.contains("wait=idle.SCL/SDA=1") && out.contains("SCL=0 SDA=1 BUSY=0"));
    assert!(b.ports[0].writes.is_empty());
    assert!(
        b.run(&mut shell, b"i2c_status 2\n")
            .contains("invalid arguments")
    );
}

#[test]
fn timeout_capture_survives_reset_and_read_resumes() {
    for (flag, stage) in [(0x80, "reg.TBE"), (0x84, "reg.BTC"), (0x44, "last2.BTC")] {
        let mut shell = Shell::new();
        let mut b = MockBoard {
            complete: true,
            ..MockBoard::default()
        };
        b.ports[0].addr = Some(0x36);
        b.ports[0].data = [0x0a, 0xbc];
        b.ports[0].stall_at = Some(flag);
        let out = b.run(
            &mut shell,
            b"i2c_speed 0 400\ni2c_bench 0 0x36 0x0C 2\ni2c_status 0\n",
        );
        assert!(out.contains(&std::format!(
            "timeout wait={stage} addr=0x36 reg=0x0C rx=0/2"
        )));
        assert!(out.contains("SCL=1 SDA=1 BUSY=1"));
        assert!(out.contains("CKCFG=0x802D RT=0x0011"));
        assert!(out.contains("last fault: Timeout"));
        assert!(!out.contains("avg/min/max"));
        if flag == 0x44 {
            assert!(out.contains("STAT0=0x0040"));
        }
        b.ports[0].stall_at = None;
        let out = b.run(
            &mut shell,
            b"i2c_read 0 0x35 0x0E 2\ni2c_read 0 0x36 0x0E 2\n",
        );
        assert!(out.contains("NACK") && out.contains("I2C0: 0A BC"));
        assert!(!b.ports[0].busy);
    }
}

#[test]
fn wait_stage_identifies_each_missing_event() {
    // 各イベントの直前でペリフェラルを停止し、復旧前の記録を確認する。
    for (len, steps, wait) in [
        (2, 1, "START.SBSEND"),
        (2, 2, "addrW.ADDSEND"),
        (2, 3, "reg.TBE"),
        (2, 4, "reg.BTC"),
        (2, 5, "restart.SBSEND"),
        (2, 6, "addrR.ADDSEND"),
        (1, 7, "rx.RBNE"),
        (2, 7, "last2.BTC"),
        (3, 7, "last3.BTC"),
        (4, 7, "rx.RBNE"),
        (4, 8, "last3.BTC"),
        (4, 9, "last2.BTC"),
        (2, 8, "stop.STOP=0"),
        (2, 8, "stop.I2CBSY=0"),
    ] {
        let mut p = MockPort {
            addr: Some(0x36),
            ..MockPort::default()
        };
        let mut t = i2c::Transfer::new(i2c::Request::read(0x36, 0x0e, len).unwrap(), 0);
        for n in 1..=steps {
            assert!(t.poll(&mut p, n * 270).is_pending());
        }
        p.flags = 0;
        if steps == 8 && len == 2 {
            p.busy = true;
            if wait == "stop.STOP=0" {
                p.ctl |= 0x200;
            }
        }
        assert!(t.poll(&mut p, steps * 270 + 270).is_pending());
        assert!(t.poll(&mut p, steps * 270 + 54_000).is_pending());
        let fault = p.last_fault.unwrap();
        assert_eq!(fault.wait, wait);
        assert_eq!(fault.error, i2c::Error::Timeout);
    }
}
