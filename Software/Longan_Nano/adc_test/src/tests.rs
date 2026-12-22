extern crate std;

use super::*;
use std::string::String;

#[derive(Default)]
struct MockBoard {
    rx: Option<Result<u8, RxError>>,
    output: String,
    blocked: bool,
    complete: bool,
    led: bool,
    rebooted: bool,
    now: u64,
    scans: usize,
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

    fn ticks(&self) -> u64 {
        self.now
    }

    fn read_adc(&mut self) -> Result<Scan, &'static str> {
        self.scans += 1;
        self.now = self.now.wrapping_add(270);
        if let Some(reason) = self.fault {
            return Err(reason);
        }
        Ok(Scan {
            raw: [0, 2048, 4095],
            ticks: 270,
        })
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
            if shell.pending == 0 && shell.tx.pos == shell.tx.len && shell.bench.is_none() {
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
        now: 42 * TICKS_PER_SECOND,
        ..MockBoard::default()
    };
    board.feed(&mut shell, b"help\r\ninfo\nuptime\r");
    assert!(board.output.is_empty());
    board.blocked = false;
    board.drain(&mut shell);
    assert!(board.output.starts_with("PSC-MCU> help\r\n"));
    for command in [
        "help",
        "info",
        "led",
        "uptime",
        "reboot",
        "adc_read",
        "adc_stream",
        "adc_stop",
        "adc_bench",
    ] {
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

const ROW: &str = "PA0=0(0.000V) PA3=2048(1.650V) PA4=4095(3.300V)\r\n";

#[test]
fn single_read_and_argument_validation() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    for line in ["adc_read 1", "adc_bench 2", "adc_stop now"] {
        board.feed(&mut shell, line.as_bytes());
        assert!(
            board
                .run(&mut shell, b"\r")
                .contains("expected no arguments")
        );
    }
    for suffix in ["", " 0", " -1", " 201", " 1.5", " 4294967296", " 100 extra"] {
        board.feed(&mut shell, b"adc_stream");
        board.feed(&mut shell, suffix.as_bytes());
        assert!(board.run(&mut shell, b"\n").contains("usage:"));
        assert!(shell.stream.is_none());
    }
    assert_eq!(board.scans, 0);
    assert!(board.run(&mut shell, b"adc_read\r\n").contains(ROW));
    assert_eq!(board.scans, 1);
}

#[test]
fn stream_100_hz_and_stop_during_transmission() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    assert!(
        board
            .run(&mut shell, b"adc_stream 100\r\n")
            .contains("100 Hz")
    );
    for n in 1..=100 {
        board.now = n * 270_000 - 1;
        shell.poll(&mut board);
        assert_eq!(board.scans, n as usize - 1);
        board.now += 1;
        shell.poll(&mut board);
        assert_eq!(board.run(&mut shell, b""), ROW);
    }
    board.now = 101 * 270_000;
    board.blocked = true;
    shell.poll(&mut board);
    board.feed(&mut shell, b"adc_stop\r\n");
    board.now = 102 * 270_000;
    shell.poll(&mut board);
    assert_eq!(board.scans, 102);
    board.blocked = false;
    let response = board.run(&mut shell, b"");
    assert!(response.starts_with(ROW));
    assert!(response.ends_with("stopped: 1 dropped\r\nPSC-MCU> "));
    board.now += TICKS_PER_SECOND;
    shell.poll(&mut board);
    assert_eq!(board.scans, 102);
}

#[test]
fn stream_wrap_skips_missed_deadlines_and_recovers_from_error() {
    let mut shell = Shell::new();
    let mut board = MockBoard {
        now: u64::MAX - 100,
        ..MockBoard::default()
    };
    board.run(&mut shell, b"adc_stream 200\n");
    assert!(
        board
            .run(&mut shell, b"adc_bench\n")
            .contains("adc_stop first")
    );
    board.now = board.now.wrapping_add(3 * 135_000);
    shell.poll(&mut board);
    assert_eq!(board.run(&mut shell, b""), ROW);
    assert_eq!(shell.stream.as_ref().unwrap().dropped, 2);
    board.fault = Some("ADC conversion timeout");
    board.now += 135_000;
    shell.poll(&mut board);
    assert!(
        board
            .run(&mut shell, b"")
            .ends_with("error: ADC conversion timeout\r\nPSC-MCU> ")
    );
    assert!(shell.stream.is_none());
    assert!(board.run(&mut shell, b"info\r").contains("Longan Nano"));
}

#[test]
fn bench_excludes_uart_and_waits_for_tc() {
    let mut shell = Shell::new();
    let mut board = MockBoard::default();
    board.feed(&mut shell, b"adc_bench\r\n");
    for _ in 0..100 {
        shell.poll(&mut board);
    }
    assert_eq!(board.scans, 0);
    board.complete = true;
    for i in 0..512 {
        if i > 0 {
            board.now += 270;
        }
        shell.poll(&mut board);
    }
    assert_eq!(board.scans, 512);
    board.complete = false;
    for _ in 0..100 {
        shell.poll(&mut board);
    }
    assert!(board.output.ends_with(ROW));
    board.now += 27 * 5000;
    board.complete = true;
    let report = board.run(&mut shell, b"");
    assert!(report.contains("avg 10000 ns/scan, 3333 ns/ch, min 10000 ns/scan"));
    assert!(
        report.contains("max 100000 scans/s (300000 samples/s total), sustained 50048 scans/s")
    );
    assert!(report.ends_with("UART: 5000 us/line\r\nPSC-MCU> "));
}

#[test]
fn calibration_error_leaves_shell_available() {
    let mut shell = Shell::new();
    let mut board = MockBoard {
        complete: true,
        fault: Some("ADC calibration timeout"),
        ..MockBoard::default()
    };
    for line in ["adc_read\n", "adc_bench\n"] {
        assert!(
            board
                .run(&mut shell, line.as_bytes())
                .ends_with("error: ADC calibration timeout\r\nPSC-MCU> ")
        );
    }
    assert!(board.run(&mut shell, b"led on\n").contains("led: on"));
}
