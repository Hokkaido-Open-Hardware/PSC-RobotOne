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
            if shell.pending == 0 && shell.tx.pos == shell.tx.len {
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
