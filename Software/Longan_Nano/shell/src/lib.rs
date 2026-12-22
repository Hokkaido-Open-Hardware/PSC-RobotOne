#![no_std]

mod commands;

#[cfg(test)]
mod tests;

use core::fmt::{self, Write};

const PROMPT: &str = "PSC-MCU> ";
const LINE_LEN: usize = 96;
const RX_LEN: usize = 128;
const TX_LEN: usize = 512;

pub struct RxError;

/// UART 操作は送受信可能になるまで待たず、現在の状態を返す。
pub trait Board {
    fn receive(&mut self) -> Option<Result<u8, RxError>>;
    fn try_send(&mut self, byte: u8) -> bool;
    fn tx_complete(&self) -> bool;
    fn led(&self) -> bool;
    fn set_led(&mut self, on: bool);
    fn uptime_seconds(&self) -> u64;
    fn reboot(&mut self);
}

struct Output {
    bytes: [u8; TX_LEN],
    pos: usize,
    len: usize,
}

impl Output {
    fn reset(&mut self, text: &str) {
        self.pos = 0;
        self.len = text.len();
        self.bytes[..self.len].copy_from_slice(text.as_bytes());
    }
}

impl Write for Output {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        let dst = self.bytes.get_mut(self.len..end).ok_or(fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

pub struct Shell {
    rx: [u8; RX_LEN],
    head: usize,
    pending: usize,
    line: [u8; LINE_LEN],
    len: usize,
    after_cr: bool,
    error: Option<&'static str>,
    tx: Output,
    reboot: bool,
}

impl Default for Shell {
    fn default() -> Self {
        Self::new()
    }
}

impl Shell {
    pub fn new() -> Self {
        let mut tx = Output {
            bytes: [0; TX_LEN],
            pos: 0,
            len: 0,
        };
        tx.reset(PROMPT);
        Self {
            rx: [0; RX_LEN],
            head: 0,
            pending: 0,
            line: [0; LINE_LEN],
            len: 0,
            after_cr: false,
            error: None,
            tx,
            reboot: false,
        }
    }

    /// 1 回に受信、入力処理、送信をそれぞれ最大 1 バイト進める。
    pub fn poll(&mut self, board: &mut impl Board) {
        if !self.reboot {
            match board.receive() {
                Some(Ok(byte)) => {
                    if self.pending == RX_LEN {
                        self.discard("input overflow");
                    }
                    self.rx[(self.head + self.pending) % RX_LEN] = byte;
                    self.pending += 1;
                }
                Some(Err(_)) => self.discard("UART error"),
                None => {}
            }
        }

        // 前の応答を送信中も受信を続ける。応答同士は混ぜない。
        if self.tx.pos == self.tx.len && self.reboot {
            if board.tx_complete() {
                board.reboot();
            }
            return;
        }
        if self.tx.pos == self.tx.len && self.pending > 0 {
            let byte = self.rx[self.head];
            self.head = (self.head + 1) % RX_LEN;
            self.pending -= 1;
            self.tx.reset("");
            if self.input(byte, board).is_err() {
                self.tx.reset("\r\nerror: response too long\r\n");
                self.tx.write_str(PROMPT).unwrap();
            }
        }
        if self.tx.pos < self.tx.len && board.try_send(self.tx.bytes[self.tx.pos]) {
            self.tx.pos += 1;
        }
    }

    // 欠落した入力を別のコマンドとして実行しない。次の改行から再開する。
    fn discard(&mut self, reason: &'static str) {
        self.pending = 0;
        self.after_cr = false;
        self.error = Some(reason);
    }

    fn input(&mut self, byte: u8, board: &mut impl Board) -> fmt::Result {
        let skip_lf = self.after_cr && byte == b'\n';
        self.after_cr = byte == b'\r';
        if skip_lf {
            return Ok(());
        }

        match byte {
            b'\r' | b'\n' => {
                self.tx.write_str("\r\n")?;
                let line = &self.line[..self.len];
                self.len = 0;
                if let Some(reason) = self.error.take() {
                    write!(self.tx, "error: {reason}\r\n")?;
                } else if let Ok(line) = core::str::from_utf8(line) {
                    let action = commands::run(line, board, &mut self.tx)?;
                    self.reboot = action == commands::Action::Reboot;
                }
                if !self.reboot {
                    self.tx.write_str(PROMPT)?;
                }
            }
            _ if self.error.is_some() => {}
            0x08 | 0x7f => {
                if self.len > 0 {
                    self.len -= 1;
                    self.tx.write_str("\x08 \x08")?;
                }
            }
            b' '..=b'~' | b'\t' => {
                if self.len == LINE_LEN {
                    self.error = Some("line too long");
                } else {
                    let byte = if byte == b'\t' { b' ' } else { byte };
                    self.line[self.len] = byte;
                    self.len += 1;
                    self.tx.write_char(char::from(byte))?;
                }
            }
            _ => self.error = Some("invalid character"),
        }
        Ok(())
    }
}
