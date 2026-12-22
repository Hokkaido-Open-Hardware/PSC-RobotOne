#![no_std]

mod commands;
pub mod encoder;
pub mod i2c;
mod measurement;

#[cfg(test)]
mod tests;

use commands::Action;
use core::fmt::{self, Write};
use measurement::{Benchmark, Job, Scan, Stream};

// GD32VF103 のシステムタイマーは CPU クロックの 1/4。
pub const SYSCLK_HZ: u32 = 108_000_000;
pub const TICKS_PER_SECOND: u64 = SYSCLK_HZ as u64 / 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bus {
    I2c0,
    I2c1,
}

const PROMPT: &str = "PSC-MCU> ";
const LINE_LEN: usize = 96;
const RX_LEN: usize = 128;
const TX_LEN: usize = 768;

pub struct RxError;

/// UART 操作は送受信可能になるまで待たず、現在の状態を返す。
pub trait Board {
    fn receive(&mut self) -> Option<Result<u8, RxError>>;
    fn try_send(&mut self, byte: u8) -> bool;
    fn tx_complete(&self) -> bool;
    fn led(&self) -> bool;
    fn set_led(&mut self, on: bool);
    fn ticks(&self) -> u64;
    fn cycles(&self) -> u32;
    fn port(&mut self, bus: Bus) -> &mut impl i2c::Port;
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
    stream: Option<Stream>,
    job: Option<Job>,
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
            stream: None,
            job: None,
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
        if self.service(board).is_err() {
            self.job = None;
            self.stream = None;
            self.tx.reset("\r\nerror: response too long\r\n");
            self.tx.write_str(PROMPT).unwrap();
        }
        if self.tx.pos < self.tx.len && board.try_send(self.tx.bytes[self.tx.pos]) {
            self.tx.pos += 1;
        }
    }

    fn service(&mut self, board: &mut impl Board) -> fmt::Result {
        if self.tx.pos != self.tx.len {
            return Ok(());
        }
        self.tx.reset("");
        if let Some(job) = &mut self.job {
            if let core::task::Poll::Ready(result) = job.poll(board, &mut self.tx)? {
                self.job = None;
                if let Err(failure) = result {
                    measurement::report_failure(&mut self.tx, board, failure)?;
                    self.stream = None;
                }
                if self.stream.is_none() {
                    self.tx.write_str(PROMPT)?;
                }
            }
            return Ok(());
        }
        if self.pending > 0 {
            let byte = self.rx[self.head];
            self.head = (self.head + 1) % RX_LEN;
            self.pending -= 1;
            self.input(byte, board)?;
        } else if let Some(stream) = &mut self.stream {
            let now = board.ticks();
            if stream.due(now) {
                self.job = Some(Job::Encoder(stream.bus, stream.sensor.read(now as u32)));
            }
        }
        Ok(())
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
                if self.stream.is_none() {
                    self.tx.write_str("\r\n")?;
                }
                let line = &self.line[..self.len];
                self.len = 0;
                if let Some(reason) = self.error.take() {
                    write!(self.tx, "error: {reason}\r\n")?;
                } else if let Ok(line) = core::str::from_utf8(line) {
                    if self.stream.is_some() && line.trim() != "encoder_stop" {
                        self.tx.write_str("run encoder_stop first\r\n")?;
                    } else {
                        let now = board.ticks();
                        let action = commands::run(line, board, &mut self.tx)?;
                        match action {
                            Action::Prompt => {}
                            Action::Stream(b, s, hz) => {
                                self.stream = Some(Stream::new(b, s, hz, now));
                                write!(self.tx, "stream: {hz} Hz (encoder_stop to stop)\r\n")?;
                            }
                            Action::Stop => {
                                let dropped = self.stream.take().map_or(0, |s| s.dropped);
                                write!(self.tx, "stopped: {dropped} dropped\r\n")?;
                            }
                            Action::Scan(b) => self.job = Some(Job::Scan(Scan::new(b, now as u32))),
                            Action::Read(b, req) => {
                                self.job = Some(Job::Read(b, i2c::Transfer::new(req, now as u32)))
                            }
                            Action::Encoder(b, s) => {
                                self.job = Some(Job::Encoder(b, s.read(now as u32)))
                            }
                            Action::Bench(b, req) => {
                                self.job = Some(Job::Bench(Benchmark::single(b, req)))
                            }
                            Action::Dual(sensors) => {
                                self.job = Some(Job::Bench(Benchmark::dual(sensors)));
                            }
                            Action::Reboot => self.reboot = true,
                        }
                    }
                }
                if !self.reboot && self.stream.is_none() && self.job.is_none() {
                    self.tx.write_str(PROMPT)?;
                }
            }
            _ if self.error.is_some() => {}
            0x08 | 0x7f => {
                if self.len > 0 {
                    self.len -= 1;
                    if self.stream.is_none() {
                        self.tx.write_str("\x08 \x08")?;
                    }
                }
            }
            b' '..=b'~' | b'\t' => {
                if self.len == LINE_LEN {
                    self.error = Some("line too long");
                } else {
                    let byte = if byte == b'\t' { b' ' } else { byte };
                    self.line[self.len] = byte;
                    self.len += 1;
                    if self.stream.is_none() {
                        self.tx.write_char(char::from(byte))?;
                    }
                }
            }
            _ => self.error = Some("invalid character"),
        }
        Ok(())
    }
}
