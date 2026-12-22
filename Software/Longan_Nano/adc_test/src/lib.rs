#![no_std]

mod commands;
mod measurement;

#[cfg(test)]
mod tests;

use commands::Action;
use core::fmt::{self, Write};
use measurement::{Benchmark, Stream, print_sample};

// GD32VF103 のシステムタイマーは CPU クロックの 1/4。
pub const SYSCLK_HZ: u32 = 108_000_000;
pub const TICKS_PER_SECOND: u64 = SYSCLK_HZ as u64 / 4;

pub struct Scan {
    /// PA0、PA3、PA4 の順に並べた 12 bit の変換値。
    pub raw: [u16; 3],
    /// ソフトウェアトリガー直前から DMA 完了を確認するまで。
    pub ticks: u64,
}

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
    fn ticks(&self) -> u64;
    fn read_adc(&mut self) -> Result<Scan, &'static str>;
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
    bench: Option<Benchmark>,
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
            bench: None,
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
            self.bench = None;
            self.stream = None;
            self.tx.reset("\r\nerror: response too long\r\n");
            self.tx.write_str(PROMPT).unwrap();
        }
        if self.tx.pos < self.tx.len && board.try_send(self.tx.bytes[self.tx.pos]) {
            self.tx.pos += 1;
        }
    }

    fn service(&mut self, board: &mut impl Board) -> fmt::Result {
        if self.tx.pos == self.tx.len {
            self.tx.reset("");
            if let Some(bench) = &mut self.bench {
                if bench.poll(board, &mut self.tx)? {
                    self.bench = None;
                    self.tx.write_str(PROMPT)?;
                }
                return Ok(());
            }
            if self.pending > 0 {
                let byte = self.rx[self.head];
                self.head = (self.head + 1) % RX_LEN;
                self.pending -= 1;
                self.input(byte, board)?;
            }
        }
        // 別の行を送信中も変換する。送信が追いつかない場合は表示だけを省く。
        if let Some(stream) = &mut self.stream {
            if stream.fault.is_none() && stream.due(board.ticks()) {
                match board.read_adc() {
                    Ok(scan) if self.tx.pos == self.tx.len => print_sample(&mut self.tx, scan.raw)?,
                    Ok(_) => stream.dropped += 1,
                    Err(reason) => stream.fault = Some(reason),
                }
            }
            if let Some(reason) = stream.fault
                && self.tx.pos == self.tx.len
            {
                self.stream = None;
                write!(self.tx, "error: {reason}\r\n{PROMPT}")?;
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
                    match commands::run(line, board, &mut self.tx)? {
                        Action::Prompt => {}
                        Action::Stream(hz) => {
                            self.stream = Some(Stream::new(board.ticks(), hz));
                            write!(self.tx, "stream: {hz} Hz (adc_stop to stop)\r\n")?;
                        }
                        Action::Stop => {
                            let dropped = self.stream.take().map_or(0, |s| s.dropped);
                            write!(self.tx, "stopped: {dropped} dropped\r\n")?;
                        }
                        Action::Bench if self.stream.is_some() => {
                            self.tx.write_str("error: run adc_stop first\r\n")?;
                        }
                        Action::Bench => self.bench = Some(Benchmark::default()),
                        Action::Reboot => {
                            self.stream = None;
                            self.reboot = true;
                        }
                    }
                }
                if !self.reboot && self.stream.is_none() && self.bench.is_none() {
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
