#![no_std]

mod commands;
mod diagnostics;
#[path = "../../i2c_test/src/encoder.rs"]
pub mod encoder;
mod field;
mod foc;
#[path = "../../i2c_test/src/i2c.rs"]
pub mod i2c;
mod swing;

#[cfg(test)]
mod tests;

use core::fmt::{self, Write};
use foc::{Fault, Motor};

const SECOND: u64 = 27_000_000;
pub const PERIOD: u32 = 108_000_000 / 20_000;
const PROMPT: &str = "PSC-MCU> ";
// foc_info の停止時記録を、制御ループをブロックせずに送信する。
const TX_LEN: usize = 2048;

pub struct RxError;

/// TIMER3 のレジスタと EN 端子の読み戻し。負荷端の電圧測定値ではない。
#[derive(Clone, Copy)]
pub struct PwmReadback {
    pub period: u32,
    pub compare: [u32; 3],
    pub counter_on: bool,
    pub channels: u32,
    pub en: bool,
}

pub trait Board {
    fn receive(&mut self) -> Option<Result<u8, RxError>>;
    fn try_send(&mut self, byte: u8) -> bool;
    fn ticks(&self) -> u64;
    fn port(&mut self) -> &mut impl i2c::Port;
    fn pwm_init(&mut self) -> bool;
    fn arm(&mut self) -> bool;
    fn write_phases(&mut self, duty: [u32; 3]);
    fn pwm_readback(&self) -> PwmReadback;
    fn disable(&mut self);
}

struct Output {
    bytes: [u8; TX_LEN],
    head: usize,
    len: usize,
}

impl Write for Output {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        if self.len + text.len() > TX_LEN {
            return Err(fmt::Error);
        }
        for byte in text.bytes() {
            self.bytes[(self.head + self.len) % TX_LEN] = byte;
            self.len += 1;
        }
        Ok(())
    }
}

pub struct Shell {
    motor: Motor,
    diagnostics: diagnostics::Diagnostics,
    tx: Output,
    line: [u8; 96],
    len: usize,
    after_cr: bool,
    invalid: bool,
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
            head: 0,
            len: 0,
        };
        let motor = Motor::new();
        motor.experiment_info(&mut tx).unwrap();
        tx.write_str(PROMPT).unwrap();
        Self {
            motor,
            diagnostics: diagnostics::Diagnostics::default(),
            tx,
            line: [0; 96],
            len: 0,
            after_cr: false,
            invalid: false,
        }
    }

    /// 送信が詰まってもコマンド処理と制御周期を待たせない。
    pub fn poll(&mut self, board: &mut impl Board) {
        if self.service(board).is_err() {
            self.diagnostics.stop();
            self.motor.fail(board, Fault::Uart);
            self.tx.len = 0;
            self.tx
                .write_str("\r\nTX overflow, outputs disabled\r\n")
                .unwrap();
            self.tx.write_str(PROMPT).unwrap();
        }
        if self.tx.len != 0 && board.try_send(self.tx.bytes[self.tx.head]) {
            self.tx.head = (self.tx.head + 1) % TX_LEN;
            self.tx.len -= 1;
        }
    }

    fn service(&mut self, board: &mut impl Board) -> fmt::Result {
        match board.receive() {
            Some(Ok(3)) => {
                self.diagnostics.stop();
                self.motor.stop(board);
                self.len = 0;
                self.invalid = false;
                self.tx.len = 0;
                self.tx.write_str("^C\r\nMotor outputs disabled\r\n")?;
                if !self.diagnostics.busy() {
                    self.tx.write_str(PROMPT)?;
                }
            }
            Some(Ok(byte)) => self.input(byte, board)?,
            Some(Err(_)) => {
                self.diagnostics.stop();
                self.motor.fail(board, Fault::Uart);
                self.invalid = true;
                self.tx.write_str("\r\nUART error, outputs disabled\r\n")?;
            }
            None => {}
        }

        if self.diagnostics.busy() {
            if self
                .diagnostics
                .poll(board, self.tx.len == 0, &mut self.tx)?
            {
                self.tx.write_str(PROMPT)?;
                self.tx
                    .write_str(core::str::from_utf8(&self.line[..self.len]).unwrap())?;
            }
            return Ok(());
        }

        // 毎周期の警告送信で UART が詰まらないよう、初回検出時だけ通知する。
        let warned = self.motor.weak_status().is_some();
        let result = self.motor.poll(board);
        if let Err(fault) = result {
            self.motor.fail(board, fault);
        }
        let warning = result.is_ok() && !warned && self.motor.weak_status().is_some();
        if warning {
            self.tx
                .write_str("\r\nwarning: AS5600 weak magnetic field (ML=1), experiment=on\r\n")?;
        }
        match result {
            Ok(false) if !warning => return Ok(()),
            Ok(false) => {}
            Ok(true) => self.motor.alignment_result(&mut self.tx)?,
            Err(Fault::MagnetWeak) => self.tx.write_str(
                "\r\nerror: MagnetWeak, outputs disabled (ML=1, experiment=off). See foc_info\r\n",
            )?,
            Err(fault) => write!(
                self.tx,
                "\r\nerror: {fault:?}, outputs disabled. See foc_info\r\n"
            )?,
        }
        self.tx.write_str(PROMPT)?;
        self.tx
            .write_str(core::str::from_utf8(&self.line[..self.len]).unwrap())
    }

    fn input(&mut self, byte: u8, board: &mut impl Board) -> fmt::Result {
        let skip = self.after_cr && byte == b'\n';
        self.after_cr = byte == b'\r';
        if skip {
            return Ok(());
        }
        match byte {
            b'\r' | b'\n' => {
                let line = core::str::from_utf8(&self.line[..self.len]).unwrap().trim();
                self.len = 0;
                if !self.diagnostics.streaming() {
                    self.tx.write_str("\r\n")?;
                }
                if self.invalid {
                    self.invalid = false;
                    self.tx.write_str("error: input discarded\r\n")?;
                } else if !line.is_empty() {
                    if line == "foc_stop" {
                        self.diagnostics.stop();
                        self.motor
                            .execute(commands::Command::Stop, board, &mut self.tx)?;
                    } else if self.diagnostics.busy() && line != "encoder_stop" {
                        self.tx
                            .write_str("error: I2C1 busy, wait or run encoder_stop\r\n")?;
                    } else if let Some(cmd) = commands::parse(line) {
                        self.motor.execute(cmd, board, &mut self.tx)?;
                    } else if let Some(cmd) = commands::diagnostic(line) {
                        if self.motor.diagnostics_ready() {
                            self.diagnostics.start(cmd, board.ticks(), &mut self.tx)?;
                        } else {
                            self.tx
                                .write_str("error: foc_stop first, wait for I2C1 idle\r\n")?;
                        }
                    } else {
                        self.tx
                            .write_str("error: invalid command or arguments (try help)\r\n")?;
                    }
                }
                if !self.diagnostics.busy() {
                    self.tx.write_str(PROMPT)?;
                }
            }
            _ if self.invalid => {}
            8 | 127 => {
                if self.len != 0 {
                    self.len -= 1;
                    if !self.diagnostics.streaming() {
                        self.tx.write_str("\x08 \x08")?;
                    }
                }
            }
            b' '..=b'~' | b'\t' if self.len < self.line.len() => {
                let byte = if byte == b'\t' { b' ' } else { byte };
                self.line[self.len] = byte;
                self.len += 1;
                if !self.diagnostics.streaming() {
                    self.tx.write_char(char::from(byte))?;
                }
            }
            _ => self.invalid = true,
        }
        Ok(())
    }
}
