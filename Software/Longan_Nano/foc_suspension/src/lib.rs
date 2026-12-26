#![no_std]

mod adc_stats;
mod commands;
mod current;
mod current_baseline;
mod field;
mod foc;
mod timing;
pub use timing::Timing;
#[path = "../../i2c_test/src/i2c.rs"]
pub mod i2c;
#[path = "../../foc_basic/src/field.rs"]
mod voltage;
const SECOND: u64 = TICKS_PER_SECOND;

use foc::{Motor, Report};

#[cfg(test)]
mod tests;

use core::fmt::{self, Write};

pub const SYSCLK_HZ: u32 = 108_000_000;
pub const TICKS_PER_SECOND: u64 = SYSCLK_HZ as u64 / 4;
pub const EN_SETTLE_TICKS: u64 = TICKS_PER_SECOND * 5 / 1000;

const PROMPT: &str = "PSC-MCU> ";
const LINE_LEN: usize = 96;
pub const PERIOD: u32 = SYSCLK_HZ / 20_000;
const MAX_COMPARE: u32 = PERIOD * 70 / 100;
const TX_LEN: usize = 2048;

/// USART_STAT 下位 4 ビット（ORERR、NERR、FERR、PERR）。
pub struct RxError(pub u8);

/// 同期測定終了時のフラグ。次のトリガーを閉じ、DMA を再設定する前に取得する。
#[derive(Clone, Copy, Default)]
pub struct AdcSyncStatus {
    pub compared: bool,
    pub started: bool,
    pub complete: bool,
    pub dma_error: bool,
    pub remaining: u32,
    // DMA 完了を検出した時の TIMER3 とシステムタイマー。
    pub dma_cnt: u16,
    pub dma_ticks: u64,
}

impl AdcSyncStatus {
    pub fn valid(self) -> bool {
        self.compared && self.started && self.complete && !self.dma_error && self.remaining == 0
    }
}

/// ADC0_RDATA の下位 16 bit は右詰め 12 bit。未転送の 0xffff もここで弾く。
pub fn decode_adc_dma(words: [u32; 3], remaining: u32) -> Option<[u16; 3]> {
    let raw = words.map(|v| v as u16);
    (remaining == 0 && raw.iter().all(|v| *v <= 4095)).then_some(raw)
}

#[derive(Default)]
struct UartStats {
    rx_errors: u32,
    last_flags: u8,
    invalid_bytes: u32,
    last_byte: u8,
    long_lines: u32,
    tx_overflows: u32,
}

impl UartStats {
    fn report(&self, out: &mut impl Write) -> fmt::Result {
        write!(
            out,
            "UART rx_errors={} last_flags=0x{:02X} invalid_bytes={} last_byte=0x{:02X} long_lines={} tx_overflows={}\r\n",
            self.rx_errors,
            self.last_flags,
            self.invalid_bytes,
            self.last_byte,
            self.long_lines,
            self.tx_overflows
        )
    }
}

/// UART 操作は送受信可能になるまで待たず、現在の状態を返す。
pub trait Board {
    fn receive(&mut self) -> Option<Result<u8, RxError>>;
    fn try_send(&mut self, byte: u8) -> bool;
    fn tx_complete(&self) -> bool;
    fn led(&self) -> bool;
    fn set_led(&mut self, on: bool);
    fn uptime_seconds(&self) -> u64;
    /// PA0、PA3、PA4 の順に 12 bit の生値を 1 組取得。PWM 中は毎回次の CH3 を待つ。
    fn read_adc(&mut self) -> Result<[u16; 3], &'static str>;
    /// TIMER3 停止、三相 GPIO Low、EN が指定レベルであることを確認する。
    fn phases_low(&self, en: bool) -> bool;
    /// 三相を Low に保ち EN だけを上げる。呼び出し側が整定時間と遮断を管理する。
    fn enable_driver(&mut self) -> Result<(), &'static str>;
    /// 単発診断専用。校正・駆動では poll で同じ時間を待つ。
    fn wait_for_en(&mut self) -> Result<(), &'static str>;
    fn ticks(&self) -> u64;
    fn port(&mut self) -> &mut impl i2c::Port;
    fn pwm_init(&mut self, timing: Timing) -> bool;
    /// 指定 EN レベルと三相 GPIO Low を維持し、ADC 同期用の CH3 だけを開始する。
    fn start_timer(&mut self, en: bool) -> bool;
    fn sync_only_ok(&self, en: bool) -> bool;
    fn sync_status(&self) -> Option<AdcSyncStatus>;
    fn arm(&mut self) -> bool;
    fn write_phases(&mut self, duty: [u32; 3]);
    /// 電流 FOC の比較値を期限内にまとめて反映する。遅れたときは旧値を維持する。
    fn write_phases_before(&mut self, duty: [u32; 3], previous: [u32; 3], deadline: u64) -> bool;
    /// 駆動中に EN、タイマー設定、比較値を読み返す。
    fn pwm_ok(&self, duty: [u32; 3]) -> bool;
    fn disable(&mut self);
    fn reboot(&mut self);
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

// ヒープを使わず、同時に 1 件だけ保持する応答の領域を診断の集計にも使う。
#[expect(clippy::large_enum_variant)]
enum Reply {
    Info(Report),
    Adc(adc_stats::AdcReport),
    I2c(foc::I2cRead),
    Diag(foc::Diagnostic),
    Ident(usize),
    CurrentTrace(usize),
    SwingLog(usize),
    DamperLog(usize),
    Baseline(&'static str),
}

impl Reply {
    fn write_next(&mut self, motor: &Motor, out: &mut impl Write) -> Result<bool, fmt::Error> {
        match self {
            Self::Info(report) => report.write_next(out),
            Self::Adc(report) => report.write_next(out),
            Self::I2c(read) => read.write_next(out),
            Self::Diag(diag) => diag.write_next(out),
            Self::Ident(line) => motor.write_ident(line, out),
            Self::CurrentTrace(line) => motor.write_trace(line, out),
            Self::DamperLog(line) => motor.write_damper_log(line, out),
            Self::SwingLog(line) => motor.write_swing_log(line, out),
            Self::Baseline(label) => {
                motor.write_baseline(label, out)?;
                Ok(true)
            }
        }
    }
}

pub struct Shell {
    motor: Motor,
    uart: UartStats,
    report: Option<Reply>,
    reboot: bool,
    tx: Output,
    line: [u8; LINE_LEN],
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
        tx.write_str(PROMPT).unwrap();
        Self {
            motor: Motor::new(),
            uart: UartStats::default(),
            report: None,
            reboot: false,
            tx,
            line: [0; LINE_LEN],
            len: 0,
            after_cr: false,
            invalid: false,
        }
    }

    /// 送信が詰まってもコマンド処理と制御周期を待たせない。
    pub fn poll(&mut self, board: &mut impl Board) {
        if self.service(board).is_err() {
            self.report = None;
            self.len = 0;
            self.invalid = true;
            self.uart.tx_overflows = self.uart.tx_overflows.saturating_add(1);
            self.motor.uart_stop(board);
            self.tx.len = 0;
            self.tx
                .write_str("\r\nTX overflow, outputs disabled\r\n")
                .unwrap();
            self.tx.write_str(PROMPT).unwrap();
        }
        // UART エラーによる停止も含め、遮断後にだけ記録を送信する。
        if let Some(log) = self.motor.pending_log.take() {
            self.report = Some(match log {
                foc::Log::PartialIdent => Reply::Ident(0),
                foc::Log::CurrentTrace => Reply::CurrentTrace(0),
                foc::Log::Baseline(label) => Reply::Baseline(label),
            });
        }
        if !self.motor.identifying()
            && self.tx.len != 0
            && board.try_send(self.tx.bytes[self.tx.head])
        {
            self.tx.head = (self.tx.head + 1) % TX_LEN;
            self.tx.len -= 1;
        }
    }

    fn service(&mut self, board: &mut impl Board) -> fmt::Result {
        if self.reboot {
            if self.tx.len == 0 && board.tx_complete() {
                board.reboot();
            }
            return Ok(());
        }
        match board.receive() {
            Some(Ok(3)) => {
                self.motor.stop(board);
                self.report = None;
                self.len = 0;
                self.invalid = false;
                self.tx.len = 0;
                self.tx.write_str("^C\r\nMotor outputs disabled\r\n")?;
                if self.motor.pending_log.is_none() {
                    self.tx.write_str(PROMPT)?;
                }
            }
            Some(Ok(byte)) => self.input(byte, board)?,
            Some(Err(RxError(flags))) => {
                self.motor.uart_stop(board);
                self.report = None;
                self.uart.rx_errors = self.uart.rx_errors.saturating_add(1);
                self.uart.last_flags = flags;
                self.len = 0;
                self.after_cr = false;
                if !self.invalid {
                    self.tx.write_str("\r\nUART error, outputs disabled\r\n")?;
                }
                self.invalid = true;
            }
            None => {}
        }
        let ident = self.motor.identifying();
        let testing = self.motor.testing();
        let trial = self.motor.in_trial();
        let (read, diag) = match &mut self.report {
            Some(Reply::I2c(read)) => (Some(read), None),
            Some(Reply::Diag(diag)) => (None, Some(diag)),
            _ => (None, None),
        };
        match self.motor.poll(board, read, diag) {
            Ok(None) => {
                if self.motor.weak_warning {
                    self.motor.weak_warning = false;
                    self.tx
                        .write_str("\r\nWARN AS5600 weak magnet, angle available\r\n")?;
                }
                if (matches!(self.report, Some(Reply::Ident(_) | Reply::CurrentTrace(_)))
                    && self.tx.len > TX_LEN - 512)
                    || (matches!(self.report, Some(Reply::Baseline(_)))
                        && self.tx.len > TX_LEN - 640)
                {
                    return Ok(());
                }
                if matches!(self.report, Some(Reply::SwingLog(_) | Reply::DamperLog(_)))
                    && self.tx.len > TX_LEN - 256
                {
                    return Ok(());
                }
                // 診断は送信待ちを作らず、制御期限直前の整形も避ける。
                if matches!(self.report, Some(Reply::Diag(_)))
                    && (self.tx.len > TX_LEN - 160 || !self.motor.diag_output_ready(board.ticks()))
                {
                    return Ok(());
                }
                // 長い応答は分割して、各部分の間に受信と制御を進める。
                if let Some(report) = &mut self.report
                    && report.write_next(&self.motor, &mut self.tx)?
                {
                    self.report = None;
                    self.prompt()?;
                }
                return Ok(());
            }
            Ok(Some(message)) => {
                write!(self.tx, "\r\n{message}\r\n")?;
                if ident {
                    self.report = Some(Reply::Ident(0));
                    return Ok(());
                }
            }
            Err(fault) => {
                self.motor.fail_and_report(board, fault, &mut self.tx)?;
                if matches!(self.report, Some(Reply::Diag(_))) {
                    foc::Diagnostic::aborted(fault, &mut self.tx)?;
                }
            }
        }
        if testing {
            self.motor.write_test_results(&mut self.tx)?;
        } else if trial {
            self.motor.write_trial_results(&mut self.tx)?;
        }
        // 校正完了や異常通知を優先し、古い状態の表示は打ち切る。
        self.report = None;
        if self.motor.pending_log.is_some() {
            return Ok(());
        }
        self.prompt()
    }

    fn prompt(&mut self) -> fmt::Result {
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
                // 表示の途中でも次のコマンド（特に停止）を待たせない。
                if self.report.take().is_some() {
                    self.prompt()?;
                }
                self.tx.write_str("\r\n")?;
                let line = core::str::from_utf8(&self.line[..self.len]).unwrap();
                self.len = 0;
                if self.motor.identifying() {
                    // 同定中の新しい行は停止扱い。測定中の再設定・再始動を禁止。
                    self.motor.stop(board);
                    self.tx.write_str("Ident cancelled, outputs disabled\r\n")?;
                } else if self.invalid {
                    self.invalid = false;
                    self.tx.write_str("error: input discarded\r\n")?;
                } else {
                    match commands::run(line, board, &mut self.motor, &self.uart, &mut self.tx)? {
                        commands::Action::Info => {
                            self.report = Some(Reply::Info(self.motor.report()));
                            return Ok(());
                        }
                        commands::Action::Adc(report) => {
                            self.report = Some(Reply::Adc(report));
                            return Ok(());
                        }
                        commands::Action::I2c(read) => {
                            self.report = Some(Reply::I2c(read));
                            return Ok(());
                        }
                        commands::Action::Diag => {
                            self.report = Some(Reply::Diag(foc::Diagnostic::default()));
                            return Ok(());
                        }
                        commands::Action::DamperLog => {
                            self.report = Some(Reply::DamperLog(0));
                            return Ok(());
                        }
                        commands::Action::SwingLog => {
                            self.report = Some(Reply::SwingLog(0));
                            return Ok(());
                        }
                        commands::Action::Reboot => self.reboot = true,
                        commands::Action::Prompt => {}
                    }
                }
                if !self.reboot && !self.motor.identifying() && self.motor.pending_log.is_none() {
                    self.tx.write_str(PROMPT)?;
                }
            }
            _ if self.invalid => {}
            8 | 127 => {
                if self.len != 0 {
                    self.len -= 1;
                    if self.report.is_none() {
                        self.tx.write_str("\x08 \x08")?;
                    }
                }
            }
            b' '..=b'~' | b'\t' if self.len < self.line.len() => {
                let byte = if byte == b'\t' { b' ' } else { byte };
                self.line[self.len] = byte;
                self.len += 1;
                // 応答中の入力は line に保ち、プロンプトの後にまとめてエコーする。
                if self.report.is_none() {
                    self.tx.write_char(char::from(byte))?;
                }
            }
            _ => {
                self.motor.uart_stop(board);
                self.report = None;
                if self.len == self.line.len() {
                    self.uart.long_lines = self.uart.long_lines.saturating_add(1);
                } else {
                    self.uart.invalid_bytes = self.uart.invalid_bytes.saturating_add(1);
                    self.uart.last_byte = byte;
                }
                self.len = 0;
                self.invalid = true;
            }
        }
        Ok(())
    }
}
