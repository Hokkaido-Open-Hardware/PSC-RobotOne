//! I2C1 の単発読み取り。FOC 中は制御用の AS5600 転送から切り出す。
use super::{Board, Mode, Motor, Request, Stage, Transfer, i2c};
use core::fmt::{self, Write};
use core::task::Poll;

pub(super) const AS5600: u8 = 0x36;
pub(super) const STATUS: u8 = 0x0b;

pub struct I2cRead {
    addr: u8,
    reg: u8,
    len: usize,
    result: Option<Result<(), i2c::Error>>,
    bytes: [u8; i2c::MAX_LEN],
    sent: usize,
}

fn byte(s: &str) -> Option<u8> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).ok()
    } else {
        s.parse().ok()
    }
}

impl Motor {
    pub fn i2c_read(&mut self, args: &[&str], now: u32) -> Result<I2cRead, &'static str> {
        const USAGE: &str = "i2c_read 1 addr reg len (1..32)";
        let ["1", addr, reg, len] = args else {
            return Err(USAGE);
        };
        let addr = byte(addr).ok_or(USAGE)?;
        let reg = byte(reg).ok_or(USAGE)?;
        let len = len.parse::<u8>().map_err(|_| USAGE)?;
        let request = Request::read(addr, reg, len).ok_or(USAGE)?;
        let mut read = I2cRead {
            addr,
            reg,
            len: len.into(),
            result: None,
            bytes: [0; i2c::MAX_LEN],
            sent: 0,
        };
        match self.mode {
            Mode::Idle | Mode::OpenLoop => {
                if self.transfer.is_some() {
                    return Err("I2C busy");
                }
                self.transfer = Some(Transfer::new(request, now));
            }
            Mode::Current | Mode::Trial | Mode::Align => {
                // 角度の上位バイトからの読み出しには AS5600 固有の繰り返しがある。
                if addr != AS5600
                    || !matches!(
                        (reg, len),
                        (STATUS, 1..=3) | (0x0c | 0x0e, 1..=2) | (0x0d | 0x0f, 1)
                    )
                {
                    return Err("FOC uses I2C1, read AS5600 STATUS, RAW ANGLE or ANGLE only");
                }
                if self.stage == Stage::Pwm {
                    let [hi, lo] = (self.raw as u16).to_be_bytes();
                    read.capture_encoder(&[self.status, hi, lo]);
                }
            }
            Mode::Test | Mode::Ident | Mode::Zero | Mode::Noise | Mode::PosZero | Mode::Free => {
                return Err("I2C busy");
            }
        }
        Ok(read)
    }

    // 表示中断や停止後も、バス解放・エラー復旧まで転送を進める。
    pub(super) fn poll_read(&mut self, board: &mut impl Board, reply: Option<&mut I2cRead>) {
        let Some(t) = &mut self.transfer else { return };
        let now = board.ticks() as u32;
        if let Poll::Ready(result) = t.poll(board.port(), now) {
            if let Some(reply) = reply {
                if result.is_ok() {
                    reply.bytes[..reply.len].copy_from_slice(t.bytes());
                }
                reply.result = Some(result);
            }
            self.transfer = None;
        }
    }
}

impl I2cRead {
    pub(super) fn needs_angle(&self) -> bool {
        self.reg >= 0x0e && self.result.is_none()
    }

    pub(super) fn capture_encoder(&mut self, bytes: &[u8]) {
        let start = usize::from(self.reg - STATUS);
        if self.result.is_none()
            && let Some(data) = bytes.get(start..start + self.len)
        {
            self.bytes[..self.len].copy_from_slice(data);
            self.result = Some(Ok(()));
        }
    }

    pub fn write_next(&mut self, out: &mut impl Write) -> Result<bool, fmt::Error> {
        match self.result {
            None => return Ok(false),
            Some(Err(error)) => {
                write!(out, "error: I2C1 {error:?}\r\n")?;
                return Ok(true);
            }
            Some(Ok(())) => {}
        }
        if self.sent == 0 {
            out.write_str("I2C1:")?;
        }
        let end = (self.sent + 8).min(self.len);
        for byte in &self.bytes[self.sent..end] {
            write!(out, " {byte:02X}")?;
        }
        self.sent = end;
        if end < self.len {
            return Ok(false);
        }
        out.write_str("\r\n")?;
        if self.addr == AS5600 {
            let pair = match (self.reg, self.len) {
                (STATUS, 3) => Some(("RAW_ANGLE", 1)),
                (0x0c, 2) => Some(("RAW_ANGLE", 0)),
                (0x0e, 2) => Some(("ANGLE", 0)),
                _ => None,
            };
            if let Some((name, i)) = pair {
                let raw = u16::from_be_bytes([self.bytes[i], self.bytes[i + 1]]) & 0x0fff;
                let mdeg = (u32::from(raw) * 22_500 + 128) / 256;
                write!(
                    out,
                    "AS5600 {name}={raw} {}.{:03} deg\r\n",
                    mdeg / 1000,
                    mdeg % 1000
                )?;
            }
        }
        Ok(true)
    }
}
