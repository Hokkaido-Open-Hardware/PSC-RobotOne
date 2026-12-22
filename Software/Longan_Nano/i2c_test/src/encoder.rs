//! シェルに依存しない角度読み取り。Sensor::read で開始し、完了まで poll する。
use crate::i2c::{Error, Port, Request, Transfer};
use core::task::Poll;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sensor {
    As5600,
    Mt6701,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Angle {
    pub raw: u16,
    pub millidegrees: u32,
}

impl Sensor {
    pub fn address(self) -> u8 {
        match self {
            Self::As5600 => 0x36,
            Self::Mt6701 => 0x06,
        }
    }

    pub fn read(self, now: u32) -> EncoderRead {
        let (reg, len) = match self {
            Self::As5600 => (0x0c, 2), // RAW ANGLE。ゼロ点・角度範囲の設定を適用しない。
            Self::Mt6701 => (0x03, 1),
        };
        let request = Request::read(self.address(), reg, len).unwrap();
        EncoderRead {
            sensor: self,
            transfer: Transfer::new(request, now),
            high: None,
        }
    }

    pub fn decode(self, bytes: [u8; 2]) -> Angle {
        let word = u16::from_be_bytes(bytes);
        let (raw, steps) = match self {
            Self::As5600 => (word & 0x0fff, 4096),
            Self::Mt6701 => (word >> 2, 16384),
        };
        // 360000 / steps を 16 で約分し、14 bit の最大値でも u32 に収める。
        let millidegrees = (u32::from(raw) * 22_500 + steps / 32) / (steps / 16);
        Angle { raw, millidegrees }
    }
}

pub struct EncoderRead {
    sensor: Sensor,
    transfer: Transfer,
    high: Option<u8>,
}

impl EncoderRead {
    /// STOP やバス復旧を待たずに制御側でサンプルを無効にできる。
    pub fn fault(&self) -> Option<Error> {
        self.transfer.fault()
    }

    pub fn poll(&mut self, port: &mut impl Port, now: u32) -> Poll<Result<Angle, Error>> {
        core::task::ready!(self.transfer.poll(port, now))?;
        let data = self.transfer.bytes();
        let bytes = match self.sensor {
            Sensor::As5600 => [data[0], data[1]],
            Sensor::Mt6701 => match self.high {
                Some(high) => [high, data[0]],
                None => {
                    // Rev.1.8 Fig.20 の順序で 0x03、0x04 を個別に読む。
                    self.high = Some(data[0]);
                    let request = Request::read(self.sensor.address(), 4, 1).unwrap();
                    self.transfer = Transfer::new(request, now);
                    return Poll::Pending;
                }
            },
        };
        Poll::Ready(Ok(self.sensor.decode(bytes)))
    }
}
