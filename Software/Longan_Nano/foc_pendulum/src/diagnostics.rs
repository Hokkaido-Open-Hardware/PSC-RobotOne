//! モーター停止中の I2C1 診断。中止時も実行中の転送はバス解放まで進める。
use crate::{
    Board, SECOND,
    commands::Diagnostic,
    encoder::{EncoderRead, Sensor},
    i2c::{Error, Request, Transfer},
};
use core::{
    fmt::{self, Write},
    task::Poll,
};

enum Job {
    Scan {
        addr: u8,
        probe: Transfer,
        found: [u8; 16],
    },
    Read(Transfer),
    Encoder(EncoderRead),
}

struct Stream {
    sensor: Sensor,
    period: u64,
    next: u64,
    dropped: u64,
}

#[derive(Default)]
pub struct Diagnostics {
    job: Option<Job>,
    stream: Option<Stream>,
    cancelled: bool,
}

fn probe(addr: u8, now: u32) -> Transfer {
    Transfer::new(Request::probe(addr).unwrap(), now)
}

impl Diagnostics {
    pub fn busy(&self) -> bool {
        self.job.is_some() || self.stream.is_some()
    }

    pub fn streaming(&self) -> bool {
        self.stream.is_some()
    }

    pub fn stop(&mut self) -> u64 {
        self.cancelled = self.job.is_some();
        self.stream.take().map_or(0, |s| s.dropped)
    }

    pub fn start(&mut self, cmd: Diagnostic, now: u64, out: &mut impl Write) -> fmt::Result {
        self.cancelled = false;
        match cmd {
            Diagnostic::Scan => {
                self.job = Some(Job::Scan {
                    addr: 6,
                    probe: probe(6, now as u32),
                    found: [0; 16],
                });
            }
            Diagnostic::Read(req) => self.job = Some(Job::Read(Transfer::new(req, now as u32))),
            Diagnostic::Encoder(sensor) => self.job = Some(Job::Encoder(sensor.read(now as u32))),
            Diagnostic::Stream(sensor, hz) => {
                write!(out, "stream: {hz} Hz (encoder_stop to stop)\r\n")?;
                self.stream = Some(Stream {
                    sensor,
                    period: SECOND / u64::from(hz),
                    next: now,
                    dropped: 0,
                });
            }
            Diagnostic::Stop => {
                let dropped = self.stop();
                write!(out, "stopped: {dropped} dropped\r\n")?;
            }
        }
        Ok(())
    }

    /// true でプロンプトに戻る。UART が詰まった場合は古い周期を飛ばす。
    pub fn poll(
        &mut self,
        board: &mut impl Board,
        tx_idle: bool,
        out: &mut impl Write,
    ) -> Result<bool, fmt::Error> {
        let now = board.ticks();
        if self.job.is_none()
            && let Some(s) = &mut self.stream
            && tx_idle
            && now >= s.next
        {
            let missed = (now - s.next) / s.period;
            s.dropped += missed;
            s.next += (missed + 1) * s.period;
            self.job = Some(Job::Encoder(s.sensor.read(now as u32)));
        }
        let Some(job) = &mut self.job else {
            return Ok(false);
        };
        let now = now as u32;
        let result = match job {
            Job::Read(t) => t.poll(board.port(), now).map_ok(|_| None),
            Job::Encoder(t) => t.poll(board.port(), now).map_ok(Some),
            Job::Scan {
                addr,
                probe: t,
                found,
            } => match t.poll(board.port(), now) {
                Poll::Pending => return Ok(false),
                Poll::Ready(Err(e)) if e != Error::Nack => Poll::Ready(Err(e)),
                Poll::Ready(response) => {
                    if response.is_ok() {
                        found[usize::from(*addr / 8)] |= 1 << (*addr % 8);
                    }
                    if !self.cancelled && *addr < 0x77 {
                        *addr = if *addr == 6 { 8 } else { *addr + 1 };
                        *t = probe(*addr, now);
                        return Ok(false);
                    }
                    Poll::Ready(Ok(None))
                }
            },
        };
        let Poll::Ready(result) = result else {
            return Ok(false);
        };
        let job = self.job.take().unwrap();
        if self.cancelled {
            self.cancelled = false;
            return Ok(true);
        }
        match result {
            Err(error) => {
                self.stream = None;
                if error == Error::Nack {
                    out.write_str("error: I2C1 NACK (check sensor/address)\r\n")?;
                } else {
                    write!(out, "error: I2C1 {error:?}\r\n")?;
                }
            }
            Ok(Some(angle)) => {
                let md = angle.millidegrees;
                write!(
                    out,
                    "I2C1 raw={} angle={}.{:03} deg\r\n",
                    angle.raw,
                    md / 1000,
                    md % 1000
                )?;
            }
            Ok(None) => {
                out.write_str("I2C1:")?;
                match job {
                    Job::Read(t) => {
                        for byte in t.bytes() {
                            write!(out, " {byte:02X}")?;
                        }
                    }
                    Job::Scan { found, .. } => {
                        if found == [0; 16] {
                            out.write_str(" no devices (NACK)")?;
                        }
                        for addr in 6..=0x77 {
                            if found[addr / 8] & (1 << (addr % 8)) != 0 {
                                write!(out, " 0x{addr:02X}")?;
                            }
                        }
                    }
                    Job::Encoder(_) => unreachable!(),
                }
                out.write_str("\r\n")?;
            }
        }
        Ok(self.stream.is_none())
    }
}
