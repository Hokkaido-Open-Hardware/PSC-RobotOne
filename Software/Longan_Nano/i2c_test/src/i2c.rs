//! GD32VF103 のマスター通信。1 バスにつき 1 個の Transfer を完了まで poll する。

use core::task::Poll;

pub const MAX_LEN: usize = 32;
pub const TICKS_PER_US: u32 = 27;
const TIMEOUT: u32 = 2_000 * TICKS_PER_US;
const HALF_PERIOD: u32 = 5 * TICKS_PER_US;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    Standard = 100,
    Fast = 400,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Nack,
    Busy,
    Timeout,
    Bus,
    Arbitration,
    Overrun,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Reg {
    Ctl0 = 0,
    Ctl1 = 0x04,
    Saddr0 = 0x08,
    Data = 0x10,
    Stat0 = 0x14,
    Stat1 = 0x18,
    Ckcfg = 0x1c,
    Rt = 0x20,
}

pub const ENABLE: u32 = 1;
const START: u32 = 1 << 8;
const STOP: u32 = 1 << 9;
pub const ACK: u32 = 1 << 10;
const POAP: u32 = 1 << 11;

const SBSEND: u32 = 1;
const ADDSEND: u32 = 1 << 1;
const BTC: u32 = 1 << 2;
const RBNE: u32 = 1 << 6;
const TBE: u32 = 1 << 7;
const BERR: u32 = 1 << 8;
const LOSTARB: u32 = 1 << 9;
const AERR: u32 = 1 << 10;
const OUERR: u32 = 1 << 11;
const BUSY: u32 = 1 << 1; // STAT1

/// 復旧で消える状態をバスごとに退避する。通常の探索 NACK では上書きしない。
#[derive(Clone, Copy, Debug)]
pub struct Fault {
    pub error: Error,
    pub wait: &'static str,
    pub addr: u8,
    pub reg: Option<u8>,
    pub received: u8,
    pub len: u8,
    pub ctl0: u16,
    pub stat0: u16,
    pub stat1: u16,
    pub scl: bool,
    pub sda: bool,
}

pub trait Port {
    fn last_fault(&mut self) -> &mut Option<Fault>;
    /// GPIO_CTL の SDA (上位4 bit) と SCL (下位4 bit)。
    fn gpio_config(&self) -> u8;
    fn speed(&self) -> Speed;
    fn configure(&mut self, speed: Speed);
    fn read(&mut self, reg: Reg) -> u32;
    fn write(&mut self, reg: Reg, value: u32);
    /// SCL, SDA の実際の入力レベル。
    fn lines(&self) -> (bool, bool);
    /// 復旧時だけ GPIO オープンドレインに切り替える。true は解放。
    fn drive(&mut self, scl: bool, sda: bool);
}

#[derive(Clone, Copy, Debug)]
pub struct Request {
    addr: u8,
    reg: u8,
    len: u8,
}

impl Request {
    pub fn read(addr: u8, reg: u8, len: u8) -> Option<Self> {
        (addr < 128 && (1..=MAX_LEN as u8).contains(&len)).then_some(Self { addr, reg, len })
    }

    pub fn probe(addr: u8) -> Option<Self> {
        (addr < 128).then_some(Self {
            addr,
            reg: 0,
            len: 0,
        })
    }
}

#[derive(Clone, Copy)]
enum State {
    Idle,
    StartWrite,
    AddressWrite,
    TxEmpty,
    Register,
    StartRead,
    AddressRead,
    Receive,
    Stop,
    Recover(Recovery),
}

#[derive(Clone, Copy)]
enum Recovery {
    Begin,
    Release(u8),
    ClockLow(u8),
    StopLow,
    StopHigh,
    Finish,
}

pub struct Transfer {
    request: Request,
    state: State,
    since: u32,
    error: Option<Error>,
    data: [u8; MAX_LEN],
    used: usize,
}

impl Transfer {
    pub fn new(request: Request, now: u32) -> Self {
        Self {
            request,
            state: State::Idle,
            since: now,
            error: None,
            data: [0; MAX_LEN],
            used: 0,
        }
    }

    /// 異常検出直後から参照可能。後始末のため Ready まで poll を続ける。
    pub fn fault(&self) -> Option<Error> {
        self.error
    }

    pub fn bytes(&self) -> &[u8] {
        &self.data[..self.used]
    }

    fn receive(&mut self, port: &mut impl Port) {
        self.data[self.used] = port.read(Reg::Data) as u8;
        self.used += 1;
    }

    fn capture(&self, port: &mut impl Port, error: Error, flags: u32) {
        let (scl, sda) = port.lines();
        let ctl0 = port.read(Reg::Ctl0);
        let stat1 = port.read(Reg::Stat1);
        let wait = match self.state {
            State::Idle if stat1 & BUSY != 0 => "idle.I2CBSY=0",
            State::Idle => "idle.SCL/SDA=1",
            State::StartWrite => "START.SBSEND",
            State::AddressWrite => "addrW.ADDSEND",
            State::TxEmpty => "reg.TBE",
            State::Register => "reg.BTC",
            State::StartRead => "restart.SBSEND",
            State::AddressRead => "addrR.ADDSEND",
            State::Receive => match usize::from(self.request.len) - self.used {
                2 => "last2.BTC",
                3 => "last3.BTC",
                _ => "rx.RBNE",
            },
            State::Stop if ctl0 & STOP != 0 => "stop.STOP=0",
            State::Stop => "stop.I2CBSY=0",
            State::Recover(_) => "recovery",
        };
        *port.last_fault() = Some(Fault {
            error,
            wait,
            addr: self.request.addr,
            reg: (self.request.len != 0).then_some(self.request.reg),
            received: self.used as u8,
            len: self.request.len,
            ctl0: ctl0 as u16,
            stat0: flags as u16,
            stat1: stat1 as u16,
            scl,
            sda,
        });
    }

    // 公式 i2c_flag_clear(ADDSEND) と同じ連続読み出し。
    // ACKEN を更新した場合も、その前のフラグ確認に依存しない。
    fn clear_address(port: &mut impl Port) {
        port.read(Reg::Stat0);
        port.read(Reg::Stat1);
    }

    /// now は 27 MHz タイマーの下位 32 bit。各イベントで期限を更新する。
    pub fn poll(&mut self, port: &mut impl Port, now: u32) -> Poll<Result<(), Error>> {
        use Reg::*;
        use State::*;
        let elapsed = now.wrapping_sub(self.since);
        if let Recover(step) = self.state {
            return self.recover(port, now, step);
        }
        let flags = port.read(Stat0);
        let len = self.request.len;
        let addr = u32::from(self.request.addr) << 1;
        let restart = ENABLE | ACK | if len == 2 { POAP } else { 0 };

        if flags & LOSTARB != 0 {
            // 他のマスターが所有している可能性があるため STOP を送らない。
            self.capture(port, Error::Arbitration, flags);
            self.error = Some(Error::Arbitration);
            port.configure(port.speed());
            return Poll::Ready(Err(Error::Arbitration));
        }
        if flags & (BERR | OUERR) != 0 || elapsed >= TIMEOUT {
            let error = if flags & BERR != 0 {
                Error::Bus
            } else if flags & OUERR != 0 {
                Error::Overrun
            } else if matches!(self.state, Idle) {
                Error::Busy
            } else {
                Error::Timeout
            };
            self.capture(port, error, flags);
            self.error = Some(error);
            self.state = Recover(Recovery::Begin);
        } else if flags & AERR != 0 && self.error.is_none() {
            port.write(Stat0, flags & !AERR);
            port.write(Ctl0, ENABLE | STOP);
            self.error = Some(Error::Nack);
            self.state = Stop;
        } else {
            self.state = match self.state {
                Idle if port.read(Stat1) & BUSY == 0 && port.lines() == (true, true) => {
                    port.write(Ctl0, ENABLE | ACK | START);
                    StartWrite
                }
                StartWrite if flags & SBSEND != 0 => {
                    port.write(Data, addr);
                    AddressWrite
                }
                AddressWrite if flags & ADDSEND != 0 => {
                    Self::clear_address(port);
                    if len == 0 {
                        port.write(Ctl0, ENABLE | STOP);
                        Stop
                    } else {
                        TxEmpty
                    }
                }
                TxEmpty if flags & TBE != 0 => {
                    port.write(Data, u32::from(self.request.reg));
                    Register
                }
                Register if flags & BTC != 0 => {
                    // Repeated START。2 バイトの場合は先に POAP をセットする。
                    if len == 2 {
                        port.write(Ctl0, restart);
                    }
                    port.write(Ctl0, restart | START);
                    StartRead
                }
                StartRead if flags & SBSEND != 0 => {
                    port.write(Data, addr | 1);
                    AddressRead
                }
                AddressRead if flags & ADDSEND != 0 => {
                    // UM §17、マスター受信 Solution B。STAT1 読出しで SCL が解放される。
                    if len <= 2 {
                        port.write(Ctl0, restart & !ACK);
                    }
                    Self::clear_address(port);
                    if len == 1 {
                        port.write(Ctl0, ENABLE | STOP);
                    }
                    Receive
                }
                Receive => match usize::from(len) - self.used {
                    1 if flags & RBNE != 0 => {
                        self.receive(port);
                        Stop
                    }
                    2 if flags & BTC != 0 => {
                        port.write(Ctl0, ENABLE | STOP | (restart & POAP));
                        self.receive(port);
                        self.receive(port);
                        Stop
                    }
                    3 if flags & BTC != 0 => {
                        port.write(Ctl0, ENABLE);
                        self.receive(port);
                        Receive
                    }
                    4.. if flags & RBNE != 0 => {
                        self.receive(port);
                        Receive
                    }
                    _ => return Poll::Pending,
                },
                Stop if port.read(Ctl0) & STOP == 0 && port.read(Stat1) & BUSY == 0 => {
                    // STOP とバス解放の後に POAP を戻し、次の転送の ACK を許可。
                    port.write(Ctl0, ENABLE | ACK);
                    return Poll::Ready(self.error.map_or(Ok(()), Err));
                }
                _ => return Poll::Pending,
            };
        }
        self.since = now;
        Poll::Pending
    }

    // 単一マスター専用。SCL 固着時は待ち続けずに周辺回路を再初期化する。
    fn recover(
        &mut self,
        port: &mut impl Port,
        now: u32,
        step: Recovery,
    ) -> Poll<Result<(), Error>> {
        use Recovery::*;
        let elapsed = now.wrapping_sub(self.since);
        if elapsed < HALF_PERIOD {
            return Poll::Pending;
        }
        let (scl, sda) = port.lines();
        let next = match step {
            Begin => {
                port.write(Reg::Ctl0, 0);
                port.drive(true, true);
                Release(9)
            }
            Release(_) | StopHigh if !scl && elapsed < TIMEOUT => return Poll::Pending,
            Release(_) | StopHigh if !scl => Finish,
            Release(n) if !sda && n > 0 => {
                port.drive(false, true);
                ClockLow(n - 1)
            }
            ClockLow(n) => {
                port.drive(true, true);
                Release(n)
            }
            Release(_) => {
                port.drive(false, true);
                port.drive(false, false);
                StopLow
            }
            StopLow => {
                port.drive(true, false);
                StopHigh
            }
            StopHigh => {
                port.drive(true, true);
                Finish
            }
            Finish => {
                port.configure(port.speed());
                return Poll::Ready(Err(self.error.unwrap_or(Error::Bus)));
            }
        };
        self.state = State::Recover(next);
        self.since = now;
        Poll::Pending
    }
}
