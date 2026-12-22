//! 1 回の poll で各バスを最大 1 ステップ進める。計測中は UART に出力しない。
use crate::{
    Board, Bus, SYSCLK_HZ, TICKS_PER_SECOND,
    encoder::{Angle, EncoderRead, Sensor},
    i2c::{Error, Port, Request, Transfer},
};
use core::{
    fmt::{self, Write},
    task::Poll,
};

pub struct Stream {
    pub bus: Bus,
    pub sensor: Sensor,
    pub dropped: u64,
    next: u64,
    period: u64,
}

impl Stream {
    pub fn new(bus: Bus, sensor: Sensor, hz: u32, now: u64) -> Self {
        Self {
            bus,
            sensor,
            dropped: 0,
            next: now,
            period: TICKS_PER_SECOND / u64::from(hz),
        }
    }

    pub fn due(&mut self, now: u64) -> bool {
        if now < self.next {
            return false;
        }
        let missed = (now - self.next) / self.period;
        self.dropped += missed;
        self.next += (missed + 1) * self.period;
        true
    }
}

pub enum Job {
    Scan(Scan),
    Read(Bus, Transfer),
    Encoder(Bus, EncoderRead),
    Bench(Benchmark),
}

type Failure = (Bus, Error);
type Progress = Result<Poll<Result<(), Failure>>, fmt::Error>;

impl Job {
    pub fn poll(&mut self, board: &mut impl Board, out: &mut impl Write) -> Progress {
        let result = match self {
            Self::Scan(scan) => scan.poll(board, out)?,
            Self::Read(bus, t) => {
                let now = board.ticks() as u32;
                let result = t.poll(board.port(*bus), now);
                if let Poll::Ready(Ok(())) = result {
                    write!(out, "I2C{}:", *bus as u8)?;
                    for byte in t.bytes() {
                        write!(out, " {byte:02X}")?;
                    }
                    out.write_str("\r\n")?;
                }
                result.map_err(|e| (*bus, e))
            }
            Self::Encoder(bus, t) => {
                let now = board.ticks() as u32;
                match t.poll(board.port(*bus), now) {
                    Poll::Ready(Ok(Angle {
                        raw,
                        millidegrees: md,
                    })) => {
                        write!(
                            out,
                            "I2C{} raw={raw} angle={}.{:03} deg\r\n",
                            *bus as u8,
                            md / 1000,
                            md % 1000
                        )?;
                        Poll::Ready(Ok(()))
                    }
                    Poll::Ready(Err(e)) => Poll::Ready(Err((*bus, e))),
                    Poll::Pending => Poll::Pending,
                }
            }
            Self::Bench(bench) => bench.poll(board, out)?,
        };
        Ok(result)
    }
}

pub fn report_failure(
    out: &mut impl Write,
    board: &mut impl Board,
    (bus, e): Failure,
) -> fmt::Result {
    let reason = match e {
        Error::Nack => "NACK (check sensor/address)",
        Error::Busy => "Bus Busy",
        Error::Timeout => "timeout",
        Error::Bus => "bus error",
        Error::Arbitration => "arbitration lost",
        Error::Overrun => "overrun",
    };
    write!(out, "error: I2C{} {reason}", bus as u8)?;
    if e != Error::Nack
        && let Some(fault) = *board.port(bus).last_fault()
    {
        out.write_char(' ')?;
        crate::commands::print_fault(out, fault)
    } else {
        out.write_str("\r\n")
    }
}

pub struct Scan {
    bus: Bus,
    addr: u8,
    probe: Transfer,
    found: [u8; 16],
}

fn probe(addr: u8, now: u32) -> Transfer {
    Transfer::new(Request::probe(addr).unwrap(), now)
}

impl Scan {
    pub fn new(bus: Bus, now: u32) -> Self {
        // 通常の 0x08..0x77 に MT6701 の 0x06 を加える。
        Self {
            bus,
            addr: 6,
            probe: probe(6, now),
            found: [0; 16],
        }
    }

    fn poll(&mut self, board: &mut impl Board, out: &mut impl Write) -> Progress {
        let now = board.ticks() as u32;
        match self.probe.poll(board.port(self.bus), now) {
            Poll::Pending => return Ok(Poll::Pending),
            Poll::Ready(Ok(())) => self.found[usize::from(self.addr / 8)] |= 1 << (self.addr % 8),
            Poll::Ready(Err(Error::Nack)) => {}
            Poll::Ready(Err(e)) => return Ok(Poll::Ready(Err((self.bus, e)))),
        }
        if self.addr < 0x77 {
            self.addr = if self.addr == 6 { 8 } else { self.addr + 1 };
            self.probe = probe(self.addr, now);
            return Ok(Poll::Pending);
        }
        write!(out, "I2C{}:", self.bus as u8)?;
        if self.found == [0; 16] {
            out.write_str(" no devices (NACK)")?;
        }
        for addr in 6..=0x77 {
            if self.found[addr / 8] & (1 << (addr % 8)) != 0 {
                write!(out, " 0x{addr:02X}")?;
            }
        }
        out.write_str("\r\n")?;
        Ok(Poll::Ready(Ok(())))
    }
}

const COUNT: u32 = 1024;
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    I2c0,
    I2c1,
    Sequential,
    Parallel,
}

impl Mode {
    fn next(self) -> Option<Self> {
        match self {
            Self::I2c0 => Some(Self::I2c1),
            Self::I2c1 => Some(Self::Sequential),
            Self::Sequential => Some(Self::Parallel),
            Self::Parallel => None,
        }
    }
}

#[derive(Default)]
struct Stats {
    sum: u64,
    min: u32,
    max: u32,
}

impl Stats {
    fn record(&mut self, cycles: u32) {
        if self.sum == 0 || cycles < self.min {
            self.min = cycles;
        }
        self.max = self.max.max(cycles);
        self.sum += u64::from(cycles);
    }

    fn print(&self, out: &mut impl Write, label: &str) -> fmt::Result {
        let avg = self.sum / u64::from(COUNT);
        write!(
            out,
            "{label} avg/min/max cycles={avg}/{}/{} us=",
            self.min, self.max
        )?;
        for (i, value) in [avg, u64::from(self.min), u64::from(self.max)]
            .iter()
            .enumerate()
        {
            let ns = value * 1_000 / u64::from(SYSCLK_HZ / 1_000_000);
            if i != 0 {
                out.write_char('/')?;
            }
            write!(out, "{}.{:03}", ns / 1000, ns % 1000)?;
        }
        write!(out, " max={} Hz\r\n", SYSCLK_HZ / self.min)
    }
}

enum Sample {
    Register(Transfer),
    Encoder(EncoderRead),
}

impl Sample {
    fn poll(&mut self, port: &mut impl Port, now: u32) -> Poll<Result<(), Error>> {
        match self {
            Sample::Register(t) => t.poll(port, now),
            Sample::Encoder(t) => t.poll(port, now).map_ok(|_| ()),
        }
    }
}

pub struct Benchmark {
    request: Option<Request>,
    sensors: [Sensor; 2],
    wait_tx: bool,
    detect: Option<Bus>,
    mode: Mode,
    count: u32,
    stats: [Stats; 4],
    active: [Option<Sample>; 2],
    start: Option<u32>,
    failure: Option<Failure>,
}

impl Benchmark {
    pub fn single(bus: Bus, req: Request) -> Self {
        Self {
            request: Some(req),
            mode: match bus {
                Bus::I2c0 => Mode::I2c0,
                Bus::I2c1 => Mode::I2c1,
            },
            ..Self::dual(Some([Sensor::As5600; 2]))
        }
    }

    pub fn dual(sensors: Option<[Sensor; 2]>) -> Self {
        Self {
            request: None,
            sensors: sensors.unwrap_or([Sensor::As5600; 2]),
            wait_tx: true,
            detect: sensors.is_none().then_some(Bus::I2c0),
            mode: Mode::I2c0,
            count: 0,
            stats: Default::default(),
            active: [None, None],
            start: None,
            failure: None,
        }
    }

    fn sample(&self, bus: Bus, now: u32) -> Sample {
        match self.request {
            Some(req) => Sample::Register(Transfer::new(req, now)),
            None => Sample::Encoder(self.sensors[bus as usize].read(now)),
        }
    }

    fn poll(&mut self, board: &mut impl Board, out: &mut impl Write) -> Progress {
        if self.wait_tx {
            if !board.tx_complete() {
                return Ok(Poll::Pending);
            }
            self.wait_tx = false;
        }
        // アドレス応答の確認は測定外。両方の接続を確認してから計測を始める。
        if let Some(bus) = self.detect {
            let now = board.ticks() as u32;
            let i = bus as usize;
            let sensor = self.sensors[i];
            let sample = self.active[i]
                .get_or_insert_with(|| Sample::Register(probe(sensor.address(), now)));
            match sample.poll(board.port(bus), now) {
                Poll::Pending => return Ok(Poll::Pending),
                Poll::Ready(Ok(())) => self.detect = (bus == Bus::I2c0).then_some(Bus::I2c1),
                Poll::Ready(Err(Error::Nack)) if sensor == Sensor::As5600 => {
                    self.sensors[i] = Sensor::Mt6701
                }
                Poll::Ready(Err(e)) => return Ok(Poll::Ready(Err((bus, e)))),
            }
            self.active[i] = None;
            return Ok(Poll::Pending);
        }
        if self.start.is_none() {
            self.start = Some(board.cycles());
            let now = board.ticks() as u32;
            if self.mode != Mode::I2c1 {
                self.active[0] = Some(self.sample(Bus::I2c0, now));
            }
            if matches!(self.mode, Mode::I2c1 | Mode::Parallel) {
                self.active[1] = Some(self.sample(Bus::I2c1, now));
            }
        }
        for bus in [Bus::I2c0, Bus::I2c1] {
            let i = bus as usize;
            let Some(sample) = &mut self.active[i] else {
                continue;
            };
            let now = board.ticks() as u32;
            let result = sample.poll(board.port(bus), now);
            if let Poll::Ready(result) = result {
                self.active[i] = None;
                if let Err(e) = result {
                    self.failure.get_or_insert((bus, e));
                } else if self.mode == Mode::Sequential && bus == Bus::I2c0 {
                    self.active[1] = Some(self.sample(Bus::I2c1, now));
                }
            }
        }
        // エラー時も相方が STOP または復旧を終えるまで処理する。
        if self.active.iter().any(Option::is_some) {
            return Ok(Poll::Pending);
        }
        let cycles = board.cycles().wrapping_sub(self.start.take().unwrap());
        if let Some(error) = self.failure {
            return Ok(Poll::Ready(Err(error)));
        }
        if cycles == 0 {
            out.write_str("error: mcycle counter stopped\r\n")?;
            return Ok(Poll::Ready(Ok(())));
        }
        self.stats[self.mode as usize].record(cycles);
        self.count += 1;
        if self.count < COUNT {
            return Ok(Poll::Pending);
        }
        self.count = 0;
        if self.request.is_none()
            && let Some(next) = self.mode.next()
        {
            self.mode = next;
            return Ok(Poll::Pending);
        }
        write!(out, "n={COUNT}")?;
        for bus in [Bus::I2c0, Bus::I2c1] {
            let i = bus as usize;
            if self.request.is_none() || i == self.mode as usize {
                write!(out, " I2C{i} {} kHz", board.port(bus).speed() as u16)?;
                if self.request.is_none() {
                    write!(out, " {:?}", self.sensors[i])?;
                }
            }
        }
        out.write_str("\r\n")?;
        for (label, stats) in ["I2C0", "I2C1", "sequential", "parallel"]
            .iter()
            .zip(&self.stats)
        {
            if stats.sum > 0 {
                stats.print(out, label)?;
            }
        }
        Ok(Poll::Ready(Ok(())))
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    #[test]
    fn timing_units_and_extrema() {
        let mut stats = Stats::default();
        for _ in 0..COUNT / 2 {
            stats.record(1080);
            stats.record(2160);
        }
        let mut out = std::string::String::new();
        stats.print(&mut out, "test").unwrap();
        assert_eq!(
            out,
            "test avg/min/max cycles=1620/1080/2160 us=15.000/10.000/20.000 max=100000 Hz\r\n"
        );
    }
}
