//! コマンドの引数解析と実行。
use crate::{
    Board, Bus, TICKS_PER_SECOND,
    encoder::Sensor,
    i2c::{Fault, Port, Reg, Request, Speed},
};
use core::fmt::{self, Write};

const MAX_ARGS: usize = 8;
const HELP: &str = "\
help                        List commands\r\n\
info                        Show MCU, UART and I2C settings\r\n\
led [on|off|toggle]          Read or change red LED (PC13)\r\n\
uptime                      Show elapsed seconds\r\n\
reboot                      Reset the MCU\r\n\
i2c_scan bus\r\n\
i2c_status bus              GPIO, registers and last fault\r\n\
i2c_read bus addr reg len\r\n\
i2c_speed bus 100|400       kHz\r\n\
i2c_bench bus addr reg len\r\n\
i2c_bench_dual [type0 type1]\r\n\
encoder_read bus type\r\n\
encoder_stream bus type Hz  1..200 Hz\r\n\
encoder_stop\r\n\
bus=0|1 type=as5600|mt6701 len=1..32 addr/reg=decimal or 0x..\r\n";

pub enum Action {
    Prompt,
    Reboot,
    Scan(Bus),
    Read(Bus, Request),
    Bench(Bus, Request),
    Dual(Option<[Sensor; 2]>),
    Encoder(Bus, Sensor),
    Stream(Bus, Sensor, u32),
    Stop,
}

fn bus(s: &str) -> Option<Bus> {
    match s {
        "0" => Some(Bus::I2c0),
        "1" => Some(Bus::I2c1),
        _ => None,
    }
}

fn sensor(s: &str) -> Option<Sensor> {
    match s {
        "as5600" => Some(Sensor::As5600),
        "mt6701" => Some(Sensor::Mt6701),
        _ => None,
    }
}

fn byte(s: &str) -> Option<u8> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).ok()
    } else {
        s.parse().ok()
    }
}

fn request(addr: &str, reg: &str, len: &str) -> Option<Request> {
    Request::read(byte(addr)?, byte(reg)?, len.parse().ok()?)
}

pub fn run(line: &str, board: &mut impl Board, out: &mut impl Write) -> Result<Action, fmt::Error> {
    let mut words = [""; MAX_ARGS + 1];
    let mut count = 0;
    for word in line.split_ascii_whitespace() {
        if count == words.len() {
            out.write_str("error: too many arguments\r\n")?;
            return Ok(Action::Prompt);
        }
        words[count] = word;
        count += 1;
    }

    match &words[..count] {
        [] => {}
        ["help"] => out.write_str(HELP)?,
        ["info"] => {
            out.write_str(
                "Longan Nano / GD32VF103CBT6 / RV32IMAC / 108 MHz\r\n\
                USART0 115200 8N1 / TX PA9 / RX PA10\r\n",
            )?;
            for (b, pins) in [(Bus::I2c0, "PB6/PB7"), (Bus::I2c1, "PB10/PB11")] {
                write!(
                    out,
                    "I2C{} {} kHz 7-bit SCL/SDA {}\r\n",
                    b as u8,
                    board.port(b).speed() as u16,
                    pins
                )?;
            }
        }
        ["led", args @ ..] => led(args, board, out)?,
        ["uptime"] => write!(out, "uptime: {} s\r\n", board.ticks() / TICKS_PER_SECOND)?,
        ["reboot"] => {
            out.write_str("rebooting...\r\n")?;
            return Ok(Action::Reboot);
        }
        ["help" | "info" | "uptime" | "reboot", ..] => {
            out.write_str("error: expected no arguments\r\n")?;
        }
        ["i2c_status", b] if let Some(b) = bus(b) => status(out, b, board.port(b))?,
        ["i2c_scan", b] if let Some(b) = bus(b) => return Ok(Action::Scan(b)),
        ["i2c_speed", b, khz @ ("100" | "400")] if let Some(b) = bus(b) => {
            board.port(b).configure(if *khz == "100" {
                Speed::Standard
            } else {
                Speed::Fast
            });
            write!(out, "I2C{} {khz} kHz\r\n", b as u8)?;
        }
        [cmd @ ("i2c_read" | "i2c_bench"), b, addr, reg, len]
            if let (Some(b), Some(req)) = (bus(b), request(addr, reg, len)) =>
        {
            return Ok(if *cmd == "i2c_read" {
                Action::Read(b, req)
            } else {
                Action::Bench(b, req)
            });
        }
        ["i2c_bench_dual"] => return Ok(Action::Dual(None)),
        ["i2c_bench_dual", a, b] if let (Some(a), Some(b)) = (sensor(a), sensor(b)) => {
            return Ok(Action::Dual(Some([a, b])));
        }
        ["encoder_read", b, s] if let (Some(b), Some(s)) = (bus(b), sensor(s)) => {
            return Ok(Action::Encoder(b, s));
        }
        ["encoder_stream", b, s, hz]
            if let (Some(b), Some(s), Ok(hz @ 1..=200)) = (bus(b), sensor(s), hz.parse()) =>
        {
            return Ok(Action::Stream(b, s, hz));
        }
        ["encoder_stop"] => return Ok(Action::Stop),
        [
            "i2c_scan" | "i2c_status" | "i2c_read" | "i2c_speed" | "i2c_bench" | "i2c_bench_dual"
            | "encoder_read" | "encoder_stream" | "encoder_stop",
            ..,
        ] => out.write_str("error: invalid arguments (try help)\r\n")?,
        _ => out.write_str("error: unknown command (try help)\r\n")?,
    }
    Ok(Action::Prompt)
}

fn led(args: &[&str], board: &mut impl Board, out: &mut impl Write) -> fmt::Result {
    match args {
        [] => {}
        ["on"] => board.set_led(true),
        ["off"] => board.set_led(false),
        ["toggle"] => board.set_led(!board.led()),
        _ => return out.write_str("usage: led [on|off|toggle]\r\n"),
    }
    out.write_str(if board.led() {
        "led: on\r\n"
    } else {
        "led: off\r\n"
    })
}

fn status(out: &mut impl Write, bus: Bus, port: &mut impl Port) -> fmt::Result {
    // 転送中の呼び出しは禁止。DATA は読まず、ADDSEND のクリア順も避ける。
    let (scl, sda) = port.lines();
    let stat1 = port.read(Reg::Stat1);
    let stat0 = port.read(Reg::Stat0);
    let (pins, ctl) = match bus {
        Bus::I2c0 => ("PB6/PB7", "CTL0[31:24]"),
        Bus::I2c1 => ("PB10/PB11", "CTL1[15:8]"),
    };
    write!(
        out,
        "I2C{} {} kHz {pins} SCL={} SDA={} BUSY={} GPIOB_{ctl}=0x{:02X}\r\n",
        bus as u8,
        port.speed() as u16,
        scl as u8,
        sda as u8,
        (stat1 >> 1) & 1,
        port.gpio_config()
    )?;
    write!(
        out,
        "CTL0=0x{:04X} CTL1=0x{:04X} SADDR0=0x{:04X} CKCFG=0x{:04X} RT=0x{:04X}\r\n",
        port.read(Reg::Ctl0),
        port.read(Reg::Ctl1),
        port.read(Reg::Saddr0),
        port.read(Reg::Ckcfg),
        port.read(Reg::Rt)
    )?;
    write!(
        out,
        "STAT0=0x{stat0:04X} STAT1=0x{stat1:04X} MASTER={} TR={}\r\n",
        stat1 & 1,
        (stat1 >> 2) & 1
    )?;
    if let Some(fault) = *port.last_fault() {
        write!(out, "last fault: {:?} ", fault.error)?;
        print_fault(out, fault)
    } else {
        out.write_str("last fault: none\r\n")
    }
}

pub fn print_fault(out: &mut impl Write, f: Fault) -> fmt::Result {
    write!(out, "wait={} addr=0x{:02X}", f.wait, f.addr)?;
    if let Some(reg) = f.reg {
        write!(out, " reg=0x{reg:02X} rx={}/{}", f.received, f.len)?;
    }
    write!(
        out,
        " CTL0=0x{:04X} STAT0=0x{:04X} STAT1=0x{:04X} SCL={} SDA={} BUSY={}\r\n",
        f.ctl0,
        f.stat0,
        f.stat1,
        f.scl as u8,
        f.sda as u8,
        (f.stat1 >> 1) & 1
    )
}
