//! シェルの入力を検証してから制御状態に反映する。
use crate::{encoder::Sensor, i2c::Request};

pub const HELP: &str = "\
pwm_init [pole_pairs 1..32, default 7] | pwm_info\r\n\
foc_start <rpm 1..300> [amplitude_percent 0..50, default 2] (rpm * pole_pairs <= 3000)\r\n\
foc_amp <amplitude_percent 0..50> | foc_stop | Ctrl+C\r\n\
foc_align [1..20 %bus, default 20] | foc_torque <-100..100> | foc_info\r\n\
foc_experiment on|off   ML alone warns when on, stops when off (default on)\r\n\
foc_swing   Swing +/-45 mechanical degrees from current angle (after foc_align)\r\n\
foc_kp <0..100 bp/deg> | foc_kd <0..10 bp/(deg/s)> (step 0.1, defaults 24 and 0.8)\r\n\
foc_swing_speed <1..180 deg/s> (average, default 45). Set swing parameters while stopped.\r\n\
foc_dir <-1|1> | foc_offset <0..35999 cdeg> | foc_rate <100..1000 Hz> | foc_limit <1..50 %bus>\r\n\
i2c_scan 1 | i2c_read 1 <addr> <reg> <len 1..32> (addr/reg decimal or 0x..)\r\n\
encoder_read 1 <type> | encoder_stream 1 <type> <Hz 1..200> | encoder_stop\r\n\
I2C1 PB10/PB11, type=as5600|mt6701, motor stopped only\r\n";

#[derive(Debug, PartialEq)]
pub enum Command {
    Init(u32),
    PwmInfo,
    Start(u32, i32),
    Amp(i32),
    Stop,
    Align(i32),
    Torque(i32),
    Swing,
    KpTenths(i32),
    KdTenths(i32),
    SwingSpeed(u32),
    Experiment(bool),
    Info,
    Direction(i32),
    Offset(i32),
    Rate(u32),
    Limit(i32),
    Help,
}

// 浮動小数点を使わず、非負の整数または小数第 1 位までを 10 倍して返す。
fn tenths(value: &str) -> Option<i32> {
    let (whole, fraction) = match value.split_once('.') {
        Some((whole, digit)) if digit.len() == 1 => (whole, digit.parse::<u8>().ok()?),
        Some(_) => return None,
        None => (value, 0),
    };
    let whole = whole.parse::<u16>().ok()?;
    Some(i32::from(whole) * 10 + i32::from(fraction))
}

pub fn parse(line: &str) -> Option<Command> {
    use Command::*;
    let mut words = line.split_ascii_whitespace();
    let name = words.next()?;
    let first = words.next();
    let second = words.next();
    if words.next().is_some() || (second.is_some() && name != "foc_start") {
        return None;
    }
    if name == "foc_experiment" {
        return match first? {
            "on" => Some(Experiment(true)),
            "off" => Some(Experiment(false)),
            _ => None,
        };
    }
    if matches!(name, "foc_kp" | "foc_kd") {
        let gain = tenths(first?)?;
        return match name {
            "foc_kp" if gain <= 1000 => Some(KpTenths(gain)),
            "foc_kd" if gain <= 100 => Some(KdTenths(gain)),
            _ => None,
        };
    }
    let number = first.map(str::parse::<i32>).transpose().ok()?;
    Some(match (name, number) {
        ("help", None) => Help,
        ("pwm_init", None) => Init(7),
        ("pwm_init", Some(n @ 1..=32)) => Init(n as u32),
        ("pwm_info", None) => PwmInfo,
        ("foc_start", Some(rpm @ 1..=300)) => {
            let percent @ 0..=50 = second.unwrap_or("2").parse().ok()? else {
                return None;
            };
            Start(rpm as u32, percent)
        }
        ("foc_amp", Some(n @ 0..=50)) => Amp(n),
        ("foc_stop", None) => Stop,
        ("foc_align", None) => Align(20),
        ("foc_align", Some(n @ 1..=20)) => Align(n),
        ("foc_torque", Some(n @ -100..=100)) => Torque(n),
        ("foc_swing", None) => Swing,
        ("foc_swing_speed", Some(n @ 1..=180)) => SwingSpeed(n as u32),
        ("foc_info", None) => Info,
        ("foc_dir", Some(n @ (-1 | 1))) => Direction(n),
        ("foc_offset", Some(n @ 0..=35999)) => Offset(n),
        ("foc_rate", Some(n @ 100..=1000)) => Rate(n as u32),
        ("foc_limit", Some(n @ 1..=50)) => Limit(n),
        _ => return None,
    })
}

pub enum Diagnostic {
    Scan,
    Read(Request),
    Encoder(Sensor),
    Stream(Sensor, u32),
    Stop,
}

fn byte(s: &str) -> Option<u8> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).ok()
    } else {
        s.parse().ok()
    }
}

fn sensor(s: &str) -> Option<Sensor> {
    match s {
        "as5600" => Some(Sensor::As5600),
        "mt6701" => Some(Sensor::Mt6701),
        _ => None,
    }
}

pub fn diagnostic(line: &str) -> Option<Diagnostic> {
    let mut words = line.split_ascii_whitespace();
    let name = words.next()?;
    if name == "encoder_stop" {
        return words.next().is_none().then_some(Diagnostic::Stop);
    }
    // PB6/PB7 は三相 PWM が使うため、I2C0 は選択させない。
    if words.next()? != "1" {
        return None;
    }
    let cmd = match name {
        "i2c_scan" => Diagnostic::Scan,
        "i2c_read" => Diagnostic::Read(Request::read(
            byte(words.next()?)?,
            byte(words.next()?)?,
            words.next()?.parse().ok()?,
        )?),
        "encoder_read" => Diagnostic::Encoder(sensor(words.next()?)?),
        "encoder_stream" => {
            let sensor = sensor(words.next()?)?;
            let hz @ 1..=200 = words.next()?.parse().ok()? else {
                return None;
            };
            Diagnostic::Stream(sensor, hz)
        }
        _ => return None,
    };
    words.next().is_none().then_some(cmd)
}
