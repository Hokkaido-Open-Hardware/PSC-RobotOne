//! コマンドの引数解析と実行。ハードウェアへのアクセスは Board に集約する。

use crate::{Board, UartStats, adc_stats::AdcReport, foc::Motor};
use core::fmt::{self, Write};

const HELP: &str = "\
help | info | uptime | led [on|off|toggle] (PC13)\r\n\
adc_read                    PA0/3/4 raw, V, delta, mA and sum\r\n\
i2c_read 1 addr reg len     I2C1, 1..32 bytes (AS5600: 1 0x36 0x0C 2)\r\n\
adc_stat                    PWM ADC count, min, max and average (raw)\r\n\
adc_sync_test               TIMER3 CH3 -> ADC0 -> DMA0, EN and phases low\r\n\
adc_en_test                 Single EN high, PWM low scan\r\n\
adc_noise_test              64 scans with EN high, PWM low\r\n\
experiment on|off           Idle only, on logs drive overcurrent\r\n\
pwm_init [pairs [kHz]]      1..32 pairs, 5|10|20 kHz (default 20)\r\n\
current_config <U> <V> <W> <trip_mA>   Signed mV/A, trip 1..10000 mA\r\n\
current_zero                EN high, PWM low, 5 ms, offsets\r\n\
current_test [delta_pct]    Pulse U/V/W, 0.1..10.0%, default 0.5%, 2 ms each\r\n\
motor_ident [vbus_mV]       Locked rotor, +/-1% max, CSV (default 9000)\r\n\
foc_start <rpm> [amp_pct]   1..300 rpm, amp 0..50% (2, experiment 20), rpm*pairs <= 3000\r\n\
foc_diag                    Open loop diagnostics\r\n\
foc_amp <amp_pct>           Open loop only, ramp to 0..50% in 250 ms\r\n\
current_pi <kp> <ki>  bp/A, bp/(A*s) | current_ramp <mA/s>\r\n\
foc_limit <1..50>           PI and alignment limit (% bus)\r\n\
foc_dir <-1|1> | foc_offset <0..35999 cdeg>\r\n\
foc_align [mA]              Voltage ramp, experiment default 150 mA\r\n\
foc_trial <Iq_mA>           +/-1..100 mA, 2 s, 60 rpm trip\r\n\
foc_current <Iq_mA>         Signed Iq, 0 stops\r\n\
foc_pos_zero | foc_pos_pd <kp> <kd> | foc_swing <deg> <s>\r\n\
foc_pos_ff <J/Kt> <B/Kt> <mgr/Kt>  SI\r\n\
foc_swing_trace | foc_swing_log\r\n\
foc_damper <Kd> <Iq_max_mA> | foc_damper_trace | foc_damper_log\r\n\
pwm_info | foc_info | foc_stop | Ctrl+C\r\n\
reboot                      Reset the MCU\r\n";

pub enum Action {
    Prompt,
    Info,
    Adc(AdcReport),
    I2c(crate::foc::I2cRead),
    Diag,
    SwingLog,
    DamperLog,
    Reboot,
}

pub(super) fn run(
    line: &str,
    board: &mut impl Board,
    motor: &mut Motor,
    uart: &UartStats,
    out: &mut impl Write,
) -> Result<Action, fmt::Error> {
    // 最長の current_config は 5 語。余分な引数を見落とさないよう 6 語まで残す。
    let mut words = [""; 6];
    let mut count = 0;
    for word in line.split_ascii_whitespace().take(words.len()) {
        words[count] = word;
        count += 1;
    }

    match &words[..count] {
        [] => {}
        ["help"] => out.write_str(HELP)?,
        ["foc_info" | "pwm_info"] => return Ok(Action::Info),
        ["foc_damper_trace"] => motor.begin_damper_trace(board, out)?,
        ["foc_damper_log"] => {
            if motor.damper_log_ready() {
                return Ok(Action::DamperLog);
            }
            out.write_str("error: need damper trace and stopped motor\r\n")?;
        }
        ["foc_swing_trace"] => motor.begin_swing_trace(out)?,
        ["foc_swing_log"] => {
            if motor.swing_log_ready() {
                return Ok(Action::SwingLog);
            }
            out.write_str("error: need one complete period and stopped motor\r\n")?;
        }
        ["info"] => {
            out.write_str(
                "Longan Nano / GD32VF103CBT6 / RV32IMAC / 108 MHz\r\n\
             USART0 115200 8N1 / TX PA9 / RX PA10\r\n\
             ADC0 12-bit / PA0 PA3 PA4 / 13.5 MHz\r\n",
            )?;
            uart.report(out)?;
        }
        ["led", args @ ..] => led(args, board, out)?,
        ["uptime"] => write!(out, "uptime: {} s\r\n", board.uptime_seconds())?,
        ["foc_diag"] => match motor.check_diag() {
            Ok(()) => return Ok(Action::Diag),
            Err(reason) => write!(out, "error: {reason}\r\n")?,
        },
        ["i2c_read", args @ ..] => match motor.i2c_read(args, board.ticks() as u32) {
            Ok(read) => return Ok(Action::I2c(read)),
            Err(reason) => write!(out, "error: {reason}\r\n")?,
        },
        ["adc_read"] => match motor.adc_read(board) {
            Ok(report) => return Ok(Action::Adc(report)),
            Err(reason) => write!(out, "error: {reason}\r\n")?,
        },
        ["adc_stat"] => return Ok(Action::Adc(motor.adc_stat())),
        ["adc_sync_test"] => motor.adc_sync_test(board, out)?,
        ["adc_en_test"] => match motor.adc_en_test(board) {
            Ok(sample) => print_sample(out, ["CS1", " CS2", " CS3"], sample)?,
            Err(reason) => write!(out, "error: {reason}\r\n")?,
        },
        ["reboot"] => {
            motor.stop(board);
            out.write_str("rebooting...\r\n")?;
            return Ok(Action::Reboot);
        }
        [
            "help" | "info" | "uptime" | "reboot" | "adc_read" | "adc_stat" | "adc_en_test"
            | "adc_sync_test" | "foc_diag",
            ..,
        ] => {
            out.write_str("error: expected no arguments\r\n")?;
        }
        args => match parse(args, motor.experiment) {
            Some(cmd) => motor.execute(cmd, board, out)?,
            None if matches!(args, ["current_test", ..]) => {
                out.write_str("error: current_test [delta_pct 0.1..10.0, default 0.5]\r\n")?;
            }
            None if matches!(args, ["foc_pos_ff", ..]) => {
                out.write_str(
                    "error: foc_pos_ff <J/Kt> <B/Kt> <mgr/Kt>, nonnegative, up to 6 decimals\r\n",
                )?;
            }
            None if matches!(args, ["foc_pos_pd", ..]) => {
                out.write_str("error: foc_pos_pd <kp> <kd>, nonnegative, up to 3 decimals\r\n")?;
            }
            None if matches!(
                args,
                [
                    "foc_trial"
                        | "foc_current"
                        | "foc_stop"
                        | "foc_start"
                        | "foc_amp"
                        | "foc_swing"
                        | "foc_damper",
                    ..
                ]
            ) =>
            {
                motor.stop(board);
                if matches!(args, ["foc_start" | "foc_amp", ..]) {
                    out.write_str("error: rpm 1..300, amplitude 0..50%, outputs disabled\r\n")?;
                } else {
                    out.write_str("error: invalid motor command, outputs disabled\r\n")?;
                }
            }
            None => out.write_str("error: unknown command or invalid arguments (try help)\r\n")?,
        },
    }
    Ok(Action::Prompt)
}

pub(super) fn print_sample(
    out: &mut impl Write,
    labels: [&str; 3],
    sample: [u16; 3],
) -> fmt::Result {
    const VREF_MV: u32 = 3300;
    for (pin, raw) in labels.into_iter().zip(sample) {
        let mv = (u32::from(raw) * VREF_MV + 2047) / 4095;
        write!(out, "{pin}={raw}({}.{:03}V)", mv / 1000, mv % 1000)?;
    }
    out.write_str("\r\n")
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

pub enum Command {
    Noise,
    Experiment(bool),
    Init(i32, crate::Timing),
    Config([i32; 3], i32),
    Zero,
    Ident(u32),
    Test(u32), // 選択相と他相の差、0.1 ポイント単位
    Start(u32, i32),
    Amp(i32),
    Gains(i32, i32),
    CurrentRamp(u32),
    Limit(i32),
    Direction(i32),
    Offset(i32),
    Align(i32),
    Trial(i32),
    Current(i32),
    PosZero,
    PosPd(u32, u32),
    PosFf([u32; 3]),
    Swing(i32, u32),
    Damper(u32, i32),
    Stop,
}

// 通電条件は丸めず検証。小数部は 1 桁のみ受け付ける。
fn test_delta(text: &str) -> Option<u32> {
    let (whole, digit) = text.split_once('.').unwrap_or((text, "0"));
    if !whole.bytes().all(|b| b.is_ascii_digit()) || digit.len() != 1 {
        return None;
    }
    let tenths = u32::from(whole.parse::<u8>().ok()?) * 10 + digit.parse::<u32>().ok()?;
    (1..=100).contains(&tenths).then_some(tenths)
}

// 非負の固定小数。位置 PD は µA/度系、物理係数は µA/rad 系で保持する。
fn fixed_gain(text: &str, decimals: u32) -> Option<u32> {
    let (whole, fraction) = text.split_once('.').unwrap_or((text, "0"));
    let digits = fraction.len() as u32;
    if !(1..=decimals).contains(&digits) || !fraction.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    whole
        .parse::<u32>()
        .ok()?
        .checked_mul(10u32.pow(decimals))?
        .checked_add(fraction.parse::<u32>().ok()? * 10u32.pow(decimals - digits))
}

fn parse(args: &[&str], experiment: bool) -> Option<Command> {
    use Command::*;
    let timing = crate::Timing::default();
    let number = |s: &str, range: core::ops::RangeInclusive<i32>| {
        s.parse::<i32>().ok().filter(|n| range.contains(n))
    };
    let gain = |s: &str| number(s, -10000..=10000).filter(|&n| n != 0);
    Some(match args {
        ["adc_noise_test"] => Noise,
        ["experiment", "on"] => Experiment(true),
        ["experiment", "off"] => Experiment(false),
        ["pwm_init"] => Init(7, timing),
        ["pwm_init", n] => Init(number(n, 1..=32)?, timing),
        ["pwm_init", n, khz] => Init(
            number(n, 1..=32)?,
            match *khz {
                "5" => crate::Timing::Khz5,
                "10" => crate::Timing::Khz10,
                "20" => crate::Timing::Khz20,
                _ => return None,
            },
        ),
        ["current_config", u, v, w, trip] => {
            Config([gain(u)?, gain(v)?, gain(w)?], number(trip, 1..=10000)?)
        }
        ["current_zero"] => Zero,
        ["motor_ident"] => Ident(9000),
        ["motor_ident", mv] => Ident(number(mv, 1..=60000)? as u32),
        ["current_test"] => Test(5),
        ["current_test", delta] => Test(test_delta(delta)?),
        ["foc_start", rpm] => Start(
            number(rpm, 1..=300)? as u32,
            if experiment { 20 } else { 2 },
        ),
        ["foc_start", rpm, amp] => Start(number(rpm, 1..=300)? as u32, number(amp, 0..=50)?),
        ["foc_amp", amp] => Amp(number(amp, 0..=50)?),
        ["current_pi", kp, ki] => Gains(number(kp, 1..=10000)?, number(ki, 0..=1000000)?),
        ["current_ramp", n] => CurrentRamp(number(n, 1..=i32::MAX)? as u32),
        ["foc_limit", n] => Limit(number(n, 1..=50)? * 100),
        ["foc_dir", n] => Direction(number(n, -1..=1).filter(|&n| n != 0)?),
        ["foc_offset", n] => Offset(number(n, 0..=35999)?),
        ["foc_align"] if experiment => Align(150),
        ["foc_align", n] => Align(number(n, 1..=10000)?),
        ["foc_trial", n] => Trial(number(n, -100..=100).filter(|&v| v != 0)?),
        ["foc_current", n] => Current(number(n, -10000..=10000)?),
        ["foc_pos_zero"] => PosZero,
        ["foc_pos_pd", kp, kd] => PosPd(fixed_gain(kp, 3)?, fixed_gain(kd, 3)?),
        ["foc_pos_ff", j, b, g] => PosFf([fixed_gain(j, 6)?, fixed_gain(b, 6)?, fixed_gain(g, 6)?]),
        ["foc_damper", kd, limit] => Damper(fixed_gain(kd, 3)?, number(limit, 1..=10000)?),
        ["foc_swing", deg, seconds] => Swing(
            number(deg, 1..=180)?,
            seconds.parse::<u32>().ok().filter(|&s| s > 0)?,
        ),
        ["foc_stop"] => Stop,
        _ => return None,
    })
}
