//! コマンドの引数解析と実行。ハードウェアへのアクセスは Board に集約する。

use crate::Board;
use core::fmt::{self, Write};

const MAX_ARGS: usize = 8;
const HELP: &str = "\
help                        List commands\r\n\
info                        Show board and UART settings\r\n\
led [on|off|toggle]          Read or change red LED (PC13)\r\n\
uptime                      Show elapsed seconds\r\n\
reboot                      Reset the MCU\r\n";

#[derive(PartialEq)]
pub enum Action {
    Prompt,
    Reboot,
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
        ["info"] => out.write_str(
            "Longan Nano / GD32VF103CBT6 / RV32IMAC / 108 MHz\r\n\
             USART0 115200 8N1 / TX PA9 / RX PA10\r\n",
        )?,
        ["led", args @ ..] => led(args, board, out)?,
        ["uptime"] => write!(out, "uptime: {} s\r\n", board.uptime_seconds())?,
        ["reboot"] => {
            out.write_str("rebooting...\r\n")?;
            return Ok(Action::Reboot);
        }
        ["help" | "info" | "uptime" | "reboot", ..] => {
            out.write_str("error: expected no arguments\r\n")?;
        }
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
