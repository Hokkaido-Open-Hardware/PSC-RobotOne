//! 3ch を 1 組として扱い、取得と表示を分離する。

use crate::{Board, TICKS_PER_SECOND};
use core::fmt::{self, Write};

const VREF_MV: u32 = 3300;
const SCANS: u64 = 512;

pub fn print_sample(out: &mut impl Write, sample: [u16; 3]) -> fmt::Result {
    for (pin, raw) in ["PA0", " PA3", " PA4"].into_iter().zip(sample) {
        let mv = (u32::from(raw) * VREF_MV + 2047) / 4095;
        write!(out, "{pin}={raw}({}.{:03}V)", mv / 1000, mv % 1000)?;
    }
    out.write_str("\r\n")
}

pub struct Stream {
    period: u64,
    next: u64,
    pub dropped: u64,
    pub fault: Option<&'static str>,
}

impl Stream {
    pub fn new(now: u64, hz: u32) -> Self {
        let period = (TICKS_PER_SECOND + u64::from(hz) / 2) / u64::from(hz);
        Self {
            period,
            next: now.wrapping_add(period),
            dropped: 0,
            fault: None,
        }
    }

    pub fn due(&mut self, now: u64) -> bool {
        let late = now.wrapping_sub(self.next);
        if late > i64::MAX as u64 {
            return false;
        }
        // 予定時刻を基準に更新し、遅れた分を連続トリガーで埋めない。
        let skipped = late / self.period;
        self.dropped += skipped;
        self.next = self.next.wrapping_add((skipped + 1) * self.period);
        true
    }
}

#[derive(Default)]
pub struct Benchmark {
    count: u64,
    total: u64,
    best: u64,
    start: u64,
    duration: u64,
    uart_start: u64,
}

impl Benchmark {
    // 1 poll あたり 1 組。前のエコーと改行が送出されてから開始する。
    // 測定中も受信を続け、UART 操作と表示の書式化は計測区間外に置く。
    pub fn poll(
        &mut self,
        board: &mut impl Board,
        out: &mut impl Write,
    ) -> Result<bool, fmt::Error> {
        if !board.tx_complete() {
            return Ok(false);
        }
        if self.count < SCANS {
            if self.count == 0 {
                self.start = board.ticks();
            }
            let scan = match board.read_adc() {
                Ok(scan) => scan,
                Err(reason) => {
                    write!(out, "error: {reason}\r\n")?;
                    return Ok(true);
                }
            };
            if scan.ticks == 0 {
                out.write_str("error: ADC timer resolution\r\n")?;
                return Ok(true);
            }
            if self.count == 0 || scan.ticks < self.best {
                self.best = scan.ticks;
            }
            self.total += scan.ticks;
            self.count += 1;
            if self.count == SCANS {
                self.duration = board.ticks().wrapping_sub(self.start);
                print_sample(out, scan.raw)?;
                self.uart_start = board.ticks();
            }
            return Ok(false);
        }

        // 最終サンプルの行だけを送信し、最後のストップビット (TC) まで測る。
        let uart_ticks = board.ticks().wrapping_sub(self.uart_start);
        let ns = self.total * 1_000_000_000 / (SCANS * TICKS_PER_SECOND);
        let max_hz = TICKS_PER_SECOND / self.best;
        write!(
            out,
            "ADC+DMA ({SCANS} scans): avg {ns} ns/scan, {} ns/ch, min {} ns/scan\r\n\
             max {max_hz} scans/s ({} samples/s total), sustained {} scans/s\r\n\
             UART: {} us/line\r\n",
            ns / 3,
            self.best * 1_000_000_000 / TICKS_PER_SECOND,
            max_hz * 3,
            SCANS * TICKS_PER_SECOND / self.duration,
            uart_ticks * 1_000_000 / TICKS_PER_SECOND,
        )?;
        Ok(true)
    }
}
