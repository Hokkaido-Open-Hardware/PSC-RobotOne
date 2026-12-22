//! ADC0 の 1 トリガーで PA0 → PA3 → PA4 を変換し、DMA0 CH0 で回収する。

use super::{APB2EN, RCU, ticks};
use adc_test::{Scan, TICKS_PER_SECOND};
use core::arch::asm;
use core::ptr::{read_volatile, write_volatile};

const ADC0: usize = 0x4001_2400;
const CTL1: *mut u32 = (ADC0 + 0x08) as *mut u32;
const ADCON: u32 = 1;
const DMA: u32 = 1 << 8;
const ETSRC_SOFTWARE: u32 = 0b111 << 17;
const ETERC: u32 = 1 << 20;
const ENABLE: u32 = ADCON | DMA | ETSRC_SOFTWARE | ETERC;

const DMA0: usize = 0x4002_0000;
const INTF: *const u32 = DMA0 as *const u32;
const INTC: *mut u32 = (DMA0 + 0x04) as *mut u32;
const CH0CTL: *mut u32 = (DMA0 + 0x08) as *mut u32;
const GIFC0: u32 = 1;
const TICKS_PER_US: u64 = TICKS_PER_SECOND / 1_000_000;

// DMA 転送先は固定アドレス。次のソフトウェアトリガーまで上書きされない。
static mut RESULTS: [u32; 3] = [0; 3];

pub(super) struct Adc {
    fault: Option<&'static str>,
}

impl Adc {
    pub(super) fn init() -> Self {
        Self {
            fault: Self::configure().err(),
        }
    }

    fn configure() -> Result<(), &'static str> {
        const APB2RST: *mut u32 = (RCU + 0x0c) as *mut u32;
        const AHBEN: *mut u32 = (RCU + 0x14) as *mut u32;
        const DMA0EN: u32 = 1;
        const PAEN: u32 = 1 << 2;
        const ADC0_BIT: u32 = 1 << 9;
        const GPIOA_CTL0: *mut u32 = 0x4001_0800 as *mut u32;
        const PINS: u32 = 0xf | (0xf << 12) | (0xf << 16);
        const CTL0: *mut u32 = (ADC0 + 0x04) as *mut u32;
        const SCAN: u32 = 1 << 8;
        const SAMPT1: *mut u32 = (ADC0 + 0x10) as *mut u32;
        const SAMPLE_28_5: u32 = 0b011;
        const RSQ0: *mut u32 = (ADC0 + 0x2c) as *mut u32;
        const RSQ2: *mut u32 = (ADC0 + 0x34) as *mut u32;
        const RDATA: usize = ADC0 + 0x4c;
        const RSTCLB: u32 = 1 << 3;
        const CLB: u32 = 1 << 2;

        const CH0CNT: *mut u32 = (DMA0 + 0x0c) as *mut u32;
        const CH0PADDR: *mut u32 = (DMA0 + 0x10) as *mut u32;
        const CH0MADDR: *mut u32 = (DMA0 + 0x14) as *mut u32;
        const WORDS: u32 = (0b10 << 10) | (0b10 << 8);
        const MEMORY_INC: u32 = 1 << 7;
        const CIRCULAR: u32 = 1 << 5;
        const CHEN: u32 = 1;

        // 割り込み禁止の起動時に一度だけ初期化する。ADC クロックは APB2 / 8。
        unsafe {
            write_volatile(AHBEN, read_volatile(AHBEN) | DMA0EN);
            write_volatile(APB2EN, read_volatile(APB2EN) | PAEN | ADC0_BIT);
            write_volatile(APB2RST, read_volatile(APB2RST) | ADC0_BIT);
            write_volatile(APB2RST, read_volatile(APB2RST) & !ADC0_BIT);
            write_volatile(GPIOA_CTL0, read_volatile(GPIOA_CTL0) & !PINS);

            // リセット時の 12 bit、右詰め、非連続モード。RL は変換数 - 1。
            write_volatile(CTL0, SCAN);
            write_volatile(SAMPT1, SAMPLE_28_5 * (1 | (1 << 9) | (1 << 12)));
            write_volatile(RSQ0, 2 << 20);
            write_volatile(RSQ2, (3 << 5) | (4 << 10));

            write_volatile(CH0CTL, 0);
            write_volatile(CH0PADDR, RDATA as u32);
            write_volatile(CH0MADDR, (&raw mut RESULTS) as u32);
            write_volatile(CH0CNT, 3);
            let config = WORDS | MEMORY_INC | CIRCULAR;
            write_volatile(CH0CTL, config);
            write_volatile(INTC, GIFC0);
            write_volatile(CH0CTL, config | CHEN);

            write_volatile(CTL1, ENABLE);
            let start = ticks();
            while ticks().wrapping_sub(start) < 10 * TICKS_PER_US {}
            for bit in [RSTCLB, CLB] {
                write_volatile(CTL1, ENABLE | bit);
                let start = ticks();
                while read_volatile(CTL1) & bit != 0 {
                    if ticks().wrapping_sub(start) >= 10_000 * TICKS_PER_US {
                        return Err("ADC calibration timeout");
                    }
                }
            }
        }
        Ok(())
    }

    pub(super) fn read(&mut self) -> Result<Scan, &'static str> {
        const SWRCST: u32 = 1 << 22;
        const FTFIF0: u32 = 1 << 1;
        const ERRIF0: u32 = 1 << 3;

        // 途中で止まった DMA を次の測定に流用するとチャネル順がずれる。
        if let Some(reason) = self.fault {
            return Err(reason);
        }
        unsafe {
            write_volatile(INTC, GIFC0);
            let start = ticks();
            write_volatile(CTL1, ENABLE | SWRCST);
            loop {
                let flags = read_volatile(INTF);
                let reason = if flags & ERRIF0 != 0 {
                    "ADC DMA error"
                } else if flags & FTFIF0 != 0 {
                    let elapsed = ticks().wrapping_sub(start);
                    // DMA 完了の確認後に SRAM を読む。読み終えるまで再トリガーしない。
                    asm!("fence iorw, iorw");
                    let data = read_volatile(&raw const RESULTS);
                    return Ok(Scan {
                        raw: data.map(|v| (v & 0xfff) as u16),
                        ticks: elapsed,
                    });
                } else if ticks().wrapping_sub(start) >= 100 * TICKS_PER_US {
                    "ADC conversion timeout"
                } else {
                    continue;
                };
                self.fault = Some(reason);
                return Err(reason);
            }
        }
    }
}
