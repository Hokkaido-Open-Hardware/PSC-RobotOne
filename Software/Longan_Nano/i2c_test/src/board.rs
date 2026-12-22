//! Longan Nano のクロック、赤色 LED、USART0、システムタイマーの設定。

mod i2c;
use core::ptr::{read_volatile, write_volatile};
use i2c_test::Bus;

const RCU: usize = 0x4002_1000;
const CTL: *mut u32 = RCU as *mut u32;
const CFG0: *mut u32 = (RCU + 0x04) as *mut u32;
const APB2EN: *mut u32 = (RCU + 0x18) as *mut u32;
const APB1EN: *mut u32 = (RCU + 0x1c) as *mut u32;
const CFG1: *mut u32 = (RCU + 0x2c) as *mut u32;

fn init_clock() {
    const IRC8MEN: u32 = 1;
    const IRC8MSTB: u32 = 1 << 1;
    const HXTALEN: u32 = 1 << 16;
    const HXTALSTB: u32 = 1 << 17;
    const PLLEN: u32 = 1 << 24;
    const PLLSTB: u32 = 1 << 25;
    const SCS: u32 = 0b11;
    const SCSS: u32 = 0b11 << 2;
    const SCS_PLL: u32 = 0b10;
    const APB1_DIV2: u32 = 0b100 << 8;
    const ADC_DIV8: u32 = 0b11 << 14;
    const PLL_HXTAL: u32 = 1 << 16;
    // 27 倍の符号 0b11010 は CFG0 の bit 29 と bits 21..18 に分かれる。
    const PLL_MUL27: u32 = (1 << 29) | (0b1010 << 18);
    const PREDV0_DIV2: u32 = 1;

    // 起動時は割り込み禁止で、RCU の各レジスタを 32 ビット幅で操作する。
    unsafe {
        // PLL の再設定中は内部発振器で動作させる。
        write_volatile(CTL, read_volatile(CTL) | IRC8MEN);
        while read_volatile(CTL) & IRC8MSTB == 0 {}
        write_volatile(CFG0, read_volatile(CFG0) & !SCS);
        while read_volatile(CFG0) & SCSS != 0 {}
        write_volatile(CTL, (read_volatile(CTL) & !PLLEN) | HXTALEN);
        while read_volatile(CTL) & (PLLSTB | HXTALSTB) != HXTALSTB {}

        // 水晶 8 MHz ÷ 2 × 27 = 108 MHz。AHB と APB2 は等倍、APB1 は半分。
        write_volatile(CFG0, APB1_DIV2 | ADC_DIV8 | PLL_HXTAL | PLL_MUL27);
        write_volatile(CFG1, PREDV0_DIV2);
        write_volatile(CTL, read_volatile(CTL) | PLLEN);
        while read_volatile(CTL) & PLLSTB == 0 {}
        write_volatile(CFG0, read_volatile(CFG0) | SCS_PLL);
        while read_volatile(CFG0) & SCSS != SCS_PLL << 2 {}
    }
}

const GPIOC: usize = 0x4001_1000;
const PC13: u32 = 1 << 13;

fn init_red_led() {
    const PCEN: u32 = 1 << 4;
    const CTL1: *mut u32 = (GPIOC + 0x04) as *mut u32;
    const SHIFT: u32 = (13 - 8) * 4;
    const OUTPUT_PP_2MHZ: u32 = 0b0010;

    // GPIOC のクロックを有効にし、消灯レベルを先に設定してから出力に切り替える。
    unsafe {
        write_volatile(APB2EN, read_volatile(APB2EN) | PCEN);
        set_red_led(false);
        let other_pins = read_volatile(CTL1) & !(0xf << SHIFT);
        write_volatile(CTL1, other_pins | (OUTPUT_PP_2MHZ << SHIFT));
    }
}

fn set_red_led(on: bool) {
    const BOP: *mut u32 = (GPIOC + 0x10) as *mut u32;
    // Active Low。BOP の上位 16 ビットで Low、下位 16 ビットで High にする。
    unsafe { write_volatile(BOP, if on { PC13 << 16 } else { PC13 }) }
}

const SYSCLK_HZ: u32 = 108_000_000;
const USART0: usize = 0x4001_3800;
const STAT: *mut u32 = USART0 as *mut u32;
const DATA: *mut u32 = (USART0 + 0x04) as *mut u32;

fn init_usart0() {
    const APB2RST: *mut u32 = (RCU + 0x0c) as *mut u32;
    const PAEN: u32 = 1 << 2;
    const USART0_BIT: u32 = 1 << 14;
    const GPIOA_CTL1: *mut u32 = 0x4001_0804 as *mut u32;
    const TX_AF_PP: u32 = 0b1011 << 4;
    const RX_FLOATING: u32 = 0b0100 << 8;
    const BAUD: *mut u32 = (USART0 + 0x08) as *mut u32;
    const CTL0: *mut u32 = (USART0 + 0x0c) as *mut u32;
    const UEN: u32 = 1 << 13;
    const TEN: u32 = 1 << 3;
    const REN: u32 = 1 << 2;
    const BAUD_RATE: u32 = 115_200;

    unsafe {
        write_volatile(APB2EN, read_volatile(APB2EN) | PAEN | USART0_BIT);
        write_volatile(APB2RST, read_volatile(APB2RST) | USART0_BIT);
        write_volatile(APB2RST, read_volatile(APB2RST) & !USART0_BIT);

        // PA9 は代替機能プッシュプル出力、PA10 はフローティング入力。
        let other_pins = read_volatile(GPIOA_CTL1) & !(0xff << 4);
        write_volatile(GPIOA_CTL1, other_pins | TX_AF_PP | RX_FLOATING);

        // APB2 = 108 MHz。リセット時の 8N1、フロー制御なしを維持する。
        write_volatile(BAUD, (SYSCLK_HZ + BAUD_RATE / 2) / BAUD_RATE);
        write_volatile(CTL0, TEN | REN);
        write_volatile(CTL0, UEN | TEN | REN);
    }
}

fn ticks() -> u64 {
    const MTIME_LO: *const u32 = 0xd100_0000 as *const u32;
    const MTIME_HI: *const u32 = 0xd100_0004 as *const u32;

    // RV32 で下位ワードの桁上がりをまたいだ場合だけ読み直す。
    unsafe {
        loop {
            let high = read_volatile(MTIME_HI);
            let low = read_volatile(MTIME_LO);
            if high == read_volatile(MTIME_HI) {
                return (u64::from(high) << 32) | u64::from(low);
            }
        }
    }
}

pub struct LonganNano {
    start: u64,
    ports: [i2c::Hardware; 2],
}

impl LonganNano {
    pub fn init() -> Self {
        init_clock();
        let start = ticks();
        init_red_led();
        init_usart0();
        Self {
            start,
            ports: i2c::init(),
        }
    }
}

impl i2c_test::Board for LonganNano {
    fn receive(&mut self) -> Option<Result<u8, i2c_test::RxError>> {
        const RBNE: u32 = 1 << 5;
        const ERRORS: u32 = 0b1111; // ORERR, NERR, FERR, PERR

        // STAT → DATA の順に読み、受信エラーもクリアする。
        unsafe {
            let status = read_volatile(STAT);
            if status & (RBNE | ERRORS) == 0 {
                return None;
            }
            let byte = read_volatile(DATA) as u8;
            if status & ERRORS != 0 {
                Some(Err(i2c_test::RxError))
            } else {
                Some(Ok(byte))
            }
        }
    }

    fn try_send(&mut self, byte: u8) -> bool {
        const TBE: u32 = 1 << 7;
        unsafe {
            if read_volatile(STAT) & TBE == 0 {
                return false;
            }
            write_volatile(DATA, u32::from(byte));
            true
        }
    }

    fn tx_complete(&self) -> bool {
        const TC: u32 = 1 << 6;
        unsafe { read_volatile(STAT) & TC != 0 }
    }

    fn led(&self) -> bool {
        const OCTL: *const u32 = (GPIOC + 0x0c) as *const u32;
        unsafe { read_volatile(OCTL) & PC13 == 0 }
    }

    fn set_led(&mut self, on: bool) {
        set_red_led(on);
    }

    fn ticks(&self) -> u64 {
        ticks().wrapping_sub(self.start)
    }

    fn cycles(&self) -> u32 {
        let value: u32;
        // 1 回の測定は下位 32 bit の周回 (約 39.8 s) より短い。
        unsafe { core::arch::asm!("csrr {}, mcycle", out(reg) value, options(nostack)) }
        value
    }

    fn port(&mut self, bus: Bus) -> &mut impl i2c_test::i2c::Port {
        &mut self.ports[bus as usize]
    }

    fn reboot(&mut self) {
        const WWDGTEN: u32 = 1 << 11;
        const WWDGT_CTL: *mut u32 = 0x4000_2c00 as *mut u32;
        const WDGTEN: u32 = 1 << 7;

        // 次のカウントで 0x40 → 0x3f となり、システムリセットが発生する。
        unsafe {
            write_volatile(APB1EN, read_volatile(APB1EN) | WWDGTEN);
            let _ = read_volatile(APB1EN);
            write_volatile(WWDGT_CTL, WDGTEN | 0x40);
        }
        loop {
            core::hint::spin_loop();
        }
    }
}
