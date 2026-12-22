//! Longan Nano のクロック、赤色 LED、周期タイマーの設定。

use core::ptr::{read_volatile, write_volatile};

const RCU: usize = 0x4002_1000;
const CTL: *mut u32 = RCU as *mut u32;
const CFG0: *mut u32 = (RCU + 0x04) as *mut u32;
const APB1RST: *mut u32 = (RCU + 0x10) as *mut u32;
const APB2EN: *mut u32 = (RCU + 0x18) as *mut u32;
const APB1EN: *mut u32 = (RCU + 0x1c) as *mut u32;
const CFG1: *mut u32 = (RCU + 0x2c) as *mut u32;

pub fn init_clock() {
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

pub fn init_red_led() {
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

pub fn set_red_led(on: bool) {
    const BOP: *mut u32 = (GPIOC + 0x10) as *mut u32;
    // Active Low。BOP の上位 16 ビットで Low、下位 16 ビットで High にする。
    unsafe { write_volatile(BOP, if on { PC13 << 16 } else { PC13 }) }
}

const TIMER2: usize = 0x4000_0400;
const INTF: *mut u32 = (TIMER2 + 0x10) as *mut u32;

pub fn init_timer2() {
    const TIMER2_BIT: u32 = 1 << 1;
    const SWEVG: *mut u32 = (TIMER2 + 0x14) as *mut u32;
    const PSC: *mut u32 = (TIMER2 + 0x28) as *mut u32;
    const CAR: *mut u32 = (TIMER2 + 0x2c) as *mut u32;
    const UPG: u32 = 1;
    const TIMER_HZ: u32 = 54_000_000 * 2;
    const COUNT_HZ: u32 = 10_000;

    // TIMER2 をリセットし、PWM 出力と割り込みは無効のままにする。
    unsafe {
        write_volatile(APB1EN, read_volatile(APB1EN) | TIMER2_BIT);
        write_volatile(APB1RST, read_volatile(APB1RST) | TIMER2_BIT);
        write_volatile(APB1RST, read_volatile(APB1RST) & !TIMER2_BIT);

        // APB1 の分周比が 2 なのでタイマー入力は APB1 の 2 倍。
        write_volatile(PSC, TIMER_HZ / COUNT_HZ - 1);
        write_volatile(CAR, COUNT_HZ - 1);
        // 分周値を反映し、ソフトウェア更新を最初の 1 秒に数えないようにする。
        write_volatile(SWEVG, UPG);
    }
    wait_for_update();
}

pub fn start_timer2() {
    const CTL0: *mut u32 = TIMER2 as *mut u32;
    const CEN: u32 = 1;
    unsafe { write_volatile(CTL0, CEN) }
}

pub fn wait_for_update() {
    const UPIF: u32 = 1;
    // カウンタは自動で再開する。読み取った後に TIMER2 のフラグをクリアする。
    unsafe {
        while read_volatile(INTF) & UPIF == 0 {}
        write_volatile(INTF, 0);
    }
}
