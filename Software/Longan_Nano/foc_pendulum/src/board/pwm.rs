//! TIMER3 の CH0/1/2 を PB6/7/8 に出力する。PB9 は外部ドライバーの正論理 EN。
use super::{APB1EN, APB2EN, RCU};
use core::ptr::{read_volatile, write_volatile};
use foc_pendulum::{PERIOD, PwmReadback};

const GPIOB: usize = 0x4001_0c00;
const BOP: usize = GPIOB + 0x10;
const EN: u32 = 1 << 9;
const TIMER3_BIT: u32 = 1 << 2;
const APB1RST: usize = RCU + 0x10;
const TIMER3: usize = 0x4000_0800;
const CTL0: usize = TIMER3;
const SWEVG: usize = TIMER3 + 0x14;
const CHCTL0: usize = TIMER3 + 0x18;
const CHCTL1: usize = TIMER3 + 0x1c;
const CHCTL2: usize = TIMER3 + 0x20;
const CNT: usize = TIMER3 + 0x24;
const PSC: usize = TIMER3 + 0x28;
const CAR: usize = TIMER3 + 0x2c;
const CHCV: [usize; 3] = [TIMER3 + 0x34, TIMER3 + 0x38, TIMER3 + 0x3c];
const CEN: u32 = 1;
const UPDIS: u32 = 1 << 1;
const CHANNELS: u32 = 0x111; // CH0EN、CH1EN、CH2EN、正極性
const PWM0: u32 = (0b110 << 4) | (1 << 3); // PWM mode 0、比較値のシャドウ有効

fn read(addr: usize) -> u32 {
    unsafe { read_volatile(addr as *const u32) }
}

fn write(addr: usize, value: u32) {
    unsafe { write_volatile(addr as *mut u32, value) }
}

fn pins(af: bool) {
    let mode = if af { 0xb } else { 0x2 };
    write(GPIOB, (read(GPIOB) & 0x00ff_ffff) | (mode * 0x1100_0000));
    // PB10/11 の I2C1 設定は保持。PB9 は常に GPIO 出力。
    write(GPIOB + 4, (read(GPIOB + 4) & !0xff) | 0x20 | mode);
}

pub fn init_pins() {
    unsafe {
        write_volatile(APB2EN, read_volatile(APB2EN) | (1 << 3) | 1);
        write_volatile(APB1EN, read_volatile(APB1EN) | TIMER3_BIT);
    }
    disable();
}

pub fn disable() {
    write(BOP, (EN | (7 << 6)) << 16);
    pins(false);
    write(CHCTL2, 0);
    write(CTL0, 0);
}

pub fn init() -> bool {
    disable();
    write(APB1RST, read(APB1RST) | TIMER3_BIT);
    write(APB1RST, read(APB1RST) & !TIMER3_BIT);
    // APB1 54 MHz × 2、エッジアライン、周期 5400 カウント。
    write(PSC, 0);
    write(CAR, PERIOD - 1);
    write(CHCTL0, PWM0 | (PWM0 << 8));
    write(CHCTL1, PWM0);
    read(CHCTL2) == 0 && read(CTL0) == 0 && configured()
}

fn configured() -> bool {
    read(CAR) == PERIOD - 1
        && read(PSC) == 0
        && read(CHCTL0) == PWM0 | (PWM0 << 8)
        && read(CHCTL1) == PWM0
        && read(GPIOB + 0x0c) & EN == 0
}

pub fn arm() -> bool {
    // 全相 50% で同時に開始し、カウンターの進行を確認してから EN を上げる。
    for addr in CHCV {
        write(addr, PERIOD / 2);
    }
    write(SWEVG, 1);
    if !configured() || CHCV.iter().any(|&addr| read(addr) != PERIOD / 2) {
        return false;
    }
    pins(true);
    write(CHCTL2, CHANNELS);
    write(CTL0, CEN);
    let first = read(CNT);
    if read(CHCTL2) != CHANNELS
        || read(CTL0) != CEN
        || read(CNT) == first
        || read(GPIOB) >> 24 != 0xbb
        || read(GPIOB + 4) & 0xff != 0x2b
    {
        disable();
        return false;
    }
    write(BOP, EN);
    if read(GPIOB + 0x0c) & EN == 0 {
        disable();
        return false;
    }
    true
}

pub fn update(duty: [u32; 3]) {
    // 書き込み途中のオーバーフローで一部の相だけ反映されるのを防ぐ。
    write(CTL0, CEN | UPDIS);
    for (addr, value) in CHCV.into_iter().zip(duty) {
        write(addr, value);
    }
    write(CTL0, CEN);
}

// 書き込み後の比較値を読む。実波形への反映はタイマーの更新イベント時。
pub fn readback() -> PwmReadback {
    PwmReadback {
        period: (read(CAR) & 0xffff) + 1,
        compare: CHCV.map(|addr| read(addr) & 0xffff),
        counter_on: read(CTL0) & CEN != 0,
        channels: read(CHCTL2) & CHANNELS,
        en: read(GPIOB + 0x08) & EN != 0, // GPIOB_ISTAT の PB9
    }
}
