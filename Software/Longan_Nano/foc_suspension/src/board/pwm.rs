//! TIMER3 の CH0/1/2 を PB6/7/8 に出力する。PB9 は外部ドライバーの正論理 EN。
use super::{APB1EN, APB2EN, RCU};
use core::ptr::{read_volatile, write_volatile};
use foc_suspension::{PERIOD, Timing};

const GPIOB: usize = 0x4001_0c00;
const AFIO_PCF0: usize = 0x4001_0004;
const TIMER3_REMAP: u32 = 1 << 12;
const BOP: usize = GPIOB + 0x10;
const EN: u32 = 1 << 9;
const PHASES: u32 = 7 << 6;
const TIMER3_BIT: u32 = 1 << 2;
const APB1RST: usize = RCU + 0x10;
const TIMER3: usize = 0x4000_0800;
const CTL0: usize = TIMER3;
const INTF: usize = TIMER3 + 0x10;
const CH3IF: u32 = 1 << 4;
const SWEVG: usize = TIMER3 + 0x14;
const CHCTL0: usize = TIMER3 + 0x18;
const CHCTL1: usize = TIMER3 + 0x1c;
const CHCTL2: usize = TIMER3 + 0x20;
const CNT: usize = TIMER3 + 0x24;
const PSC: usize = TIMER3 + 0x28;
const CAR: usize = TIMER3 + 0x2c;
const CHCV: [usize; 3] = [TIMER3 + 0x34, TIMER3 + 0x38, TIMER3 + 0x3c];
// CH3 は内部比較イベント専用。PB9 は GPIO のまま EN に使う。
const CH3CV: usize = TIMER3 + 0x40;
const CEN: u32 = 1;
const UPDIS: u32 = 1 << 1;
const CH3EN: u32 = 1 << 12;
const CHANNELS: u32 = CH3EN | 0x111; // CH3 の同期信号を維持して CH0～2 を追加
const PWM0: u32 = (0b110 << 4) | (1 << 3); // PWM mode 0、比較値のシャドウ有効
// CH3 は PWM mode 1。アップカウントで CNT == CH3CV のときに立ち上がる。
// PB9 は GPIO のままなので、この信号は外部には出さない。
const PWM1: u32 = (0b111 << 4) | (1 << 3);
const CH2_CH3: u32 = PWM0 | (PWM1 << 8);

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

pub(super) fn cut_en() {
    write(BOP, EN << 16);
}

pub fn disable() {
    write(BOP, (EN | PHASES) << 16);
    pins(false);
    write(CHCTL2, 0);
    write(CTL0, 0);
}

// 出力ラッチと実際の端子レベルを両方確認する。
fn gpio_ok(en: bool) -> bool {
    let expected = if en { EN } else { 0 };
    read(GPIOB) >> 24 == 0x22
        && read(GPIOB + 4) & 0xff == 0x22
        && read(GPIOB + 0x0c) & (PHASES | EN) == expected
        && read(GPIOB + 0x08) & (PHASES | EN) == expected
}

pub(super) fn phases_low(en: bool) -> bool {
    read(CTL0) == 0 && read(CHCTL2) == 0 && gpio_ok(en)
}

pub(super) fn enable_driver() {
    write(BOP, EN);
}

pub fn init(timing: Timing) -> bool {
    disable();
    write(APB1RST, read(APB1RST) | TIMER3_BIT);
    write(APB1RST, read(APB1RST) & !TIMER3_BIT);
    // APB1 54 MHz × 2、エッジアライン、周期 5400 カウント。
    write(PSC, timing.divider() - 1);
    write(CAR, PERIOD - 1);
    write(CHCTL0, PWM0 | (PWM0 << 8));
    write(CHCTL1, CH2_CH3);
    write(CH3CV, timing.sample_at());
    write(SWEVG, 1);
    phases_low(false) && configured(timing)
}

fn configured(timing: Timing) -> bool {
    // CH0～2 が PB6～8 から PD12～14 にリマップされていないことも確認する。
    read(AFIO_PCF0) & TIMER3_REMAP == 0
        && read(CAR) == PERIOD - 1
        && read(CH3CV) == timing.sample_at()
        && read(PSC) == timing.divider() - 1
        && read(CHCTL0) == PWM0 | (PWM0 << 8)
        && read(CHCTL1) == CH2_CH3
}

pub fn start_timer(en: bool, timing: Timing) -> bool {
    // EN は診断時 Low、駆動前は High。いずれも GPIO の設定とレベルを変更しない。
    if !phases_low(en) {
        return false;
    }
    for addr in CHCV {
        write(addr, PERIOD / 2);
    }
    write(SWEVG, 1);
    if !configured(timing) || CHCV.iter().any(|&addr| read(addr) != PERIOD / 2) {
        return false;
    }
    write(INTF, 0);
    write(CHCTL2, CH3EN);
    write(CTL0, CEN);
    let first = read(CNT);
    sync_only_ok(en) && read(CNT) != first
}

pub(super) fn sync_only_ok(en: bool) -> bool {
    read(CHCTL2) == CH3EN && read(CTL0) == CEN && gpio_ok(en)
}

pub(super) fn trigger_window(timing: Timing) -> bool {
    timing.trigger_window(read(CNT))
}

pub(super) fn clear_compare() {
    // TIMER3 の割り込み・DMA は使用しない。前回の比較一致を持ち越さない。
    write(INTF, 0);
}

pub(super) fn counter() -> u16 {
    read(CNT) as u16
}

pub(super) fn compared() -> bool {
    read(INTF) & CH3IF != 0
}

pub fn arm() -> bool {
    // 整定済みの EN を切り替えず、三相を同時に全相 50% から開始する。
    if !sync_only_ok(true) {
        disable();
        return false;
    }
    pins(true);
    write(CHCTL2, CHANNELS);
    if !armed() {
        disable();
        return false;
    }
    true
}

fn armed() -> bool {
    read(CHCTL2) == CHANNELS
        && read(CTL0) == CEN
        && read(GPIOB) >> 24 == 0xbb
        && read(GPIOB + 4) & 0xff == 0x2b
        && read(GPIOB + 0x0c) & EN != 0
        && read(GPIOB + 0x08) & EN != 0
}

pub(super) fn pwm_ok(duty: [u32; 3], timing: Timing) -> bool {
    armed() && configured(timing) && CHCV.map(read) == duty
}

pub fn update(duty: [u32; 3]) {
    // 書き込み途中のオーバーフローで一部の相だけ反映されるのを防ぐ。
    write(CTL0, CEN | UPDIS);
    write_compare(duty);
    write(CTL0, CEN);
}

fn write_compare(duty: [u32; 3]) {
    for (addr, value) in CHCV.into_iter().zip(duty) {
        write(addr, value);
    }
}

pub(super) fn update_before(duty: [u32; 3], previous: [u32; 3], deadline: u64) -> bool {
    if super::ticks() >= deadline {
        return false;
    }
    // タイマーを止めずにシャドウ転送を保留。書き込み中に期限を越えた
    // 場合も、旧値を復元してから転送を再開する。
    write(CTL0, CEN | UPDIS);
    write_compare(duty);
    let ready = super::ticks() < deadline;
    if !ready {
        write_compare(previous);
    }
    write(CTL0, CEN);
    ready
}
