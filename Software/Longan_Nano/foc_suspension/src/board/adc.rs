//! ADC0 の 1 トリガーで PA0 → PA3 → PA4 を変換し、DMA0 CH0 で回収する。

use super::{APB2EN, RCU, pwm, ticks};
use core::arch::asm;
use core::ptr::{read_volatile, write_volatile};
use foc_suspension::{AdcSyncStatus, SYSCLK_HZ, TICKS_PER_SECOND, Timing};

const ADC0: usize = 0x4001_2400;
const STAT: *mut u32 = ADC0 as *mut u32;
const STRC: u32 = 1 << 4;
const CTL1: *mut u32 = (ADC0 + 0x08) as *mut u32;
const ADCON: u32 = 1;
const DMA: u32 = 1 << 8;
const ETSRC_SOFTWARE: u32 = 0b111 << 17;
const ETSRC_TIMER3_CH3: u32 = 0b101 << 17;
const ETERC: u32 = 1 << 20;
const SYNC: u32 = ADCON | DMA | ETSRC_TIMER3_CH3;
const ENABLE: u32 = ADCON | DMA | ETSRC_SOFTWARE | ETERC;

const DMA0: usize = 0x4002_0000;
const INTF: *const u32 = DMA0 as *const u32;
const INTC: *mut u32 = (DMA0 + 0x04) as *mut u32;
const CH0CTL: *mut u32 = (DMA0 + 0x08) as *mut u32;
const CH0CNT: *mut u32 = (DMA0 + 0x0c) as *mut u32;
const CH0MADDR: *mut u32 = (DMA0 + 0x14) as *mut u32;
const WORDS: u32 = (0b10 << 10) | (0b10 << 8);
const MEMORY_INC: u32 = 1 << 7;
const CHEN: u32 = 1;
const GIFC0: u32 = 1;
const FTFIF0: u32 = 1 << 1;
const ERRIF0: u32 = 1 << 3;
const TICKS_PER_US: u64 = TICKS_PER_SECOND / 1_000_000;

// DMA 転送先は固定アドレス。次のトリガーまで上書きされない。
static mut RESULTS: [u32; 3] = [0; 3];
const SAMPT1: *mut u32 = (ADC0 + 0x10) as *mut u32;
const RSQ0: *mut u32 = (ADC0 + 0x2c) as *mut u32;
const RSQ2: *mut u32 = (ADC0 + 0x34) as *mut u32;
const UVW: u32 = (3 << 5) | (4 << 10);

pub(super) struct Adc {
    pub(super) sync: Option<AdcSyncStatus>,
    fault: Option<&'static str>,
}

impl Adc {
    pub(super) fn init() -> Self {
        Self {
            fault: Self::configure().err(),
            sync: None,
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
        const SAMPLE_28_5: u32 = 0b011;
        const RDATA: usize = ADC0 + 0x4c;
        const RSTCLB: u32 = 1 << 3;
        const CLB: u32 = 1 << 2;

        const CH0PADDR: *mut u32 = (DMA0 + 0x10) as *mut u32;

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
            // CH3 の立ち上がりごとに必ず U/V/W の 1 組だけ変換する。
            write_volatile(RSQ2, UVW);

            write_volatile(CH0CTL, 0);
            write_volatile(CH0PADDR, RDATA as u32);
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

    pub(super) fn check_ready(&self) -> Result<(), &'static str> {
        self.fault.map_or(Ok(()), Err)
    }

    pub(super) fn read(
        &mut self,
        sync_pwm: bool,
        timing: Timing,
        mut receive: impl FnMut(),
    ) -> Result<[u16; 3], &'static str> {
        const SWRCST: u32 = 1 << 22;
        let timeout_us = if sync_pwm { timing.timeout_us() } else { 100 };
        let after_compare = 20 * TICKS_PER_US;

        self.sync = None;
        self.check_ready()?;
        let start = ticks();
        // 時刻カウンター停止時も待ち続けない。CH3 の Low 待ちも同じ期限に含める。
        let mut remaining = timeout_us * (SYSCLK_HZ / 1_000_000);
        let mut expired = || {
            receive();
            remaining = remaining.saturating_sub(1);
            remaining == 0 || ticks().wrapping_sub(start) >= u64::from(timeout_us) * TICKS_PER_US
        };
        unsafe {
            // ADCON だけを再度 1 に書くと変換を開始するため、同期時には
            // ETERC を閉じた状態で先に ETSRC を変更し、最後に ETERC を開く。
            if sync_pwm {
                write_volatile(CTL1, SYNC);
                pwm::clear_compare();
            }
            // 非循環 DMA を 3 ワードずつ再設定。次の組は次の CH3 で取得する。
            write_volatile(CH0CTL, WORDS | MEMORY_INC);
            // 前回値や書き残しが有効な ADC 値として通らないようにする。
            let dest = &raw mut RESULTS;
            write_volatile(dest, [u32::MAX; 3]);
            write_volatile(CH0MADDR, (&raw mut RESULTS) as u32);
            write_volatile(CH0CNT, 3);
            write_volatile(INTC, GIFC0);
            write_volatile(STAT, 0);
            asm!("fence iorw, iorw");
            write_volatile(CH0CTL, WORDS | MEMORY_INC | CHEN);
            let mut dma_cnt = 0;
            let mut dma_ticks = 0;

            enum Failure {
                Window,
                Dma,
                Timeout,
            }
            let result = (|| {
                if sync_pwm {
                    while !pwm::trigger_window(timing) {
                        if expired() {
                            return Err(Failure::Window);
                        }
                    }
                    pwm::clear_compare();
                    write_volatile(CTL1, SYNC | ETERC);
                } else {
                    write_volatile(CTL1, ENABLE | SWRCST);
                }
                let mut compared_at = None;
                loop {
                    let flags = read_volatile(INTF);
                    if flags & ERRIF0 != 0 {
                        return Err(Failure::Dma);
                    }
                    if flags & FTFIF0 != 0 {
                        if sync_pwm {
                            dma_cnt = pwm::counter();
                            dma_ticks = ticks();
                        }
                        return Ok(());
                    }
                    if sync_pwm && pwm::compared() {
                        let now = ticks();
                        let edge = *compared_at.get_or_insert(now);
                        if now.wrapping_sub(edge) >= after_compare {
                            return Err(Failure::Timeout);
                        }
                    }
                    if expired() {
                        return Err(Failure::Timeout);
                    }
                }
            })();

            if sync_pwm {
                // 必ず次の比較一致より前に外部トリガーを切り離す。
                write_volatile(CTL1, ENABLE);
                let flags = read_volatile(INTF);
                self.sync = Some(AdcSyncStatus {
                    compared: pwm::compared(),
                    started: read_volatile(STAT) & STRC != 0,
                    complete: flags & FTFIF0 != 0,
                    dma_error: flags & ERRIF0 != 0,
                    remaining: read_volatile(CH0CNT),
                    dma_cnt,
                    dma_ticks,
                });
            }
            write_volatile(CH0CTL, WORDS | MEMORY_INC);
            let error = match (result, self.sync) {
                (Err(Failure::Timeout), Some(s)) if !s.compared => {
                    Some("TIMER3 CH3 compare timeout")
                }
                (Err(Failure::Timeout), Some(s)) if !s.started => {
                    Some("ADC external trigger timeout")
                }
                (Err(Failure::Timeout), Some(_)) => Some("ADC DMA completion timeout"),
                (Err(Failure::Timeout), None) => Some("ADC conversion timeout"),
                (Err(Failure::Window), _) => Some("TIMER3 trigger window timeout"),
                (Err(Failure::Dma), _) => Some("ADC DMA error"),
                (Ok(()), Some(s)) if !s.valid() => Some("ADC sync flags mismatch"),
                (Ok(()), _) => None,
            };
            if let Some(reason) = error {
                // 途中で止まった変換の再利用は禁止。再起動まで EN 有効化も拒否する。
                self.fault = Some(reason);
                return Err(reason);
            }
            asm!("fence iorw, iorw");
            let data = read_volatile(dest);
            foc_suspension::decode_adc_dma(data, read_volatile(CH0CNT)).ok_or_else(|| {
                let reason = "ADC DMA incomplete scan";
                self.fault = Some(reason);
                reason
            })
        }
    }
}
