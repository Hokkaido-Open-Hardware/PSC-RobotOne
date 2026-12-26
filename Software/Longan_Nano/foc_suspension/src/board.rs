//! Longan Nano のクロック、赤色 LED、USART0、システムタイマー、ADC の設定。

mod adc;
mod i2c;
pub mod pwm;

use core::ptr::{read_volatile, write_volatile};
use foc_suspension::{EN_SETTLE_TICKS, SYSCLK_HZ, TICKS_PER_SECOND, Timing};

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

// 115200 bps では約 87 µs ごとに受信。低周波時に ADC の同期待ちで取りこぼさない。
#[derive(Default)]
struct RxQueue {
    bytes: [Option<Result<u8, foc_suspension::RxError>>; 8],
    len: usize,
}

impl RxQueue {
    fn read() -> Option<Result<u8, foc_suspension::RxError>> {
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
                Some(Err(foc_suspension::RxError((status & ERRORS) as u8)))
            } else {
                Some(Ok(byte))
            }
        }
    }

    fn capture(&mut self) {
        if let Some(mut byte) = Self::read() {
            if self.len == self.bytes.len() {
                byte = Err(foc_suspension::RxError(8));
            }
            if matches!(byte, Ok(3) | Err(_)) {
                // 処理待ちの文字より非常停止・通信異常を優先。変換完了前に EN を落とす。
                self.len = 0;
                pwm::cut_en();
            }
            self.bytes[self.len] = Some(byte);
            self.len += 1;
        }
    }
}

pub struct LonganNano {
    start: u64,
    adc: adc::Adc,
    port: i2c::Hardware,
    timer_running: bool,
    timing: Timing,
    rx: RxQueue,
}

impl LonganNano {
    pub fn init() -> Self {
        pwm::init_pins();
        init_clock();
        let start = ticks();
        init_red_led();
        init_usart0();
        let adc = adc::Adc::init();
        Self {
            start,
            adc,
            port: i2c::init(),
            timer_running: false,
            timing: Timing::default(),
            rx: RxQueue::default(),
        }
    }
}

impl foc_suspension::Board for LonganNano {
    fn receive(&mut self) -> Option<Result<u8, foc_suspension::RxError>> {
        if self.rx.len == 0 {
            return RxQueue::read();
        }
        self.rx.len -= 1;
        let next = self.rx.bytes[0].take();
        self.rx.bytes.rotate_left(1);
        next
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

    fn uptime_seconds(&self) -> u64 {
        ticks().wrapping_sub(self.start) / TICKS_PER_SECOND
    }

    fn read_adc(&mut self) -> Result<[u16; 3], &'static str> {
        self.adc
            .read(self.timer_running, self.timing, || self.rx.capture())
    }

    fn phases_low(&self, en: bool) -> bool {
        pwm::phases_low(en)
    }

    fn enable_driver(&mut self) -> Result<(), &'static str> {
        self.adc.check_ready()?;
        pwm::enable_driver();
        Ok(())
    }

    fn wait_for_en(&mut self) -> Result<(), &'static str> {
        let start = ticks();
        // システムタイマーが止まっても EN を上げたまま待ち続けない。
        for _ in 0..EN_SETTLE_TICKS * (u64::from(SYSCLK_HZ) / TICKS_PER_SECOND) {
            if ticks().wrapping_sub(start) >= EN_SETTLE_TICKS {
                return Ok(());
            }
        }
        Err("ADC test timer timeout")
    }

    fn ticks(&self) -> u64 {
        ticks()
    }

    fn port(&mut self) -> &mut impl foc_suspension::i2c::Port {
        &mut self.port
    }

    fn pwm_init(&mut self, timing: Timing) -> bool {
        self.timing = timing;
        pwm::init(timing)
    }

    fn start_timer(&mut self, en: bool) -> bool {
        self.timer_running = pwm::start_timer(en, self.timing);
        self.timer_running
    }

    fn sync_only_ok(&self, en: bool) -> bool {
        self.timer_running && pwm::sync_only_ok(en)
    }

    fn sync_status(&self) -> Option<foc_suspension::AdcSyncStatus> {
        self.adc.sync
    }

    fn arm(&mut self) -> bool {
        self.timer_running && pwm::arm()
    }

    fn write_phases(&mut self, duty: [u32; 3]) {
        pwm::update(duty)
    }

    fn write_phases_before(&mut self, duty: [u32; 3], previous: [u32; 3], deadline: u64) -> bool {
        pwm::update_before(duty, previous, deadline)
    }

    fn pwm_ok(&self, duty: [u32; 3]) -> bool {
        self.timer_running && pwm::pwm_ok(duty, self.timing)
    }

    fn disable(&mut self) {
        pwm::disable();
        self.timer_running = false;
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
