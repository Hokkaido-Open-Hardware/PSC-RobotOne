//! Longan Nano のクロック、TIMER3、I2C1、USART0、システムタイマーの設定。

mod i2c;
pub mod pwm;
use core::ptr::{read_volatile, write_volatile};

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
    port: i2c::Hardware,
}

impl LonganNano {
    pub fn init() -> Self {
        pwm::init_pins();
        init_clock();
        init_usart0();
        Self { port: i2c::init() }
    }
}

impl foc_pendulum::Board for LonganNano {
    fn receive(&mut self) -> Option<Result<u8, foc_pendulum::RxError>> {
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
                Some(Err(foc_pendulum::RxError))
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

    fn ticks(&self) -> u64 {
        ticks()
    }

    fn port(&mut self) -> &mut impl foc_pendulum::i2c::Port {
        &mut self.port
    }

    fn pwm_init(&mut self) -> bool {
        pwm::init()
    }

    fn arm(&mut self) -> bool {
        pwm::arm()
    }

    fn write_phases(&mut self, duty: [u32; 3]) {
        pwm::update(duty)
    }

    fn pwm_readback(&self) -> foc_pendulum::PwmReadback {
        pwm::readback()
    }

    fn disable(&mut self) {
        pwm::disable()
    }
}
