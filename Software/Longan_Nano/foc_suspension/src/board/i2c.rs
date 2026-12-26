//! Longan Nano の I2C1 (PB10/11)。リマップなし。
use super::{APB1EN, APB2EN, RCU};
use core::ptr::{read_volatile, write_volatile};
use foc_suspension::i2c::{ACK, ENABLE, Fault, Port, Reg, Speed};

const GPIOB: usize = 0x4001_0c00;
const ISTAT: *const u32 = (GPIOB + 8) as *const u32;
const BOP: *mut u32 = (GPIOB + 0x10) as *mut u32;
const APB1RST: *mut u32 = (RCU + 0x10) as *mut u32;

pub struct Hardware {
    speed: Speed,
    last_fault: Option<Fault>,
}

const I2C1: usize = 0x4000_5800;
const I2C1_BIT: u32 = 1 << 22;
const PIN: u32 = 10;

pub fn init() -> Hardware {
    unsafe {
        write_volatile(APB2EN, read_volatile(APB2EN) | 1 | (1 << 3));
        write_volatile(APB1EN, read_volatile(APB1EN) | I2C1_BIT);
    }
    let mut bus = Hardware {
        speed: Speed::Fast,
        last_fault: None,
    };
    bus.configure(Speed::Fast);
    bus
}

impl Hardware {
    fn gpio_field(&self) -> (*mut u32, u32) {
        ((GPIOB + 4) as *mut u32, (PIN - 8) * 4)
    }

    fn mode(&self, pair: u32) {
        let (ctl, shift) = self.gpio_field();
        unsafe {
            let other = read_volatile(ctl) & !(0xff << shift);
            write_volatile(ctl, other | (pair << shift));
        }
    }
}

impl Port for Hardware {
    fn last_fault(&mut self) -> &mut Option<Fault> {
        &mut self.last_fault
    }

    fn gpio_config(&self) -> u8 {
        let (ctl, shift) = self.gpio_field();
        (unsafe { read_volatile(ctl) } >> shift) as u8
    }

    fn speed(&self) -> Speed {
        self.speed
    }

    fn configure(&mut self, speed: Speed) {
        self.speed = speed;
        // APB1 = 54 MHz。標準は 1:1、Fast は Low:High = 2:1。
        let (ckcfg, rise) = match speed {
            Speed::Standard => (270, 55),
            Speed::Fast => ((1 << 15) | 45, 17),
        };
        unsafe {
            write_volatile(APB1RST, read_volatile(APB1RST) | I2C1_BIT);
            write_volatile(APB1RST, read_volatile(APB1RST) & !I2C1_BIT);
            write_volatile(BOP, 3 << PIN);
            self.mode(0xff); // AF オープンドレイン、50 MHz
        }
        self.write(Reg::Ctl1, 54);
        self.write(Reg::Saddr0, 0); // 7 bit
        self.write(Reg::Ckcfg, ckcfg);
        self.write(Reg::Rt, rise);
        self.write(Reg::Ctl0, ENABLE | ACK);
    }

    fn read(&mut self, reg: Reg) -> u32 {
        unsafe { read_volatile((I2C1 + reg as usize) as *const u32) }
    }

    fn write(&mut self, reg: Reg, value: u32) {
        unsafe { write_volatile((I2C1 + reg as usize) as *mut u32, value) }
    }

    fn lines(&self) -> (bool, bool) {
        let bits = unsafe { read_volatile(ISTAT) } >> PIN;
        (bits & 1 != 0, bits & 2 != 0)
    }

    fn drive(&mut self, scl: bool, sda: bool) {
        let high = u32::from(scl) | (u32::from(sda) << 1);
        unsafe { write_volatile(BOP, (high | ((3 ^ high) << 16)) << PIN) }
        self.mode(0x77); // GPIO オープンドレイン
    }
}
