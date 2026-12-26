#![no_std]
#![no_main]

mod board;

use core::arch::global_asm;
use core::panic::PanicInfo;
use foc_suspension::Shell;

global_asm!(include_str!("start.S"));

#[unsafe(no_mangle)]
extern "C" fn main() -> ! {
    let mut board = board::LonganNano::init();
    let mut shell = Shell::new();
    loop {
        shell.poll(&mut board);
    }
}

#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    board::pwm::disable();
    loop {
        core::hint::spin_loop();
    }
}
