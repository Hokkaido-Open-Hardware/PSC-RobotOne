#![no_std]
#![no_main]

mod board;

use core::arch::global_asm;
use core::panic::PanicInfo;

global_asm!(include_str!("start.S"));

#[unsafe(no_mangle)]
extern "C" fn main() -> ! {
    board::init_clock();
    board::init_red_led();
    board::init_timer2();

    let mut on = true;
    board::set_red_led(on);
    board::start_timer2();
    loop {
        board::wait_for_update();
        on = !on;
        board::set_red_led(on);
    }
}

#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}
