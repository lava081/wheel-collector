#![no_std]
#![forbid(unsafe_code)]
#![no_main]

#[cortex_m_rt::entry]
fn main() -> ! {
    match wheel_platform::boot::Board::init() {
        Ok(mut board) => wheel_boot::run(&mut board),
        Err(_) => wheel_platform::boot::init_failed(),
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}
