//! STM32F103C8T6 (LCKFB DiKuoXing 8 MHz HSE -> 72 MHz PLL / 48 MHz USB / 12 MHz ADC)
//! bare-metal clock ownership, MMIO helpers, TIM4 1 MHz monotonic clock, BKP reset, and IWDG.
use core::sync::atomic::{AtomicU32, Ordering};
use stm32_metapac::{Interrupt, interrupt};
use wheel_contract::runtime::marker_words;

pub const RCC_BASE: usize = 0x4002_1000;
pub const FLASH_BASE: usize = 0x4002_2000;
pub const TIM2_BASE: usize = 0x4000_0000;
pub const TIM3_BASE: usize = 0x4000_0400;
pub const TIM4_BASE: usize = 0x4000_0800;
pub const IWDG_BASE: usize = 0x4000_3000;
pub const USART2_BASE: usize = 0x4000_4400;
pub const USART3_BASE: usize = 0x4000_4800;
pub const USB_BASE: usize = 0x4000_5c00;
pub const USB_PMA_BASE: usize = 0x4000_6000;
pub const BKP_BASE: usize = 0x4000_6c00;
pub const PWR_BASE: usize = 0x4000_7000;
pub const GPIOA_BASE: usize = 0x4001_0800;
pub const GPIOB_BASE: usize = 0x4001_0c00;
pub const GPIOC_BASE: usize = 0x4001_1000;
pub const ADC1_BASE: usize = 0x4001_2400;

static TIMER_HIGH: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy, Debug)]
pub enum InitError {
    Clock,
    UsbTaken,
    UsbConfig,
}

#[inline(always)]
pub(crate) unsafe fn read(address: usize) -> u32 {
    unsafe { core::ptr::read_volatile(address as *const u32) }
}

#[inline(always)]
pub(crate) unsafe fn write(address: usize, value: u32) {
    unsafe { core::ptr::write_volatile(address as *mut u32, value) }
}

#[inline(always)]
pub(crate) unsafe fn modify(address: usize, clear: u32, set: u32) {
    unsafe { write(address, (read(address) & !clear) | set) }
}

fn wait_until(mut cond: impl FnMut() -> bool, limit: u32) -> Result<(), InitError> {
    for _ in 0..limit {
        if cond() {
            return Ok(());
        }
    }
    Err(InitError::Clock)
}

/// Idempotently configures 8 MHz HSE -> PLL x9 = 72 MHz SYSCLK, 36 MHz APB1, 72 MHz APB2,
/// 12 MHz ADC (DIV6), and 48 MHz USB (PLL / 1.5), with 2 Flash wait states + prefetch.
pub fn init_clock_72mhz() -> Result<(), InitError> {
    unsafe {
        // Return to HSI and stop PLL first so Boot -> APP_A transition re-locks cleanly
        modify(RCC_BASE, 0, 1); // HSION
        wait_until(|| read(RCC_BASE) & 2 != 0, 50_000)?;
        modify(RCC_BASE + 0x04, 3, 0); // SW = HSI
        wait_until(|| (read(RCC_BASE + 0x04) & 0x0c) == 0, 50_000)?;
        modify(RCC_BASE, 1 << 24, 0); // PLLON = 0
        wait_until(|| (read(RCC_BASE) & (1 << 25)) == 0, 50_000)?;

        // Enable external 8 MHz HSE crystal (no bypass)
        modify(RCC_BASE, 1 << 18, 1 << 16); // clear HSEBYP, set HSEON
        wait_until(|| read(RCC_BASE) & (1 << 17) != 0, 250_000)?;

        // FLASH_ACR: PRFTBE (bit 4) | LATENCY_2WS (2)
        write(FLASH_BASE, 0x12);

        // HPRE=DIV1, PPRE1=DIV2 (4<<8), PPRE2=DIV1, ADCPRE=DIV6 (2<<14),
        // PLLSRC=HSE (1<<16), PLLXTPRE=DIV1, PLLMUL=x9 (7<<18), USBPRE=DIV1_5 (0<<22)
        write(
            RCC_BASE + 0x04,
            (4 << 8) | (2 << 14) | (1 << 16) | (7 << 18),
        );

        modify(RCC_BASE, 0, 1 << 24); // PLLON
        wait_until(|| read(RCC_BASE) & (1 << 25) != 0, 250_000)?;

        modify(RCC_BASE + 0x04, 3, 2); // SW = PLL
        wait_until(|| (read(RCC_BASE + 0x04) & 0x0c) == 0x08, 250_000)?;
    }
    Ok(())
}

/// Start TIM4 as a free-running 1 MHz (1 us) counter extended to 64 bits.
pub(crate) unsafe fn init_tim4_clock(nvic: &mut cortex_m::peripheral::NVIC) {
    TIMER_HIGH.store(0, Ordering::Relaxed);
    unsafe {
        modify(RCC_BASE + 0x1c, 0, 1 << 2); // TIM4EN
        modify(RCC_BASE + 0x10, 0, 1 << 2); // TIM4RST
        modify(RCC_BASE + 0x10, 1 << 2, 0);
        write(TIM4_BASE, 0);
        write(TIM4_BASE + 0x28, 71); // 72 MHz / 72 = 1 MHz
        write(TIM4_BASE + 0x2c, 0xffff);
        write(TIM4_BASE + 0x14, 1); // UG
        write(TIM4_BASE + 0x10, 0); // clear UIF
        write(TIM4_BASE + 0x0c, 1); // UIE
        write(TIM4_BASE, 1); // CEN
        nvic.set_priority(Interrupt::TIM4, 0x40);
        cortex_m::peripheral::NVIC::unmask(Interrupt::TIM4);
    }
}

#[interrupt]
unsafe fn TIM4() {
    unsafe {
        let sr = read(TIM4_BASE + 0x10);
        if sr & 1 != 0 {
            TIMER_HIGH.fetch_add(1, Ordering::Relaxed);
            write(TIM4_BASE + 0x10, !1);
        }
    }
}

pub fn timer_now() -> u64 {
    cortex_m::interrupt::free(|_| unsafe {
        let mut high = TIMER_HIGH.load(Ordering::Relaxed);
        let mut cnt = read(TIM4_BASE + 0x24) & 0xffff;
        if read(TIM4_BASE + 0x10) & 1 != 0 {
            high = high.wrapping_add(1);
            cnt = read(TIM4_BASE + 0x24) & 0xffff;
        }
        ((high as u64) << 16) | (cnt as u64)
    })
}

/// ~2.0s independent watchdog (LSI ~40 kHz / 64 = 625 Hz, reload = 1250).
pub(crate) unsafe fn init_watchdog() {
    unsafe {
        write(IWDG_BASE, 0x5555);
        write(IWDG_BASE + 0x04, 4);
        write(IWDG_BASE + 0x08, 1250);
        write(IWDG_BASE, 0xaaaa);
        write(IWDG_BASE, 0xcccc);
    }
}

#[inline(always)]
pub fn feed_watchdog() {
    unsafe { write(IWDG_BASE, 0xaaaa) }
}

pub(crate) fn enable_backup_access() -> bool {
    unsafe {
        modify(RCC_BASE + 0x1c, 0, (1 << 27) | (1 << 28)); // BKPEN | PWREN
        modify(PWR_BASE, 0, 1 << 8); // DBP
    }
    (0..1024).any(|_| unsafe { read(PWR_BASE) & (1 << 8) != 0 })
}

pub fn reset_to_boot() -> ! {
    cortex_m::interrupt::disable();
    if enable_backup_access() {
        let words = marker_words();
        unsafe { write(BKP_BASE + 0x04, 0) };
        for (i, &w) in words.iter().enumerate().skip(1) {
            unsafe { write(BKP_BASE + 0x04 + 4 * i, u32::from(w)) };
        }
        cortex_m::asm::dsb();
        unsafe { write(BKP_BASE + 0x04, u32::from(words[0])) };
        cortex_m::asm::dsb();
    }
    cortex_m::peripheral::SCB::sys_reset()
}

pub fn device_uid() -> [u8; 12] {
    let mut out = [0u8; 12];
    for (i, chunk) in out.chunks_exact_mut(4).enumerate() {
        let word = unsafe { read(0x1fff_f7e8 + 4 * i) };
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    out
}

pub fn flash_layout_supported() -> bool {
    let kb = unsafe { core::ptr::read_volatile(0x1fff_f7e0 as *const u16) };
    let obr = unsafe { read(FLASH_BASE + 0x1c) };
    kb >= 64 && (obr & 2) == 0
}
