//! APP_A runtime hardware owner: TIM2 (PA0) & TIM3 (PA6) 1 MHz hardware PWM input capture,
//! ADC1 (PB0 + VREFINT) on-demand 12V sampler, PC13 activity LED, and Type-C USB CDC-ACM.
use crate::{
    board::{
        GPIOA_BASE, GPIOC_BASE, InitError, RCC_BASE, TIM2_BASE, TIM3_BASE, device_uid,
        feed_watchdog, init_clock_72mhz, init_tim4_clock, init_watchdog, modify, read,
        reset_to_boot, timer_now, write,
    },
    entropy,
    power_adc::PowerAdc,
    ultrasonic,
    usb_cdc::{self, UsbCdc},
};
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering},
};
use stm32_metapac::{Interrupt, interrupt};
use wheel_contract::{
    power::{PowerRaw, PowerStartError},
    ultrasonic::UltrasonicSide,
    wheel::PulseEvent,
};

const RING_CAP: usize = 64;

struct PulseRing {
    buf: UnsafeCell<[PulseEvent; RING_CAP]>,
    head: AtomicUsize,
    tail: AtomicUsize,
    overrun: AtomicBool,
}

unsafe impl Sync for PulseRing {}

impl PulseRing {
    const fn new() -> Self {
        Self {
            buf: UnsafeCell::new(
                [PulseEvent {
                    rising_tick_us: 0,
                    high_width_us: 0,
                }; RING_CAP],
            ),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            overrun: AtomicBool::new(false),
        }
    }

    unsafe fn push_isr(&self, ev: PulseEvent) {
        let head = self.head.load(Ordering::Relaxed);
        let next = (head + 1) % RING_CAP;
        if next == self.tail.load(Ordering::Acquire) {
            self.overrun.store(true, Ordering::Release);
            return;
        }
        unsafe { (*self.buf.get())[head] = ev };
        self.head.store(next, Ordering::Release);
    }

    fn pop(&self) -> Option<PulseEvent> {
        let tail = self.tail.load(Ordering::Relaxed);
        if tail == self.head.load(Ordering::Acquire) {
            return None;
        }
        let ev = unsafe { (*self.buf.get())[tail] };
        self.tail.store((tail + 1) % RING_CAP, Ordering::Release);
        Some(ev)
    }

    fn take_overrun(&self) -> bool {
        self.overrun.swap(false, Ordering::AcqRel)
    }
}

struct IsrCaptureState {
    have_rising: bool,
    rising_ccr1: u16,
    rising_us: u64,
}

struct ChannelIsr {
    state: UnsafeCell<IsrCaptureState>,
    ring: PulseRing,
    overcaptures: AtomicU32,
}

unsafe impl Sync for ChannelIsr {}

impl ChannelIsr {
    const fn new() -> Self {
        Self {
            state: UnsafeCell::new(IsrCaptureState {
                have_rising: false,
                rising_ccr1: 0,
                rising_us: 0,
            }),
            ring: PulseRing::new(),
            overcaptures: AtomicU32::new(0),
        }
    }
}

static LEFT_ISR: ChannelIsr = ChannelIsr::new();
static RIGHT_ISR: ChannelIsr = ChannelIsr::new();

pub struct Board {
    pub cdc: UsbCdc,
    power: PowerAdc,
    boot_nonce: Option<[u8; 16]>,
    seen_left_overcaptures: u32,
    seen_right_overcaptures: u32,
}

impl Board {
    pub fn init() -> Result<Self, InitError> {
        let mut core = cortex_m::Peripherals::take().ok_or(InitError::Clock)?;
        init_clock_72mhz()?;
        unsafe {
            init_tim4_clock(&mut core.NVIC);
            init_watchdog();
            init_pc13_led();
        }
        let boot_nonce = entropy::generate();
        let power = PowerAdc::new();
        let cdc = usb_cdc::init()?;
        unsafe {
            init_wheel_timers(&mut core.NVIC);
            ultrasonic::init();
        }
        Ok(Self {
            cdc,
            power,
            boot_nonce,
            seen_left_overcaptures: 0,
            seen_right_overcaptures: 0,
        })
    }

    pub fn now_us(&self) -> u64 {
        timer_now()
    }

    pub fn boot_nonce(&self) -> Option<[u8; 16]> {
        self.boot_nonce
    }

    pub fn device_uid(&self) -> [u8; 12] {
        device_uid()
    }

    pub fn feed_watchdog(&mut self) {
        feed_watchdog();
    }

    pub fn set_led_active(&mut self, active: bool) {
        // LCKFB DiKuoXing onboard PC13 LED is active-low (BRR = bit 29, BSRR = bit 13)
        let mask = if active { 1 << 29 } else { 1 << 13 };
        unsafe { write(GPIOC_BASE + 0x10, mask) };
    }

    pub fn pop_left_pulse(&mut self) -> Option<PulseEvent> {
        LEFT_ISR.ring.pop()
    }

    pub fn pop_right_pulse(&mut self) -> Option<PulseEvent> {
        RIGHT_ISR.ring.pop()
    }

    pub fn take_left_discontinuity(&mut self) -> bool {
        let total = LEFT_ISR.overcaptures.load(Ordering::Acquire);
        let changed = total != self.seen_left_overcaptures;
        self.seen_left_overcaptures = total;
        changed || LEFT_ISR.ring.take_overrun()
    }

    pub fn take_right_discontinuity(&mut self) -> bool {
        let total = RIGHT_ISR.overcaptures.load(Ordering::Acquire);
        let changed = total != self.seen_right_overcaptures;
        self.seen_right_overcaptures = total;
        changed || RIGHT_ISR.ring.take_overrun()
    }

    pub fn start_power_sample(&mut self, now_us: u64) -> Result<(), PowerStartError> {
        self.power.start(now_us)
    }

    pub fn poll_power_sample(&mut self, now_us: u64) -> Option<PowerRaw> {
        self.power.poll(now_us)
    }

    pub fn read_ultrasonic_byte(&mut self, side: UltrasonicSide) -> Option<Result<u8, ()>> {
        unsafe { ultrasonic::read_byte(side) }
    }

    pub fn send_ultrasonic_trigger(&mut self, side: UltrasonicSide) {
        unsafe { ultrasonic::send_trigger(side) }
    }

    pub fn reset_to_boot(&mut self) -> ! {
        reset_to_boot()
    }
}

unsafe fn init_pc13_led() {
    unsafe {
        modify(RCC_BASE + 0x18, 0, 1 << 4); // IOPCEN
        write(GPIOC_BASE + 0x10, 1 << 13); // PC13 high (LED off)
        modify(GPIOC_BASE + 0x04, 0x0f << 20, 0x02 << 20); // push-pull 2 MHz
    }
}

unsafe fn init_single_wheel_timer(base: usize) {
    unsafe {
        write(base, 0);
        write(base + 0x28, 71); // 72 MHz / 72 = 1 MHz (1 us/tick)
        write(base + 0x2c, 0xffff);
        // CCMR1: CC1S=01 (TI1), IC1F=0011 (N=8); CC2S=10 (TI1), IC2F=0011
        write(base + 0x18, 0x3231);
        // CCER: CC1E=1 rising; CC2E=1 falling (CC2P=1)
        write(base + 0x20, 0x0031);
        write(base + 0x14, 1); // UG
        write(base + 0x10, 0);
        write(base + 0x0c, 0x0006); // CC1IE | CC2IE
        write(base, 1); // CEN
    }
}

unsafe fn init_wheel_timers(nvic: &mut cortex_m::peripheral::NVIC) {
    unsafe {
        modify(RCC_BASE + 0x18, 0, (1 << 0) | (1 << 2)); // AFIOEN | IOPAEN
        modify(0x4001_0004, (3 << 8) | (3 << 10), 0); // TIM2_REMAP=00, TIM3_REMAP=00
        modify(GPIOA_BASE, 0x0f | (0x0f << 24), 0x04 | (0x04 << 24)); // PA0, PA6 floating input

        modify(RCC_BASE + 0x1c, 0, 3); // TIM2EN | TIM3EN
        modify(RCC_BASE + 0x10, 0, 3); // TIM2RST | TIM3RST
        modify(RCC_BASE + 0x10, 3, 0);

        init_single_wheel_timer(TIM2_BASE);
        init_single_wheel_timer(TIM3_BASE);

        nvic.set_priority(Interrupt::TIM2, 0x20);
        nvic.set_priority(Interrupt::TIM3, 0x20);
        cortex_m::peripheral::NVIC::unmask(Interrupt::TIM2);
        cortex_m::peripheral::NVIC::unmask(Interrupt::TIM3);
    }
}

#[inline(always)]
unsafe fn handle_wheel_timer_irq(base: usize, ch: &ChannelIsr) {
    unsafe {
        let sr = read(base + 0x10);
        let cnt = (read(base + 0x24) & 0xffff) as u16;
        let now = timer_now();
        let st = &mut *ch.state.get();

        if sr & ((1 << 9) | (1 << 10)) != 0 {
            let _ = read(base + 0x34);
            let _ = read(base + 0x38);
            write(base + 0x10, !((1 << 9) | (1 << 10) | (1 << 1) | (1 << 2)));
            st.have_rising = false;
            ch.overcaptures.fetch_add(1, Ordering::Release);
            return;
        }

        if sr & (1 << 1) != 0 {
            let ccr1 = (read(base + 0x34) & 0xffff) as u16;
            let age_us = u64::from(cnt.wrapping_sub(ccr1));
            st.rising_ccr1 = ccr1;
            st.rising_us = now.saturating_sub(age_us);
            st.have_rising = true;
        }

        if sr & (1 << 2) != 0 {
            let ccr2 = (read(base + 0x38) & 0xffff) as u16;
            if st.have_rising {
                st.have_rising = false;
                if now.saturating_sub(st.rising_us) < 10_000 {
                    let width_us = u32::from(ccr2.wrapping_sub(st.rising_ccr1));
                    ch.ring.push_isr(PulseEvent {
                        rising_tick_us: st.rising_us,
                        high_width_us: width_us,
                    });
                }
            }
        }
    }
}

#[interrupt]
unsafe fn TIM2() {
    unsafe { handle_wheel_timer_irq(TIM2_BASE, &LEFT_ISR) }
}

#[interrupt]
unsafe fn TIM3() {
    unsafe { handle_wheel_timer_irq(TIM3_BASE, &RIGHT_ISR) }
}
