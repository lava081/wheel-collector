//! STM32F103C8T6 Bootloader platform: 1 KiB page erase, 16-bit halfword Flash programming,
//! BKP DR1..DR8 boot-entry marker, USB CDC transport, and clean HSI/VTOR jump to APP_A.
use crate::{
    board::{
        BKP_BASE, FLASH_BASE, InitError, RCC_BASE, USB_BASE, enable_backup_access, feed_watchdog,
        flash_layout_supported, init_clock_72mhz, init_tim4_clock, init_watchdog, modify, read,
        timer_now, write,
    },
    usb_cdc::{self, UsbCdc},
};
use wheel_contract::{
    ENV_BYTES, ENV_ORIGIN, Flash, Hardware, SECTOR_BYTES, Slot, runtime::marker_valid,
};

const FLASH_ERR_MASK: u32 = (1 << 2) | (1 << 4); // PGERR | WRPRTERR

pub struct Board {
    cdc: UsbCdc,
    requested: bool,
    layout: bool,
}

impl Board {
    pub fn init() -> Result<Self, InitError> {
        let requested = consume_request();
        let mut core = cortex_m::Peripherals::take().ok_or(InitError::Clock)?;
        init_clock_72mhz()?;
        unsafe {
            init_tim4_clock(&mut core.NVIC);
            init_watchdog();
        }
        let cdc = usb_cdc::init()?;
        let layout = flash_layout_supported();
        Ok(Self {
            cdc,
            requested,
            layout,
        })
    }
}

fn readable(address: u32, length: usize) -> bool {
    let start = Slot::A.origin();
    let end = ENV_ORIGIN + ENV_BYTES;
    (start..=end).contains(&address) && length <= (end - address) as usize
}

impl Flash for Board {
    fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()> {
        if !readable(address, out.len()) || address & 3 != 0 {
            return Err(());
        }
        for (i, chunk) in out.chunks_mut(4).enumerate() {
            let word = unsafe { read((address as usize) + i * 4) };
            chunk.copy_from_slice(&word.to_le_bytes()[..chunk.len()]);
        }
        feed_watchdog();
        Ok(())
    }

    fn erase_page(&mut self, address: u32) -> Result<(), ()> {
        if !self.layout
            || !readable(address, SECTOR_BYTES as usize)
            || address & (SECTOR_BYTES - 1) != 0
        {
            return Err(());
        }
        cortex_m::interrupt::free(|_| unsafe { flash_operation(address, core::ptr::null(), true) })
    }

    fn program_chunk(&mut self, address: u32, data: &[u8; 32]) -> Result<(), ()> {
        if !self.layout || !readable(address, 32) || address & 3 != 0 {
            return Err(());
        }
        let mut halfwords = [0u16; 16];
        for (hw, pair) in halfwords.iter_mut().zip(data.chunks_exact(2)) {
            *hw = u16::from_le_bytes([pair[0], pair[1]]);
        }
        cortex_m::interrupt::free(|_| unsafe {
            flash_operation(address, halfwords.as_ptr(), false)
        })
    }
}

impl Hardware for Board {
    fn now_ms(&mut self) -> u32 {
        (timer_now() / 1000) as u32
    }

    fn transport_poll(&mut self) {
        self.cdc.poll();
    }

    fn transport_read(&mut self) -> Option<Result<u8, ()>> {
        self.cdc.read_byte().map(|r| r.map_err(|_| ()))
    }

    fn transport_write_blocking(&mut self, bytes: &[u8]) -> bool {
        let start = timer_now();
        let mut cursor = 0usize;
        let mut need_zlp = false;
        while cursor < bytes.len() || need_zlp {
            feed_watchdog();
            self.cdc.poll();
            if timer_now().wrapping_sub(start) >= 150_000 {
                self.cdc.abort_in();
                return false;
            }
            let pkt: &[u8] = if cursor < bytes.len() {
                let end = (cursor + 64).min(bytes.len());
                &bytes[cursor..end]
            } else {
                &[]
            };
            match self.cdc.try_write_packet(pkt) {
                Ok(true) => {
                    if cursor < bytes.len() {
                        let written = pkt.len();
                        cursor += written;
                        if cursor == bytes.len() && written == 64 {
                            need_zlp = true;
                        }
                    } else {
                        need_zlp = false;
                    }
                }
                Ok(false) => {}
                Err(_) => return false,
            }
        }
        while !self.cdc.all_in_flushed() {
            feed_watchdog();
            self.cdc.poll();
            if timer_now().wrapping_sub(start) >= 150_000 {
                self.cdc.abort_in();
                return false;
            }
        }
        true
    }

    fn watchdog_feed(&mut self) {
        feed_watchdog();
    }

    fn layout_supported(&self) -> bool {
        self.layout
    }

    fn session(&mut self) -> Option<u32> {
        let nonce = crate::entropy::generate()?;
        Some(u32::from_le_bytes([nonce[0], nonce[1], nonce[2], nonce[3]]))
    }

    fn boot_requested(&mut self) -> bool {
        core::mem::take(&mut self.requested)
    }

    fn jump(&mut self, slot: Slot) -> ! {
        unsafe { jump_to_app(slot.origin()) }
    }
}

unsafe fn flash_operation(address: u32, halfwords: *const u16, erase: bool) -> Result<(), ()> {
    unsafe {
        let sr = FLASH_BASE + 0x0c;
        let cr = FLASH_BASE + 0x10;
        let ar = FLASH_BASE + 0x14;
        if read(sr) & 1 != 0 {
            return Err(());
        }
        if read(cr) & (1 << 7) != 0 {
            write(FLASH_BASE + 0x04, 0x4567_0123);
            write(FLASH_BASE + 0x04, 0xcdef_89ab);
        }
        if read(cr) & (1 << 7) != 0 {
            return Err(());
        }
        write(sr, FLASH_ERR_MASK | (1 << 5));

        if erase {
            write(cr, 1 << 1); // PER
            write(ar, address);
            write(cr, (1 << 1) | (1 << 6)); // PER | STRT
            core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
            let mut spins = 0u32;
            while read(sr) & 1 != 0 {
                feed_watchdog();
                spins = spins.wrapping_add(1);
                if spins > 20_000_000 {
                    break;
                }
            }
        } else {
            for i in 0..16 {
                write(cr, 1); // PG
                let hw = core::ptr::read(halfwords.add(i));
                core::ptr::write_volatile((address as usize + 2 * i) as *mut u16, hw);
                core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
                let mut spins = 0u32;
                while read(sr) & 1 != 0 {
                    feed_watchdog();
                    spins = spins.wrapping_add(1);
                    if spins > 5_000_000 {
                        break;
                    }
                }
                if read(sr) & FLASH_ERR_MASK != 0 || read(sr) & 1 != 0 {
                    break;
                }
            }
        }

        let ok = (read(sr) & (FLASH_ERR_MASK | 1)) == 0;
        write(sr, FLASH_ERR_MASK | (1 << 5));
        write(cr, 1 << 7); // LOCK
        core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
        if ok { Ok(()) } else { Err(()) }
    }
}

fn consume_request() -> bool {
    let csr = unsafe { read(RCC_BASE + 0x24) };
    let mut accepted = false;
    if enable_backup_access() {
        let mut words = [0u16; 8];
        for (i, w) in words.iter_mut().enumerate() {
            *w = (unsafe { read(BKP_BASE + 0x04 + 4 * i) } & 0xffff) as u16;
        }
        let sw_reset = (csr & (1 << 28)) != 0;
        let por_reset = (csr & (1 << 27)) != 0;
        accepted = marker_valid(&words, sw_reset, por_reset);
        for i in 0..8 {
            unsafe { write(BKP_BASE + 0x04 + 4 * i, 0) };
        }
        cortex_m::asm::dsb();
    }
    unsafe { modify(RCC_BASE + 0x24, 0, 1 << 24) }; // RMVF
    accepted
}

unsafe fn jump_to_app(origin: u32) -> ! {
    cortex_m::interrupt::disable();
    unsafe {
        write(USB_BASE + 0x40, 3); // USB_CNTR = FRES | PDWN
        write(USB_BASE + 0x44, 0); // USB_ISTR = 0
        modify(RCC_BASE + 0x10, 0, (1 << 23) | (1 << 2)); // USBRST | TIM4RST
        modify(RCC_BASE + 0x10, (1 << 23) | (1 << 2), 0);

        modify(RCC_BASE, 0, 1); // HSION
        while read(RCC_BASE) & 2 == 0 {}
        modify(RCC_BASE + 0x04, 3, 0); // SW = HSI
        while (read(RCC_BASE + 0x04) & 0x0c) != 0 {}
        modify(RCC_BASE, 1 << 24, 0); // PLLON = 0
        while (read(RCC_BASE) & (1 << 25)) != 0 {}

        write(0xe000_e010, 0);
        write(0xe000_e014, 0);
        write(0xe000_e018, 0);
        for i in 0..8 {
            write(0xe000_e180 + 4 * i, u32::MAX);
            write(0xe000_e280 + 4 * i, u32::MAX);
        }
        write(0xe000_ed04, (1 << 25) | (1 << 27));
        write(0xe000_ed08, origin); // SCB->VTOR

        let sp = read(origin as usize);
        let pc = read(origin as usize + 4);
        core::arch::asm!(
            "dsb",
            "isb",
            "msr msp, r0",
            "movs r2, #0",
            "msr control, r2",
            "msr basepri, r2",
            "msr faultmask, r2",
            "dsb",
            "isb",
            "cpsie i",
            "bx r1",
            in("r0") sp,
            in("r1") pc,
            options(noreturn)
        );
    }
}

pub fn init_failed() -> ! {
    struct ReadOnly;
    impl Flash for ReadOnly {
        fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()> {
            if !readable(address, out.len()) || address & 3 != 0 {
                return Err(());
            }
            for (i, chunk) in out.chunks_mut(4).enumerate() {
                let w = unsafe { read((address as usize) + 4 * i) }.to_le_bytes();
                chunk.copy_from_slice(&w[..chunk.len()]);
            }
            feed_watchdog();
            Ok(())
        }
        fn erase_page(&mut self, _: u32) -> Result<(), ()> {
            Err(())
        }
        fn program_chunk(&mut self, _: u32, _: &[u8; 32]) -> Result<(), ()> {
            Err(())
        }
    }
    if flash_layout_supported() && wheel_contract::image_valid(&mut ReadOnly, Slot::A) {
        unsafe { jump_to_app(Slot::A.origin()) }
    }
    loop {
        feed_watchdog();
        cortex_m::asm::wfi();
    }
}
