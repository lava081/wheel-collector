//! Shared synchronous USB CDC-ACM transport on Type-C (PA11 USBDM / PA12 USBDP) with unified
//! mass-production descriptors so one static udev rule enumerates every F103 board.
use crate::board::{
    GPIOA_BASE, InitError, RCC_BASE, USB_BASE, USB_PMA_BASE, feed_watchdog, modify, read,
    timer_now, write,
};
use core::{
    mem::MaybeUninit,
    sync::atomic::{AtomicBool, Ordering},
};
use stm32_usbd::{MemoryAccess, UsbBus, UsbPeripheral};
use usb_device::{
    bus::UsbBusAllocator,
    device::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid},
    prelude::UsbError as DevUsbError,
};
use usbd_serial::{CdcAcmClass, USB_CLASS_CDC};
use wheel_contract::{USB_MANUFACTURER, USB_PID, USB_PRODUCT, USB_SERIAL_FIXED, USB_VID};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UsbError;

pub struct F103Usb;
unsafe impl Sync for F103Usb {}

unsafe impl UsbPeripheral for F103Usb {
    const REGISTERS: *const () = USB_BASE as *const ();
    const DP_PULL_UP_FEATURE: bool = false;
    const EP_MEMORY: *const () = USB_PMA_BASE as *const ();
    const EP_MEMORY_SIZE: usize = 512;
    const EP_MEMORY_ACCESS: MemoryAccess = MemoryAccess::Word16x1;

    fn enable() {
        cortex_m::interrupt::free(|_| unsafe {
            modify(RCC_BASE + 0x1c, 0, 1 << 23); // USBEN
            modify(RCC_BASE + 0x10, 0, 1 << 23); // USBRST
            modify(RCC_BASE + 0x10, 1 << 23, 0);
        });
    }

    fn startup_delay() {
        cortex_m::asm::delay(100);
    }
}

static TAKEN: AtomicBool = AtomicBool::new(false);
static mut BUS_ALLOC: MaybeUninit<UsbBusAllocator<UsbBus<F103Usb>>> = MaybeUninit::uninit();

pub struct UsbCdc {
    dev: UsbDevice<'static, UsbBus<F103Usb>>,
    cdc: CdcAcmClass<'static, UsbBus<F103Usb>>,
    rx_buf: [u8; 64],
    rx_pos: usize,
    rx_len: usize,
    was_connected: bool,
    disconnected_edge: bool,
}

/// Pulls PA12 (USB D+) low for 20 ms to force clean host re-enumeration across soft resets
/// and Boot <-> APP_A transitions, then constructs the synchronous CDC-ACM device.
pub fn init() -> Result<UsbCdc, InitError> {
    if TAKEN.swap(true, Ordering::AcqRel) {
        return Err(InitError::UsbTaken);
    }
    unsafe {
        modify(RCC_BASE + 0x18, 0, 1 << 2); // IOPAEN
        write(GPIOA_BASE + 0x14, 1 << 12); // BRR PA12 low
        modify(GPIOA_BASE + 0x04, 0x0f << 16, 0x02 << 16); // PA12 push-pull 2 MHz
        let start = timer_now();
        while timer_now().wrapping_sub(start) < 20_000 {
            feed_watchdog();
        }
        // Restore PA11 & PA12 to floating input before handing off to USB FS transceiver
        modify(GPIOA_BASE + 0x04, 0xff << 12, 0x44 << 12);
    }

    let alloc = unsafe {
        let ptr = core::ptr::addr_of_mut!(BUS_ALLOC);
        (*ptr).write(UsbBus::new(F103Usb))
    };

    let cdc = CdcAcmClass::new(alloc, 64);
    let strings = [StringDescriptors::default()
        .manufacturer(USB_MANUFACTURER)
        .product(USB_PRODUCT)
        .serial_number(USB_SERIAL_FIXED)];
    let dev = UsbDeviceBuilder::new(alloc, UsbVidPid(USB_VID, USB_PID))
        .device_class(USB_CLASS_CDC)
        .strings(&strings)
        .map_err(|_| InitError::UsbConfig)?
        .max_packet_size_0(64)
        .map_err(|_| InitError::UsbConfig)?
        .build();

    Ok(UsbCdc {
        dev,
        cdc,
        rx_buf: [0; 64],
        rx_pos: 0,
        rx_len: 0,
        was_connected: false,
        disconnected_edge: false,
    })
}

impl UsbCdc {
    #[inline]
    pub fn poll(&mut self) {
        let _ = self.dev.poll(&mut [&mut self.cdc]);
        let active = self.is_connected();
        if self.was_connected && !active {
            self.was_connected = false;
            self.rx_pos = 0;
            self.rx_len = 0;
            self.disconnected_edge = true;
        } else if active {
            self.was_connected = true;
        }
    }

    #[inline]
    pub fn is_configured(&self) -> bool {
        self.dev.state() == UsbDeviceState::Configured
    }

    #[inline]
    pub fn is_connected(&self) -> bool {
        self.is_configured() && self.cdc.dtr()
    }

    pub fn take_disconnect_event(&mut self) -> bool {
        core::mem::take(&mut self.disconnected_edge)
    }

    /// Nonblocking poll of RX endpoint into internal 64-byte slice.
    pub fn read_byte(&mut self) -> Option<Result<u8, UsbError>> {
        self.poll();
        if self.rx_pos < self.rx_len {
            let b = self.rx_buf[self.rx_pos];
            self.rx_pos += 1;
            return Some(Ok(b));
        }
        if !self.is_configured() {
            return None;
        }
        match self.cdc.read_packet(&mut self.rx_buf) {
            Ok(n) if n > 0 => {
                self.rx_pos = 1;
                self.rx_len = n;
                Some(Ok(self.rx_buf[0]))
            }
            Ok(_) | Err(DevUsbError::WouldBlock) => None,
            Err(_) => Some(Err(UsbError)),
        }
    }

    /// Nonblocking attempt to submit one <= 64-byte packet (or 0-byte ZLP) to USB PMA.
    pub fn try_write_packet(&mut self, packet: &[u8]) -> Result<bool, UsbError> {
        self.poll();
        if !self.is_configured() {
            return Err(UsbError);
        }
        match self.cdc.write_packet(packet) {
            Ok(_) => Ok(true),
            Err(DevUsbError::WouldBlock) => Ok(false),
            Err(_) => Err(UsbError),
        }
    }

    /// True once all Bulk IN endpoint PMA buffers have been ACKed by the USB host (STAT_TX != VALID).
    pub fn all_in_flushed(&self) -> bool {
        for idx in 1..4 {
            let r = unsafe { read(USB_BASE + 4 * idx) };
            // EP_TYPE bits 10:9 == 00 (BULK) and STAT_TX bits 5:4 == 11 (VALID)
            if (r & (3 << 9)) == 0 && (r & 0x30) == 0x30 {
                return false;
            }
        }
        true
    }

    /// Abort any unconsumed Bulk IN packet left in PMA after timeout.
    pub fn abort_in(&mut self) {
        for idx in 1..4 {
            let addr = USB_BASE + 4 * idx;
            let r = unsafe { read(addr) };
            if (r & (3 << 9)) == 0 && (r & 0x30) == 0x30 {
                unsafe { write(addr, (r & 0x070f) | 0x8080 | ((r & 0x30) ^ 0x20)) };
            }
        }
    }
}
