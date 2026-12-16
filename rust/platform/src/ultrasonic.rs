//! Bare-metal STM32F103 USART2 (PA2/PA3, rear-left) & USART3 (PB10/PB11, rear-right)
//! 9600-8-N-1 polled UART driver for dual SR04T-A1 ultrasonic sensors.
use crate::board::{GPIOA_BASE, GPIOB_BASE, RCC_BASE, USART2_BASE, USART3_BASE, modify, read, write};
use wheel_contract::ultrasonic::UltrasonicSide;

/// APB1 = 36 MHz, 9600 bps -> USARTDIV = 36_000_000 / (16 * 9600) = 234.375 -> BRR = 0x0EA6 (3750).
const BRR_9600_APB1_36MHZ: u32 = 3750;

const SR_ERR_MASK: u32 = 0x0F; // PE | FE | NE | ORE
const SR_RXNE: u32 = 1 << 5;
const SR_TXE: u32 = 1 << 7;
const CR1_ENABLE: u32 = (1 << 13) | (1 << 3) | (1 << 2); // UE | TE | RE

fn usart_base(side: UltrasonicSide) -> usize {
    match side {
        UltrasonicSide::Left => USART2_BASE,
        UltrasonicSide::Right => USART3_BASE,
    }
}

/// Configure USART2 (PA2 TX / PA3 RX) and USART3 (PB10 TX / PB11 RX) at 9600-8-N-1.
pub(crate) unsafe fn init() {
    unsafe {
        // Enable AFIO, GPIOA, GPIOB clocks on APB2.
        modify(RCC_BASE + 0x18, 0, (1 << 0) | (1 << 2) | (1 << 3));
        // Clear USART2_REMAP (bit 3) and USART3_REMAP (bits 5:4) in AFIO_MAPR.
        modify(0x4001_0004, (1 << 3) | (3 << 4), 0);

        // PA2 (USART2_TX): AF push-pull 2 MHz (0xA); PA3 (USART2_RX): input pull-up (0x8 + ODR=1).
        modify(
            GPIOA_BASE,
            (0x0f << 8) | (0x0f << 12),
            (0x0a << 8) | (0x08 << 12),
        );
        write(GPIOA_BASE + 0x10, 1 << 3); // PA3 pull-up via BSRR

        // PB10 (USART3_TX): AF push-pull 2 MHz (0xA); PB11 (USART3_RX): input pull-up (0x8 + ODR=1).
        modify(
            GPIOB_BASE + 0x04,
            (0x0f << 8) | (0x0f << 12),
            (0x0a << 8) | (0x08 << 12),
        );
        write(GPIOB_BASE + 0x10, 1 << 11); // PB11 pull-up via BSRR

        // Enable & reset USART2 (bit 17) and USART3 (bit 18) on APB1.
        let mask = (1 << 17) | (1 << 18);
        modify(RCC_BASE + 0x1c, 0, mask);
        modify(RCC_BASE + 0x10, 0, mask);
        modify(RCC_BASE + 0x10, mask, 0);

        for base in [USART2_BASE, USART3_BASE] {
            write(base + 0x0c, 0); // CR1 = 0
            write(base + 0x10, 0); // CR2 = 0 (1 stop bit)
            write(base + 0x14, 0); // CR3 = 0 (no flow control)
            write(base + 0x08, BRR_9600_APB1_36MHZ);
            write(base + 0x0c, CR1_ENABLE);
        }
    }
}

/// Send single 0x00 trigger byte to SR04T-A1 (non-blocking).
pub(crate) unsafe fn send_trigger(side: UltrasonicSide) {
    let base = usart_base(side);
    unsafe {
        if read(base) & SR_TXE != 0 {
            write(base + 0x04, 0x00);
        }
    }
}

/// Non-blocking poll for one received UART byte; returns `Some(Err(()))` on framing/overrun error.
pub(crate) unsafe fn read_byte(side: UltrasonicSide) -> Option<Result<u8, ()>> {
    let base = usart_base(side);
    unsafe {
        let sr = read(base);
        if sr & (SR_RXNE | SR_ERR_MASK) == 0 {
            return None;
        }
        let dr = (read(base + 0x04) & 0xff) as u8;
        if sr & SR_ERR_MASK != 0 {
            Some(Err(()))
        } else {
            Some(Ok(dr))
        }
    }
}
