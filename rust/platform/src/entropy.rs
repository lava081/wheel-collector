//! Hardware-seeded per-boot 128-bit session identifier for STM32F103 (which lacks TRNG).
//! Combines persistent BKP monotonic boot counter (DR9/DR10), 96-bit factory UID, RCC reset
//! flags, oscillator startup phase jitter, and 32 rounds of ADC1 internal sensor LSB entropy.
use crate::board::{
    ADC1_BASE, BKP_BASE, RCC_BASE, device_uid, enable_backup_access, feed_watchdog, modify, read,
    timer_now, write,
};

fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

fn next_boot_counter() -> u32 {
    if !enable_backup_access() {
        return 1;
    }
    unsafe {
        let lo = read(BKP_BASE + 0x24) & 0xffff; // DR9
        let hi = read(BKP_BASE + 0x28) & 0xffff; // DR10
        let next = ((hi << 16) | lo).wrapping_add(1).max(1);
        write(BKP_BASE + 0x24, next & 0xffff);
        write(BKP_BASE + 0x28, (next >> 16) & 0xffff);
        next
    }
}

fn adc_thermal_jitter() -> u64 {
    unsafe {
        modify(RCC_BASE + 0x18, 0, 1 << 9); // ADC1EN
        // Enable ADC1 + TSVREFE with software trigger
        write(ADC1_BASE + 0x08, (1 << 23) | (1 << 20) | (7 << 17) | 1);
        let t0 = timer_now();
        while timer_now().wrapping_sub(t0) < 25 {
            feed_watchdog();
        }
        // Short 1.5-cycle sampling on internal temp/VREFINT maximizes thermal LSB noise
        write(ADC1_BASE + 0x0c, 0);
        write(ADC1_BASE + 0x2c, 0);
        let mut acc = 0u64;
        for step in 0..32u32 {
            let ch = if step & 1 == 0 { 16 } else { 17 };
            write(ADC1_BASE + 0x34, ch);
            write(
                ADC1_BASE + 0x08,
                (1 << 23) | (1 << 22) | (1 << 20) | (7 << 17) | 1,
            );
            let wait = timer_now();
            while read(ADC1_BASE) & 2 == 0 {
                if timer_now().wrapping_sub(wait) > 200 {
                    break;
                }
            }
            let sample = read(ADC1_BASE + 0x4c) & 0x0fff;
            acc = acc.rotate_left(7) ^ u64::from(sample) ^ timer_now();
        }
        write(ADC1_BASE + 0x08, 0);
        acc
    }
}

pub fn generate() -> Option<[u8; 16]> {
    let uid = device_uid();
    let u0 = u32::from_le_bytes([uid[0], uid[1], uid[2], uid[3]]) as u64;
    let u1 = u32::from_le_bytes([uid[4], uid[5], uid[6], uid[7]]) as u64;
    let u2 = u32::from_le_bytes([uid[8], uid[9], uid[10], uid[11]]) as u64;
    let counter = next_boot_counter() as u64;
    let csr = unsafe { read(RCC_BASE + 0x24) } as u64;
    let jitter = adc_thermal_jitter();

    let seed_a = u0 ^ (u1 << 32) ^ counter.wrapping_mul(0xd6e8_feb8_6659_fd93) ^ jitter;
    let seed_b = u2 ^ (csr << 32) ^ timer_now() ^ jitter.rotate_left(29) ^ (counter << 17);

    let mut lo = splitmix64(seed_a);
    let hi = splitmix64(seed_b ^ lo);
    lo = splitmix64(lo ^ hi);
    if lo == 0 && hi == 0 {
        lo = 1;
    }
    let mut out = [0u8; 16];
    out[..8].copy_from_slice(&lo.to_le_bytes());
    out[8..].copy_from_slice(&hi.to_le_bytes());
    Some(out)
}
