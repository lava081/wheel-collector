#![no_std]
#![deny(unsafe_op_in_unsafe_fn)]

pub const CORE_HZ: u32 = 72_000_000;

#[cfg(all(target_arch = "arm", feature = "firmware"))]
pub mod board;
#[cfg(all(target_arch = "arm", feature = "boot-hw"))]
pub mod boot;
#[cfg(all(target_arch = "arm", feature = "firmware"))]
pub mod entropy;
#[cfg(all(target_arch = "arm", feature = "app-hw"))]
pub mod power_adc;
#[cfg(all(target_arch = "arm", feature = "app-hw"))]
pub mod runtime;
#[cfg(all(target_arch = "arm", feature = "app-hw"))]
pub mod ultrasonic;
#[cfg(all(target_arch = "arm", feature = "firmware"))]
pub mod usb_cdc;
