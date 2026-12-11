//! Single-owner, nonblocking STM32F103 12-bit 12V supply ADC boundary.
pub const ADC_BITS: u8 = 12;
pub const ADC_MAX: u16 = (1 << ADC_BITS) - 1;
/// STM32F103x8/xB DS5319 Table 53: typical internal VREFINT (1200 mV).
pub const VREFINT_TYPICAL_MV: u32 = 1200;
/// 100 kOhm / 10 kOhm divider on bare PB0 (ADC1_IN8) -> ratio (100 + 10) / 10 = 11:1.
pub const DIVIDER_NUM: u32 = 11;
pub const DIVIDER_DEN: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PowerStatus {
    Ok = 0,
    Busy = 1,
    Timeout = 2,
    AdcError = 3,
    InvalidReference = 4,
    CalibrationInvalid = 5,
    Saturated = 6,
    ClockError = 7,
    Unavailable = 8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerStartError {
    Busy,
    Unavailable,
}

#[derive(Clone, Copy, Debug)]
pub struct PowerRaw {
    pub status: PowerStatus,
    pub sample_tick_us: u64,
    pub raw_vin: u16,
    pub raw_ref: u16,
}
