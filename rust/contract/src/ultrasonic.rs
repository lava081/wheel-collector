//! Dual-rear SR04T-A1 ultrasonic contract types (USART2 rear-left, USART3 rear-right).

pub const MIN_RANGE_MM: u16 = 250;
pub const MAX_RANGE_MM: u16 = 6000;
pub const DEFAULT_REPORT_PERIOD_MS: u16 = 160;
pub const MIN_REPORT_PERIOD_MS: u16 = 150;
pub const MAX_REPORT_PERIOD_MS: u16 = 1000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UltrasonicSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum UltrasonicStatus {
    Ok = 0,
    Disabled = 1,
    Initializing = 2,
    Timeout = 3,
    NoSensor = 4,
}
