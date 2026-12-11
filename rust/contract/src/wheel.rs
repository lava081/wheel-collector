//! Hardware timer pulse-capture event boundary between ISR/platform and collector.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PulseEvent {
    pub rising_tick_us: u64,
    pub high_width_us: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum WheelStatus {
    Ok = 0,
    NotReady = 1,
    Overcapture = 2,
    ClockError = 3,
    SensorFault = 4,
}
