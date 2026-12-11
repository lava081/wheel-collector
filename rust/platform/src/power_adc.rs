//! Nonblocking STM32F103 ADC1 sampler on PB0 (ADC1_IN8, 12V divider) and internal
//! VREFINT (ADC1_IN17), averaging 4 samples per request with hardware self-calibration.
use crate::board::{ADC1_BASE, GPIOB_BASE, RCC_BASE, modify, read, timer_now, write};
use wheel_contract::power::{ADC_MAX, PowerRaw, PowerStartError, PowerStatus};

const REQUEST_TIMEOUT_US: u64 = 20_000;
const STABILIZE_US: u64 = 25;
const CAL_TIMEOUT_US: u64 = 5_000;
const CONV_TIMEOUT_US: u64 = 500;
const OVERSAMPLE_COUNT: u8 = 4;

const CR2_BASE: u32 = (1 << 23) | (1 << 20) | (7 << 17) | 1; // TSVREFE | EXTTRIG | SWSTART_SEL | ADON

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    Stabilize,
    ResetCal,
    Calibrate,
    VinStart(u8),
    VinWait(u8),
    RefStart(u8),
    RefWait(u8),
    Fault,
}

pub struct PowerAdc {
    phase: Phase,
    calibrated: bool,
    began_us: u64,
    phase_us: u64,
    last_poll_us: u64,
    vin_acc: u32,
    ref_acc: u32,
}

impl Default for PowerAdc {
    fn default() -> Self {
        Self::new()
    }
}

impl PowerAdc {
    pub fn new() -> Self {
        unsafe {
            modify(RCC_BASE + 0x18, 0, (1 << 3) | (1 << 9)); // IOPBEN | ADC1EN
            modify(GPIOB_BASE, 0x0f, 0x00); // PB0 analog input (MODE=00, CNF=00)
        }
        Self {
            phase: Phase::Idle,
            calibrated: false,
            began_us: 0,
            phase_us: 0,
            last_poll_us: 0,
            vin_acc: 0,
            ref_acc: 0,
        }
    }

    pub fn start(&mut self, caller_now: u64) -> Result<(), PowerStartError> {
        if !matches!(self.phase, Phase::Idle | Phase::Fault) {
            return Err(PowerStartError::Busy);
        }
        let now = timer_now().max(caller_now);
        self.began_us = now;
        self.phase_us = now;
        self.last_poll_us = now;
        self.vin_acc = 0;
        self.ref_acc = 0;
        if self.calibrated {
            self.phase = Phase::VinStart(0);
        } else {
            unsafe {
                write(ADC1_BASE + 0x04, 0);
                // 239.5 cycles (~20 us at 12 MHz) on IN17 (SMPR1 bits 23:21) and IN8 (SMPR2 bits 26:24)
                write(ADC1_BASE + 0x0c, 7 << 21);
                write(ADC1_BASE + 0x10, 7 << 24);
                write(ADC1_BASE + 0x2c, 0);
                write(ADC1_BASE + 0x08, CR2_BASE);
            }
            self.phase = Phase::Stabilize;
        }
        Ok(())
    }

    pub fn poll(&mut self, caller_now: u64) -> Option<PowerRaw> {
        if matches!(self.phase, Phase::Idle | Phase::Fault) {
            return None;
        }
        let now = timer_now().max(caller_now);
        if now < self.last_poll_us {
            return self.fault(PowerStatus::ClockError);
        }
        self.last_poll_us = now;
        if now - self.began_us >= REQUEST_TIMEOUT_US {
            return self.fault(PowerStatus::Timeout);
        }

        match self.phase {
            Phase::Stabilize => {
                if now - self.phase_us >= STABILIZE_US {
                    unsafe { write(ADC1_BASE + 0x08, CR2_BASE | (1 << 3)) }; // RSTCAL
                    self.phase_us = timer_now().max(now);
                    self.phase = Phase::ResetCal;
                }
            }
            Phase::ResetCal => {
                if now - self.phase_us >= CAL_TIMEOUT_US {
                    return self.fault(PowerStatus::Timeout);
                }
                if unsafe { read(ADC1_BASE + 0x08) } & (1 << 3) == 0 {
                    unsafe { write(ADC1_BASE + 0x08, CR2_BASE | (1 << 2)) }; // CAL
                    self.phase_us = timer_now().max(now);
                    self.phase = Phase::Calibrate;
                }
            }
            Phase::Calibrate => {
                if now - self.phase_us >= CAL_TIMEOUT_US {
                    return self.fault(PowerStatus::Timeout);
                }
                if unsafe { read(ADC1_BASE + 0x08) } & (1 << 2) == 0 {
                    self.calibrated = true;
                    self.phase = Phase::VinStart(0);
                }
            }
            Phase::VinStart(idx) => {
                start_channel(8);
                self.phase_us = timer_now().max(now);
                self.phase = Phase::VinWait(idx);
            }
            Phase::VinWait(idx) => {
                if now - self.phase_us >= CONV_TIMEOUT_US {
                    return self.fault(PowerStatus::Timeout);
                }
                if let Some(val) = poll_eoc() {
                    self.vin_acc += u32::from(val);
                    self.phase = if idx + 1 < OVERSAMPLE_COUNT {
                        Phase::VinStart(idx + 1)
                    } else {
                        Phase::RefStart(0)
                    };
                }
            }
            Phase::RefStart(idx) => {
                start_channel(17);
                self.phase_us = timer_now().max(now);
                self.phase = Phase::RefWait(idx);
            }
            Phase::RefWait(idx) => {
                if now - self.phase_us >= CONV_TIMEOUT_US {
                    return self.fault(PowerStatus::Timeout);
                }
                if let Some(val) = poll_eoc() {
                    self.ref_acc += u32::from(val);
                    if idx + 1 < OVERSAMPLE_COUNT {
                        self.phase = Phase::RefStart(idx + 1);
                    } else {
                        self.phase = Phase::Idle;
                        let n = u32::from(OVERSAMPLE_COUNT);
                        let raw_vin = ((self.vin_acc + n / 2) / n) as u16;
                        let raw_ref = ((self.ref_acc + n / 2) / n) as u16;
                        let status = if raw_ref == 0 || raw_ref >= ADC_MAX {
                            PowerStatus::InvalidReference
                        } else if raw_vin >= ADC_MAX {
                            PowerStatus::Saturated
                        } else {
                            PowerStatus::Ok
                        };
                        return Some(PowerRaw {
                            status,
                            sample_tick_us: timer_now().max(now),
                            raw_vin,
                            raw_ref,
                        });
                    }
                }
            }
            Phase::Idle | Phase::Fault => {}
        }
        None
    }

    fn fault(&mut self, status: PowerStatus) -> Option<PowerRaw> {
        self.calibrated = false;
        self.phase = Phase::Fault;
        Some(PowerRaw {
            status,
            sample_tick_us: 0,
            raw_vin: 0,
            raw_ref: 0,
        })
    }
}

fn start_channel(ch: u32) {
    unsafe {
        write(ADC1_BASE, 0); // clear EOC
        write(ADC1_BASE + 0x34, ch & 0x1f);
        write(ADC1_BASE + 0x08, CR2_BASE | (1 << 22)); // SWSTART
    }
}

fn poll_eoc() -> Option<u16> {
    unsafe {
        if read(ADC1_BASE) & 2 != 0 {
            Some((read(ADC1_BASE + 0x4c) & 0x0fff) as u16)
        } else {
            None
        }
    }
}
