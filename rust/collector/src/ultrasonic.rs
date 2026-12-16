//! Dual-rear SR04T-A1 UART state machine: silent boot probe, crosstalk-free alternating trigger,
//! and fixed-rate host reporting over wire_v2.
use wheel_contract::ultrasonic::{
    DEFAULT_REPORT_PERIOD_MS, MAX_RANGE_MM, MAX_REPORT_PERIOD_MS, MIN_RANGE_MM,
    MIN_REPORT_PERIOD_MS, UltrasonicSide, UltrasonicStatus,
};
use wheel_proto::{UltrasonicCtrlAck, UltrasonicSample};

pub const ACK_FLAG_INIT_DONE: u32 = 1 << 0;
pub const ACK_FLAG_LEFT_DETECTED: u32 = 1 << 1;
pub const ACK_FLAG_RIGHT_DETECTED: u32 = 1 << 2;
pub const ACK_FLAG_ENABLED: u32 = 1 << 3;

pub const SAMPLE_FLAG_LEFT_VALID: u32 = 1 << 0;
pub const SAMPLE_FLAG_RIGHT_VALID: u32 = 1 << 1;
pub const SAMPLE_FLAG_LEFT_DETECTED: u32 = 1 << 2;
pub const SAMPLE_FLAG_RIGHT_DETECTED: u32 = 1 << 3;
pub const SAMPLE_FLAG_INIT_DONE: u32 = 1 << 4;
pub const SAMPLE_FLAG_ENABLED: u32 = 1 << 5;

const BOOT_SETTLE_US: u64 = 20_000;
const PROBE_WINDOW_US: u64 = 120_000;
const PROBE_GAP_US: u64 = 10_000;
const STALE_READING_US: u64 = 500_000;

#[derive(Clone, Copy, Debug, Default)]
struct FrameParser {
    buf: [u8; 4],
    len: usize,
}

impl FrameParser {
    const fn new() -> Self {
        Self {
            buf: [0; 4],
            len: 0,
        }
    }

    fn reset(&mut self) {
        self.len = 0;
    }

    /// Parse SR04T-A1 4-byte UART frame: `0xFF, H_DATA, L_DATA, SUM`.
    fn feed(&mut self, byte: u8) -> Option<u16> {
        if self.len == 0 {
            if byte == 0xFF {
                self.buf[0] = byte;
                self.len = 1;
            }
            return None;
        }
        self.buf[self.len] = byte;
        self.len += 1;
        if self.len < 4 {
            return None;
        }
        self.len = 0;
        let sum = self.buf[0].wrapping_add(self.buf[1]).wrapping_add(self.buf[2]);
        if sum == self.buf[3] {
            return Some(u16::from_be_bytes([self.buf[1], self.buf[2]]));
        }
        // Resync if a 0xFF header byte appeared inside the rejected window.
        for i in 1..4 {
            if self.buf[i] == 0xFF {
                let rem = 4 - i;
                for j in 0..rem {
                    self.buf[j] = self.buf[i + j];
                }
                self.len = rem;
                break;
            }
        }
        None
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Channel {
    parser: FrameParser,
    detected: bool,
    has_reading: bool,
    last_mm: u16,
    last_rx_us: u64,
}

impl Channel {
    const fn new() -> Self {
        Self {
            parser: FrameParser::new(),
            detected: false,
            has_reading: false,
            last_mm: 0,
            last_rx_us: 0,
        }
    }

    fn feed(&mut self, byte: u8, now_us: u64) -> bool {
        if let Some(mm) = self.parser.feed(byte) {
            self.detected = true;
            self.last_mm = mm;
            self.last_rx_us = now_us;
            self.has_reading = true;
            return true;
        }
        false
    }

    fn clear_reading(&mut self) {
        self.parser.reset();
        self.has_reading = false;
        self.last_mm = 0;
        self.last_rx_us = 0;
    }

    fn evaluate(&self, now_us: u64) -> (u32, u32, bool) {
        if !self.has_reading || now_us < self.last_rx_us {
            return (0, u32::MAX, false);
        }
        let age_us = now_us - self.last_rx_us;
        let age_ms = (age_us / 1000).min(u32::MAX as u64) as u32;
        let in_range = (MIN_RANGE_MM..=MAX_RANGE_MM).contains(&self.last_mm);
        let valid = age_us <= STALE_READING_US && in_range;
        (if valid { u32::from(self.last_mm) } else { 0 }, age_ms, valid)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InitPhase {
    WaitSettle,
    WaitLeft,
    GapBeforeRight,
    WaitRight,
    Done,
}

pub struct Ultrasonic {
    left: Channel,
    right: Channel,
    phase: InitPhase,
    phase_deadline_us: u64,
    enabled: bool,
    period_ms: u16,
    next_side: UltrasonicSide,
    next_trigger_us: u64,
    next_report_us: u64,
    stream_seq: u16,
    pending_ack: Option<(u16, UltrasonicCtrlAck)>,
}

impl Ultrasonic {
    pub const fn new(now_us: u64) -> Self {
        Self {
            left: Channel::new(),
            right: Channel::new(),
            phase: InitPhase::WaitSettle,
            phase_deadline_us: now_us.saturating_add(BOOT_SETTLE_US),
            enabled: false,
            period_ms: DEFAULT_REPORT_PERIOD_MS,
            next_side: UltrasonicSide::Left,
            next_trigger_us: 0,
            next_report_us: 0,
            stream_seq: 0,
            pending_ack: None,
        }
    }

    pub fn init_done(&self) -> bool {
        self.phase == InitPhase::Done
    }

    pub fn feed_byte(&mut self, side: UltrasonicSide, byte: u8, now_us: u64) {
        let got_frame = match side {
            UltrasonicSide::Left => self.left.feed(byte, now_us),
            UltrasonicSide::Right => self.right.feed(byte, now_us),
        };
        if !got_frame {
            return;
        }
        match (self.phase, side) {
            (InitPhase::WaitLeft, UltrasonicSide::Left) => {
                self.phase = InitPhase::GapBeforeRight;
                self.phase_deadline_us = now_us.saturating_add(PROBE_GAP_US);
            }
            (InitPhase::WaitRight, UltrasonicSide::Right) => {
                self.finish_init(now_us);
            }
            _ => {}
        }
    }

    pub fn discontinuity(&mut self, side: UltrasonicSide) {
        match side {
            UltrasonicSide::Left => self.left.parser.reset(),
            UltrasonicSide::Right => self.right.parser.reset(),
        }
    }

    pub fn set_control(&mut self, seq: u16, enabled: bool, period_ms: u32, now_us: u64) {
        let effective = if period_ms == 0 {
            DEFAULT_REPORT_PERIOD_MS
        } else {
            (period_ms as u16).clamp(MIN_REPORT_PERIOD_MS, MAX_REPORT_PERIOD_MS)
        };
        self.period_ms = effective;
        if enabled && !self.enabled {
            self.left.clear_reading();
            self.right.clear_reading();
            self.next_side = UltrasonicSide::Left;
            self.next_trigger_us = now_us;
            self.next_report_us = now_us.saturating_add(u64::from(effective) * 1000);
            self.stream_seq = 0;
        }
        self.enabled = enabled;
        self.pending_ack = Some((
            seq,
            UltrasonicCtrlAck {
                enabled: u32::from(self.enabled),
                period_ms: u32::from(self.period_ms),
                flags: self.ack_flags(),
            },
        ));
    }

    pub fn reset_stream(&mut self) {
        self.enabled = false;
        self.pending_ack = None;
        self.next_report_us = 0;
        self.stream_seq = 0;
    }

    pub fn take_ack(&mut self) -> Option<(u16, UltrasonicCtrlAck)> {
        self.pending_ack.take()
    }

    pub fn restore_ack(&mut self, seq: u16, ack: UltrasonicCtrlAck) {
        self.pending_ack = Some((seq, ack));
    }

    /// Advance silent boot probe and active alternating trigger schedule.
    pub fn take_trigger(&mut self, now_us: u64) -> Option<UltrasonicSide> {
        match self.phase {
            InitPhase::WaitSettle => {
                if now_us >= self.phase_deadline_us {
                    self.phase = InitPhase::WaitLeft;
                    self.phase_deadline_us = now_us.saturating_add(PROBE_WINDOW_US);
                    return Some(UltrasonicSide::Left);
                }
                return None;
            }
            InitPhase::WaitLeft => {
                if now_us >= self.phase_deadline_us {
                    self.phase = InitPhase::WaitRight;
                    self.phase_deadline_us = now_us.saturating_add(PROBE_WINDOW_US);
                    return Some(UltrasonicSide::Right);
                }
                return None;
            }
            InitPhase::GapBeforeRight => {
                if now_us >= self.phase_deadline_us {
                    self.phase = InitPhase::WaitRight;
                    self.phase_deadline_us = now_us.saturating_add(PROBE_WINDOW_US);
                    return Some(UltrasonicSide::Right);
                }
                return None;
            }
            InitPhase::WaitRight => {
                if now_us >= self.phase_deadline_us {
                    self.finish_init(now_us);
                } else {
                    return None;
                }
            }
            InitPhase::Done => {}
        }

        if !self.enabled {
            return None;
        }
        if now_us < self.next_trigger_us {
            return None;
        }
        let side = self.next_side;
        self.next_side = match side {
            UltrasonicSide::Left => UltrasonicSide::Right,
            UltrasonicSide::Right => UltrasonicSide::Left,
        };
        let half_period_us = (u64::from(self.period_ms) * 1000) / 2;
        self.next_trigger_us = now_us.saturating_add(half_period_us);
        Some(side)
    }

    pub fn periodic_sample(
        &mut self,
        now_us: u64,
        host_connected: bool,
    ) -> Option<(u16, UltrasonicSample)> {
        if !host_connected || !self.enabled {
            return None;
        }
        let period_us = u64::from(self.period_ms) * 1000;
        if self.next_report_us == 0 {
            self.next_report_us = now_us.saturating_add(period_us);
            return None;
        }
        if now_us < self.next_report_us {
            return None;
        }
        self.next_report_us = now_us.saturating_add(period_us);
        let seq = self.stream_seq;
        self.stream_seq = self.stream_seq.wrapping_add(1);
        Some((seq, self.build_sample(now_us)))
    }

    fn finish_init(&mut self, now_us: u64) {
        self.phase = InitPhase::Done;
        if self.enabled {
            self.next_side = UltrasonicSide::Left;
            self.next_trigger_us = now_us;
        }
    }

    fn ack_flags(&self) -> u32 {
        let mut flags = 0u32;
        if self.init_done() {
            flags |= ACK_FLAG_INIT_DONE;
        }
        if self.left.detected {
            flags |= ACK_FLAG_LEFT_DETECTED;
        }
        if self.right.detected {
            flags |= ACK_FLAG_RIGHT_DETECTED;
        }
        if self.enabled {
            flags |= ACK_FLAG_ENABLED;
        }
        flags
    }

    fn build_sample(&self, now_us: u64) -> UltrasonicSample {
        let (left_mm, left_age_ms, left_valid) = self.left.evaluate(now_us);
        let (right_mm, right_age_ms, right_valid) = self.right.evaluate(now_us);
        let mut flags = 0u32;
        if left_valid {
            flags |= SAMPLE_FLAG_LEFT_VALID;
        }
        if right_valid {
            flags |= SAMPLE_FLAG_RIGHT_VALID;
        }
        if self.left.detected {
            flags |= SAMPLE_FLAG_LEFT_DETECTED;
        }
        if self.right.detected {
            flags |= SAMPLE_FLAG_RIGHT_DETECTED;
        }
        if self.init_done() {
            flags |= SAMPLE_FLAG_INIT_DONE;
        }
        if self.enabled {
            flags |= SAMPLE_FLAG_ENABLED;
        }
        let status = if !self.enabled {
            UltrasonicStatus::Disabled
        } else if !self.init_done() {
            UltrasonicStatus::Initializing
        } else if left_valid || right_valid {
            UltrasonicStatus::Ok
        } else if !self.left.detected && !self.right.detected {
            UltrasonicStatus::NoSensor
        } else {
            UltrasonicStatus::Timeout
        };
        UltrasonicSample {
            status: status as u32,
            sample_tick_us: now_us,
            left_mm,
            right_mm,
            left_age_ms,
            right_age_ms,
            flags,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sr04_frame(mm: u16) -> [u8; 4] {
        let [hi, lo] = mm.to_be_bytes();
        let sum = 0xFFu8.wrapping_add(hi).wrapping_add(lo);
        [0xFF, hi, lo, sum]
    }

    #[test]
    fn silent_boot_probe_then_idle_until_enabled() {
        let mut u = Ultrasonic::new(0);
        assert_eq!(u.take_trigger(10_000), None);
        assert_eq!(u.take_trigger(20_000), Some(UltrasonicSide::Left));
        for b in sr04_frame(1234) {
            u.feed_byte(UltrasonicSide::Left, b, 30_000);
        }
        assert_eq!(u.take_trigger(35_000), None);
        assert_eq!(u.take_trigger(40_000), Some(UltrasonicSide::Right));
        for b in sr04_frame(2345) {
            u.feed_byte(UltrasonicSide::Right, b, 50_000);
        }
        assert!(u.init_done());
        // Remains completely silent until host enables reporting.
        assert_eq!(u.take_trigger(500_000), None);
        assert!(u.periodic_sample(500_000, true).is_none());
    }

    #[test]
    fn host_enable_alternates_triggers_and_reports_fixed_rate() {
        let mut u = Ultrasonic::new(0);
        assert_eq!(u.take_trigger(20_000), Some(UltrasonicSide::Left));
        assert_eq!(u.take_trigger(140_000), Some(UltrasonicSide::Right));
        assert_eq!(u.take_trigger(260_000), None);
        assert!(u.init_done());

        u.set_control(7, true, 0, 300_000);
        let (seq, ack) = u.take_ack().unwrap();
        assert_eq!(seq, 7);
        assert_eq!(ack.enabled, 1);
        assert_eq!(ack.period_ms, 160);
        assert_eq!(ack.flags, ACK_FLAG_INIT_DONE | ACK_FLAG_ENABLED);

        assert_eq!(u.take_trigger(300_000), Some(UltrasonicSide::Left));
        for b in sr04_frame(850) {
            u.feed_byte(UltrasonicSide::Left, b, 320_000);
        }
        // Guard interval >= 80 ms before right probe triggers.
        assert_eq!(u.take_trigger(379_999), None);
        assert_eq!(u.take_trigger(380_000), Some(UltrasonicSide::Right));
        for b in sr04_frame(920) {
            u.feed_byte(UltrasonicSide::Right, b, 400_000);
        }

        let (sseq, sample) = u.periodic_sample(460_000, true).unwrap();
        assert_eq!(sseq, 0);
        assert_eq!(sample.status, UltrasonicStatus::Ok as u32);
        assert_eq!(sample.left_mm, 850);
        assert_eq!(sample.right_mm, 920);
        assert_eq!(
            sample.flags,
            SAMPLE_FLAG_LEFT_VALID
                | SAMPLE_FLAG_RIGHT_VALID
                | SAMPLE_FLAG_LEFT_DETECTED
                | SAMPLE_FLAG_RIGHT_DETECTED
                | SAMPLE_FLAG_INIT_DONE
                | SAMPLE_FLAG_ENABLED
        );

        u.set_control(8, false, 0, 500_000);
        assert_eq!(u.take_trigger(700_000), None);
        assert!(u.periodic_sample(700_000, true).is_none());
    }
}
