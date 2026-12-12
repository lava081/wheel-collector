//! Dual-channel pulse-width direction & real-time sliding-window M/T wheel speed estimator.
//! Preserves H743 650 mm nominal tire scale (160 motion events/rev) and short/long direction
//! installation mapping, using pure integer state until host-queried snapshot construction.
use wheel_contract::wheel::{PulseEvent, WheelSide, WheelStatus};
use wheel_proto::WheelSample;

pub const WINDOW_CAPACITY: usize = 64;
pub const WINDOW_SPAN_US: u32 = 150_000;
pub const STALL_TIMEOUT_US: u64 = 1_000_000;
/// pi * 0.650 m / 160 pulses = 0.012_762_720_15 m/pulse = 12_762_720 nm/pulse.
pub const NM_PER_PULSE: u64 = 12_762_720;

const REPLY_RETRY_US: u64 = 5_000;
const REPLY_WINDOW_US: u64 = 200_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Direction {
    #[default]
    Unknown,
    Forward,
    Reverse,
}

#[derive(Clone, Copy, Debug)]
struct Channel {
    timestamps: [u64; WINDOW_CAPACITY],
    head: usize,
    len: usize,
    streak_len: usize,
    direction: Direction,
    candidate: Direction,
    candidate_count: u8,
    pulse_count: u32,
}

impl Default for Channel {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Eval {
    mps: f32,
    window_pulses: u32,
    start_us: u64,
    end_us: u64,
    age_ms: u32,
    valid: bool,
}

impl Channel {
    const fn new() -> Self {
        Self {
            timestamps: [0; WINDOW_CAPACITY],
            head: 0,
            len: 0,
            streak_len: 0,
            direction: Direction::Unknown,
            candidate: Direction::Unknown,
            candidate_count: 0,
            pulse_count: 0,
        }
    }

    fn reset_motion(&mut self) {
        self.len = 0;
        self.streak_len = 0;
        self.direction = Direction::Unknown;
        self.candidate = Direction::Unknown;
        self.candidate_count = 0;
    }

    fn push_pulse(&mut self, event: PulseEvent, left: bool) {
        let short = match event.high_width_us {
            50..=130 => true,
            140..=230 => false,
            _ => return,
        };
        if self.len > 0 {
            let last = self.latest_tick();
            if event.rising_tick_us <= last {
                return;
            }
            if event.rising_tick_us - last >= STALL_TIMEOUT_US {
                self.reset_motion();
            }
        }

        self.pulse_count = self.pulse_count.wrapping_add(1);
        let requested = if short == left {
            Direction::Forward
        } else {
            Direction::Reverse
        };

        if self.candidate == requested {
            self.candidate_count = (self.candidate_count + 1).min(3);
            self.streak_len = (self.streak_len + 1).min(WINDOW_CAPACITY);
        } else {
            self.candidate = requested;
            self.candidate_count = 1;
            self.streak_len = 1;
        }

        if self.candidate_count >= 3 {
            self.direction = requested;
        } else if self.direction != requested {
            self.direction = Direction::Unknown;
        }

        self.timestamps[self.head] = event.rising_tick_us;
        self.head = (self.head + 1) % WINDOW_CAPACITY;
        if self.len < WINDOW_CAPACITY {
            self.len += 1;
        }
    }

    fn latest_tick(&self) -> u64 {
        let idx = (self.head + WINDOW_CAPACITY - 1) % WINDOW_CAPACITY;
        self.timestamps[idx]
    }

    /// Index `0` is newest, `k` is `k` pulses older.
    fn tick_back(&self, back: usize) -> u64 {
        let idx = (self.head + WINDOW_CAPACITY - 1 - back) % WINDOW_CAPACITY;
        self.timestamps[idx]
    }

    fn evaluate(&self, now_us: u64) -> Eval {
        if self.len == 0 {
            return Eval {
                age_ms: u32::MAX,
                ..Eval::default()
            };
        }
        let last = self.latest_tick();
        if now_us < last {
            return Eval {
                age_ms: u32::MAX,
                ..Eval::default()
            };
        }
        let silence_us = now_us - last;
        let age_ms = (silence_us / 1000).min(u32::MAX as u64) as u32;
        if silence_us >= STALL_TIMEOUT_US
            || self.direction == Direction::Unknown
            || self.streak_len < 2
            || self.len < 2
        {
            return Eval {
                mps: 0.0,
                window_pulses: 0,
                start_us: 0,
                end_us: 0,
                age_ms,
                valid: false,
            };
        }

        let usable = self.len.min(self.streak_len);
        let mut back = 0usize;
        while back + 1 < usable {
            let candidate_tick = self.tick_back(back + 1);
            if last - candidate_tick <= u64::from(WINDOW_SPAN_US) {
                back += 1;
            } else {
                break;
            }
        }
        // Fallback at low speed (pulse period > WINDOW_SPAN_US): use the most recent pair.
        if back == 0 {
            back = 1;
        }

        let first = self.tick_back(back);
        let raw_dt_us = last - first;
        if raw_dt_us == 0 {
            return Eval {
                age_ms,
                ..Eval::default()
            };
        }

        let intervals = back as u64;
        // Deceleration envelope: if silence since last pulse exceeds average inter-pulse period,
        // stretch effective window duration so speed decays smoothly before full stall timeout.
        let effective_dt_us = raw_dt_us.max(silence_us.saturating_mul(intervals));
        let (interval_start, interval_end) = if silence_us * intervals > raw_dt_us {
            (last, now_us)
        } else {
            (first, last)
        };

        // Pure u64 intermediate: micrometers per second = intervals * NM_PER_PULSE / effective_dt_us * 1000
        let um_per_s =
            intervals.saturating_mul(NM_PER_PULSE).saturating_mul(1_000) / effective_dt_us;
        let sign = if self.direction == Direction::Reverse {
            -1.0f32
        } else {
            1.0f32
        };

        Eval {
            mps: (um_per_s as f32 * 1e-6) * sign,
            window_pulses: back as u32,
            start_us: interval_start,
            end_us: interval_end,
            age_ms,
            valid: true,
        }
    }
}

#[derive(Clone, Copy)]
enum ReplyPhase {
    Idle,
    Pending { next_us: u64, deadline_us: u64 },
}

pub struct Wheel {
    left: Channel,
    right: Channel,
    source_epoch: u32,
    pending_status: WheelStatus,
    reply_phase: ReplyPhase,
    cached: Option<WheelSample>,
}

impl Default for Wheel {
    fn default() -> Self {
        Self::new()
    }
}

impl Wheel {
    pub const fn new() -> Self {
        Self {
            left: Channel::new(),
            right: Channel::new(),
            source_epoch: 1,
            pending_status: WheelStatus::Ok,
            reply_phase: ReplyPhase::Idle,
            cached: None,
        }
    }

    pub fn feed_pulse(&mut self, side: WheelSide, event: PulseEvent) {
        match side {
            WheelSide::Left => self.left.push_pulse(event, true),
            WheelSide::Right => self.right.push_pulse(event, false),
        }
        if self.pending_status == WheelStatus::Overcapture {
            self.pending_status = WheelStatus::Ok;
        }
    }

    pub fn discontinuity(&mut self) {
        self.left.reset_motion();
        self.right.reset_motion();
        self.source_epoch = self.source_epoch.wrapping_add(1);
        self.pending_status = WheelStatus::Overcapture;
    }

    /// Host-triggered query matching Power's idempotent nonce contract.
    pub fn request(
        &mut self,
        nonce: [u8; 16],
        counter_epoch: u32,
        now_us: u64,
    ) -> Option<WheelSample> {
        if let Some(cached) = self.cached.filter(|c| c.echo_nonce == nonce) {
            if matches!(self.reply_phase, ReplyPhase::Idle) {
                self.begin_reply(now_us);
            }
            return Some(cached);
        }

        let sample = self.snapshot(nonce, counter_epoch, now_us);
        if self.pending_status == WheelStatus::Overcapture {
            self.pending_status = WheelStatus::Ok;
        }
        self.cached = Some(sample);
        self.begin_reply(now_us);
        None
    }

    fn begin_reply(&mut self, now_us: u64) {
        self.reply_phase = ReplyPhase::Pending {
            next_us: now_us,
            deadline_us: now_us.saturating_add(REPLY_WINDOW_US),
        };
    }

    pub fn response(&mut self, now_us: u64) -> Option<WheelSample> {
        let ReplyPhase::Pending {
            next_us,
            deadline_us,
        } = self.reply_phase
        else {
            return None;
        };
        if now_us >= deadline_us {
            self.reply_phase = ReplyPhase::Idle;
            return None;
        }
        (now_us >= next_us).then_some(self.cached).flatten()
    }

    pub fn response_queued(&mut self, now_us: u64, accepted: bool) {
        if let ReplyPhase::Pending { deadline_us, .. } = self.reply_phase {
            self.reply_phase = if accepted || now_us >= deadline_us {
                ReplyPhase::Idle
            } else {
                ReplyPhase::Pending {
                    next_us: now_us.saturating_add(REPLY_RETRY_US),
                    deadline_us,
                }
            };
        }
    }

    fn snapshot(&self, nonce: [u8; 16], counter_epoch: u32, now_us: u64) -> WheelSample {
        if self.pending_status != WheelStatus::Ok {
            return WheelSample {
                echo_nonce: nonce,
                status: self.pending_status as u32,
                counter_epoch,
                source_epoch: self.source_epoch,
                sample_tick_us: now_us,
                window_start_tick_us: 0,
                window_end_tick_us: 0,
                window_span_us: WINDOW_SPAN_US,
                left_window_pulses: 0,
                right_window_pulses: 0,
                left_mps: f32::NAN,
                right_mps: f32::NAN,
                left_pulse_count: self.left.pulse_count,
                right_pulse_count: self.right.pulse_count,
                left_age_ms: u32::MAX,
                right_age_ms: u32::MAX,
                left_valid: false,
                right_valid: false,
                direction_mismatch: false,
                event_time_valid: false,
            };
        }

        let l = self.left.evaluate(now_us);
        let r = self.right.evaluate(now_us);
        let (win_start, win_end, event_valid) = match (l.valid, r.valid) {
            (true, true) => (l.start_us.min(r.start_us), l.end_us.max(r.end_us), true),
            (true, false) => (l.start_us, l.end_us, true),
            (false, true) => (r.start_us, r.end_us, true),
            (false, false) => (0, 0, false),
        };

        WheelSample {
            echo_nonce: nonce,
            status: WheelStatus::Ok as u32,
            counter_epoch,
            source_epoch: self.source_epoch,
            sample_tick_us: now_us,
            window_start_tick_us: win_start,
            window_end_tick_us: win_end,
            window_span_us: WINDOW_SPAN_US,
            left_window_pulses: l.window_pulses,
            right_window_pulses: r.window_pulses,
            left_mps: if l.valid { l.mps } else { 0.0 },
            right_mps: if r.valid { r.mps } else { 0.0 },
            left_pulse_count: self.left.pulse_count,
            right_pulse_count: self.right.pulse_count,
            left_age_ms: l.age_ms,
            right_age_ms: r.age_ms,
            left_valid: l.valid,
            right_valid: r.valid,
            direction_mismatch: l.valid && r.valid && ((l.mps > 0.0) != (r.mps > 0.0)),
            event_time_valid: event_valid && win_end >= win_start && win_end <= now_us,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reverse_lock_mismatch_stall_and_discontinuity() {
        let mut w = Wheel::new();
        // Left reverse = long pulse (180 us), Right forward = long pulse (180 us) -> direction mismatch
        for i in 0..6 {
            let t = 50_000 + i * 20_000;
            w.feed_pulse(
                WheelSide::Left,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 180,
                },
            );
            w.feed_pulse(
                WheelSide::Right,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 180,
                },
            );
        }
        let nonce1 = [0x41; 16];
        assert!(w.request(nonce1, 1, 155_000).is_none());
        let s1 = w.response(155_000).unwrap();
        w.response_queued(155_000, true);
        assert!(s1.left_valid && s1.right_valid);
        assert!(s1.left_mps < -0.6 && s1.right_mps > 0.6);
        assert!(s1.direction_mismatch);

        // Stall after > 1000 ms silence zeroes velocity and clears motion-window valid flag
        let nonce2 = [0x42; 16];
        let _ = w.request(nonce2, 1, 1_300_000);
        let s2 = w.response(1_300_000).unwrap();
        w.response_queued(1_300_000, true);
        assert_eq!(s2.status, WheelStatus::Ok as u32);
        assert!(!s2.left_valid && !s2.right_valid);
        assert_eq!(s2.left_mps, 0.0);
        assert_eq!(s2.right_mps, 0.0);

        // Discontinuity increments source_epoch and reports Overcapture once
        w.discontinuity();
        let nonce3 = [0x43; 16];
        let _ = w.request(nonce3, 1, 1_310_000);
        let s3 = w.response(1_310_000).unwrap();
        assert_eq!(s3.status, WheelStatus::Overcapture as u32);
        assert_eq!(s3.source_epoch, 2);
        assert!(s3.left_mps.is_nan() && s3.right_mps.is_nan());
    }

    #[test]
    fn speed_range_1kmh_to_100kmh_dual_capped_window() {
        // 1 km/h (0.27778 m/s) -> period ~45_946 us; 150 ms window captures 3 intervals (4 pulses)
        let mut w_low = Wheel::new();
        for i in 0..6u64 {
            let t = 100_000 + i * 45_946;
            w_low.feed_pulse(
                WheelSide::Left,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 90,
                },
            );
            w_low.feed_pulse(
                WheelSide::Right,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 180,
                },
            );
        }
        let now_low = 100_000 + 5 * 45_946 + 1_000;
        let _ = w_low.request([0x51; 16], 1, now_low);
        let s_low = w_low.response(now_low).unwrap();
        w_low.response_queued(now_low, true);
        assert!(s_low.left_valid && s_low.right_valid && !s_low.direction_mismatch);
        assert_eq!(s_low.window_span_us, 150_000);
        assert_eq!(s_low.left_window_pulses, 3);
        assert_eq!(s_low.right_window_pulses, 3);
        assert!((s_low.left_mps - (1.0 / 3.6)).abs() < 0.005);
        assert!((s_low.right_mps - (1.0 / 3.6)).abs() < 0.005);

        // 100 km/h (27.7778 m/s) -> period ~459 us; capped at 63 intervals (~28.9 ms) for low lag
        let mut w_high = Wheel::new();
        for i in 0..80u64 {
            let t = 1_000_000 + i * 459;
            w_high.feed_pulse(
                WheelSide::Left,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 90,
                },
            );
            w_high.feed_pulse(
                WheelSide::Right,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 180,
                },
            );
        }
        let now_high = 1_000_000 + 79 * 459 + 100;
        let _ = w_high.request([0x52; 16], 1, now_high);
        let s_high = w_high.response(now_high).unwrap();
        assert!(s_high.left_valid && s_high.right_valid && !s_high.direction_mismatch);
        assert_eq!(s_high.left_window_pulses, (WINDOW_CAPACITY - 1) as u32);
        assert_eq!(s_high.right_window_pulses, (WINDOW_CAPACITY - 1) as u32);
        assert_eq!(
            s_high.window_end_tick_us - s_high.window_start_tick_us,
            63 * 459
        );
        assert!((s_high.left_mps - (100.0 / 3.6)).abs() < 0.06);
        assert!((s_high.right_mps - (100.0 / 3.6)).abs() < 0.06);
    }
}
