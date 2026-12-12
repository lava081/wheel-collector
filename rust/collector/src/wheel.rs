//! Dual-channel pulse-width direction & real-time sliding-window M/T wheel speed estimator.
//! Preserves 650 mm nominal tire scale (160 motion events/rev) and short/long direction
//! installation mapping, using pure integer state until host-queried snapshot construction.
use wheel_contract::wheel::{PulseEvent, WheelSide, WheelStatus};
use wheel_proto::WheelSample;

pub const WINDOW_CAPACITY: usize = 64;
pub const WINDOW_SPAN_US: u32 = 150_000;
pub const STALL_TIMEOUT_US: u64 = 1_000_000;
/// pi * 0.650 m / 160 pulses = 0.012_762_720_15 m/pulse = 12_762_720 nm/pulse.
pub const NM_PER_PULSE: u64 = 12_762_720;

pub const FLAG_LEFT_VALID: u32 = 1 << 0;
pub const FLAG_RIGHT_VALID: u32 = 1 << 1;
pub const FLAG_DIRECTION_MISMATCH: u32 = 1 << 2;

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
        if silence_us >= STALL_TIMEOUT_US {
            return Eval {
                age_ms,
                ..Eval::default()
            };
        }
        if self.direction == Direction::Unknown || self.len < 2 || self.streak_len < 2 {
            return Eval {
                age_ms,
                ..Eval::default()
            };
        }

        let max_back = self.len.min(self.streak_len) - 1;
        let span_us = u64::from(WINDOW_SPAN_US);
        let mut back = 1usize;
        while back < max_back {
            let next = back + 1;
            let dt = last - self.tick_back(next);
            if dt > span_us {
                break;
            }
            back = next;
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
    pending_status: WheelStatus,
    reply_phase: ReplyPhase,
    cached: Option<(u16, WheelSample)>,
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
        self.pending_status = WheelStatus::Overcapture;
    }

    /// Host-triggered query matched by wrapping 16-bit header seq.
    pub fn request(&mut self, seq: u16, now_us: u64) -> Option<(u16, WheelSample)> {
        if let Some((cached_seq, cached)) = self.cached.filter(|(s, _)| *s == seq) {
            if matches!(self.reply_phase, ReplyPhase::Idle) {
                self.begin_reply(now_us);
            }
            return Some((cached_seq, cached));
        }

        let sample = self.snapshot(now_us);
        if self.pending_status == WheelStatus::Overcapture {
            self.pending_status = WheelStatus::Ok;
        }
        self.cached = Some((seq, sample));
        self.begin_reply(now_us);
        None
    }

    fn begin_reply(&mut self, now_us: u64) {
        self.reply_phase = ReplyPhase::Pending {
            next_us: now_us,
            deadline_us: now_us.saturating_add(REPLY_WINDOW_US),
        };
    }

    pub fn response(&mut self, now_us: u64) -> Option<(u16, WheelSample)> {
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

    fn snapshot(&self, now_us: u64) -> WheelSample {
        if self.pending_status != WheelStatus::Ok {
            return WheelSample {
                status: self.pending_status as u32,
                sample_tick_us: now_us,
                left_mps: f32::NAN,
                right_mps: f32::NAN,
                left_pulse_count: self.left.pulse_count,
                right_pulse_count: self.right.pulse_count,
                left_age_ms: u32::MAX,
                right_age_ms: u32::MAX,
                flags: 0,
            };
        }

        let l = self.left.evaluate(now_us);
        let r = self.right.evaluate(now_us);
        let mismatch = l.valid && r.valid && ((l.mps > 0.0) != (r.mps > 0.0));
        let flags = (u32::from(l.valid) * FLAG_LEFT_VALID)
            | (u32::from(r.valid) * FLAG_RIGHT_VALID)
            | (u32::from(mismatch) * FLAG_DIRECTION_MISMATCH);

        WheelSample {
            status: WheelStatus::Ok as u32,
            sample_tick_us: now_us,
            left_mps: if l.valid { l.mps } else { 0.0 },
            right_mps: if r.valid { r.mps } else { 0.0 },
            left_pulse_count: self.left.pulse_count,
            right_pulse_count: self.right.pulse_count,
            left_age_ms: l.age_ms,
            right_age_ms: r.age_ms,
            flags,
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
        assert!(w.request(1, 155_000).is_none());
        let (seq1, s1) = w.response(155_000).unwrap();
        w.response_queued(155_000, true);
        assert_eq!(seq1, 1);
        assert_eq!(
            s1.flags,
            FLAG_LEFT_VALID | FLAG_RIGHT_VALID | FLAG_DIRECTION_MISMATCH
        );
        assert!(s1.left_mps < -0.6 && s1.right_mps > 0.6);

        // Stall after > 1000 ms silence zeroes velocity and clears valid flags
        let _ = w.request(2, 1_300_000);
        let (seq2, s2) = w.response(1_300_000).unwrap();
        w.response_queued(1_300_000, true);
        assert_eq!(seq2, 2);
        assert_eq!(s2.status, WheelStatus::Ok as u32);
        assert_eq!(s2.flags, 0);
        assert_eq!(s2.left_mps, 0.0);
        assert_eq!(s2.right_mps, 0.0);

        // Discontinuity reports Overcapture once
        w.discontinuity();
        let _ = w.request(3, 1_310_000);
        let (_, s3) = w.response(1_310_000).unwrap();
        assert_eq!(s3.status, WheelStatus::Overcapture as u32);
        assert_eq!(s3.flags, 0);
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
        let _ = w_low.request(10, now_low);
        let (_, s_low) = w_low.response(now_low).unwrap();
        w_low.response_queued(now_low, true);
        assert_eq!(s_low.flags, FLAG_LEFT_VALID | FLAG_RIGHT_VALID);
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
        let _ = w_high.request(11, now_high);
        let (_, s_high) = w_high.response(now_high).unwrap();
        assert_eq!(s_high.flags, FLAG_LEFT_VALID | FLAG_RIGHT_VALID);
        assert!((s_high.left_mps - (100.0 / 3.6)).abs() < 0.06);
        assert!((s_high.right_mps - (100.0 / 3.6)).abs() < 0.06);
    }
}
