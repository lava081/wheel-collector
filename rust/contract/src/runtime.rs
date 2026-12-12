//! Runtime Boot-return transaction (deduplicated by wrapping u16 seq) and STM32F103 BKP marker ABI.
pub const ENTER_KIND: u8 = 249;
pub const ACK_KIND: u8 = 250;
pub const TTL_MS: u32 = 500;
pub const MARKER_MAGIC: u32 = 0x3742_4c52;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootAck {
    pub seq: u16,
}

#[derive(Clone, Copy)]
struct Pending {
    ack: BootAck,
    began: u32,
    queued: bool,
}

pub struct BootEnter {
    pending: Option<Pending>,
    history: [u16; 8],
    used: usize,
    next: usize,
    reset_ready: bool,
}

impl Default for BootEnter {
    fn default() -> Self {
        Self::new()
    }
}

impl BootEnter {
    pub const fn new() -> Self {
        Self {
            pending: None,
            history: [0; 8],
            used: 0,
            next: 0,
            reset_ready: false,
        }
    }

    pub fn accept(&mut self, seq: u16, now_ms: u32) -> bool {
        if self.pending.is_some() || self.history[..self.used].contains(&seq) {
            return false;
        }
        self.history[self.next] = seq;
        self.next = (self.next + 1) % 8;
        self.used = self.used.saturating_add(1).min(8);
        self.pending = Some(Pending {
            ack: BootAck { seq },
            began: now_ms,
            queued: false,
        });
        self.reset_ready = false;
        true
    }

    fn expire(&mut self, now_ms: u32) -> bool {
        if let Some(p) = self.pending
            && now_ms.wrapping_sub(p.began) >= TTL_MS
        {
            self.pending = None;
            return true;
        }
        false
    }

    pub fn pending_ack(&mut self, now_ms: u32) -> Option<BootAck> {
        if self.expire(now_ms) {
            return None;
        }
        self.pending.filter(|p| !p.queued).map(|p| p.ack)
    }

    pub fn mark_queued(&mut self) {
        if let Some(p) = &mut self.pending {
            p.queued = true;
        }
    }

    /// Call only after the complete BootEnterAck frame has been ACKed by USB host IN token.
    pub fn completed(&mut self, ack: BootAck, now_ms: u32, success: bool) {
        if self.expire(now_ms) {
            return;
        }
        if let Some(p) = self.pending
            && p.queued
            && p.ack == ack
        {
            self.pending = None;
            self.reset_ready = success;
        }
    }

    pub fn take_reset(&mut self) -> bool {
        core::mem::take(&mut self.reset_ready)
    }
}

pub fn marker_words() -> [u16; 8] {
    let magic_lo = MARKER_MAGIC as u16;
    let magic_hi = (MARKER_MAGIC >> 16) as u16;
    let inv_lo = !magic_lo;
    let inv_hi = !magic_hi;
    let mut m = [magic_lo, magic_hi, inv_lo, inv_hi, 1, 0, 0, 0];
    m[7] = marker_checksum(&m);
    m
}

pub fn marker_checksum(words: &[u16; 8]) -> u16 {
    words[..7]
        .iter()
        .fold(0x4d29u16, |s, &w| s.rotate_left(5) ^ w)
}

pub fn marker_valid(words: &[u16; 8], software_reset: bool, power_reset: bool) -> bool {
    software_reset && !power_reset && *words == marker_words()
}
