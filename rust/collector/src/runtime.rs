//! Bounded 4-slot transmit queue, physical completion tracking, and periodic timer.
use wheel_contract::runtime::BootAck;
use wheel_proto::{
    WireMessage,
    envelope::{self, ENCODED_CAPACITY, Header, RAW_CAPACITY},
};

pub const TX_SLOTS: usize = 4;
const TX_TIMEOUT_US: u64 = 200_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Completion {
    #[default]
    Ordinary,
    Boot(BootAck),
}

#[derive(Debug)]
pub struct TxFrame {
    data: [u8; ENCODED_CAPACITY],
    len: usize,
    header: Header,
    completion: Completion,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Payload(wheel_proto::Error),
    Wire(envelope::Error),
    Full,
}

impl TxFrame {
    pub fn message<M: WireMessage>(
        boot_id: [u8; 16],
        attempt_sequence: u32,
        now: u64,
        message: &M,
        completion: Completion,
    ) -> Result<Self, Error> {
        let mut payload = [0u8; RAW_CAPACITY - 22 - 4];
        let n = message.encode(&mut payload).map_err(Error::Payload)?;
        let header = Header {
            kind: M::KIND,
            boot_id,
            attempt_sequence,
            clock_us: now,
        };
        let mut frame = Self {
            data: [0; ENCODED_CAPACITY],
            len: 0,
            header,
            completion,
        };
        frame.len =
            envelope::encode(header, &payload[..n], &mut frame.data).map_err(Error::Wire)?;
        Ok(frame)
    }

    pub fn bytes(&self) -> &[u8] {
        &self.data[..self.len]
    }

    pub fn header(&self) -> Header {
        self.header
    }

    pub fn completion(&self) -> Completion {
        self.completion
    }
}

pub struct ActiveTx {
    frame: TxFrame,
    cursor: usize,
    need_zlp: bool,
    started_us: u64,
}

impl ActiveTx {
    pub fn next_packet(&self, max_packet: usize) -> Option<&[u8]> {
        if self.cursor < self.frame.len {
            let end = (self.cursor + max_packet).min(self.frame.len);
            Some(&self.frame.data[self.cursor..end])
        } else if self.need_zlp {
            Some(&[])
        } else {
            None
        }
    }

    pub fn advance(&mut self, written: usize, max_packet: usize) {
        if self.cursor < self.frame.len {
            self.cursor += written;
            if self.cursor == self.frame.len && written == max_packet {
                self.need_zlp = true;
            }
        } else if self.need_zlp && written == 0 {
            self.need_zlp = false;
        }
    }

    pub fn all_submitted(&self) -> bool {
        self.cursor == self.frame.len && !self.need_zlp
    }

    pub fn timed_out(&self, now: u64) -> bool {
        now >= self.started_us.saturating_add(TX_TIMEOUT_US)
    }
}

pub struct Periodic {
    next_us: u64,
    period_us: u64,
}

impl Periodic {
    pub const fn new(first_us: u64, period_us: u64) -> Self {
        Self {
            next_us: first_us,
            period_us,
        }
    }

    pub fn due(&mut self, now: u64) -> bool {
        if now < self.next_us {
            return false;
        }
        let elapsed = now - self.next_us;
        let steps = elapsed / self.period_us + 1;
        self.next_us = self.next_us.saturating_add(steps * self.period_us);
        true
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct TxStats {
    pub accepted: u32,
    pub completed: u32,
    pub aborted: u32,
    pub full: u32,
}

pub struct TxQueue {
    slots: [Option<TxFrame>; TX_SLOTS],
    used: usize,
    active: Option<ActiveTx>,
    pub stats: TxStats,
}

impl Default for TxQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl TxQueue {
    pub const fn new() -> Self {
        Self {
            slots: [None, None, None, None],
            used: 0,
            active: None,
            stats: TxStats {
                accepted: 0,
                completed: 0,
                aborted: 0,
                full: 0,
            },
        }
    }

    pub fn enqueue(&mut self, frame: TxFrame) -> Result<(), Error> {
        if self.used >= TX_SLOTS {
            self.stats.full = self.stats.full.wrapping_add(1);
            return Err(Error::Full);
        }
        self.slots[self.used] = Some(frame);
        self.used += 1;
        self.stats.accepted = self.stats.accepted.wrapping_add(1);
        Ok(())
    }

    pub fn clear(&mut self) -> Option<Completion> {
        for slot in &mut self.slots {
            *slot = None;
        }
        self.used = 0;
        self.active.take().map(|a| a.frame.completion())
    }

    pub fn service(
        &mut self,
        now: u64,
        mut step: impl FnMut(&mut ActiveTx) -> Option<bool>,
    ) -> Option<(Completion, bool)> {
        if self.active.is_none() && self.used > 0 {
            let frame = self.slots[0].take().unwrap();
            for i in 1..self.used {
                self.slots[i - 1] = self.slots[i].take();
            }
            self.used -= 1;
            self.active = Some(ActiveTx {
                frame,
                cursor: 0,
                need_zlp: false,
                started_us: now,
            });
        }
        if let Some(active) = self.active.as_mut()
            && let Some(ok) = step(active)
        {
            let finished = self.active.take().unwrap();
            if ok {
                self.stats.completed = self.stats.completed.wrapping_add(1);
            } else {
                self.stats.aborted = self.stats.aborted.wrapping_add(1);
            }
            return Some((finished.frame.completion(), ok));
        }
        None
    }
}
