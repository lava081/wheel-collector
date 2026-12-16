#![no_std]
#![forbid(unsafe_code)]

pub mod power;
pub mod runtime;
pub mod ultrasonic;
pub mod wheel;

/// Unified USB CDC-ACM device identity shared across Boot and APP_A on all flashed
/// STM32F103 boards so one simple udev rule always enumerates `/dev/wheel_collector`.
pub const USB_VID: u16 = 0x0483;
pub const USB_PID: u16 = 0x5740;
pub const USB_MANUFACTURER: &str = "yinxicar";
pub const USB_PRODUCT: &str = "wheel-collector";
pub const USB_SERIAL_FIXED: &str = "wheel-collector-v1";

pub const TICK_HZ: u32 = 1_000_000;
pub const NOMINAL_CDC_BAUD: u32 = 460_800;

/// STM32F103 medium-density Flash layout (64 KiB, 64 x 1 KiB pages):
/// - Boot:  0x0800_0000 .. 0x0800_6000 (24 KiB, Pages 0..23)
/// - APP_A: 0x0800_6000 .. 0x0800_FC00 (39 KiB, Pages 24..62, 100% page-aligned firmware slot)
/// - ENV:   0x0800_FC00 .. 0x0801_0000 (1 KiB, Page 63, independent erase block; stores 32B commit
///   manifest at 0x0800_FC00 + reserved non-volatile metadata space, no firmware generated)
pub const BOOT_ORIGIN: u32 = 0x0800_0000;
pub const BOOT_BYTES: u32 = 24 * 1024;
pub const APP_A_ORIGIN: u32 = 0x0800_6000;
pub const APP_A_BYTES: u32 = 39 * 1024;
pub const ENV_ORIGIN: u32 = 0x0800_fc00;
pub const ENV_BYTES: u32 = 1024;
pub const SECTOR_BYTES: u32 = 1024;
pub const SRAM_ORIGIN: u32 = 0x2000_0000;
pub const SRAM_END: u32 = 0x2000_5000;

pub const MAX_PAYLOAD: usize = 256;
pub const MAX_FRAME: usize = 280;
pub const DATA_BYTES: usize = 224;
pub const MANIFEST_BYTES: u32 = 32;
pub const MANIFEST_MAGIC: u32 = 0x314d_3748;

pub const INFO: u8 = 1;
pub const BEGIN: u8 = 2;
pub const DATA: u8 = 3;
pub const COMMIT: u8 = 4;
pub const RUN: u8 = 5;
pub const ABORT: u8 = 6;
pub const START_FAILED: u8 = 0xf0;
pub const RETRY: u8 = 0xfe;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Slot {
    A = 1,
}

impl Slot {
    pub const fn from_byte(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::A),
            _ => None,
        }
    }

    pub const fn origin(self) -> u32 {
        APP_A_ORIGIN
    }

    pub const fn bytes(self) -> u32 {
        APP_A_BYTES
    }

    pub const fn capacity(self) -> u32 {
        APP_A_BYTES
    }

    pub const fn manifest(self) -> u32 {
        ENV_ORIGIN
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    Ok = 0,
    Frame = 1,
    Session = 2,
    Sequence = 3,
    Slot = 4,
    Length = 5,
    State = 6,
    Range = 7,
    Flash = 8,
    Crc = 9,
    Vector = 10,
    Image = 11,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Packet {
    pub opcode: u8,
    pub slot: u8,
    pub status: u8,
    pub sequence: u32,
    pub session: u32,
    pub length: u16,
    pub payload: [u8; MAX_PAYLOAD],
}

impl Packet {
    pub const fn new(opcode: u8) -> Self {
        Self {
            opcode,
            slot: 0,
            status: 0,
            sequence: 0,
            session: 0,
            length: 0,
            payload: [0; MAX_PAYLOAD],
        }
    }

    pub fn encode(&self, out: &mut [u8; MAX_FRAME]) -> Option<usize> {
        let n = self.length as usize;
        if n > MAX_PAYLOAD {
            return None;
        }
        out[..20].fill(0);
        out[..4].copy_from_slice(b"H7BL");
        out[4] = 1;
        out[5] = self.opcode;
        out[6] = self.slot;
        out[7] = self.status;
        put(&mut out[8..], self.sequence);
        out[12..14].copy_from_slice(&self.length.to_le_bytes());
        put(&mut out[16..], self.session);
        out[20..20 + n].copy_from_slice(&self.payload[..n]);
        let crc = crc32c(&out[..20 + n]);
        put(&mut out[20 + n..], crc);
        Some(24 + n)
    }
}

pub fn get(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

pub fn put(p: &mut [u8], v: u32) {
    p[..4].copy_from_slice(&v.to_le_bytes());
}

fn crc_update(mut crc: u32, p: &[u8]) -> u32 {
    for b in p {
        crc ^= *b as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ 0x82f6_3b78u32.wrapping_mul(crc & 1);
        }
    }
    crc
}

pub fn crc32c(p: &[u8]) -> u32 {
    !crc_update(u32::MAX, p)
}

#[allow(clippy::large_enum_variant)]
pub enum Parse {
    None,
    Packet(Packet),
    BadCrc,
}

pub struct Parser {
    bytes: [u8; MAX_FRAME],
    used: usize,
    total: usize,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    pub const fn new() -> Self {
        Self {
            bytes: [0; MAX_FRAME],
            used: 0,
            total: 0,
        }
    }

    pub fn reset(&mut self) {
        self.used = 0;
        self.total = 0;
    }

    pub fn feed(&mut self, b: u8) -> Parse {
        if self.used < 4 && b != b"H7BL"[self.used] {
            self.used = usize::from(b == b'H');
            self.bytes[0] = b;
            return Parse::None;
        }
        self.bytes[self.used] = b;
        self.used += 1;
        if self.used == 20 {
            let n = u16::from_le_bytes([self.bytes[12], self.bytes[13]]) as usize;
            if self.bytes[4] != 1 || self.bytes[14] != 0 || self.bytes[15] != 0 || n > MAX_PAYLOAD {
                self.reset();
                return Parse::None;
            }
            self.total = 24 + n;
        }
        if self.total == 0 || self.used != self.total {
            return Parse::None;
        }
        let n = self.total - 4;
        self.reset();
        if crc32c(&self.bytes[..n]) != get(&self.bytes[n..]) {
            return Parse::BadCrc;
        }
        let mut p = Packet::new(self.bytes[5]);
        p.slot = self.bytes[6];
        p.status = self.bytes[7];
        p.sequence = get(&self.bytes[8..]);
        p.session = get(&self.bytes[16..]);
        p.length = (n - 20) as u16;
        p.payload[..n - 20].copy_from_slice(&self.bytes[20..n]);
        Parse::Packet(p)
    }
}

#[allow(clippy::result_unit_err)]
pub trait Flash {
    fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()>;
    fn erase_page(&mut self, address: u32) -> Result<(), ()>;
    fn program_chunk(&mut self, address: u32, data: &[u8; 32]) -> Result<(), ()>;
}

pub trait Hardware: Flash {
    fn now_ms(&mut self) -> u32;
    fn transport_poll(&mut self);
    fn transport_read(&mut self) -> Option<Result<u8, ()>>;
    fn transport_write_blocking(&mut self, bytes: &[u8]) -> bool;
    fn watchdog_feed(&mut self);
    fn layout_supported(&self) -> bool;
    fn session(&mut self) -> Option<u32>;
    fn boot_requested(&mut self) -> bool;
    fn jump(&mut self, slot: Slot) -> !;
}

pub fn vector_valid(origin: u32, length: u32, sp: u32, reset: u32) -> bool {
    let Some(end) = origin.checked_add(length) else {
        return false;
    };
    let pc = reset & !1;
    length >= 8
        && sp & 7 == 0
        && sp > SRAM_ORIGIN
        && sp <= SRAM_END
        && reset & 1 != 0
        && pc >= origin + 8
        && pc < end
}

fn vector(f: &mut impl Flash, slot: Slot, length: u32) -> bool {
    let mut p = [0; 8];
    f.read(slot.origin(), &mut p).is_ok()
        && vector_valid(slot.origin(), length, get(&p), get(&p[4..]))
}

fn image_crc(f: &mut impl Flash, slot: Slot, length: u32) -> Result<u32, ()> {
    let mut p = [0; 128];
    let mut off = 0;
    let mut crc = u32::MAX;
    while off < length {
        let n = (length - off).min(128) as usize;
        f.read(slot.origin() + off, &mut p[..n])?;
        crc = crc_update(crc, &p[..n]);
        off += n as u32;
    }
    Ok(!crc)
}

pub fn image_valid(f: &mut impl Flash, slot: Slot) -> bool {
    let mut m = [0; 32];
    if f.read(slot.manifest(), &mut m).is_err() {
        return false;
    }
    let n = get(&m[16..]);
    get(&m) == MANIFEST_MAGIC
        && get(&m[4..]) == 1
        && get(&m[8..]) == slot as u32
        && get(&m[12..]) == slot.origin()
        && n >= 8
        && n <= slot.capacity()
        && get(&m[24..]) == !n
        && get(&m[28..]) == crc32c(&m[..28])
        && vector(f, slot, n)
        && image_crc(f, slot, n) == Ok(get(&m[20..]))
}

#[derive(Clone, Copy)]
enum Transfer {
    Idle,
    Receiving {
        slot: Slot,
        length: u32,
        crc: u32,
        offset: u32,
    },
    Committed {
        slot: Slot,
        offset: u32,
    },
    Faulted {
        slot: Option<Slot>,
        offset: u32,
        receiving: bool,
    },
}

pub struct Core {
    pub session: u32,
    pub next_sequence: u32,
    pub claimed: bool,
    state: Transfer,
    last: Option<(u32, u32, Packet)>,
    run: Option<Slot>,
}

impl Core {
    pub fn new(session: u32) -> Self {
        Self {
            session: session.max(1),
            next_sequence: 1,
            claimed: false,
            state: Transfer::Idle,
            last: None,
            run: None,
        }
    }

    pub fn selected(&self) -> Option<Slot> {
        match self.state {
            Transfer::Idle => None,
            Transfer::Receiving { slot, .. } | Transfer::Committed { slot, .. } => Some(slot),
            Transfer::Faulted { slot, .. } => slot,
        }
    }

    pub fn offset(&self) -> u32 {
        match self.state {
            Transfer::Receiving { offset, .. }
            | Transfer::Committed { offset, .. }
            | Transfer::Faulted { offset, .. } => offset,
            _ => 0,
        }
    }

    pub fn faulted(&self) -> bool {
        matches!(self.state, Transfer::Faulted { .. })
    }

    pub fn receiving(&self) -> bool {
        matches!(
            self.state,
            Transfer::Receiving { .. }
                | Transfer::Faulted {
                    receiving: true,
                    ..
                }
        )
    }

    fn fault(&mut self) {
        self.state = Transfer::Faulted {
            slot: self.selected(),
            offset: self.offset(),
            receiving: self.receiving(),
        };
    }

    pub fn default_due(&self, requested: bool, entered: u32, last: u32, now: u32) -> bool {
        let age = now.wrapping_sub(if self.claimed { last } else { entered });
        self.selected().is_none()
            && age < 0x8000_0000
            && age
                >= if requested || self.claimed {
                    30_000
                } else {
                    1_500
                }
    }

    pub fn default_rejected(&mut self) {
        if self.selected().is_none() {
            self.claimed = false;
        }
    }

    pub fn retry(&self) -> Packet {
        let mut p = Packet::new(RETRY);
        p.slot = self.selected().map_or(0, |x| x as u8);
        p.status = Status::Crc as u8;
        p.sequence = self.next_sequence;
        p.session = self.session;
        p.length = 8;
        put(&mut p.payload, self.next_sequence);
        put(&mut p.payload[4..], self.offset());
        p
    }

    pub fn handle(&mut self, f: &mut impl Flash, q: &Packet) -> Packet {
        let mut r = Packet::new(q.opcode | 0x80);
        r.slot = q.slot;
        r.sequence = q.sequence;
        r.session = self.session;
        if q.status != 0 || q.length as usize > MAX_PAYLOAD || q.opcode & 0x80 != 0 {
            r.status = Status::Frame as u8;
            return r;
        }
        if q.opcode == INFO {
            if q.slot != 0 || q.session != 0 || q.length != 0 {
                r.status = Status::Frame as u8;
                return r;
            }
            self.claimed = true;
            r.length = 44;
            let flags = u32::from(self.receiving())
                | (u32::from(self.faulted()) * 2)
                | (u32::from(self.run.is_some()) * 4);
            // Layout ID = 2 identifies F103 single APP_A layout (slot B = 0/0).
            let values = [
                2,
                self.session,
                Slot::A.origin(),
                Slot::A.capacity(),
                0,
                0,
                DATA_BYTES as u32,
                self.next_sequence,
                flags,
                self.selected().map_or(0, |s| s as u32),
                self.offset(),
            ];
            for (i, v) in values.iter().enumerate() {
                put(&mut r.payload[4 * i..], *v);
            }
            return r;
        }
        if q.session != self.session {
            r.status = Status::Session as u8;
            return r;
        }
        let mut encoded = [0; MAX_FRAME];
        let n = q.encode(&mut encoded).unwrap();
        let fp = crc32c(&encoded[..n - 4]);
        if let Some((seq, old, cached)) = &self.last
            && q.sequence == *seq
        {
            if fp == *old {
                return cached.clone();
            }
            r.status = Status::Sequence as u8;
            return r;
        }
        if q.sequence == 0 || q.sequence != self.next_sequence {
            r.status = Status::Sequence as u8;
            return r;
        }
        r.status = self.dispatch(f, q) as u8;
        self.last = Some((q.sequence, fp, r.clone()));
        if self.next_sequence == u32::MAX {
            self.fault();
        } else {
            self.next_sequence += 1;
        }
        r
    }

    fn dispatch(&mut self, f: &mut impl Flash, q: &Packet) -> Status {
        match q.opcode {
            BEGIN => {
                let Some(slot) = Slot::from_byte(q.slot) else {
                    return Status::Slot;
                };
                if q.length != 8 {
                    return Status::Length;
                }
                let n = get(&q.payload);
                if n < 8 || n > slot.capacity() {
                    return Status::Range;
                }
                if self.receiving() || self.faulted() {
                    return Status::State;
                }
                self.claimed = true;
                self.run = None;
                self.state = Transfer::Committed { slot, offset: 0 };
                // Erase dedicated ENV partition page first so an interrupted update never boots a half-erased slot.
                if f.erase_page(slot.manifest()).is_err() {
                    self.fault();
                    return Status::Flash;
                }
                let slot_end = slot.origin() + slot.bytes();
                let mut page = slot.origin();
                while page < slot_end {
                    if f.erase_page(page).is_err() {
                        self.fault();
                        return Status::Flash;
                    }
                    page += SECTOR_BYTES;
                }
                self.state = Transfer::Receiving {
                    slot,
                    length: n,
                    crc: get(&q.payload[4..]),
                    offset: 0,
                };
                Status::Ok
            }
            DATA => {
                let Transfer::Receiving {
                    slot,
                    length,
                    crc,
                    offset,
                } = self.state
                else {
                    return Status::State;
                };
                if q.slot != slot as u8 {
                    return Status::State;
                }
                if q.length <= 4 || q.length as usize > 4 + DATA_BYTES {
                    return Status::Length;
                }
                let off = get(&q.payload);
                let n = q.length as u32 - 4;
                if off != offset
                    || off & 31 != 0
                    || n > length - offset
                    || (n & 31 != 0 && off + n != length)
                {
                    return Status::Range;
                }
                let mut i = 0;
                while i < n {
                    let mut chunk = [0xff; 32];
                    let part = (n - i).min(32) as usize;
                    chunk[..part]
                        .copy_from_slice(&q.payload[4 + i as usize..4 + i as usize + part]);
                    let addr = slot.origin() + off + i;
                    let mut actual = [0; 32];
                    if f.program_chunk(addr, &chunk).is_err()
                        || f.read(addr, &mut actual).is_err()
                        || actual != chunk
                    {
                        self.fault();
                        return Status::Flash;
                    }
                    i += 32;
                }
                self.state = Transfer::Receiving {
                    slot,
                    length,
                    crc,
                    offset: offset + n,
                };
                Status::Ok
            }
            COMMIT => {
                if q.length != 0 {
                    return Status::Length;
                }
                let Transfer::Receiving {
                    slot,
                    length,
                    crc,
                    offset,
                } = self.state
                else {
                    return Status::State;
                };
                if q.slot != slot as u8 || offset != length {
                    return Status::State;
                }
                if image_crc(f, slot, length) != Ok(crc) {
                    self.fault();
                    return Status::Crc;
                }
                if !vector(f, slot, length) {
                    self.fault();
                    return Status::Vector;
                }
                let mut m = [0; 32];
                for (i, v) in [
                    MANIFEST_MAGIC,
                    1,
                    slot as u32,
                    slot.origin(),
                    length,
                    crc,
                    !length,
                ]
                .iter()
                .enumerate()
                {
                    put(&mut m[4 * i..], *v);
                }
                let check = crc32c(&m[..28]);
                put(&mut m[28..], check);
                if f.program_chunk(slot.manifest(), &m).is_err() || !image_valid(f, slot) {
                    self.fault();
                    return Status::Flash;
                }
                self.state = Transfer::Committed {
                    slot,
                    offset: length,
                };
                self.run = None;
                Status::Ok
            }
            RUN => {
                if q.length != 0 {
                    return Status::Length;
                }
                let Some(slot) = Slot::from_byte(q.slot) else {
                    return Status::Slot;
                };
                if self.receiving() || self.faulted() {
                    return Status::State;
                }
                if !image_valid(f, slot) {
                    return Status::Image;
                }
                self.claimed = true;
                self.run = Some(slot);
                Status::Ok
            }
            ABORT => {
                if q.length != 0 {
                    return Status::Length;
                }
                if q.slot != 0 {
                    return Status::Slot;
                }
                self.state = Transfer::Idle;
                self.run = None;
                self.claimed = true;
                Status::Ok
            }
            _ => Status::Frame,
        }
    }

    pub fn run_after_tc(&self, q: &Packet, r: &Packet, tc: bool) -> Option<Slot> {
        let slot = self.run?;
        let (seq, _, cached) = self.last.as_ref()?;
        if tc
            && q.opcode == RUN
            && q.status == 0
            && q.length == 0
            && r.opcode == (RUN | 0x80)
            && r.status == 0
            && r.length == 0
            && q.slot == slot as u8
            && r.slot == q.slot
            && q.session == self.session
            && r.session == self.session
            && q.sequence == *seq
            && r.sequence == q.sequence
            && cached == r
        {
            Some(slot)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MemFlash([u8; 40 * 1024]);

    impl MemFlash {
        fn new() -> Self {
            Self([0xff; 40 * 1024])
        }
    }

    impl Flash for MemFlash {
        fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()> {
            let off = address.checked_sub(Slot::A.origin()).ok_or(())? as usize;
            let slice = self.0.get(off..off + out.len()).ok_or(())?;
            out.copy_from_slice(slice);
            Ok(())
        }

        fn erase_page(&mut self, address: u32) -> Result<(), ()> {
            if address & (SECTOR_BYTES - 1) != 0 {
                return Err(());
            }
            let off = address.checked_sub(Slot::A.origin()).ok_or(())? as usize;
            let page = self.0.get_mut(off..off + SECTOR_BYTES as usize).ok_or(())?;
            page.fill(0xff);
            Ok(())
        }

        fn program_chunk(&mut self, address: u32, data: &[u8; 32]) -> Result<(), ()> {
            let off = address.checked_sub(Slot::A.origin()).ok_or(())? as usize;
            let dst = self.0.get_mut(off..off + 32).ok_or(())?;
            for (d, &s) in dst.iter_mut().zip(data.iter()) {
                *d &= s;
            }
            Ok(())
        }
    }

    fn pkt(opcode: u8, slot: u8, session: u32, sequence: u32, payload: &[u8]) -> Packet {
        let mut p = Packet::new(opcode);
        p.slot = slot;
        p.session = session;
        p.sequence = sequence;
        p.length = payload.len() as u16;
        p.payload[..payload.len()].copy_from_slice(payload);
        p
    }

    #[test]
    fn bootloader_flash_commit_and_run_roundtrip() {
        assert_eq!(Slot::A.origin(), 0x0800_6000);
        assert_eq!(Slot::A.capacity(), 39 * 1024);
        assert_eq!(Slot::A.manifest(), ENV_ORIGIN);
        assert_eq!(ENV_ORIGIN, 0x0800_fc00);
        let mut flash = MemFlash::new();
        let mut core = Core::new(0x1234_5678);
        assert!(!core.default_due(false, 100, 100, 1_500));
        assert!(core.default_due(false, 100, 100, 1_600));

        let mut img = [0u8; 128];
        img[0..4].copy_from_slice(&SRAM_END.to_le_bytes());
        img[4..8].copy_from_slice(&(Slot::A.origin() + 0x41).to_le_bytes());
        for (i, b) in img[8..].iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(7).wrapping_add(3);
        }
        let crc = crc32c(&img);

        let info_req = pkt(INFO, 0, 0, 0, &[]);
        let info_rsp = core.handle(&mut flash, &info_req);
        assert_eq!(info_rsp.status, Status::Ok as u8);
        assert_eq!(info_rsp.session, 0x1234_5678);

        let mut begin_pl = [0u8; 8];
        begin_pl[..4].copy_from_slice(&(img.len() as u32).to_le_bytes());
        begin_pl[4..8].copy_from_slice(&crc.to_le_bytes());
        let begin_req = pkt(BEGIN, Slot::A as u8, 0x1234_5678, 1, &begin_pl);
        assert_eq!(core.handle(&mut flash, &begin_req).status, Status::Ok as u8);

        let mut data_pl = [0u8; 4 + 128];
        data_pl[..4].copy_from_slice(&0u32.to_le_bytes());
        data_pl[4..].copy_from_slice(&img);
        let data_req = pkt(DATA, Slot::A as u8, 0x1234_5678, 2, &data_pl);
        assert_eq!(core.handle(&mut flash, &data_req).status, Status::Ok as u8);

        let commit_req = pkt(COMMIT, Slot::A as u8, 0x1234_5678, 3, &[]);
        assert_eq!(
            core.handle(&mut flash, &commit_req).status,
            Status::Ok as u8
        );
        assert!(image_valid(&mut flash, Slot::A));

        let run_req = pkt(RUN, Slot::A as u8, 0x1234_5678, 4, &[]);
        let run_rsp = core.handle(&mut flash, &run_req);
        assert_eq!(run_rsp.status, Status::Ok as u8);
        assert_eq!(core.run_after_tc(&run_req, &run_rsp, true), Some(Slot::A));
    }
}
