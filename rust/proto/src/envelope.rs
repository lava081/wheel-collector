//! Compact wire_v2 COBS + CRC-32C envelope with uniform 4B header (`<BBH`: version=2, kind, seq16).
pub const RAW_CAPACITY: usize = 128;
pub const ENCODED_CAPACITY: usize = 132;
pub const VERSION: u8 = 2;
pub const HEADER_BYTES: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Capacity,
    Cobs,
    Version,
    Kind,
    Length,
    Crc,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub kind: u8,
    pub seq: u16,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    pub header: Header,
    pub payload: &'a [u8],
}

pub fn crc32c(data: &[u8]) -> u32 {
    const TABLE: [u32; 16] = [
        0x00000000, 0x105ec76f, 0x20bd8ede, 0x30e349b1, 0x417b1dbc, 0x5125dad3, 0x61c69362,
        0x7198540d, 0x82f63b78, 0x92a8fc17, 0xa24bb5a6, 0xb21572c9, 0xc38d26c4, 0xd3d3e1ab,
        0xe330a81a, 0xf36e6f75,
    ];
    let mut c = u32::MAX;
    for b in data {
        c ^= *b as u32;
        c = (c >> 4) ^ TABLE[(c & 15) as usize];
        c = (c >> 4) ^ TABLE[(c & 15) as usize];
    }
    c ^ u32::MAX
}

pub fn encode(header: Header, payload: &[u8], output: &mut [u8]) -> Result<usize, Error> {
    if header.kind == 0 {
        return Err(Error::Kind);
    }
    let n = HEADER_BYTES + payload.len();
    if n + 4 > RAW_CAPACITY {
        return Err(Error::Capacity);
    }
    let mut raw = [0u8; RAW_CAPACITY];
    raw[0] = VERSION;
    raw[1] = header.kind;
    raw[2..4].copy_from_slice(&header.seq.to_le_bytes());
    raw[HEADER_BYTES..n].copy_from_slice(payload);
    let crc = crc32c(&raw[..n]);
    raw[n..n + 4].copy_from_slice(&crc.to_le_bytes());
    cobs_encode(&raw[..n + 4], output)
}

pub fn cobs_encode(raw: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    if out.len() < 2 {
        return Err(Error::Capacity);
    }
    let (mut used, mut pos, mut code) = (1usize, 0usize, 1u8);
    for &b in raw {
        if b == 0 {
            out[pos] = code;
            code = 1;
            pos = used;
            if used >= out.len() {
                return Err(Error::Capacity);
            }
            used += 1;
        } else {
            if used >= out.len() {
                return Err(Error::Capacity);
            }
            out[used] = b;
            used += 1;
            code += 1;
            if code == 255 {
                out[pos] = code;
                code = 1;
                pos = used;
                if used >= out.len() {
                    return Err(Error::Capacity);
                }
                used += 1;
            }
        }
    }
    out[pos] = code;
    if used >= out.len() {
        return Err(Error::Capacity);
    }
    out[used] = 0;
    Ok(used + 1)
}

pub fn decode<'a>(encoded: &[u8], raw: &'a mut [u8]) -> Result<Frame<'a>, Error> {
    if encoded.is_empty() || encoded.len() >= ENCODED_CAPACITY {
        return Err(Error::Length);
    }
    let (mut i, mut n) = (0, 0);
    while i < encoded.len() {
        let code = encoded[i];
        i += 1;
        if code == 0 || code as usize - 1 > encoded.len() - i {
            return Err(Error::Cobs);
        }
        for _ in 1..code {
            if n >= raw.len() {
                return Err(Error::Capacity);
            }
            if encoded[i] == 0 {
                return Err(Error::Cobs);
            }
            raw[n] = encoded[i];
            n += 1;
            i += 1;
        }
        if code != 255 && i < encoded.len() {
            if n >= raw.len() {
                return Err(Error::Capacity);
            }
            raw[n] = 0;
            n += 1;
        }
    }
    if !(HEADER_BYTES + 4..=RAW_CAPACITY).contains(&n) {
        return Err(Error::Length);
    }
    if raw[0] != VERSION {
        return Err(Error::Version);
    }
    if raw[1] == 0 {
        return Err(Error::Kind);
    }
    let get32 = |b: &[u8]| u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    if get32(&raw[n - 4..n]) != crc32c(&raw[..n - 4]) {
        return Err(Error::Crc);
    }
    let seq = u16::from_le_bytes([raw[2], raw[3]]);
    Ok(Frame {
        header: Header { kind: raw[1], seq },
        payload: &raw[HEADER_BYTES..n - 4],
    })
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub accepted: u32,
    pub rejected: u32,
    pub oversize: u32,
    pub discontinuities: u32,
}

pub struct Stream {
    encoded: [u8; ENCODED_CAPACITY],
    raw: [u8; RAW_CAPACITY],
    used: usize,
    discarding: bool,
    maximum_encoded: usize,
    pub stats: Stats,
}

impl Default for Stream {
    fn default() -> Self {
        Self::new(ENCODED_CAPACITY - 1)
    }
}

impl Stream {
    pub const fn new(maximum_encoded: usize) -> Self {
        Self {
            encoded: [0; ENCODED_CAPACITY],
            raw: [0; RAW_CAPACITY],
            used: 0,
            discarding: false,
            maximum_encoded: if maximum_encoded < ENCODED_CAPACITY {
                maximum_encoded
            } else {
                ENCODED_CAPACITY - 1
            },
            stats: Stats {
                accepted: 0,
                rejected: 0,
                oversize: 0,
                discontinuities: 0,
            },
        }
    }

    pub fn discontinuity(&mut self) {
        self.used = 0;
        self.discarding = true;
        self.stats.discontinuities = self.stats.discontinuities.wrapping_add(1);
    }

    pub fn feed(&mut self, byte: u8) -> Result<Option<Frame<'_>>, Error> {
        if byte == 0 {
            if self.discarding {
                self.discarding = false;
                self.used = 0;
                return Ok(None);
            }
            let n = self.used;
            self.used = 0;
            if n == 0 {
                return Ok(None);
            }
            match decode(&self.encoded[..n], &mut self.raw) {
                Ok(frame) => {
                    self.stats.accepted = self.stats.accepted.wrapping_add(1);
                    Ok(Some(frame))
                }
                Err(e) => {
                    self.stats.rejected = self.stats.rejected.wrapping_add(1);
                    Err(e)
                }
            }
        } else {
            if !self.discarding {
                if self.used >= self.maximum_encoded {
                    self.used = 0;
                    self.discarding = true;
                    self.stats.oversize = self.stats.oversize.wrapping_add(1);
                    self.stats.rejected = self.stats.rejected.wrapping_add(1);
                    return Err(Error::Capacity);
                }
                self.encoded[self.used] = byte;
                self.used += 1;
            }
            Ok(None)
        }
    }
}
