//! Bounded, allocation-free implementation of the v3 Protobuf wire contract.
//! `rust/proto/tools/generate.py --check` verifies generated types against `protocol/v3/`.
#![no_std]
#![forbid(unsafe_code)]

pub mod envelope;
#[allow(non_snake_case)]
#[rustfmt::skip]
mod generated;
pub mod protobuf;
pub use generated::*;
pub use protobuf::{Bytes, Error, Message, WireMessage};

/// A qualified boot session identifier must contain at least one nonzero byte.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootNonce([u8; 16]);

impl BootNonce {
    pub fn new(bytes: [u8; 16]) -> Option<Self> {
        (bytes != [0; 16]).then_some(Self(bytes))
    }

    pub const fn into_bytes(self) -> [u8; 16] {
        self.0
    }
}
