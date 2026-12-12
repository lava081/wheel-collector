//! Bounded, allocation-free implementation of the compact wire_v2 Protobuf contract.
//! `rust/proto/tools/generate.py --check` verifies generated types against `protocol/v2/`.
#![no_std]
#![forbid(unsafe_code)]

pub mod envelope;
#[allow(non_snake_case)]
#[rustfmt::skip]
mod generated;
pub mod protobuf;
pub use generated::*;
pub use protobuf::{Bytes, Error, Message, WireMessage};
