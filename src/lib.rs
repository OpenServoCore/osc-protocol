#![doc = include_str!("../docs/overview.md")]
#![doc = include_str!("../docs/frame.md")]
#![doc = include_str!("../docs/usage.md")]
#![doc = include_str!("../docs/design.md")]
#![no_std]

pub mod buf;
pub mod build;
pub mod bytes;
pub mod crc;
pub mod frame;
pub mod group;
pub mod tel;
pub mod wire;

pub use bytes::FrameBytes;

// Runs the README's example as a doctest.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;
