//! The frame layout, payload builders and parsers of the osc-native wire
//! protocol.
//!
//! osc-native is a half-duplex UART bus protocol for smart servos. A host
//! sends instruction frames, and each servo that is addressed answers with a
//! status frame. This crate is `no_std` and has no dependencies, so the same
//! types work in a host tool and in the firmware on the servo's chip. It does
//! no I/O and keeps no state. The full protocol is described in the
//! [osc-native protocol spec](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/osc-native-protocol.md).
//!
//! The crate only covers the parts of the protocol that every device on the
//! bus shares. The baud rates a device offers, the layout of its register
//! table and its limits, like the longest TEL row, are up to each device, and
//! the code that uses the crate defines them.
//!
//! There is no streaming parser in this crate. A break marks the start of a
//! frame, and the header says how long the frame is. So the code that drives
//! the UART keeps the timing, and this crate only describes the bytes. It
//! provides `#[repr(C)]` views, the offset math and the osc-CRC-16.
//!
//! # The frame
//!
//! A frame starts with a UART break. In a receive buffer the break shows up as
//! one `0x00` byte, the anchor, and every offset in this crate counts from it.
//!
//! ```text
//! offset   0      1    2     3      4 .. 4+p    4+p .. 6+p
//!          0x00   ID   LEN   INST   payload     CRC, little-endian
//! ```
//!
//! - `ID` is the servo address. `0x01..=0xF9` names one servo and `0xFE` is
//!   broadcast ([`wire::Id`]).
//! - `LEN` counts `INST`, the payload and the CRC, so `LEN = 3 + p`
//!   ([`wire::len_for`]).
//! - `INST` is one packed byte ([`wire::Inst`]). With bit 7 clear it is an
//!   instruction, with the opcode in bits 6 to 4 and four flag bits. With
//!   bit 7 set it is a status, with the result code in bits 6 to 2 and the
//!   ALERT bit.
//! - The CRC is osc-CRC-16 ([`crc`]) over `ID .. payload`. Its value does not
//!   change with a leading `0x00`, so the span from the anchor gives the same
//!   CRC.
//!
//! A payload is at most 252 bytes ([`wire::MAX_PAYLOAD`]), so a frame takes at
//! most 258 bytes counting the break byte. A send buffer ([`reply::FrameBuf`])
//! has the same layout. Its `0x00` at offset 0 stands for the break, and the
//! UART sends the frame from offset 1 after it sends the break.
//!
//! # Modules
//!
//! | Module | Part of the protocol |
//! |---|---|
//! | [`wire`] | IDs, the `INST` byte, opcodes, result codes, MGMT sub-ops, length math and protocol constants |
//! | [`frame`] | the received header and the payloads of READ, WRITE and MGMT |
//! | [`group`] | the payloads of GREAD and GWRITE, in the uniform and the per-target form |
//! | [`build`] | payload builders for every instruction, the encode side of `frame` and `group` |
//! | [`reply`] | [`FrameBuf`](reply::FrameBuf), the buffer a host or a servo builds a frame in |
//! | [`bytes`] | [`FrameBytes`], a frame's bytes as up to two slices |
//! | [`crc`] | osc-CRC-16 |
//! | [`tel`] | TEL stream frames, the rows a servo streams on its own |
//!
//! A receiver reads frames in place from a ring buffer, and a frame can wrap
//! at the end of the ring. That is why the parsers take a [`FrameBytes`],
//! which holds the frame as a head slice and a tail slice. A plain `&[u8]`
//! converts into one with `FrameBytes::from`.
//!
//! # A READ and its parse
//!
//! A host builds a READ of 8 bytes at address `0x0200` from servo 3, and a
//! servo parses it back.
//!
//! ```
//! use osc_protocol::frame::{Header, ReadReq};
//! use osc_protocol::reply::FrameBuf;
//! use osc_protocol::wire::{Id, Inst, Opcode};
//! use osc_protocol::{FrameBytes, build, crc};
//!
//! let mut buf = FrameBuf::<16>::new();
//! buf.start(Id::new(3), Inst::instruction(Opcode::Read, 0));
//! let p = build::read(buf.payload_mut(), 0x0200, 8).unwrap();
//! buf.finish(p as u8);
//! let frame = buf.seal();
//! assert_eq!(
//!     frame,
//!     &[0x00, 0x03, 0x07, 0x20, 0x00, 0x02, 0x08, 0x00, 0x15, 0x70]
//! );
//!
//! // The servo checks the header and the CRC, then parses the payload.
//! let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
//! assert_eq!(h.validate(), Ok(()));
//! assert_eq!(h.inst.opcode(), Some(Opcode::Read));
//! let covered = h.covered_len();
//! let sent = u16::from_le_bytes([frame[covered], frame[covered + 1]]);
//! assert_eq!(crc::osc_crc(&frame[..covered]), sent);
//! let payload = FrameBytes::from(&frame[Header::SIZE..covered]);
//! let req = ReadReq::parse(payload).unwrap();
//! assert_eq!((req.addr, req.count), (0x0200, 8));
//! ```
//!
//! # A status reply
//!
//! The servo answers with a status frame. The host checks the result code
//! and takes the data.
//!
//! ```
//! use osc_protocol::frame::Header;
//! use osc_protocol::reply::FrameBuf;
//! use osc_protocol::wire::{Id, Inst, ResultCode};
//!
//! let mut buf = FrameBuf::<16>::new();
//! buf.start(Id::new(7), Inst::status(ResultCode::Ok, false));
//! buf.payload_mut()[..2].copy_from_slice(&[0x2C, 0x01]);
//! buf.finish(2);
//! let frame = buf.seal();
//!
//! let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
//! assert_eq!(h.validate(), Ok(()));
//! assert_eq!(h.id, Id::new(7));
//! assert!(h.inst.is_status());
//! assert_eq!(h.inst.result(), Some(ResultCode::Ok));
//! assert!(!h.inst.alert());
//! let data = &frame[Header::SIZE..Header::SIZE + h.payload_len() as usize];
//! assert_eq!(data, &[0x2C, 0x01]);
//! ```
//!
//! The `examples` folder has a READ with its reply and a group read, as
//! programs that run with `cargo run --example`.
//!
//! # Design choices
//!
//! The crate is made for small microcontrollers on a bus that runs at up to 3
//! Mbaud, so it keeps the work per frame small. A receiver parses a frame in
//! place in its receive buffer, and the parsers borrow the bytes instead of
//! copying them. A frame that wraps at the end of a ring buffer is read as two
//! slices through `FrameBytes`, so it never has to be copied into one piece
//! first. The parsers keep no state between frames, and nothing allocates. The
//! CRC can come from a hardware CRC unit through `FrameBuf::set_crc`, and
//! `crc::bitrev16` converts the result of a unit that works LSB-first.
//!
//! Nothing in the crate takes a lock or waits. Every function runs to
//! completion on the bytes it is given, so any of it can be called from an
//! interrupt handler.
//!
//! Where the types can hold a rule, they do. `Opcode`, `ResultCode` and
//! `MgmtOp` are enums, so they cannot hold a value the protocol does not
//! define, and their `from_*` functions return `None` for any other byte.
//! `frame::Reboot` takes the device's own rate type, so `Reboot::parse`
//! returns `None` for a rate index the device does not have. Every
//! payload parser returns `None` for a payload of the wrong shape, and the
//! builders return `None` when the payload does not fit the buffer or the
//! 252-byte limit. A `FrameBuf` smaller than 6 bytes does not compile.
//!
//! Where a rule cannot be put in the types, the crate takes speed and
//! flexibility over a runtime check. These are the rules the caller has to
//! follow:
//!
//! - `Header::from_anchor` is `unsafe`, and the pointer the caller gives it
//!   must point to 4 readable bytes that stay valid for the chosen lifetime.
//! - `Header::validate` does not look at the anchor byte, so the caller reads a
//!   header only at the byte where its receiver saw a break.
//! - The caller checks the header with `Header::validate` and the CRC before
//!   parsing the payload, because the payload parsers only check its shape.
//! - `Header::payload_len` and `wire::payload_len` must only be called on a
//!   `LEN` of 3 or more, because they subtract 3 without a check.
//! - The caller chooses the parser from the opcode and the flags, for example
//!   `GreadPerTarget` when PER_TARGET is set and `ProfileReq` when PROFILE is
//!   set on a READ.
//! - An `Id` from an untrusted byte must be made with `Id::try_unicast` or
//!   checked with `Id::is_valid`, because `Id::new` takes any byte.
//! - The caller gives `Inst::instruction` only the `Inst::FLAG_*` constants,
//!   because it keeps all four low bits of `flags`, the reserved bit 1
//!   included.
//! - The caller keeps the payload length it passes to `FrameBuf::finish` at
//!   most `MAX_PAYLOAD` and at most `N - 6`, because it is only checked with
//!   `debug_assert`, and `wire::len_for` has the same limit.
//! - `FrameBuf::finish` must come before `covered`, `set_crc`, `frame` or
//!   `seal`, because they read `LEN` back from the buffer.
//! - After a write through `FrameBuf::bytes_mut`, keeping the frame layout
//!   correct is up to the caller.
//! - A bad address or an ID out of range is rejected by the servo. The
//!   builders do not reject it, because they only check the payload's shape.
//! - The caller passes `uid_prefix_matches` the prefix that `EnumReq::parse`
//!   returned, because a shorter prefix compares only the bytes it has.
//! - The caller passes `StreamFrame::parse` the row length of the chunks the
//!   burst was armed with (`Chunks::row_bytes`), because a TEL frame does not
//!   carry it.
//! - The caller checks a row against the device's limits before sending it,
//!   because `Chunks::to_le_bytes` encodes any row.
//! - The caller gives `encode_stream_head` a buffer of at least `STREAM_HDR`
//!   bytes, because it leaves a shorter one untouched and reports nothing.
//!
//! # Features
//!
//! - `software-crc` adds `FrameBuf::seal`, which computes the CRC in
//!   software and writes it into the frame. A chip with a
//!   CRC peripheral leaves it off and calls
//!   [`FrameBuf::set_crc`](reply::FrameBuf::set_crc) with its own result. The
//!   functions in [`crc`] are there either way.
//! - `fn-align` (nightly) aligns the hot group payload parsers to 4 bytes. It
//!   is for chips where the time to fetch a function depends on where it
//!   starts.
//!
//! No feature is on by default.
//!
//! # Toolchain
//!
//! The crate builds on stable Rust, from the version in `rust-version` in
//! `Cargo.toml`. Only the `fn-align` feature needs a nightly compiler.
#![no_std]
#![cfg_attr(feature = "fn-align", feature(fn_align))]

pub mod build;
pub mod bytes;
pub mod crc;
pub mod frame;
pub mod group;
pub mod reply;
pub mod tel;
pub mod wire;

pub use bytes::FrameBytes;
