# osc-protocol

osc-protocol is a `no_std` Rust crate for osc-native, a half-duplex UART bus protocol for smart servos. It has the frame layout, a payload builder and a parser for every instruction, the osc-CRC-16 and the TEL stream frames. It has no dependencies and does no I/O, so the same code works in a host tool and in the firmware on the servo's chip.

The crate only covers the parts of the protocol that every device on the bus shares. The baud rates a device offers, the layout of its register table and its limits, like the longest TEL row, are up to each device, and the code that uses the crate defines them.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project, where the servo firmware and the host tools both use it.

## Usage

The crate is not on crates.io yet, so add it as a git dependency:

```toml
[dependencies]
osc-protocol = { git = "https://github.com/OpenServoCore/osc-protocol", features = ["software-crc"] }
```

Turn on `software-crc` for a host tool. A chip with a CRC peripheral can leave it off and supply the CRC from that peripheral.

## Example

A host builds a READ of 8 bytes at address `0x0200` from servo 3, and the servo parses it back.

```rust
use osc_protocol::frame::{Header, ReadReq};
use osc_protocol::reply::FrameBuf;
use osc_protocol::wire::{Id, Inst, Opcode};
use osc_protocol::{FrameBytes, build, crc};

let mut buf = FrameBuf::<16>::new();
buf.start(Id::new(3), Inst::instruction(Opcode::Read, 0));
let p = build::read(buf.payload_mut(), 0x0200, 8).unwrap();
buf.finish(p as u8);
let frame = buf.seal();
assert_eq!(
    frame,
    &[0x00, 0x03, 0x07, 0x20, 0x00, 0x02, 0x08, 0x00, 0x15, 0x70]
);

// The servo checks the header and the CRC, then parses the payload.
let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
assert_eq!(h.validate(), Ok(()));
let covered = h.covered_len();
let sent = u16::from_le_bytes([frame[covered], frame[covered + 1]]);
assert_eq!(crc::osc_crc(&frame[..covered]), sent);
let req = ReadReq::parse(FrameBytes::from(&frame[Header::SIZE..covered])).unwrap();
assert_eq!((req.addr, req.count), (0x0200, 8));
```

The `examples` folder has a READ with the servo's reply and a group read. Run them with `cargo run --example read` and `cargo run --example group_read`.

## Design choices

The crate is made for small microcontrollers on a bus that runs at up to 3 Mbaud, so it keeps the work per frame small. A receiver parses a frame in place in its receive buffer, and the parsers borrow the bytes instead of copying them. A frame that wraps at the end of a ring buffer is read as two slices through `FrameBytes`, so it never has to be copied into one piece first. The parsers keep no state between frames, and nothing allocates. The CRC can come from a hardware CRC unit through `FrameBuf::set_crc`, and `crc::bitrev16` converts the result of a unit that works LSB-first.

Nothing in the crate takes a lock or waits. Every function runs to completion on the bytes it is given, so any of it can be called from an interrupt handler.

Where the types can hold a rule, they do. `Opcode`, `ResultCode` and `MgmtOp` are enums, so they cannot hold a value the protocol does not define, and their `from_*` functions return `None` for any other byte. `frame::Reboot` takes the device's own rate type, so `Reboot::parse` returns `None` for a rate index the device does not have. Every payload parser returns `None` for a payload of the wrong shape, and the builders return `None` when the payload does not fit the buffer or the 252-byte limit. A `FrameBuf` smaller than 6 bytes does not compile.

Where a rule cannot be put in the types, the crate takes speed and flexibility over a runtime check. Then there is a rule the caller has to follow. These are the main ones:

- `Header::from_anchor` is `unsafe`, and the pointer the caller gives it must point to 4 readable bytes that stay valid for the chosen lifetime.
- The caller checks the header with `Header::validate` and the CRC before parsing the payload, because the payload parsers only check its shape.
- `Header::payload_len` and `wire::payload_len` must only be called on a `LEN` of 3 or more, because they subtract 3 without a check.
- An `Id` from an untrusted byte must be made with `Id::try_unicast` or checked with `Id::is_valid`, because `Id::new` takes any byte.
- The caller keeps the payload length it passes to `FrameBuf::finish` at most `MAX_PAYLOAD` and at most `N - 6`, because it is only checked with `debug_assert`, and `wire::len_for` has the same limit.
- `FrameBuf::finish` must come before `covered`, `set_crc`, `frame` or `seal`, because they read `LEN` back from the buffer.

The crate docs have the full list under "Design choices".

## Features

- `software-crc` adds `FrameBuf::seal`, which computes the CRC in software and writes it into the frame.
- `fn-align` (nightly) aligns the hot group payload parsers to 4 bytes. It is for chips where the time to fetch a function depends on where it starts.

No feature is on by default.

## The spec

The protocol is described in the [osc-native protocol spec](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/osc-native-protocol.md).

## Toolchain

It builds on stable Rust 1.92 or newer. Only the `fn-align` feature needs a nightly compiler.

## Status

This is pre-1.0 and the API will still change.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
