# osc-protocol

osc-protocol is a `no_std` Rust crate for osc-native, a half-duplex UART bus protocol for smart servos. A host sends instruction frames, and each servo that is addressed answers with a status frame. The crate describes those frames. It has no required dependencies and does no I/O, so the same code works in a host tool and in the firmware on the servo's chip.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project, where the servo firmware and the host tools both use it.

osc-native is made for servos on small, cheap microcontrollers. A frame starts with a UART break and has 5 bytes of overhead, so a receiver needs no sync search and no byte stuffing, and a servo can prepare its reply while the instruction is still arriving. The [specification](docs/specification.md) holds the rules a device follows, and the [rationale](docs/rationale.md) gives the reasons behind them.

What it has:

- The frame layout, with the header checks and the length math.
- A payload builder and a parser for every instruction: PING, READ, WRITE, COMMIT, the group forms GREAD and GWRITE, and the MGMT sub-ops.
- A buffer to build a frame in, and a view that reads a frame in place from a ring buffer, even when it wraps at the end.
- The osc-CRC-16, in software or from a chip's CRC unit.
- The TEL stream frames, which a servo sends on its own.

The crate only covers the parts of the protocol that every device on the bus shares. The baud rates a device offers, the layout of its register table and its limits are up to each device, and the code that uses the crate defines them.

## Getting started

The crate is not on crates.io yet, so add it as a git dependency:

```toml
[dependencies]
osc-protocol = { git = "https://github.com/OpenServoCore/osc-protocol" }
```

It builds on stable Rust 1.92 or newer.

## Feature flags

Both features are off by default.

| Feature | What it turns on |
|---|---|
| `defmt` | `defmt::Format` for the error types, `FrameBytes` and the parsed frame types. |
| `dma-buffers` | `FrameBytes::from` for a `Region` of bytes from a ring of the [`dma-buffers`](https://github.com/OpenServoCore/dma-buffers) crate. |

## Example

A host builds a READ of 8 bytes at address `0x0200` from servo 3, and the servo parses it back.

```rust
use osc_protocol::buf::FrameBuf;
use osc_protocol::frame::{Header, ReadReq};
use osc_protocol::wire::{Id, Inst, Opcode};
use osc_protocol::{FrameBytes, build, crc};

let mut buf = FrameBuf::<16>::new();
buf.start(Id::new(3), Inst::instruction(Opcode::Read, 0));
let p = build::read(buf.payload_mut(), 0x0200, 8).unwrap();
let frame = buf.finish(p).unwrap().seal();
assert_eq!(
    frame,
    &[0x00, 0x03, 0x07, 0x20, 0x00, 0x02, 0x08, 0x00, 0x15, 0x70]
);

// The servo checks the header and the CRC, then parses the payload.
let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
assert_eq!(h.validate(), Ok(()));
assert_eq!(h.inst.opcode(), Some(Opcode::Read));
let covered = h.covered_len();
let sent = u16::from_le_bytes([frame[covered], frame[covered + 1]]);
assert_eq!(crc::checksum(&frame[..covered]), sent);
let req = ReadReq::parse(FrameBytes::from(&frame[Header::SIZE..covered])).unwrap();
assert_eq!((req.addr, req.count), (0x0200, 8));
```

The parsers read a frame through a `FrameBytes`, which holds the frame's bytes as a head slice and a tail slice. A receiver with one contiguous buffer converts a `&[u8]` with `FrameBytes::from`, as in the example. A receiver that keeps frames in a ring gives the frame's head and tail to `FrameBytes::new`, so a frame that wraps at the end of the ring is not copied. For a `VecDeque` that holds the frame, the two slices come from `VecDeque::as_slices`. For a DMA ring of the `dma-buffers` crate, they come from `Region::segments`, and with the `dma-buffers` feature `FrameBytes::from` takes the `Region` itself.

The `examples` folder has two programs that run on a desktop computer:

| Example | What it shows | Run it with |
|---------|---------------|-------------|
| `read` | A host sends a READ, a servo answers it or refuses it, and the host checks the reply. | `cargo run --example read` |
| `group_read` | One GREAD for several servos in both forms, and how each servo finds its turn to answer. | `cargo run --example group_read` |

## Concepts

The guide is in [`docs`](docs), one file per topic. `cargo doc --open` shows the same text as one page with links to every item.

| Topic | What it covers |
|-------|----------------|
| [Overview](docs/overview.md) | What the crate covers and what it leaves to the device, and the modules. |
| [The frame](docs/frame.md) | The bytes of a frame, from the break to the CRC. |
| [Building and parsing](docs/usage.md) | A status reply, a group write with its errors, and a CRC from a hardware unit. |
| [Design choices](docs/design.md) | What the types refuse, and every rule the caller has to follow where the crate takes speed over a check. |
| [The osc-native specification](docs/specification.md) | The protocol itself: framing, instructions, timing and the MGMT sub-ops. |
| [The rationale](docs/rationale.md) | Why the protocol is built the way it is. Not normative. |
| [Hardware](docs/hardware.md) | What a microcontroller and the wiring need in order to implement the protocol. Not normative. |

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-protocol). CI runs these on every pull request, and they can be run locally first:

```sh
cargo fmt -- --check
cargo clippy --all-targets -- -D warnings
cargo test
cargo test --release
RUSTDOCFLAGS="-D warnings -W missing_docs" cargo doc --no-deps
```

- CI also runs clippy with each feature, the tests on Rust 1.92 and under Miri (`cargo +nightly miri test`), and clippy and a build for `riscv32imc-unknown-none-elf` and `thumbv6m-none-eabi`.
- Docs are written in the third person and the present tense.
- A commit subject is `area: lowercase imperative`, like `frame: reject a short header`.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
