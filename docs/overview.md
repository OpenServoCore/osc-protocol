The frame layout, payload builders and parsers of the osc-native wire protocol.

osc-native is a half-duplex UART bus protocol for smart servos. A host sends instruction frames, and each servo that is addressed answers with a status frame. This crate is `no_std` and has no required dependencies, so the same types work in a host tool and in the firmware on the servo's chip. It does no I/O and keeps no state. The full protocol is described in the [osc-native specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md).

The crate only covers the parts of the protocol that every device on the bus shares. The baud rates a device offers, the layout of its register table and its limits, like the longest TEL row, are up to each device, and the code that uses the crate defines them.

There is no streaming parser in this crate. A break marks the start of a frame, and the header says how long the frame is. So the code that drives the UART keeps the timing, and this crate only describes the bytes. It provides `#[repr(C)]` views, the offset math and the osc-CRC-16.

The crate builds on stable Rust, from the version in `rust-version` in `Cargo.toml`. It has two feature flags, both off by default. `defmt` derives `defmt::Format` for the error types, [`FrameBytes`] and the parsed frame types. `dma-buffers` converts a `Region` of bytes from a ring of the `dma-buffers` crate into a [`FrameBytes`].

# Modules

| Module | Part of the protocol |
|---|---|
| [`wire`] | IDs, the `INST` byte, opcodes, result codes, MGMT sub-ops, length math and protocol constants |
| [`frame`] | the received header and the payloads of READ, WRITE and MGMT |
| [`group`] | the payloads of GREAD and GWRITE, in the uniform and the per-target form |
| [`build`] | payload builders for every instruction, the encode side of `frame` and `group` |
| [`buf`] | [`buf::FrameBuf`], the buffer a host or a servo builds a frame in |
| [`bytes`] | [`FrameBytes`], a frame's bytes as up to two slices |
| [`crc`] | osc-CRC-16 |
| [`tel`] | TEL stream frames, the rows a servo streams on its own |

A receiver reads frames in place from a ring buffer, and a frame can wrap at the end of the ring. That is why the parsers take a [`FrameBytes`], which holds the frame as a head slice and a tail slice. A plain `&[u8]` converts into one with `FrameBytes::from`. A ring gives its head and tail slices to `FrameBytes::new`.
