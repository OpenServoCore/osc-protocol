# Changelog

## 0.1.0 - 2026-12-05

The first release.

- `wire`: IDs, the `INST` byte, opcodes, result codes, MGMT sub-ops, frame length math and the protocol constants. A byte that is not a wire value converts to a `wire::Error`. The three lengths of the rescue pulse are `RESCUE_PULSE_MIN_US`, `RESCUE_PULSE_ALWAYS_US` and `RESCUE_PULSE_HOST_US`.
- `frame`: the received header with its checks, and parsers for the READ, READ+PROFILE, WRITE and MGMT payloads (ENUM, ASSIGN, REBOOT and CAL args). `RebootReq` takes the device's own rate type. A parser returns a `frame::PayloadError` when it refuses, and so do the parsers of `group` and `tel`.
- `group`: GREAD and GWRITE payload views in the uniform and the per-target form, profile reads included.
- `build`: a payload builder for every instruction. A builder returns a `build::Error` when it refuses.
- `buf`: `FrameBuf`, the buffer a frame is built in.
- `bytes`: `FrameBytes`, a frame's bytes as up to two slices. Its accessors `get`, `u16_le_at` and `sub` return a `bytes::Error` for an offset out of range.
- `crc`: osc-CRC-16 (CRC-16/ARC) and `bitrev16`.
- `tel`: the TEL frame parser, the stream head and the chunk list a burst is armed with.
- Feature `defmt`, which derives `defmt::Format` for the error types, `FrameBytes` and the parsed frame types.
- Feature `dma-buffers`, which converts a `dma_buffers::ring::Region` of bytes into a `FrameBytes`.
- `frame::Header::validate` returns a `frame::HeaderError`, the name `FrameError` had before. `wire::Error` and `bytes::Error` are `#[non_exhaustive]`, as the other error enums are.
- `tel::StreamFrame::parse` takes a `FrameBytes`, so a TEL frame that wraps a ring buffer parses in place, and `StreamFrame::rows` yields each row as a `FrameBytes`.
- The `dma-buffers` feature follows dma-buffers 0.1. A major release of dma-buffers makes a major release of osc-protocol.
- The guide, the protocol specification, its rationale and the hardware notes, in the `docs` folder.
