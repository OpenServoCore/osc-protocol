# Design choices

The crate is made for small microcontrollers on a bus that runs at up to 3 Mbaud, so it keeps the work per frame small. A receiver parses a frame in place in its receive buffer, and the parsers borrow the bytes instead of copying them. A frame that wraps at the end of a ring buffer is read as two slices through [`FrameBytes`], so it never has to be copied into one piece first. The parsers keep no state between frames, and nothing allocates.

Nothing in the crate takes a lock or waits. Every function runs to completion on the bytes it is given, so any of it can be called from an interrupt handler.

Where the types can hold a rule, they do.

- [`wire::Opcode`], [`wire::ResultCode`] and [`wire::MgmtOp`] are enums, so they cannot hold a value the protocol does not define. Their `from_*` functions return a [`wire::Error`] for any other byte.
- [`frame::RebootReq`] takes the device's own rate type, so `RebootReq::parse` returns an error for a rate index the device does not have.
- Every payload parser returns a [`frame::PayloadError`] for a payload of the wrong shape, and a [`FrameBytes`] accessor returns a [`bytes::Error`] for an offset past the end.
- Every builder returns a [`build::Error`] when it refuses.
- A `Result` that is dropped is a compiler warning.
- [`buf::FrameBuf::finish`] checks the payload length, and the CRC can only be set on what it returns.
- A `FrameBuf` smaller than 6 bytes does not build.
- [`wire::Inst::instruction`] keeps the reserved flag bit at 0.

[`wire::Inst::opcode`] and [`wire::Inst::result`] return an `Option`, not a `Result`. An `Inst` holds any byte, and `None` says the byte is not of that kind: `opcode` of a status byte, `result` of an instruction byte, or a code the protocol reserves. That is an answer, not a failure. [`frame::Header::validate`] refuses an instruction with the reserved opcode 0, and [`wire::Inst::is_status`] tells the two kinds of byte apart.

The crate has one `unsafe` block, the cast in [`frame::Header::from_bytes`]. A `const` assert checks the layout the cast needs.

## The rules the caller follows

Where a rule cannot be put in the types, the crate takes speed and flexibility over a runtime check. These are the rules the caller has to follow.

Receiving:

- `Header::validate` does not look at the anchor byte, so the caller reads a header only at the byte where its receiver saw a break.
- The caller checks the header with `Header::validate` and the CRC before parsing the payload, because the payload parsers only check its shape.
- A payload parser is given at most `MAX_PAYLOAD` bytes. The parsers do not check that limit, and a group parser reports a servo's place in the list as a `u8`.
- `Header::payload_len` and `wire::payload_len` must only be called on a `LEN` of 3 or more, because they subtract 3 without a check.
- The caller chooses the parser from the opcode and the flags, for example `GreadPerTarget` when PER_TARGET is set and `ProfileReq` when PROFILE is set on a READ.
- `Inst::hold`, `profile`, `noreply` and `per_target` are for an instruction byte, and `Inst::alert` is for a status byte. They do not check bit 7, so the caller checks `Inst::is_status` or `Inst::opcode` first.
- `Header::validate` passes a status whose result code is reserved, so a host handles `Inst::result` returning `None`. It also passes a status whose `ID` is broadcast and an instruction with the reserved flag bit set.
- An `Id` from an untrusted byte must be made with `Id::try_unicast` or checked with `Id::is_valid`, because `Id::new` takes any byte.
- The caller passes `StreamFrame::parse` the row length of the chunks the burst was armed with (`Chunks::row_bytes`), because a TEL frame does not carry it.

Sending:

- `wire::len_for` must only be called with a payload length of at most `MAX_PAYLOAD`, because it adds 3 without a check.
- `FrameBuf::frame` returns a frame only after `FrameBuf::finish` and the CRC, because it reads `LEN` back from the buffer.
- After a write through `FrameBuf::bytes_mut`, keeping the frame layout correct is up to the caller.
- A bad address or an ID out of range is rejected by the servo. The builders do not reject it, because they only check the payload's shape.
- The caller checks a row against the device's limits before sending it, because `Chunks::to_le_bytes` encodes any row.

In a debug build `wire::len_for` and `wire::payload_len` panic on an overflow. In a release build they wrap.
