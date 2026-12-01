# A status reply

A servo answers an instruction with a status frame. The host checks the result code and takes the data.

```rust
use osc_protocol::buf::FrameBuf;
use osc_protocol::frame::Header;
use osc_protocol::wire::{Id, Inst, ResultCode};

let mut buf = FrameBuf::<16>::new();
buf.start(Id::new(7), Inst::status(ResultCode::Ok, false));
buf.payload_mut()[..2].copy_from_slice(&[0x2C, 0x01]);
let frame = buf.finish(2).unwrap().seal();

let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
assert_eq!(h.validate(), Ok(()));
assert_eq!(h.id, Id::new(7));
assert!(h.inst.is_status());
assert_eq!(h.inst.result(), Some(ResultCode::Ok));
assert!(!h.inst.alert());
let data = &frame[Header::SIZE..Header::SIZE + h.payload_len() as usize];
assert_eq!(data, &[0x2C, 0x01]);
```

# A group write

A GWRITE carries one entry per servo, so its builder takes them one at a time. Every step returns a [`build::Error`] when it refuses. `NoRoom` means the entry was good and the frame is full, so a host can finish this frame and put the entry in the next one.

```rust
use osc_protocol::FrameBytes;
use osc_protocol::buf::FrameBuf;
use osc_protocol::build::{self, GwriteUniformBuilder};
use osc_protocol::group::GwriteUniform;
use osc_protocol::wire::{Id, Inst, Opcode};

let mut buf = FrameBuf::<64>::new();
buf.start(Id::BROADCAST, Inst::instruction(Opcode::Gwrite, 0));
// Two bytes at 0x0180 for each servo.
let mut w = GwriteUniformBuilder::new(buf.payload_mut(), 0x0180, 2)?;
w.push(Id::new(1), &[0x2C, 0x01])?;
w.push(Id::new(2), &[0x58, 0x02])?;
// Data of another length is refused, and the builder can still be used.
assert_eq!(w.push(Id::new(3), &[0x00]), Err(build::Error::WrongLen));
let p = w.finish()?;
let frame = buf.finish(p)?.seal();

// Every servo parses the payload and looks for its own entry.
let payload = FrameBytes::from(&frame[4..frame.len() - 2]);
let g = GwriteUniform::parse(payload).unwrap();
assert_eq!(g.find(Id::new(2)), Some(FrameBytes::from(&[0x58, 0x02][..])));
assert_eq!(g.find(Id::new(3)), None);
# Ok::<(), build::Error>(())
```

# A CRC from a hardware unit

[`buf::Unsealed::seal`] computes the CRC in software. A chip with a CRC unit feeds the unit the covered bytes and passes the result to [`buf::Unsealed::set_crc`]. [`crc::bitrev16`] converts the result of a unit that works LSB-first.

```rust
use osc_protocol::buf::FrameBuf;
use osc_protocol::crc;
use osc_protocol::wire::{Id, Inst, Opcode};

let mut buf = FrameBuf::<16>::new();
buf.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
let unsealed = buf.finish(0).unwrap();
// The software CRC stands in for the chip's unit here.
let from_the_unit = crc::checksum(unsealed.covered());
let frame = unsealed.set_crc(from_the_unit);
assert_eq!(frame, &[0x00, 0x01, 0x03, 0x10, 0x50, 0xFC]);
```

The `examples` folder has a READ with its reply and a group read, as programs that run with `cargo run --example`.
