//! A host builds a READ, a servo answers it, and the host parses the reply.
//!
//! Run it with `cargo run --example read`.

use osc_protocol::frame::{Header, ReadReq};
use osc_protocol::reply::FrameBuf;
use osc_protocol::wire::{Id, Inst, Opcode, ResultCode};
use osc_protocol::{FrameBytes, build, crc};

/// Checks a received frame (anchor byte first) and returns its header and
/// payload. A frame that fails is dropped without a reply.
fn check(frame: &[u8]) -> Option<(&Header, &[u8])> {
    let h = Header::from_bytes(frame.get(..Header::SIZE)?.try_into().ok()?);
    h.validate().ok()?;
    if frame.len() != h.frame_end() {
        return None;
    }
    let covered = h.covered_len();
    let sent = u16::from_le_bytes([frame[covered], frame[covered + 1]]);
    if crc::osc_crc(&frame[..covered]) != sent {
        return None;
    }
    Some((h, &frame[Header::SIZE..covered]))
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn main() {
    // The host reads 8 bytes at 0x0200 from servo 3.
    let mut out = FrameBuf::<64>::new();
    out.start(Id::new(3), Inst::instruction(Opcode::Read, 0));
    let p = build::read(out.payload_mut(), 0x0200, 8).expect("fits");
    out.finish(p as u8);
    let request = out.seal().to_vec();
    assert_eq!(
        request,
        [0x00, 0x03, 0x07, 0x20, 0x00, 0x02, 0x08, 0x00, 0x15, 0x70]
    );
    // The UART sends a break, then the bytes after the anchor.
    println!("host sends    break + {}", hex(&request[1..]));

    // The servo sees the break as a 0x00 byte, so it gets the same bytes.
    let own = Id::new(3);
    let mut table = [0u8; 1024];
    table[0x200..0x208].copy_from_slice(&[0x2C, 0x01, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00]);
    let (h, payload) = check(&request).expect("a good frame");
    assert!(h.id.addresses(own));
    assert_eq!(h.inst.opcode(), Some(Opcode::Read));
    let req = ReadReq::parse(FrameBytes::from(payload)).expect("a READ payload");
    let span = &table[req.addr as usize..][..req.count as usize];

    let mut reply = FrameBuf::<64>::new();
    reply.start(own, Inst::status(ResultCode::Ok, false));
    reply.payload_mut()[..span.len()].copy_from_slice(span);
    reply.finish(span.len() as u8);
    let status = reply.seal().to_vec();
    println!("servo answers break + {}", hex(&status[1..]));

    // The host checks the status and takes the data.
    let (h, data) = check(&status).expect("a good frame");
    assert_eq!(h.id, Id::new(3));
    assert_eq!(h.inst.result(), Some(ResultCode::Ok));
    assert!(!h.inst.alert());
    assert_eq!(data, span);
    println!("host reads    {} from 0x{:04X}", hex(data), req.addr);

    // One flipped bit and the CRC no longer matches.
    let mut garbled = status.clone();
    garbled[5] ^= 0x01;
    assert!(check(&garbled).is_none());
    println!("a garbled copy is dropped");
}
