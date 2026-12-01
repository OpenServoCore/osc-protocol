//! A host builds one GREAD for three servos, and each servo finds its turn in
//! the status chain.
//!
//! Run it with `cargo run --example group_read`.

use osc_protocol::frame::Header;
use osc_protocol::group::{GreadPerTarget, GreadTarget, GreadUniform};
use osc_protocol::reply::FrameBuf;
use osc_protocol::wire::{Id, Inst, Opcode};
use osc_protocol::{FrameBytes, build};

fn main() {
    // Uniform form: the same 8 bytes at 0x0084 from servos 1, 2 and 5.
    let ids = [Id::new(1), Id::new(2), Id::new(5)];
    let mut out = FrameBuf::<64>::new();
    out.start(Id::BROADCAST, Inst::instruction(Opcode::Gread, 0));
    let p = build::gread_uniform(out.payload_mut(), 0x0084, 8, &ids).expect("fits");
    let frame = out.finish(p).expect("fits").seal().to_vec();

    // Every servo on the bus parses the same payload. A group instruction
    // names its servos in the payload, so the frame goes to broadcast.
    let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
    assert_eq!(h.validate(), Ok(()));
    let payload = FrameBytes::from(&frame[Header::SIZE..h.covered_len()]);
    let g = GreadUniform::parse(payload).expect("a GREAD payload");
    assert_eq!((g.addr, g.count), (0x0084, 8));
    for own in [1, 2, 5, 9].map(Id::new) {
        match g.slot_of(own) {
            Some(slot) => println!("servo {} answers in slot {slot}", own.as_byte()),
            None => println!("servo {} is not listed and stays quiet", own.as_byte()),
        }
    }
    assert_eq!(g.slot_of(Id::new(5)), Some(2));

    // Per-target form: each servo gets its own span.
    let targets = [
        GreadTarget {
            id: Id::new(10),
            addr: 0x0200,
            count: 4,
        },
        GreadTarget {
            id: Id::new(20),
            addr: 0x0010,
            count: 2,
        },
    ];
    let mut out = FrameBuf::<64>::new();
    out.start(
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, Inst::FLAG_PER_TARGET),
    );
    let p = build::gread_per_target(out.payload_mut(), &targets).expect("fits");
    let frame = out.finish(p).expect("fits").seal().to_vec();

    let h = Header::from_bytes(frame[..Header::SIZE].try_into().unwrap());
    assert!(h.inst.per_target());
    let payload = FrameBytes::from(&frame[Header::SIZE..h.covered_len()]);
    let g = GreadPerTarget::parse(payload).expect("a per-target GREAD payload");
    assert!(g.iter().eq(targets));
    let (slot, t) = g.find(Id::new(20)).expect("listed");
    assert_eq!((slot, t.addr, t.count), (1, 0x0010, 2));
    println!(
        "servo 20 answers in slot {slot} with {} bytes at 0x{:04X}",
        t.count, t.addr
    );
}
