//! Instruction payload builders, the encode side of the [`frame`](crate::frame)
//! and [`group`](crate::group) parsers. A builder writes a payload into the
//! caller's buffer, usually
//! [`FrameBuf::payload_mut`](crate::buf::FrameBuf::payload_mut), and returns
//! its length for [`FrameBuf::finish`](crate::buf::FrameBuf::finish).
//!
//! A built payload parses back through its parser, and a builder refuses
//! what the parser would reject (an empty ID list, a zero CAL field, data of
//! the wrong length) and a payload over [`wire::MAX_PAYLOAD`] bytes. The
//! builders do not check ID ranges or table addresses. The servo does.
//!
//! Every builder returns [`Error`] when it refuses. It checks its arguments
//! first, so [`Error::NoRoom`] means the arguments were good and only the
//! room was short.

use core::fmt;

use crate::frame::{REBOOT_MODE_APP, REBOOT_MODE_BOOTLOADER, RebootReq};
use crate::group::{GreadProfileTarget, GreadTarget};
use crate::wire::{self, Id, MgmtOp};

/// Why a builder refused.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The payload does not fit the buffer or the 252-byte limit.
    NoRoom,
    /// The data of an entry is not `count` bytes long.
    WrongLen,
    /// No ID or no entry was given.
    Empty,
    /// An argument has a value the parser rejects: a zero `count`, a zero
    /// CAL field or a prefix over 128 bits.
    BadArg,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Error::NoRoom => "the payload does not fit the buffer or the 252-byte limit",
            Error::WrongLen => "the data of an entry is not `count` bytes long",
            Error::Empty => "no ID or no entry was given",
            Error::BadArg => "an argument has a value the parser rejects",
        })
    }
}

impl core::error::Error for Error {}

/// The first `n` bytes of `dst`, or `NoRoom` when `dst` is shorter or `n` is
/// over the payload limit.
#[inline]
fn room(dst: &mut [u8], n: usize) -> Result<&mut [u8], Error> {
    if n > wire::MAX_PAYLOAD as usize {
        return Err(Error::NoRoom);
    }
    dst.get_mut(..n).ok_or(Error::NoRoom)
}

/// READ / GREAD span head: `addr(2) count(2)` little-endian.
#[inline]
pub fn read(dst: &mut [u8], addr: u16, count: u16) -> Result<usize, Error> {
    let p = room(dst, 4)?;
    p[..2].copy_from_slice(&addr.to_le_bytes());
    p[2..].copy_from_slice(&count.to_le_bytes());
    Ok(4)
}

/// READ+PROFILE: `slot(1)`.
#[inline]
pub fn read_profile(dst: &mut [u8], slot: u8) -> Result<usize, Error> {
    room(dst, 1)?[0] = slot;
    Ok(1)
}

/// WRITE: `addr(2)` little-endian, then the data bytes.
#[inline]
pub fn write(dst: &mut [u8], addr: u16, data: &[u8]) -> Result<usize, Error> {
    let total = 2 + data.len();
    let p = room(dst, total)?;
    p[..2].copy_from_slice(&addr.to_le_bytes());
    p[2..].copy_from_slice(data);
    Ok(total)
}

/// Uniform GREAD: `addr(2) count(2) id-list(1 each)`.
pub fn gread_uniform(dst: &mut [u8], addr: u16, count: u16, ids: &[Id]) -> Result<usize, Error> {
    if ids.is_empty() {
        return Err(Error::Empty);
    }
    let total = 4 + ids.len();
    let p = room(dst, total)?;
    p[..2].copy_from_slice(&addr.to_le_bytes());
    p[2..4].copy_from_slice(&count.to_le_bytes());
    for (b, id) in p[4..].iter_mut().zip(ids) {
        *b = id.as_byte();
    }
    Ok(total)
}

/// PER_TARGET GREAD: `[id(1) addr(2) count(2)]x`.
pub fn gread_per_target(dst: &mut [u8], targets: &[GreadTarget]) -> Result<usize, Error> {
    if targets.is_empty() {
        return Err(Error::Empty);
    }
    let total = 5 * targets.len();
    let p = room(dst, total)?;
    for (chunk, t) in p.as_chunks_mut::<5>().0.iter_mut().zip(targets) {
        chunk[0] = t.id.as_byte();
        chunk[1..3].copy_from_slice(&t.addr.to_le_bytes());
        chunk[3..5].copy_from_slice(&t.count.to_le_bytes());
    }
    Ok(total)
}

/// Uniform GREAD+PROFILE: `slot(1) id-list(1 each)`.
pub fn gread_profile_uniform(dst: &mut [u8], slot: u8, ids: &[Id]) -> Result<usize, Error> {
    if ids.is_empty() {
        return Err(Error::Empty);
    }
    let total = 1 + ids.len();
    let p = room(dst, total)?;
    p[0] = slot;
    for (b, id) in p[1..].iter_mut().zip(ids) {
        *b = id.as_byte();
    }
    Ok(total)
}

/// PER_TARGET GREAD+PROFILE: `[id(1) slot(1)]x`.
pub fn gread_profile_per_target(
    dst: &mut [u8],
    targets: &[GreadProfileTarget],
) -> Result<usize, Error> {
    if targets.is_empty() {
        return Err(Error::Empty);
    }
    let total = 2 * targets.len();
    let p = room(dst, total)?;
    for (chunk, t) in p.as_chunks_mut::<2>().0.iter_mut().zip(targets) {
        chunk[0] = t.id.as_byte();
        chunk[1] = t.slot;
    }
    Ok(total)
}

/// Uniform GWRITE: `addr(2) count(1)` head, then [`push`](Self::push) per
/// `[id(1) data(count)]` entry. Entry data length is pinned to `count`.
#[derive(Debug)]
pub struct GwriteUniformBuilder<'a> {
    dst: &'a mut [u8],
    len: usize,
    count: u8,
}

impl<'a> GwriteUniformBuilder<'a> {
    /// Writes the head into `dst`. `BadArg` when `count` is 0, `NoRoom` when
    /// `dst` has no room for the head.
    pub fn new(dst: &'a mut [u8], addr: u16, count: u8) -> Result<Self, Error> {
        if count == 0 {
            return Err(Error::BadArg);
        }
        let p = room(dst, 3)?;
        p[..2].copy_from_slice(&addr.to_le_bytes());
        p[2] = count;
        Ok(Self { dst, len: 3, count })
    }

    /// Appends one entry. `WrongLen` when `data` is not `count` bytes,
    /// `NoRoom` when the entry does not fit. Nothing is written on an error,
    /// and the builder can still be used.
    pub fn push(&mut self, id: Id, data: &[u8]) -> Result<(), Error> {
        if data.len() != self.count as usize {
            return Err(Error::WrongLen);
        }
        let end = self.len + 1 + data.len();
        let e = room(self.dst, end)?;
        e[self.len] = id.as_byte();
        e[self.len + 1..].copy_from_slice(data);
        self.len = end;
        Ok(())
    }

    /// The payload length. `Empty` when no entry was pushed, because the
    /// parser rejects a head with no entry.
    pub fn finish(self) -> Result<usize, Error> {
        if self.len > 3 {
            Ok(self.len)
        } else {
            Err(Error::Empty)
        }
    }
}

/// PER_TARGET GWRITE: [`push`](Self::push) per `[id(1) addr(2) count(1)
/// data(count)]` entry, each entry's data sizing itself.
#[derive(Debug)]
pub struct GwritePerTargetBuilder<'a> {
    dst: &'a mut [u8],
    len: usize,
}

impl<'a> GwritePerTargetBuilder<'a> {
    /// An empty payload in `dst`.
    pub fn new(dst: &'a mut [u8]) -> Self {
        Self { dst, len: 0 }
    }

    /// Appends one entry. `NoRoom` when the entry does not fit. Nothing is
    /// written on an error, and the builder can still be used.
    pub fn push(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        let end = self.len + 4 + data.len();
        let e = &mut room(self.dst, end)?[self.len..];
        e[0] = id.as_byte();
        e[1..3].copy_from_slice(&addr.to_le_bytes());
        // The payload limit keeps `data` under 249 bytes.
        e[3] = data.len() as u8;
        e[4..].copy_from_slice(data);
        self.len = end;
        Ok(())
    }

    /// The payload length. `Empty` when no entry was pushed.
    pub fn finish(self) -> Result<usize, Error> {
        if self.len > 0 {
            Ok(self.len)
        } else {
            Err(Error::Empty)
        }
    }
}

/// MGMT SAVE: `sub-op(1)`, no args.
#[inline]
pub fn mgmt_save(dst: &mut [u8]) -> Result<usize, Error> {
    room(dst, 1)?[0] = MgmtOp::Save as u8;
    Ok(1)
}

/// MGMT FACTORY: `sub-op(1)`, no args.
#[inline]
pub fn mgmt_factory(dst: &mut [u8]) -> Result<usize, Error> {
    room(dst, 1)?[0] = MgmtOp::Factory as u8;
    Ok(1)
}

/// MGMT ENUM: `sub-op(1) prefix_len(1)` in bits (0..=128), then the
/// `ceil(prefix_len/8)`-byte LSB-first prefix. `BadArg` when `prefix_len` is
/// over 128.
pub fn mgmt_enum(
    dst: &mut [u8],
    prefix_len: u8,
    prefix: &[u8; wire::UID_LEN],
) -> Result<usize, Error> {
    if prefix_len > (wire::UID_LEN * 8) as u8 {
        return Err(Error::BadArg);
    }
    let n = prefix_len.div_ceil(8) as usize;
    let total = 2 + n;
    let p = room(dst, total)?;
    p[0] = MgmtOp::Enum as u8;
    p[1] = prefix_len;
    p[2..].copy_from_slice(&prefix[..n]);
    Ok(total)
}

/// MGMT REBOOT: `sub-op(1) mode(1)`, plus `baud(1)` into the bootloader.
pub fn mgmt_reboot<B: Into<u8>>(dst: &mut [u8], reboot: RebootReq<B>) -> Result<usize, Error> {
    match reboot {
        RebootReq::App => {
            room(dst, 2)?.copy_from_slice(&[MgmtOp::Reboot as u8, REBOOT_MODE_APP]);
            Ok(2)
        }
        RebootReq::Bootloader(baud) => {
            let rate = baud.into();
            room(dst, 3)?.copy_from_slice(&[MgmtOp::Reboot as u8, REBOOT_MODE_BOOTLOADER, rate]);
            Ok(3)
        }
    }
}

/// MGMT ASSIGN: `sub-op(1) uid(16) new_id(1)`. The servo checks `new_id`.
pub fn mgmt_assign(dst: &mut [u8], uid: &[u8; wire::UID_LEN], new_id: Id) -> Result<usize, Error> {
    let total = 2 + wire::UID_LEN;
    let p = room(dst, total)?;
    p[0] = MgmtOp::Assign as u8;
    p[1..1 + wire::UID_LEN].copy_from_slice(uid);
    p[1 + wire::UID_LEN] = new_id.as_byte();
    Ok(total)
}

/// MGMT CAL: `sub-op(1) gap_us(2 LE) gaps(1)`. `BadArg` for a zero in
/// either field, which the parser rejects too.
pub fn mgmt_cal(dst: &mut [u8], gap_us: u16, gaps: u8) -> Result<usize, Error> {
    if gap_us == 0 || gaps == 0 {
        return Err(Error::BadArg);
    }
    let p = room(dst, 4)?;
    p[0] = MgmtOp::Cal as u8;
    p[1..3].copy_from_slice(&gap_us.to_le_bytes());
    p[3] = gaps;
    Ok(4)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bytes::FrameBytes;
    use crate::frame::{AssignReq, CalReq, EnumReq, MgmtReq, ProfileReq, ReadReq, WriteReq};
    use crate::group;

    /// A device's own rate type with three indexes, so it refuses index 3.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    enum Rate {
        Slow,
        Mid,
        Fast,
    }

    impl TryFrom<u8> for Rate {
        type Error = ();
        fn try_from(b: u8) -> Result<Self, ()> {
            match b {
                0 => Ok(Rate::Slow),
                1 => Ok(Rate::Mid),
                2 => Ok(Rate::Fast),
                _ => Err(()),
            }
        }
    }

    impl From<Rate> for u8 {
        fn from(r: Rate) -> u8 {
            r as u8
        }
    }

    fn fb(b: &[u8]) -> FrameBytes<'_> {
        FrameBytes::from(b)
    }

    #[test]
    fn read_round_trips_and_matches_vector() {
        let mut b = [0u8; 8];
        let n = read(&mut b, 0x0200, 8).unwrap();
        // The READ test vector's payload bytes.
        assert_eq!(&b[..n], &[0x00, 0x02, 0x08, 0x00]);
        let r = ReadReq::parse(fb(&b[..n])).unwrap();
        assert_eq!((r.addr, r.count), (0x0200, 8));
    }

    #[test]
    fn read_profile_round_trips() {
        let mut b = [0u8; 4];
        let n = read_profile(&mut b, 2).unwrap();
        assert_eq!(ProfileReq::parse(fb(&b[..n])).unwrap().slot, 2);
    }

    #[test]
    fn write_round_trips_and_matches_vector() {
        let mut b = [0u8; 16];
        let n = write(&mut b, 0x0180, &[0x2C, 0x01]).unwrap();
        // The WRITE test vector's payload bytes.
        assert_eq!(&b[..n], &[0x80, 0x01, 0x2C, 0x01]);
        let w = WriteReq::parse(fb(&b[..n])).unwrap();
        assert_eq!(w.addr, 0x0180);
        assert_eq!(w.data, fb(&[0x2C, 0x01]));
    }

    #[test]
    fn gread_uniform_round_trips() {
        let mut b = [0u8; 16];
        let ids = [Id::new(1), Id::new(2), Id::new(5)];
        let n = gread_uniform(&mut b, 0x0084, 8, &ids).unwrap();
        let g = group::GreadUniform::parse(fb(&b[..n])).unwrap();
        assert_eq!((g.addr, g.count), (0x0084, 8));
        assert!(g.ids().eq(ids));
        assert_eq!(gread_uniform(&mut b, 0x0084, 8, &[]), Err(Error::Empty));
    }

    #[test]
    fn gread_per_target_round_trips() {
        let mut b = [0u8; 16];
        let ts = [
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
        let n = gread_per_target(&mut b, &ts).unwrap();
        let g = group::GreadPerTarget::parse(fb(&b[..n])).unwrap();
        assert!(g.iter().eq(ts));
        assert_eq!(gread_per_target(&mut b, &[]), Err(Error::Empty));
    }

    #[test]
    fn gread_profile_forms_round_trip() {
        let mut b = [0u8; 16];
        let ids = [Id::new(1), Id::new(5)];
        let n = gread_profile_uniform(&mut b, 2, &ids).unwrap();
        let g = group::GreadProfileUniform::parse(fb(&b[..n])).unwrap();
        assert_eq!(g.slot, 2);
        assert!(g.ids().eq(ids));

        let ts = [
            GreadProfileTarget {
                id: Id::new(10),
                slot: 0,
            },
            GreadProfileTarget {
                id: Id::new(20),
                slot: 3,
            },
        ];
        let n = gread_profile_per_target(&mut b, &ts).unwrap();
        let g = group::GreadProfilePerTarget::parse(fb(&b[..n])).unwrap();
        assert!(g.iter().eq(ts));
    }

    #[test]
    fn gwrite_uniform_round_trips() {
        let mut b = [0u8; 32];
        let mut w = GwriteUniformBuilder::new(&mut b, 0x0180, 4).unwrap();
        w.push(Id::new(1), &[1, 2, 3, 4]).unwrap();
        w.push(Id::new(2), &[5, 6, 7, 8]).unwrap();
        let n = w.finish().unwrap();
        let g = group::GwriteUniform::parse(fb(&b[..n])).unwrap();
        assert_eq!((g.addr, g.count), (0x0180, 4));
        assert_eq!(g.find(Id::new(2)), Some(fb(&[5, 6, 7, 8])));
    }

    #[test]
    fn gwrite_uniform_gates_mirror_the_parser() {
        let mut b = [0u8; 32];
        // count 0 has no stride; wrong-length data breaks it; a bare head
        // would parse as ragged/empty.
        assert_eq!(
            GwriteUniformBuilder::new(&mut b, 0, 0).err(),
            Some(Error::BadArg)
        );
        let mut w = GwriteUniformBuilder::new(&mut b, 0, 4).unwrap();
        assert_eq!(w.push(Id::new(1), &[1, 2]), Err(Error::WrongLen));
        assert_eq!(w.finish(), Err(Error::Empty));
    }

    #[test]
    fn gwrite_per_target_round_trips() {
        let mut b = [0u8; 32];
        let mut w = GwritePerTargetBuilder::new(&mut b);
        w.push(Id::new(3), 0x0000, &[0xAA, 0xBB]).unwrap();
        w.push(Id::new(4), 0x0100, &[1, 2, 3, 4]).unwrap();
        let n = w.finish().unwrap();
        let g = group::GwritePerTarget::parse(fb(&b[..n])).unwrap();
        assert_eq!(g.find(Id::new(4)).unwrap().data, fb(&[1, 2, 3, 4]));
        assert_eq!(
            GwritePerTargetBuilder::new(&mut b).finish(),
            Err(Error::Empty)
        );
    }

    #[test]
    fn mgmt_forms_round_trip() {
        let mut b = [0u8; 24];

        let n = mgmt_save(&mut b).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!((m.op, m.args), (MgmtOp::Save, fb(&[])));
        let n = mgmt_factory(&mut b).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!((m.op, m.args), (MgmtOp::Factory, fb(&[])));
        assert_eq!(mgmt_save(&mut []), Err(Error::NoRoom));
        assert_eq!(mgmt_factory(&mut []), Err(Error::NoRoom));

        let mut prefix = [0u8; wire::UID_LEN];
        prefix[0] = 0b0000_0101;
        let n = mgmt_enum(&mut b, 3, &prefix).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        let e = EnumReq::parse(m.args).unwrap();
        assert_eq!(e.prefix_len, 3);
        assert_eq!(e.prefix, fb(&prefix[..1]));
        assert_eq!(mgmt_enum(&mut b, 129, &prefix), Err(Error::BadArg));

        let uid = [7u8; wire::UID_LEN];
        let n = mgmt_assign(&mut b, &uid, Id::new(9)).unwrap();
        let a = AssignReq::parse(MgmtReq::parse(fb(&b[..n])).unwrap().args).unwrap();
        assert_eq!((a.uid, a.new_id), (fb(&uid), Id::new(9)));

        let n = mgmt_cal(&mut b, 400, 8).unwrap();
        let c = CalReq::parse(MgmtReq::parse(fb(&b[..n])).unwrap().args).unwrap();
        assert_eq!((c.gap_us, c.gaps), (400, 8));
        assert_eq!(mgmt_cal(&mut b, 0, 8), Err(Error::BadArg));
        assert_eq!(mgmt_cal(&mut b, 400, 0), Err(Error::BadArg));

        for r in [RebootReq::App, RebootReq::Bootloader(Rate::Fast)] {
            let n = mgmt_reboot(&mut b, r).unwrap();
            let m = MgmtReq::parse(fb(&b[..n])).unwrap();
            assert_eq!(m.op, MgmtOp::Reboot);
            assert_eq!(RebootReq::parse(m.args), Some(r));
        }
        for r in [RebootReq::App, RebootReq::Bootloader(0xA5u8)] {
            let n = mgmt_reboot(&mut b, r).unwrap();
            let m = MgmtReq::parse(fb(&b[..n])).unwrap();
            assert_eq!(RebootReq::parse(m.args), Some(r));
        }
    }

    #[test]
    fn reboot_args_name_the_mode_and_the_bootloader_rate() {
        assert_eq!(RebootReq::<Rate>::parse(fb(&[0])), Some(RebootReq::App));
        assert_eq!(
            RebootReq::parse(fb(&[1, 2])),
            Some(RebootReq::Bootloader(Rate::Fast))
        );
        for bad in [&[][..], &[1], &[1, 3], &[0, 0], &[2, 0], &[1, 2, 0]] {
            assert_eq!(RebootReq::<Rate>::parse(fb(bad)), None, "{bad:?}");
        }
    }

    #[test]
    fn reboot_with_plain_u8_takes_any_index() {
        let mut b = [0u8; 4];
        assert_eq!(mgmt_reboot(&mut b, RebootReq::Bootloader(0xFFu8)), Ok(3));
        assert_eq!(b[..3], [MgmtOp::Reboot as u8, 1, 0xFF]);
        assert_eq!(mgmt_reboot(&mut b, RebootReq::<u8>::App), Ok(2));
        assert_eq!(b[..2], [MgmtOp::Reboot as u8, 0]);
        assert_eq!(
            RebootReq::<u8>::parse(fb(&[1, 0xFF])),
            Some(RebootReq::Bootloader(0xFF))
        );
        assert_eq!(RebootReq::<u8>::parse(fb(&[0])), Some(RebootReq::App));
        for bad in [&[][..], &[1], &[0, 0], &[2, 0], &[1, 0, 0]] {
            assert_eq!(RebootReq::<u8>::parse(fb(bad)), None, "{bad:?}");
        }
        assert_eq!(
            mgmt_reboot(&mut b[..2], RebootReq::Bootloader(1u8)),
            Err(Error::NoRoom)
        );
    }

    #[test]
    fn builders_hold_the_payload_ceiling() {
        // 250 ids would build a 254 B payload - past the payload ceiling even
        // in a roomier buffer.
        let mut b = [0u8; 300];
        let ids = [Id::new(1); 250];
        assert_eq!(gread_uniform(&mut b, 0, 2, &ids), Err(Error::NoRoom));
        // One shy of the full unicast space fits: 4 + 248 = 252.
        assert_eq!(gread_uniform(&mut b, 0, 2, &ids[..248]), Ok(252));
    }
}
