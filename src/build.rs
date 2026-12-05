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
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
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

/// Builds a uniform GWRITE: an `addr(2) count(1)` head, then one
/// [`push`](Self::push) per `[id(1) data(count)]` entry. The data of every
/// entry is `count` bytes.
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

/// Builds a PER_TARGET GWRITE: one [`push`](Self::push) per `[id(1) addr(2)
/// count(1) data(count)]` entry. Each entry has its own address and length.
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
    use crate::frame::{
        AssignReq, CalReq, EnumReq, MgmtReq, PayloadError, ProfileReq, ReadReq, WriteReq,
    };
    use crate::group;

    /// A device's own rate type, as a `mgmt_reboot` caller would have one.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    enum Rate {
        Slow,
        Fast,
    }

    impl TryFrom<u8> for Rate {
        type Error = ();
        fn try_from(b: u8) -> Result<Self, ()> {
            match b {
                0 => Ok(Rate::Slow),
                2 => Ok(Rate::Fast),
                _ => Err(()),
            }
        }
    }

    impl From<Rate> for u8 {
        fn from(r: Rate) -> u8 {
            match r {
                Rate::Slow => 0,
                Rate::Fast => 2,
            }
        }
    }

    fn fb(b: &[u8]) -> FrameBytes<'_> {
        FrameBytes::from(b)
    }

    /// Runs `build` on a buffer of exactly the payload's size, and on one a
    /// byte shorter, which must be refused with nothing written.
    fn exact_fit(len: usize, build: impl Fn(&mut [u8]) -> Result<usize, Error>) {
        let mut b = [0xEE; 300];
        assert_eq!(build(&mut b[..len]), Ok(len));
        assert_eq!(b[len], 0xEE, "a byte past the payload was written");
        let mut short = [0xEE; 300];
        assert_eq!(build(&mut short[..len - 1]), Err(Error::NoRoom));
        assert_eq!(short, [0xEE; 300], "a refused build wrote bytes");
    }

    #[test]
    fn read_round_trips_and_matches_vector() {
        let mut b = [0u8; 8];
        let n = read(&mut b, 0x0200, 8).unwrap();
        // The READ test vector's payload bytes.
        assert_eq!(&b[..n], &[0x00, 0x02, 0x08, 0x00]);
        let r = ReadReq::parse(fb(&b[..n])).unwrap();
        assert_eq!((r.addr, r.count), (0x0200, 8));
        exact_fit(4, |d| read(d, 0x0200, 8));
    }

    #[test]
    fn read_profile_round_trips() {
        let mut b = [0u8; 4];
        let n = read_profile(&mut b, 2).unwrap();
        assert_eq!(ProfileReq::parse(fb(&b[..n])).unwrap().slot, 2);
        exact_fit(1, |d| read_profile(d, 2));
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
        exact_fit(4, |d| write(d, 0x0180, &[0x2C, 0x01]));
        // A WRITE of no bytes is the address alone.
        assert_eq!(write(&mut b, 0x0180, &[]), Ok(2));
    }

    #[test]
    fn write_holds_the_payload_limit() {
        let mut b = [0u8; 300];
        assert_eq!(write(&mut b, 0, &[0; 250]), Ok(252));
        assert_eq!(write(&mut b, 0, &[0; 251]), Err(Error::NoRoom));
    }

    #[test]
    fn gread_uniform_round_trips() {
        let mut b = [0u8; 16];
        let ids = [Id::new(1), Id::new(2), Id::new(5)];
        let n = gread_uniform(&mut b, 0x0084, 8, &ids).unwrap();
        let g = group::GreadUniform::parse(fb(&b[..n])).unwrap();
        assert_eq!((g.addr, g.count), (0x0084, 8));
        assert!(g.ids().eq(ids));
        exact_fit(7, |d| gread_uniform(d, 0x0084, 8, &ids));
        // No ID is an argument error, whatever the room.
        assert_eq!(gread_uniform(&mut b, 0x0084, 8, &[]), Err(Error::Empty));
        assert_eq!(gread_uniform(&mut [], 0x0084, 8, &[]), Err(Error::Empty));
        assert_eq!(
            group::GreadUniform::parse(fb(&b[..4])),
            Err(PayloadError::Malformed)
        );
    }

    #[test]
    fn gread_uniform_holds_the_payload_limit() {
        // 248 IDs fill the payload, which is every unicast address but one.
        let mut b = [0u8; 300];
        let ids = [Id::new(1); 249];
        assert_eq!(gread_uniform(&mut b, 0, 2, &ids[..248]), Ok(252));
        assert_eq!(gread_uniform(&mut b, 0, 2, &ids), Err(Error::NoRoom));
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
        exact_fit(10, |d| gread_per_target(d, &ts));
        assert_eq!(gread_per_target(&mut b, &[]), Err(Error::Empty));
    }

    #[test]
    fn gread_per_target_holds_the_payload_limit() {
        // 50 targets of 5 bytes fit, the number the spec gives.
        let mut b = [0u8; 300];
        let t = GreadTarget {
            id: Id::new(1),
            addr: 0,
            count: 1,
        };
        assert_eq!(gread_per_target(&mut b, &[t; 50]), Ok(250));
        assert_eq!(gread_per_target(&mut b, &[t; 51]), Err(Error::NoRoom));
    }

    #[test]
    fn gread_profile_forms_round_trip() {
        let mut b = [0u8; 16];
        let ids = [Id::new(1), Id::new(5)];
        let n = gread_profile_uniform(&mut b, 2, &ids).unwrap();
        let g = group::GreadProfileUniform::parse(fb(&b[..n])).unwrap();
        assert_eq!(g.slot, 2);
        assert!(g.ids().eq(ids));
        exact_fit(3, |d| gread_profile_uniform(d, 2, &ids));
        assert_eq!(gread_profile_uniform(&mut b, 2, &[]), Err(Error::Empty));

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
        exact_fit(4, |d| gread_profile_per_target(d, &ts));
        assert_eq!(gread_profile_per_target(&mut b, &[]), Err(Error::Empty));
    }

    #[test]
    fn gread_profile_forms_hold_the_payload_limit() {
        let mut b = [0u8; 300];
        let ids = [Id::new(1); 252];
        assert_eq!(gread_profile_uniform(&mut b, 0, &ids[..251]), Ok(252));
        assert_eq!(gread_profile_uniform(&mut b, 0, &ids), Err(Error::NoRoom));
        let t = GreadProfileTarget {
            id: Id::new(1),
            slot: 0,
        };
        assert_eq!(gread_profile_per_target(&mut b, &[t; 126]), Ok(252));
        assert_eq!(
            gread_profile_per_target(&mut b, &[t; 127]),
            Err(Error::NoRoom)
        );
    }

    #[test]
    fn gwrite_uniform_round_trips() {
        let mut b = [0u8; 32];
        let mut w = GwriteUniformBuilder::new(&mut b, 0x0180, 4).unwrap();
        w.push(Id::new(1), &[1, 2, 3, 4]).unwrap();
        w.push(Id::new(2), &[5, 6, 7, 8]).unwrap();
        let n = w.finish().unwrap();
        assert_eq!(n, 13);
        let g = group::GwriteUniform::parse(fb(&b[..n])).unwrap();
        assert_eq!((g.addr, g.count), (0x0180, 4));
        assert_eq!(g.find(Id::new(1)), Some(fb(&[1, 2, 3, 4])));
        assert_eq!(g.find(Id::new(2)), Some(fb(&[5, 6, 7, 8])));
    }

    /// The builder refuses each payload the parser rejects.
    #[test]
    fn gwrite_uniform_refuses_what_the_parser_rejects() {
        let mut b = [0u8; 32];
        // A zero count.
        assert_eq!(
            GwriteUniformBuilder::new(&mut b, 0, 0).err(),
            Some(Error::BadArg)
        );
        assert_eq!(
            group::GwriteUniform::parse(fb(&[0, 0, 0, 1, 2])),
            Err(PayloadError::Malformed)
        );
        // No room for the head.
        assert_eq!(
            GwriteUniformBuilder::new(&mut b[..2], 0, 4).err(),
            Some(Error::NoRoom)
        );
        // Data that is not `count` bytes.
        let mut w = GwriteUniformBuilder::new(&mut b, 0, 4).unwrap();
        assert_eq!(w.push(Id::new(1), &[1, 2]), Err(Error::WrongLen));
        assert_eq!(
            group::GwriteUniform::parse(fb(&[0, 0, 4, 1, 1, 2])),
            Err(PayloadError::Malformed)
        );
        // A head with no entry.
        assert_eq!(w.finish(), Err(Error::Empty));
        assert_eq!(
            group::GwriteUniform::parse(fb(&[0, 0, 4])),
            Err(PayloadError::Malformed)
        );
    }

    #[test]
    fn gwrite_uniform_push_writes_nothing_when_it_refuses() {
        // Room for the head and one entry of 4 bytes.
        let mut b = [0xEE; 16];
        let mut w = GwriteUniformBuilder::new(&mut b[..8], 0x0180, 4).unwrap();
        assert_eq!(w.push(Id::new(1), &[1, 2, 3]), Err(Error::WrongLen));
        w.push(Id::new(1), &[1, 2, 3, 4]).unwrap();
        assert_eq!(w.push(Id::new(2), &[5, 6, 7, 8]), Err(Error::NoRoom));
        // The builder is still good after a refused push.
        assert_eq!(w.finish(), Ok(8));
        assert_eq!(b[..8], [0x80, 0x01, 4, 1, 1, 2, 3, 4]);
        assert_eq!(b[8..], [0xEE; 8]);
    }

    #[test]
    fn gwrite_uniform_holds_the_payload_limit() {
        // 49 entries of 4 bytes fit, the number the spec gives.
        let mut b = [0u8; 300];
        let mut w = GwriteUniformBuilder::new(&mut b, 0, 4).unwrap();
        for _ in 0..49 {
            w.push(Id::new(1), &[0; 4]).unwrap();
        }
        assert_eq!(w.push(Id::new(1), &[0; 4]), Err(Error::NoRoom));
        assert_eq!(w.finish(), Ok(248));
    }

    #[test]
    fn gwrite_per_target_round_trips() {
        let mut b = [0u8; 32];
        let mut w = GwritePerTargetBuilder::new(&mut b);
        w.push(Id::new(3), 0x0000, &[0xAA, 0xBB]).unwrap();
        w.push(Id::new(4), 0x0100, &[1, 2, 3, 4]).unwrap();
        let n = w.finish().unwrap();
        assert_eq!(n, 14);
        let g = group::GwritePerTarget::parse(fb(&b[..n])).unwrap();
        let t = g.find(Id::new(3)).unwrap();
        assert_eq!((t.addr, t.data), (0x0000, fb(&[0xAA, 0xBB])));
        let t = g.find(Id::new(4)).unwrap();
        assert_eq!((t.addr, t.data), (0x0100, fb(&[1, 2, 3, 4])));
        assert_eq!(
            GwritePerTargetBuilder::new(&mut b).finish(),
            Err(Error::Empty)
        );
    }

    #[test]
    fn gwrite_per_target_push_writes_nothing_when_it_refuses() {
        let mut b = [0xEE; 16];
        let mut w = GwritePerTargetBuilder::new(&mut b[..6]);
        w.push(Id::new(3), 0x0010, &[0xAA]).unwrap();
        assert_eq!(w.push(Id::new(4), 0x0100, &[]), Err(Error::NoRoom));
        assert_eq!(w.finish(), Ok(5));
        assert_eq!(b[..5], [3, 0x10, 0x00, 1, 0xAA]);
        assert_eq!(b[5..], [0xEE; 11]);
    }

    #[test]
    fn gwrite_per_target_holds_the_payload_limit() {
        let mut b = [0u8; 300];
        let mut w = GwritePerTargetBuilder::new(&mut b);
        w.push(Id::new(1), 0, &[0; 244]).unwrap();
        // 248 bytes are used. An entry of no data needs 4 more and fits,
        // and nothing fits after it.
        assert_eq!(w.push(Id::new(2), 0, &[0; 1]), Err(Error::NoRoom));
        w.push(Id::new(2), 0, &[]).unwrap();
        assert_eq!(w.push(Id::new(3), 0, &[]), Err(Error::NoRoom));
        assert_eq!(w.finish(), Ok(252));
        // One entry cannot hold more than 248 bytes of data.
        let mut w = GwritePerTargetBuilder::new(&mut b);
        assert_eq!(w.push(Id::new(1), 0, &[0; 249]), Err(Error::NoRoom));
        w.push(Id::new(1), 0, &[0; 248]).unwrap();
        assert_eq!(w.finish(), Ok(252));
    }

    #[test]
    fn mgmt_save_and_factory_have_no_args() {
        let mut b = [0u8; 4];
        let n = mgmt_save(&mut b).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!((m.op, m.args), (MgmtOp::Save, fb(&[])));
        let n = mgmt_factory(&mut b).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!((m.op, m.args), (MgmtOp::Factory, fb(&[])));
        exact_fit(1, mgmt_save);
        exact_fit(1, mgmt_factory);
    }

    #[test]
    fn mgmt_enum_round_trips() {
        let mut b = [0u8; 24];
        let mut prefix = [0u8; wire::UID_LEN];
        prefix[0] = 0b0000_0101;
        prefix[1] = 0xFF;
        let n = mgmt_enum(&mut b, 3, &prefix).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!(m.op, MgmtOp::Enum);
        let e = EnumReq::parse(m.args).unwrap();
        assert_eq!(e.prefix_len, 3);
        // Only the bytes the prefix needs are sent.
        assert_eq!(e.prefix, fb(&prefix[..1]));
        exact_fit(3, |d| mgmt_enum(d, 3, &prefix));
        // An empty prefix and a whole UID.
        assert_eq!(mgmt_enum(&mut b, 0, &prefix), Ok(2));
        assert_eq!(mgmt_enum(&mut b, 128, &prefix), Ok(18));
        let e = EnumReq::parse(MgmtReq::parse(fb(&b[..18])).unwrap().args).unwrap();
        assert_eq!(e.prefix, fb(&prefix));
        assert_eq!(mgmt_enum(&mut b, 129, &prefix), Err(Error::BadArg));
    }

    #[test]
    fn mgmt_assign_round_trips() {
        let mut b = [0u8; 24];
        let uid: [u8; wire::UID_LEN] = core::array::from_fn(|i| i as u8 + 1);
        let n = mgmt_assign(&mut b, &uid, Id::new(9)).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!(m.op, MgmtOp::Assign);
        let a = AssignReq::parse(m.args).unwrap();
        assert_eq!((a.uid, a.new_id), (fb(&uid), Id::new(9)));
        exact_fit(18, |d| mgmt_assign(d, &uid, Id::new(9)));
    }

    #[test]
    fn mgmt_cal_round_trips() {
        let mut b = [0u8; 8];
        let n = mgmt_cal(&mut b, 400, 8).unwrap();
        let m = MgmtReq::parse(fb(&b[..n])).unwrap();
        assert_eq!(m.op, MgmtOp::Cal);
        let c = CalReq::parse(m.args).unwrap();
        assert_eq!((c.gap_us, c.gaps), (400, 8));
        exact_fit(4, |d| mgmt_cal(d, 400, 8));
        assert_eq!(mgmt_cal(&mut b, 0, 8), Err(Error::BadArg));
        assert_eq!(mgmt_cal(&mut b, 400, 0), Err(Error::BadArg));
    }

    #[test]
    fn mgmt_reboot_round_trips() {
        let mut b = [0u8; 8];
        for r in [RebootReq::App, RebootReq::Bootloader(Rate::Fast)] {
            let n = mgmt_reboot(&mut b, r).unwrap();
            let m = MgmtReq::parse(fb(&b[..n])).unwrap();
            assert_eq!(m.op, MgmtOp::Reboot);
            assert_eq!(RebootReq::parse(m.args), Ok(r));
        }
        exact_fit(2, |d| mgmt_reboot(d, RebootReq::<Rate>::App));
        exact_fit(3, |d| mgmt_reboot(d, RebootReq::Bootloader(Rate::Slow)));
    }

    #[test]
    fn mgmt_reboot_with_plain_u8_writes_any_index() {
        let mut b = [0u8; 4];
        assert_eq!(mgmt_reboot(&mut b, RebootReq::Bootloader(0xFFu8)), Ok(3));
        assert_eq!(b[..3], [MgmtOp::Reboot as u8, 1, 0xFF]);
        assert_eq!(mgmt_reboot(&mut b, RebootReq::<u8>::App), Ok(2));
        assert_eq!(b[..2], [MgmtOp::Reboot as u8, 0]);
    }

    #[test]
    fn error_messages_differ() {
        extern crate std;
        use std::string::ToString;
        let all = [Error::NoRoom, Error::WrongLen, Error::Empty, Error::BadArg];
        for (i, a) in all.iter().enumerate() {
            for b in &all[i + 1..] {
                assert_ne!(a.to_string(), b.to_string());
            }
        }
    }
}
