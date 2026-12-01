//! The header of a received frame and the payload parsers of READ, WRITE and
//! MGMT. The parsers borrow the frame's bytes and copy nothing.

use core::fmt;

use crate::bytes::FrameBytes;
use crate::wire::{self, Id, Inst, MgmtOp};

/// Why a header is refused. A frame with such a header is dropped and gets
/// no reply.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum FrameError {
    /// `LEN` is below 3, too short for `INST` and the CRC.
    ShortLen,
    /// `ID` is neither a unicast address nor broadcast.
    BadId,
    /// An instruction frame with opcode 0.
    BadOpcode,
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            FrameError::ShortLen => "LEN is below 3",
            FrameError::BadId => "ID is neither a unicast address nor broadcast",
            FrameError::BadOpcode => "an instruction frame with opcode 0",
        })
    }
}

impl core::error::Error for FrameError {}

/// The four fixed bytes at a frame anchor: the break's `0x00` ring byte, then
/// `ID`, `LEN`, `INST`. All fields are `u8`-transparent, so the struct
/// is four bytes at alignment 1 and any bit pattern is a valid `Header`.
#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Header {
    /// The anchor byte: the break's `0x00` in a receive buffer, and
    /// [`wire::ANCHOR_BYTE`] in a send buffer.
    pub anchor: u8,
    /// The address byte.
    pub id: Id,
    /// `INST` + payload + CRC bytes.
    pub len: u8,
    /// The packed instruction or status byte.
    pub inst: Inst,
}

// `Header::from_bytes` casts a `[u8; 4]` to a `Header`.
const _: () = assert!(size_of::<Header>() == Header::SIZE && align_of::<Header>() == 1);

impl Header {
    /// Bytes in a header, the anchor byte included.
    pub const SIZE: usize = 4;

    /// The header over the first four bytes of a frame.
    #[inline]
    pub fn from_bytes(b: &[u8; 4]) -> &Header {
        // SAFETY: `Header` is 4 bytes at alignment 1 (asserted below) and
        // every bit pattern is a valid one. The borrow lives as long as `b`.
        unsafe { &*(b.as_ptr() as *const Header) }
    }

    /// Checks that `LEN` is at least 3, that `ID` is a unicast address or
    /// broadcast, and that an instruction has an opcode. It does not look at the
    /// anchor byte, the reserved bits or the result code of a status.
    pub fn validate(&self) -> Result<(), FrameError> {
        if self.len < 3 {
            return Err(FrameError::ShortLen);
        }
        if !self.id.is_valid() {
            return Err(FrameError::BadId);
        }
        if !self.inst.is_status() && self.inst.opcode().is_none() {
            return Err(FrameError::BadOpcode);
        }
        Ok(())
    }

    /// Ring bytes from the anchor to the frame's end, exclusive.
    #[inline]
    pub fn frame_end(&self) -> usize {
        wire::footprint(self.len)
    }

    /// Bytes from the anchor up to the CRC, the span the CRC covers counted
    /// with the anchor byte ([`wire::covered_len`]).
    #[inline]
    pub fn covered_len(&self) -> usize {
        wire::covered_len(self.len)
    }

    /// Payload bytes, `LEN - 3`. It expects a header that passed
    /// [`validate`](Self::validate).
    #[inline]
    pub fn payload_len(&self) -> u8 {
        wire::payload_len(self.len)
    }
}

/// READ / GREAD span request: `addr(2) count(2)` little-endian.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ReadReq {
    /// First table address.
    pub addr: u16,
    /// Bytes to read.
    pub count: u16,
}

impl ReadReq {
    /// `None` unless the payload is exactly 4 bytes.
    #[inline]
    pub fn parse(payload: FrameBytes) -> Option<ReadReq> {
        if payload.len() != 4 {
            return None;
        }
        Some(ReadReq {
            addr: payload.u16_le_at(0)?,
            count: payload.u16_le_at(2)?,
        })
    }
}

/// READ+PROFILE request: `slot(1)`, a profile slot in place of an address
/// and a count.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ProfileReq {
    /// The profile slot to read.
    pub slot: u8,
}

impl ProfileReq {
    /// `None` unless the payload is exactly 1 byte.
    #[inline]
    pub fn parse(payload: FrameBytes) -> Option<ProfileReq> {
        if payload.len() != 1 {
            return None;
        }
        Some(ProfileReq {
            slot: payload.u8_at(0)?,
        })
    }
}

/// WRITE request: `addr(2)` little-endian, then the data bytes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct WriteReq<'a> {
    /// First table address.
    pub addr: u16,
    /// The bytes to write, borrowed from the frame. May be empty.
    pub data: FrameBytes<'a>,
}

impl<'a> WriteReq<'a> {
    /// `None` when the payload is shorter than the address.
    #[inline]
    pub fn parse(payload: FrameBytes<'a>) -> Option<WriteReq<'a>> {
        let addr = payload.u16_le_at(0)?;
        let data = payload.sub(2, payload.len().checked_sub(2)?)?;
        Some(WriteReq { addr, data })
    }
}

/// MGMT request: sub-op byte, then its args.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MgmtReq<'a> {
    /// The sub-op.
    pub op: MgmtOp,
    /// The rest of the payload, parsed by the sub-op's own type.
    pub args: FrameBytes<'a>,
}

impl<'a> MgmtReq<'a> {
    /// `None` for an empty payload or an unknown sub-op.
    #[inline]
    pub fn parse(payload: FrameBytes<'a>) -> Option<MgmtReq<'a>> {
        let op = MgmtOp::from_byte(payload.u8_at(0)?)?;
        let args = payload.sub(1, payload.len().checked_sub(1)?)?;
        Some(MgmtReq { op, args })
    }
}

/// MGMT ENUM args: `prefix_len(1)` in bits (0..=128), then the
/// `ceil(prefix_len/8)`-byte prefix, borrowed from the frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct EnumReq<'a> {
    /// Prefix length in bits.
    pub prefix_len: u8,
    /// The `ceil(prefix_len / 8)` prefix bytes.
    pub prefix: FrameBytes<'a>,
}

impl<'a> EnumReq<'a> {
    /// The longest prefix, a whole UID.
    pub const MAX_PREFIX_BITS: u8 = (wire::UID_LEN * 8) as u8;

    /// `None` when `prefix_len` is over [`MAX_PREFIX_BITS`](Self::MAX_PREFIX_BITS)
    /// or the byte count does not match it.
    #[inline]
    pub fn parse(args: FrameBytes<'a>) -> Option<EnumReq<'a>> {
        let prefix_len = args.u8_at(0)?;
        if prefix_len > Self::MAX_PREFIX_BITS {
            return None;
        }
        let n = prefix_len.div_ceil(8) as usize;
        if args.len() != 1 + n {
            return None;
        }
        Some(EnumReq {
            prefix_len,
            prefix: args.sub(1, n)?,
        })
    }

    /// True when `uid` begins with the prefix. The prefix is a stream of
    /// bits, least significant first: bit `k` is `uid[k / 8] >> (k % 8) & 1`,
    /// the order a UART sends them in. Bits past `prefix_len` are not
    /// compared.
    pub fn matches(&self, uid: &[u8; wire::UID_LEN]) -> bool {
        let mut left = self.prefix_len;
        uid.iter().zip(self.prefix.bytes()).all(|(&u, p)| {
            let mask = if left >= 8 { 0xFF } else { (1u8 << left) - 1 };
            left = left.saturating_sub(8);
            (u ^ p) & mask == 0
        })
    }
}

/// The `mode` byte of [`RebootReq::App`].
pub const REBOOT_MODE_APP: u8 = 0;
/// The `mode` byte of [`RebootReq::Bootloader`].
pub const REBOOT_MODE_BOOTLOADER: u8 = 1;

/// MGMT REBOOT args: `mode(1)`, then for the bootloader the `baud(1)` index
/// it runs at.
///
/// The device defines the rate indexes. `B` is its own rate type, and the
/// default `u8` takes any index as it is.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RebootReq<B = u8> {
    /// Restart into the application.
    App,
    /// Restart into the bootloader, running at this rate.
    Bootloader(B),
}

impl<B: TryFrom<u8>> RebootReq<B> {
    /// `None` for an unknown mode, a baud index `B` does not take, or the
    /// wrong length.
    #[inline]
    pub fn parse(args: FrameBytes<'_>) -> Option<Self> {
        match (args.len(), args.u8_at(0)?) {
            (1, REBOOT_MODE_APP) => Some(RebootReq::App),
            (2, REBOOT_MODE_BOOTLOADER) => {
                Some(RebootReq::Bootloader(B::try_from(args.u8_at(1)?).ok()?))
            }
            _ => None,
        }
    }
}

/// MGMT ASSIGN args: `uid(16) new_id(1)`. The UID is borrowed from the
/// frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AssignReq<'a> {
    /// The 16-byte UID of the servo to assign.
    pub uid: FrameBytes<'a>,
    /// The ID it takes. Its range is checked by the servo, not here.
    pub new_id: Id,
}

impl<'a> AssignReq<'a> {
    /// `None` unless the args are exactly 17 bytes.
    #[inline]
    pub fn parse(args: FrameBytes<'a>) -> Option<AssignReq<'a>> {
        if args.len() != wire::UID_LEN + 1 {
            return None;
        }
        Some(AssignReq {
            uid: args.sub(0, wire::UID_LEN)?,
            new_id: Id::new(args.u8_at(wire::UID_LEN)?),
        })
    }
}

/// MGMT CAL args: `gap_us(2)` little-endian, `gaps(1)`. The host follows the
/// frame with `gaps + 1` breaks that are `gap_us` microseconds apart, and the
/// servo calibrates its clock against them.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CalReq {
    /// Spacing between the breaks, microseconds.
    pub gap_us: u16,
    /// Gaps in the train, one less than the breaks.
    pub gaps: u8,
}

impl CalReq {
    /// `None` for the wrong length or a zero in either field.
    #[inline]
    pub fn parse(args: FrameBytes) -> Option<CalReq> {
        if args.len() != 3 {
            return None;
        }
        let gap_us = args.u16_le_at(0)?;
        let gaps = args.u8_at(2)?;
        if gap_us == 0 || gaps == 0 {
            return None;
        }
        Some(CalReq { gap_us, gaps })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{Opcode, ResultCode};

    #[test]
    fn header_over_ping_vector() {
        let h = Header::from_bytes(&[0x00, 0x01, 0x03, 0x10]);
        assert_eq!(h.anchor, 0x00);
        assert_eq!(h.id, Id::new(1));
        assert_eq!(h.len, 3);
        assert_eq!(h.inst.opcode(), Some(Opcode::Ping));
        assert_eq!(h.payload_len(), 0);
        assert_eq!(h.covered_len(), 4);
        assert_eq!(h.frame_end(), 6);
        assert_eq!(h.validate(), Ok(()));
    }

    #[test]
    fn header_payload_len() {
        // The WRITE vector with 3 payload bytes: LEN 6.
        let h = Header::from_bytes(&[0x00, 0x02, 0x06, 0x30]);
        assert_eq!(h.payload_len(), 3);
        assert_eq!(h.frame_end(), 9);
        // The largest frame.
        let h = Header::from_bytes(&[0x00, 0x02, 0xFF, 0x30]);
        assert_eq!(h.payload_len(), wire::MAX_PAYLOAD);
        assert_eq!(h.covered_len(), 256);
        assert_eq!(h.frame_end(), wire::MAX_FRAME);
    }

    fn hdr(id: u8, len: u8, inst: u8) -> Header {
        *Header::from_bytes(&[0x00, id, len, inst])
    }

    #[test]
    fn validate_rejects_a_short_len() {
        for len in 0..3 {
            let h = hdr(0x01, len, 0x10);
            assert_eq!(h.validate(), Err(FrameError::ShortLen), "{len}");
        }
        for len in 3..=u8::MAX {
            let h = hdr(0x01, len, 0x10);
            assert_eq!(h.validate(), Ok(()), "{len}");
        }
    }

    #[test]
    fn validate_rejects_every_id_that_is_not_an_address() {
        for id in 0..=u8::MAX {
            let h = hdr(id, 0x03, 0x10);
            let want = match id {
                0x01..=0xF9 | 0xFE => Ok(()),
                _ => Err(FrameError::BadId),
            };
            assert_eq!(h.validate(), want, "{id:#04X}");
        }
    }

    #[test]
    fn validate_rejects_opcode_zero_and_passes_a_status() {
        for flags in 0..=0x0F {
            let h = hdr(0x01, 0x03, flags);
            assert_eq!(h.validate(), Err(FrameError::BadOpcode), "{flags}");
        }
        // A status has no opcode, and `validate` does not look at its result
        // code: a reserved one passes, and `Inst::result` returns `None`.
        let h = hdr(0x01, 0x03, 0x80 | (31 << 2));
        assert_eq!(h.validate(), Ok(()));
        assert_eq!(h.inst.result(), None);
    }

    #[test]
    fn validate_reports_the_len_before_the_id() {
        let h = Header::from_bytes(&[0x00, 0x00, 0x02, 0x00]);
        assert_eq!(h.validate(), Err(FrameError::ShortLen));
        let h = Header::from_bytes(&[0x00, 0x00, 0x03, 0x00]);
        assert_eq!(h.validate(), Err(FrameError::BadId));
    }

    fn fb(b: &[u8]) -> FrameBytes<'_> {
        FrameBytes::from(b)
    }

    #[test]
    fn read_req_parse() {
        assert_eq!(
            ReadReq::parse(fb(&[0x00, 0x02, 0x08, 0x00])),
            Some(ReadReq {
                addr: 0x0200,
                count: 8
            })
        );
        assert_eq!(ReadReq::parse(fb(&[0x00, 0x02, 0x08])), None);
        assert_eq!(ReadReq::parse(fb(&[0, 0, 0, 0, 0])), None);
    }

    #[test]
    fn profile_req_parse() {
        assert_eq!(ProfileReq::parse(fb(&[2])), Some(ProfileReq { slot: 2 }));
        assert_eq!(ProfileReq::parse(fb(&[])), None);
        assert_eq!(ProfileReq::parse(fb(&[2, 0])), None);
    }

    #[test]
    fn write_req_parse() {
        assert_eq!(
            WriteReq::parse(fb(&[0x80, 0x01, 0x2C, 0x01])),
            Some(WriteReq {
                addr: 0x0180,
                data: fb(&[0x2C, 0x01])
            })
        );
        // Empty data is legal (>= 2 bytes = addr only).
        assert_eq!(
            WriteReq::parse(fb(&[0x00, 0x01])),
            Some(WriteReq {
                addr: 0x0100,
                data: fb(&[])
            })
        );
        assert_eq!(WriteReq::parse(fb(&[0x80])), None);
    }

    #[test]
    fn mgmt_req_parse() {
        assert_eq!(
            MgmtReq::parse(fb(&[0x02, 0xAA])),
            Some(MgmtReq {
                op: MgmtOp::Assign,
                args: fb(&[0xAA])
            })
        );
        assert_eq!(MgmtReq::parse(fb(&[])), None);
        assert_eq!(MgmtReq::parse(fb(&[0x00])), None);
    }

    #[test]
    fn cal_req_parse() {
        // 400 us gaps, 8 of them: `[0x06, 0x90, 0x01, 0x08]` MGMT payload.
        assert_eq!(
            CalReq::parse(fb(&[0x90, 0x01, 0x08])),
            Some(CalReq {
                gap_us: 400,
                gaps: 8
            })
        );
        // Wrong arg count, zero gap, zero count: no train.
        assert_eq!(CalReq::parse(fb(&[0x90, 0x01])), None);
        assert_eq!(CalReq::parse(fb(&[0x90, 0x01, 0x08, 0x00])), None);
        assert_eq!(CalReq::parse(fb(&[0x00, 0x00, 0x08])), None);
        assert_eq!(CalReq::parse(fb(&[0x90, 0x01, 0x00])), None);
    }

    #[test]
    fn enum_req_parse() {
        // Empty prefix: the tree root, matches every servo.
        assert_eq!(
            EnumReq::parse(fb(&[0])),
            Some(EnumReq {
                prefix_len: 0,
                prefix: fb(&[])
            })
        );
        // 10 bits -> 2 prefix bytes.
        let e = EnumReq::parse(fb(&[10, 0xAB, 0x03])).unwrap();
        assert_eq!(e.prefix_len, 10);
        assert_eq!(e.prefix, fb(&[0xAB, 0x03]));
        // Full 128-bit prefix.
        let mut full = [0u8; 17];
        full[0] = 128;
        for (i, b) in full[1..].iter_mut().enumerate() {
            *b = i as u8 + 1;
        }
        let e = EnumReq::parse(fb(&full)).unwrap();
        assert_eq!(e.prefix, fb(&full[1..]));
        // Split across the ring seam: the prefix spans head and tail.
        let e = EnumReq::parse(FrameBytes::new(&full[..5], &full[5..])).unwrap();
        assert_eq!(e.prefix, fb(&full[1..]));
        // A prefix_len over 128 bits, with the 17 bytes it would need.
        let mut over = [0u8; 18];
        over[0] = 129;
        assert_eq!(EnumReq::parse(fb(&over)), None);
        assert_eq!(EnumReq::parse(fb(&[129])), None);
        // A byte count that does not match prefix_len.
        assert_eq!(EnumReq::parse(fb(&[10, 0xAB])), None);
        assert_eq!(EnumReq::parse(fb(&[8, 0xAB, 0xCD])), None);
        assert_eq!(EnumReq::parse(fb(&[])), None);
    }

    #[test]
    fn uid_prefix_match_boundaries() {
        let mut uid = [0u8; 16];
        uid[0] = 0b1010_0101;
        uid[1] = 0xFF;
        uid[15] = 0x80;
        let m = |prefix_len: u8, prefix: &[u8]| {
            let prefix = fb(prefix);
            EnumReq { prefix_len, prefix }.matches(&uid)
        };
        // Length 0 matches everything.
        assert!(m(0, &[]));
        // Bit 0 is the LSB of byte 0 (LSB-first stream).
        assert!(m(1, &[0b1]));
        assert!(!m(1, &[0b0]));
        // Partial byte: only the low `rem` bits compare.
        assert!(m(3, &[0b101]));
        assert!(!m(3, &[0b111])); // bit 1 differs
        assert!(m(3, &[0b1111_1101])); // high bits past the prefix are masked off
        // Byte boundary: 8 bits = whole first byte.
        assert!(m(8, &[0b1010_0101]));
        assert!(!m(8, &[0b0010_0101]));
        // Bytes past the prefix length compare nothing.
        assert!(m(8, &[0b1010_0101, 0x00]));
        assert!(!m(9, &[0b1010_0101, 0x00]));
        // 127 bits: everything but the UID's top bit.
        let mut p = uid;
        p[15] = 0x00; // differs only in bit 127
        assert!(m(127, &p));
        assert!(!m(128, &p));
        // 128 bits: exact match, whole or split at the ring seam.
        assert!(m(128, &uid));
        let whole = EnumReq {
            prefix_len: 128,
            prefix: FrameBytes::new(&uid[..7], &uid[7..]),
        };
        assert!(whole.matches(&uid));
        let other = EnumReq {
            prefix_len: 128,
            prefix: FrameBytes::new(&p[..7], &p[7..]),
        };
        assert!(!other.matches(&uid));
    }

    #[test]
    fn assign_req_parse() {
        let mut args = [0u8; 17];
        for (i, b) in args[..16].iter_mut().enumerate() {
            *b = i as u8 + 1;
        }
        args[16] = 7;
        assert_eq!(
            AssignReq::parse(fb(&args)),
            Some(AssignReq {
                uid: fb(&args[..16]),
                new_id: Id::new(7)
            })
        );
        assert_eq!(
            AssignReq::parse(FrameBytes::new(&args[..9], &args[9..])),
            Some(AssignReq {
                uid: fb(&args[..16]),
                new_id: Id::new(7)
            })
        );
        assert_eq!(AssignReq::parse(fb(&args[..16])), None);
        assert_eq!(AssignReq::parse(fb(&[])), None);
        let mut long = [0u8; 18];
        long[..17].copy_from_slice(&args);
        assert_eq!(AssignReq::parse(fb(&long)), None);
    }

    #[test]
    fn status_frame_validates() {
        let bytes = [
            0x00,
            0x07,
            0x03,
            Inst::status(ResultCode::Ok, false).as_byte(),
        ];
        let h = Header::from_bytes(&bytes);
        assert!(h.inst.is_status());
        assert_eq!(h.inst.opcode(), None);
        assert_eq!(h.validate(), Ok(()));
    }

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

    #[test]
    fn reboot_args_name_the_mode_and_the_bootloader_rate() {
        assert_eq!(RebootReq::<Rate>::parse(fb(&[0])), Some(RebootReq::App));
        for (idx, rate) in [Rate::Slow, Rate::Mid, Rate::Fast].into_iter().enumerate() {
            assert_eq!(
                RebootReq::parse(fb(&[1, idx as u8])),
                Some(RebootReq::Bootloader(rate))
            );
        }
        for bad in [&[][..], &[1], &[1, 3], &[0, 0], &[2, 0], &[1, 2, 0]] {
            assert_eq!(RebootReq::<Rate>::parse(fb(bad)), None, "{bad:?}");
        }
    }

    #[test]
    fn reboot_with_plain_u8_takes_any_index() {
        assert_eq!(
            RebootReq::<u8>::parse(fb(&[1, 0xFF])),
            Some(RebootReq::Bootloader(0xFF))
        );
        assert_eq!(RebootReq::<u8>::parse(fb(&[0])), Some(RebootReq::App));
        for bad in [&[][..], &[1], &[0, 0], &[2, 0], &[1, 0, 0]] {
            assert_eq!(RebootReq::<u8>::parse(fb(bad)), None, "{bad:?}");
        }
    }
}
