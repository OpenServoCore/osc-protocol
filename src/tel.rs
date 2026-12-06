//! TEL stream frames and the chunk list a burst is armed with. A row is the
//! bytes of up to two chunks of the device's table, copied whole each control
//! tick. The device sets its own limits on a row and the rates a burst
//! streams at, so this module does not check them.

use core::num::NonZeroUsize;

use crate::bytes::FrameBytes;
use crate::frame::PayloadError;
use crate::wire::{Inst, ResultCode};

/// Bytes in the head of a TEL frame payload: `seq(1) flags(1) tick(2)`.
/// The rows follow it.
pub const STREAM_HEAD_LEN: usize = 4;

/// Bit 0 of the flags byte in the head: the last frame of the burst. The
/// other bits are reserved and 0.
pub const STREAM_FLAG_LAST: u8 = 1 << 0;

/// Chunks a row copies.
pub const CHUNKS_MAX: usize = 2;

/// One run of table bytes a row carries: `len` bytes from `addr`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Chunk {
    /// First table address.
    pub addr: u16,
    /// Bytes, 0 for no chunk.
    pub len: u16,
}

impl Chunk {
    /// `len` bytes from `addr`.
    pub const fn new(addr: u16, len: u16) -> Self {
        Self { addr, len }
    }
}

/// The chunks of a row, in the order a row carries them. A second chunk of
/// length 0 means the row has one chunk.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Chunks(pub [Chunk; CHUNKS_MAX]);

impl Chunks {
    /// No chunk at all, which is not a valid row.
    pub const NONE: Self = Self([Chunk::new(0, 0); CHUNKS_MAX]);

    /// A row of one chunk, `len` bytes from `addr`.
    pub const fn one(addr: u16, len: u16) -> Self {
        Self([Chunk::new(addr, len), Chunk::new(0, 0)])
    }

    /// A row of chunk `a`, then chunk `b`.
    pub const fn two(a: Chunk, b: Chunk) -> Self {
        Self([a, b])
    }

    /// Bytes in one row, the two lengths added.
    pub const fn row_bytes(&self) -> usize {
        self.0[0].len as usize + self.0[1].len as usize
    }

    /// The offset in a row of the table bytes `[addr, addr + width)`. `None`
    /// when no single chunk holds all of them. With a `width` of 0, the address
    /// one past a chunk's end also has an offset.
    pub const fn offset(&self, addr: u16, width: u16) -> Option<usize> {
        let mut at = 0;
        let mut i = 0;
        while i < CHUNKS_MAX {
            let c = self.0[i];
            if addr >= c.addr && addr as u32 + width as u32 <= c.addr as u32 + c.len as u32 {
                return Some(at + (addr - c.addr) as usize);
            }
            at += c.len as usize;
            i += 1;
        }
        None
    }

    /// The chunk list as the 8 bytes a host writes to arm a burst: `addr(2)`
    /// and `len(2)` of each chunk, little-endian.
    pub const fn to_le_bytes(&self) -> [u8; 4 * CHUNKS_MAX] {
        let [a, b] = self.0;
        let [a0, a1] = a.addr.to_le_bytes();
        let [l0, l1] = a.len.to_le_bytes();
        let [b0, b1] = b.addr.to_le_bytes();
        let [m0, m1] = b.len.to_le_bytes();
        [a0, a1, l0, l1, b0, b1, m0, m1]
    }

    /// The inverse of [`to_le_bytes`](Self::to_le_bytes).
    pub const fn from_le_bytes(b: [u8; 4 * CHUNKS_MAX]) -> Self {
        let [a0, a1, l0, l1, b0, b1, m0, m1] = b;
        let w = u16::from_le_bytes;
        Self([
            Chunk::new(w([a0, a1]), w([l0, l1])),
            Chunk::new(w([b0, b1]), w([m0, m1])),
        ])
    }
}

/// One TEL frame payload, split: the head and the rows.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StreamFrame<'a> {
    /// The frame's sequence number.
    pub seq: u8,
    /// The LAST flag: no frame of this burst follows.
    pub last: bool,
    /// The first row's `sample_tick`, low 16 bits.
    pub tick: u16,
    rows: FrameBytes<'a>,
    row_bytes: NonZeroUsize,
}

impl<'a> StreamFrame<'a> {
    /// The head and the rows of a TEL frame payload whose rows are `row_bytes`
    /// long.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] when `payload` cannot be a frame of
    /// `row_bytes` rows: it is shorter than the head, has no row, or ends in
    /// part of a row.
    pub fn parse(payload: FrameBytes<'a>, row_bytes: usize) -> Result<Self, PayloadError> {
        let row_bytes = NonZeroUsize::new(row_bytes).ok_or(PayloadError::Malformed)?;
        let rows_len = payload
            .len()
            .checked_sub(STREAM_HEAD_LEN)
            .ok_or(PayloadError::Malformed)?;
        if rows_len == 0 || rows_len % row_bytes != 0 {
            return Err(PayloadError::Malformed);
        }
        Ok(Self {
            seq: payload.get(0)?,
            last: payload.get(1)? & STREAM_FLAG_LAST != 0,
            tick: payload.u16_le_at(2)?,
            rows: payload.sub(STREAM_HEAD_LEN, rows_len)?,
            row_bytes,
        })
    }

    /// Rows in the frame.
    pub fn len(&self) -> usize {
        self.rows.len() / self.row_bytes
    }

    /// True when the frame has no row. A parsed frame always has one.
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    /// The rows in order, each the chunks' bytes back to back. A row may
    /// span the two slices of the payload.
    pub fn rows(&self) -> impl Iterator<Item = FrameBytes<'a>> + use<'a> {
        let (rows, n) = (self.rows, self.row_bytes.get());
        (0..self.len()).map_while(move |i| rows.sub(i * n, n).ok())
    }
}

/// The head of a TEL frame payload: the frame's sequence number, the LAST
/// flag and the first row's tick.
#[inline]
pub const fn stream_head(seq: u8, last: bool, tick: u16) -> [u8; STREAM_HEAD_LEN] {
    let [t0, t1] = tick.to_le_bytes();
    [seq, if last { STREAM_FLAG_LAST } else { 0 }, t0, t1]
}

/// True when the frame ends a TEL burst: a `Stream` status whose head has
/// the LAST flag.
#[inline]
pub fn stream_last(inst: Inst, payload: FrameBytes<'_>) -> bool {
    inst.result() == Some(ResultCode::Stream)
        && payload.get(1).is_ok_and(|f| f & STREAM_FLAG_LAST != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_find_a_field_inside_one_chunk() {
        let c = Chunks::two(Chunk::new(0x224, 4), Chunk::new(0x244, 8));
        assert_eq!(c.row_bytes(), 12);
        assert_eq!(c.offset(0x224, 2), Some(0));
        assert_eq!(c.offset(0x226, 2), Some(2));
        assert_eq!(c.offset(0x244, 4), Some(4));
        assert_eq!(c.offset(0x248, 4), Some(8));
        assert_eq!(c.offset(0x228, 2), None);
        assert_eq!(c.offset(0x226, 4), None, "straddles a chunk end");
        assert_eq!(Chunks::NONE.offset(0, 2), None);
        // The second chunk's bytes follow the first chunk's in a row.
        assert_eq!(Chunks::one(0x224, 4).offset(0x244, 4), None);
        assert_eq!(Chunks::one(0x224, 4).row_bytes(), 4);
    }

    #[test]
    fn chunks_round_trip_the_control_registers() {
        let c = Chunks::two(Chunk::new(0x224, 6), Chunk::new(0x23E, 2));
        let b = c.to_le_bytes();
        assert_eq!(b, [0x24, 0x02, 6, 0, 0x3E, 0x02, 2, 0]);
        assert_eq!(Chunks::from_le_bytes(b), c);
    }

    /// Head [seq][flags][tick u16], then the rows: the count comes from the
    /// length alone.
    #[test]
    fn stream_frame_takes_its_row_count_from_the_length() {
        fn parse(p: &[u8], row_bytes: usize) -> Result<StreamFrame<'_>, PayloadError> {
            StreamFrame::parse(FrameBytes::from(p), row_bytes)
        }
        let p = [0x42, STREAM_FLAG_LAST, 0x34, 0x12, 1, 0, 2, 0, 3, 0];
        let f = parse(&p, 2).expect("a frame");
        assert_eq!((f.seq, f.last, f.tick, f.len()), (0x42, true, 0x1234, 3));
        let mut rows = f.rows();
        assert_eq!(rows.next(), Some(FrameBytes::from(&[1, 0][..])));
        assert_eq!(rows.nth(1), Some(FrameBytes::from(&[3, 0][..])));
        assert_eq!(rows.next(), None);
        let mut more = p;
        more[1] = 0;
        assert!(!parse(&more, 2).expect("a frame").last);
        // Only bit 0 of the flags byte is the LAST flag.
        more[1] = 0xFE;
        assert!(!parse(&more, 2).expect("a frame").last);
        assert!(parse(&p, 4).is_err(), "a ragged remainder");
        assert!(parse(&p[..4], 2).is_err(), "no row");
        assert!(parse(&p[..3], 2).is_err(), "no head");
        assert!(parse(&p, 0).is_err());
    }

    /// A payload that wraps a ring parses the same at every split, and a row
    /// can span the seam.
    #[test]
    fn stream_frame_reads_across_the_seam() {
        let p = [7, 0, 0x34, 0x12, 1, 2, 3, 4, 5, 6];
        let whole = StreamFrame::parse(FrameBytes::from(&p[..]), 3).expect("a frame");
        for k in 0..=p.len() {
            let f = StreamFrame::parse(FrameBytes::new(&p[..k], &p[k..]), 3).expect("a frame");
            assert_eq!((f.seq, f.last, f.tick, f.len()), (7, false, 0x1234, 2));
            assert!(f.rows().eq(whole.rows()), "split at {k}");
            assert!(f.rows().flat_map(|r| r.bytes()).eq(1..=6), "split at {k}");
        }
    }

    #[test]
    fn head_carries_seq_flags_and_the_stamp() {
        assert_eq!(
            stream_head(0x42, true, 0x1234),
            [0x42, STREAM_FLAG_LAST, 0x34, 0x12]
        );
        assert_eq!(stream_head(1, false, 2), [1, 0, 2, 0]);
    }

    /// The host detects the burst end from the head the servo encodes.
    #[test]
    fn stream_last_reads_the_encoded_last_flag() {
        let inst = Inst::status(ResultCode::Stream, false);
        assert!(stream_last(
            inst,
            FrameBytes::from(&stream_head(0, true, 0)[..])
        ));
        assert!(!stream_last(
            inst,
            FrameBytes::from(&stream_head(0, false, 0)[..])
        ));
    }

    #[test]
    fn stream_last_detects_the_burst_end() {
        use crate::wire::Opcode;
        let s = Inst::status(ResultCode::Stream, false);
        assert!(stream_last(
            s,
            FrameBytes::from(&[0u8, STREAM_FLAG_LAST][..])
        ));
        assert!(!stream_last(s, FrameBytes::from(&[0u8, 0x02][..])));
        assert!(!stream_last(s, FrameBytes::from(&[0u8][..])));
        assert!(!stream_last(
            Inst::status(ResultCode::Ok, false),
            FrameBytes::from(&[0u8, STREAM_FLAG_LAST][..])
        ));
        assert!(!stream_last(
            Inst::instruction(Opcode::Ping, 0),
            FrameBytes::from(&[0u8, STREAM_FLAG_LAST][..])
        ));
    }
}
