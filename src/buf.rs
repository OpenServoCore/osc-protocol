//! The buffer a frame is built in. A servo builds its status frames in one,
//! and a host its instructions.

use crate::build::Error;
use crate::crc;
use crate::wire::{self, Id, Inst};

/// A frame under construction: `[0x00][ID][LEN][INST][payload][CRC][CRC]`.
/// That is the layout of a received frame, with the `0x00` at offset 0
/// standing for the break. `N` is the largest frame the buffer holds, the
/// `0x00` byte included.
///
/// The buffer is aligned to 4 bytes, for a chip whose CRC unit or DMA reads
/// it in words.
#[repr(C, align(4))]
#[derive(Debug)]
pub struct FrameBuf<const N: usize> {
    bytes: [u8; N],
}

impl<const N: usize> FrameBuf<N> {
    /// Bytes of a frame with an empty payload: the `0x00` byte, `ID`, `LEN`,
    /// `INST` and the CRC.
    const MIN: usize = 6;

    /// A zeroed buffer. An `N` below 6 fails to build. `cargo check` does
    /// not report it, because the check runs when the code is generated.
    ///
    /// ```compile_fail
    /// let buf = osc_protocol::buf::FrameBuf::<5>::new();
    /// ```
    #[inline]
    pub const fn new() -> Self {
        const { assert!(N >= Self::MIN) }
        Self { bytes: [0; N] }
    }

    /// Writes the `0x00` byte, `ID` and `INST`. `LEN` stays 0 until
    /// [`finish`](Self::finish).
    #[inline]
    pub fn start(&mut self, id: Id, inst: Inst) {
        self.bytes[0] = wire::ANCHOR_BYTE;
        self.bytes[1] = id.as_byte();
        self.bytes[2] = 0;
        self.bytes[3] = inst.as_byte();
    }

    /// The payload region, which leaves room for the CRC.
    #[inline]
    pub fn payload_mut(&mut self) -> &mut [u8] {
        &mut self.bytes[4..N - 2]
    }

    /// Writes `LEN` for a payload of `payload_len` bytes and returns the
    /// frame, which still needs its CRC. `NoRoom` when the payload is over
    /// [`wire::MAX_PAYLOAD`] or does not fit `N`.
    #[inline]
    pub fn finish(&mut self, payload_len: usize) -> Result<Unsealed<'_>, Error> {
        if payload_len > wire::MAX_PAYLOAD as usize {
            return Err(Error::NoRoom);
        }
        let frame = self
            .bytes
            .get_mut(..Self::MIN + payload_len)
            .ok_or(Error::NoRoom)?;
        frame[2] = wire::len_for(payload_len as u8);
        Ok(Unsealed { frame })
    }

    /// The bytes that `LEN` names, from the `0x00` byte to the CRC. This is
    /// the whole frame once [`finish`](Self::finish) has run and the CRC is
    /// set. A sender puts a break on the wire and then `frame()[1..]`.
    #[inline]
    pub fn frame(&self) -> &[u8] {
        let end = wire::footprint(self.bytes[2]).min(N);
        &self.bytes[..end]
    }

    /// The raw storage, for a driver that lays the frame out by itself.
    #[inline]
    pub fn bytes(&self) -> &[u8; N] {
        &self.bytes
    }

    /// The raw storage, mutable. After a write through it, keeping the
    /// frame layout correct is up to the caller.
    #[inline]
    pub fn bytes_mut(&mut self) -> &mut [u8; N] {
        &mut self.bytes
    }
}

impl<const N: usize> Default for FrameBuf<N> {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

/// A finished frame that still needs its CRC. [`FrameBuf::finish`] returns
/// it.
#[derive(Debug)]
#[must_use = "the frame has no CRC until `seal` or `set_crc` is called"]
pub struct Unsealed<'a> {
    frame: &'a mut [u8],
}

impl<'a> Unsealed<'a> {
    /// The bytes the CRC covers, from the `0x00` byte through the payload.
    /// A hardware CRC unit is fed these.
    #[inline]
    pub fn covered(&self) -> &[u8] {
        let end = self.frame.len().saturating_sub(2);
        &self.frame[..end]
    }

    /// Writes `crc` little-endian after the covered bytes and returns the
    /// frame.
    #[inline]
    pub fn set_crc(self, crc: u16) -> &'a [u8] {
        if let Some(tail) = self.frame.last_chunk_mut::<2>() {
            *tail = crc.to_le_bytes();
        }
        self.frame
    }

    /// Computes the CRC in software, writes it and returns the frame. A
    /// chip with a CRC unit calls [`set_crc`](Self::set_crc) with its own
    /// result instead.
    #[inline]
    pub fn seal(self) -> &'a [u8] {
        let crc = crc::checksum(self.covered());
        self.set_crc(crc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{Opcode, ResultCode};

    #[test]
    fn ping_vector() {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
        assert_eq!(
            b.finish(0).unwrap().seal(),
            &[0x00, 0x01, 0x03, 0x10, 0x50, 0xFC]
        );
    }

    #[test]
    fn write_vector() {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(5), Inst::instruction(Opcode::Write, 0));
        let pl = b.payload_mut();
        pl[..2].copy_from_slice(&0x0180u16.to_le_bytes());
        pl[2] = 0x2C;
        pl[3] = 0x01;
        assert_eq!(
            b.finish(4).unwrap().seal(),
            &[0x00, 0x05, 0x07, 0x30, 0x80, 0x01, 0x2C, 0x01, 0xB1, 0xB3]
        );
    }

    #[test]
    fn read_vector() {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(3), Inst::instruction(Opcode::Read, 0));
        let pl = b.payload_mut();
        pl[..2].copy_from_slice(&0x0200u16.to_le_bytes());
        pl[2..4].copy_from_slice(&8u16.to_le_bytes());
        assert_eq!(
            b.finish(4).unwrap().seal(),
            &[0x00, 0x03, 0x07, 0x20, 0x00, 0x02, 0x08, 0x00, 0x15, 0x70]
        );
    }

    #[test]
    fn write_odd_payload_vector() {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(2), Inst::instruction(Opcode::Write, 0));
        let pl = b.payload_mut();
        pl[..2].copy_from_slice(&0x0100u16.to_le_bytes());
        pl[2] = 0xAA;
        let frame = b.finish(3).unwrap().seal();
        assert_eq!(
            frame,
            &[0x00, 0x02, 0x06, 0x30, 0x00, 0x01, 0xAA, 0x07, 0x0D]
        );
    }

    #[test]
    fn finish_refuses_a_payload_that_does_not_fit() {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
        assert_eq!(b.payload_mut().len(), 10);
        assert_eq!(b.finish(11).err(), Some(Error::NoRoom));
        assert_eq!(b.finish(10).unwrap().seal().len(), 16);

        // The payload limit holds in a buffer with more room.
        let mut big = FrameBuf::<300>::new();
        big.start(Id::new(1), Inst::instruction(Opcode::Write, 0));
        assert_eq!(big.finish(253).err(), Some(Error::NoRoom));
        assert_eq!(big.finish(252).unwrap().seal().len(), 258);
        assert_eq!(big.frame().len(), 258);
        assert_eq!(big.frame()[2], 255);
    }

    #[test]
    fn smallest_buffer_holds_an_empty_frame() {
        let mut b = FrameBuf::<6>::new();
        b.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
        assert!(b.payload_mut().is_empty());
        assert_eq!(b.finish(1).err(), Some(Error::NoRoom));
        assert_eq!(
            b.finish(0).unwrap().seal(),
            &[0x00, 0x01, 0x03, 0x10, 0x50, 0xFC]
        );
    }

    #[test]
    fn set_crc_takes_a_crc_from_outside() {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
        let f = b.finish(0).unwrap();
        assert_eq!(f.covered(), &[0x00, 0x01, 0x03, 0x10]);
        assert_eq!(f.set_crc(0xFC50), &[0x00, 0x01, 0x03, 0x10, 0x50, 0xFC]);
        assert_eq!(b.frame(), &[0x00, 0x01, 0x03, 0x10, 0x50, 0xFC]);
    }

    #[test]
    fn frame_never_reads_past_the_buffer() {
        let mut b = FrameBuf::<8>::new();
        b.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
        // Before `finish`, `LEN` is 0 and there is no frame yet.
        assert_eq!(b.frame().len(), 3);
        b.bytes_mut()[2] = 0xFF;
        assert_eq!(b.frame().len(), 8);
    }

    #[test]
    fn a_new_buffer_is_zeroed() {
        assert_eq!(FrameBuf::<12>::new().bytes(), &[0u8; 12]);
        assert_eq!(FrameBuf::<12>::default().bytes(), &[0u8; 12]);
    }

    #[test]
    fn start_writes_the_anchor_id_and_inst() {
        let mut b = FrameBuf::<8>::new();
        *b.bytes_mut() = [0xEE; 8];
        b.start(Id::new(7), Inst::status(ResultCode::Range, true));
        assert_eq!(b.bytes()[..4], [0x00, 0x07, 0x00, 0x89]);
    }
}
