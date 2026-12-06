//! A frame's bytes as up to two slices. A receiver that keeps frames in a ring
//! buffer reads them in place, and a frame that wraps the end of the ring is a
//! head slice and a tail slice. The tail is empty for a frame that does not
//! wrap.

use core::fmt;

/// Why a [`FrameBytes`] accessor refuses.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The offset or the range is past the end of the bytes.
    OutOfRange,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Error::OutOfRange => "offset out of range",
        })
    }
}

impl core::error::Error for Error {}

/// A frame's bytes as a head slice followed by a tail slice. No method
/// panics. An offset out of range returns [`Error::OutOfRange`].
#[derive(Copy, Clone)]
pub struct FrameBytes<'a> {
    head: &'a [u8],
    tail: &'a [u8],
}

impl<'a> FrameBytes<'a> {
    /// The bytes of `head` followed by the bytes of `tail`.
    #[inline]
    pub fn new(head: &'a [u8], tail: &'a [u8]) -> Self {
        Self { head, tail }
    }

    /// Total length of both segments.
    #[inline]
    pub fn len(&self) -> usize {
        self.head.len() + self.tail.len()
    }

    /// True when both segments are empty.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.head.is_empty() && self.tail.is_empty()
    }

    /// Byte `i`, counted over both slices.
    ///
    /// # Errors
    ///
    /// [`Error::OutOfRange`] when `i` is not below [`len`](Self::len).
    #[inline]
    pub fn get(&self, i: usize) -> Result<u8, Error> {
        let hlen = self.head.len();
        let b = if i < hlen {
            self.head.get(i)
        } else {
            self.tail.get(i - hlen)
        };
        b.copied().ok_or(Error::OutOfRange)
    }

    /// The little-endian `u16` at offset `i`.
    ///
    /// # Errors
    ///
    /// [`Error::OutOfRange`] when the two bytes at `i` are not both in range.
    #[inline]
    pub fn u16_le_at(&self, i: usize) -> Result<u16, Error> {
        Ok(u16::from_le_bytes([self.get(i)?, self.get(i + 1)?]))
    }

    /// The `len` bytes from offset `start`, which may span both slices.
    ///
    /// # Errors
    ///
    /// [`Error::OutOfRange`] when the range leaves the bytes.
    #[inline]
    pub fn sub(&self, start: usize, len: usize) -> Result<FrameBytes<'a>, Error> {
        let end = start.checked_add(len).ok_or(Error::OutOfRange)?;
        if end > self.len() {
            return Err(Error::OutOfRange);
        }
        let hlen = self.head.len();
        let range = |r: Option<&'a [u8]>| r.ok_or(Error::OutOfRange);
        if start >= hlen {
            let s = start - hlen;
            Ok(FrameBytes::new(range(self.tail.get(s..s + len))?, &[]))
        } else if end <= hlen {
            Ok(FrameBytes::new(range(self.head.get(start..end))?, &[]))
        } else {
            Ok(FrameBytes::new(
                range(self.head.get(start..))?,
                range(self.tail.get(..end - hlen))?,
            ))
        }
    }

    /// The head and the tail slice, for a caller that copies or forwards them
    /// as they are.
    #[inline]
    pub fn segments(&self) -> (&'a [u8], &'a [u8]) {
        (self.head, self.tail)
    }

    /// The bytes in order.
    #[inline]
    pub fn bytes(&self) -> impl Iterator<Item = u8> + use<'a> {
        let (head, tail) = (self.head, self.tail);
        head.iter().chain(tail.iter()).copied()
    }
}

impl<'a> From<&'a [u8]> for FrameBytes<'a> {
    #[inline]
    fn from(bytes: &'a [u8]) -> Self {
        FrameBytes::new(bytes, &[])
    }
}

#[cfg(feature = "dma-buffers")]
impl<'a> From<dma_buffers::ring::Region<'a, u8>> for FrameBytes<'a> {
    /// The bytes of a region of a DMA ring, in place. A region that wraps
    /// the end of the ring gives a head and a tail slice.
    #[inline]
    fn from(region: dma_buffers::ring::Region<'a, u8>) -> Self {
        let (head, tail) = region.segments();
        FrameBytes::new(head, tail)
    }
}

impl PartialEq for FrameBytes<'_> {
    fn eq(&self, other: &Self) -> bool {
        self.len() == other.len() && self.bytes().eq(other.bytes())
    }
}

impl Eq for FrameBytes<'_> {}

impl fmt::Debug for FrameBytes<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list().entries(self.bytes()).finish()
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for FrameBytes<'_> {
    fn format(&self, f: defmt::Formatter<'_>) {
        if self.tail.is_empty() {
            defmt::write!(f, "{=[u8]}", self.head);
            return;
        }
        defmt::write!(f, "[");
        for (i, b) in self.bytes().enumerate() {
            if i > 0 {
                defmt::write!(f, ", ");
            }
            defmt::write!(f, "{=u8}", b);
        }
        defmt::write!(f, "]");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn split_eq(full: &[u8]) {
        for k in 0..=full.len() {
            let fb = FrameBytes::new(&full[..k], &full[k..]);
            assert_eq!(fb.len(), full.len());
            assert_eq!(fb.is_empty(), full.is_empty());
            for (i, &b) in full.iter().enumerate() {
                assert_eq!(fb.get(i), Ok(b));
            }
            assert_eq!(fb.get(full.len()), Err(Error::OutOfRange));
            assert_eq!(fb, FrameBytes::from(full));
        }
    }

    #[test]
    fn accessors_are_split_invariant() {
        split_eq(&[]);
        split_eq(&[0xAA]);
        split_eq(&[1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn u16_le_across_seam() {
        let full = [0x11, 0x22, 0x33, 0x44];
        for k in 0..=full.len() {
            let fb = FrameBytes::new(&full[..k], &full[k..]);
            assert_eq!(fb.u16_le_at(0), Ok(0x2211));
            assert_eq!(fb.u16_le_at(2), Ok(0x4433));
            assert_eq!(fb.u16_le_at(3), Err(Error::OutOfRange));
            assert_eq!(fb.u16_le_at(usize::MAX), Err(Error::OutOfRange));
        }
    }

    #[test]
    fn sub_spans_seam() {
        let full = [10, 11, 12, 13, 14, 15];
        for k in 0..=full.len() {
            let fb = FrameBytes::new(&full[..k], &full[k..]);
            let s = fb.sub(1, 4).unwrap();
            assert_eq!(s, FrameBytes::from(&full[1..5]));
            assert_eq!(fb.sub(4, 3), Err(Error::OutOfRange));
            assert_eq!(fb.sub(0, full.len()), Ok(fb));
            // An empty range is fine anywhere up to the end, and not past it.
            assert_eq!(fb.sub(full.len(), 0), Ok(FrameBytes::from(&[][..])));
            assert_eq!(fb.sub(full.len() + 1, 0), Err(Error::OutOfRange));
            // A range whose end overflows is out of the view.
            assert_eq!(fb.sub(usize::MAX, 2), Err(Error::OutOfRange));
            assert_eq!(fb.sub(2, usize::MAX), Err(Error::OutOfRange));
        }
    }

    #[test]
    fn segments_are_the_two_slices_as_given() {
        let full = [1, 2, 3, 4];
        let fb = FrameBytes::new(&full[..3], &full[3..]);
        assert_eq!(fb.segments(), (&full[..3], &full[3..]));
        assert_eq!(FrameBytes::from(&full[..]).segments(), (&full[..], &[][..]));
        assert!(fb.bytes().eq(full));
    }

    #[cfg(feature = "dma-buffers")]
    #[test]
    fn a_wrapping_ring_region_converts_in_place() {
        use dma_buffers::ring::Ring;

        static mut STORAGE: [u8; 8] = [10, 11, 12, 13, 14, 15, 16, 17];
        // SAFETY: the storage is a `static mut` that nothing writes while the
        // view is in use.
        let ring = unsafe { Ring::from_ptr(&raw const STORAGE) };
        let fb = FrameBytes::from(ring.region(6, 4));
        assert_eq!(fb.segments(), (&[16, 17][..], &[10, 11][..]));
        assert_eq!(fb.u16_le_at(1), Ok(u16::from_le_bytes([17, 10])));
        assert_eq!(fb.get(4), Err(Error::OutOfRange));
        assert_eq!(
            FrameBytes::from(ring.region(1, 3)),
            FrameBytes::from(&[11, 12, 13][..])
        );
    }
}
