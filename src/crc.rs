//! osc-CRC-16, the frame checksum, in software.
//!
//! It is CRC-16/ARC: polynomial `0x8005` reflected (`0xA001`), initial value
//! `0x0000`, reflected input and output, no output XOR. The check value is
//! `checksum(b"123456789") == 0xBB3D`. A leading `0x00` does not change the
//! value, so a span counted from the anchor byte gives the same CRC as the span
//! from `ID`.

const POLY_REFLECTED: u16 = 0xA001;

/// Folds one byte into a running CRC.
#[inline]
pub fn update_byte(mut crc: u16, byte: u8) -> u16 {
    crc ^= byte as u16;
    for _ in 0..8 {
        crc = if crc & 1 != 0 {
            (crc >> 1) ^ POLY_REFLECTED
        } else {
            crc >> 1
        };
    }
    crc
}

/// Returns the osc-CRC-16 of `covered`, the frame bytes from `ID` through
/// the last payload byte. The span may also start at the anchor byte.
#[inline]
pub fn checksum(covered: &[u8]) -> u16 {
    update(0, covered)
}

/// Folds `chunk` into a running CRC. The CRC works byte by byte, so the
/// bytes of a frame can be fed in any number of chunks. `checksum(x)` is
/// `update(0, x)`.
#[inline(never)]
pub fn update(mut crc: u16, chunk: &[u8]) -> u16 {
    for &b in chunk {
        crc = update_byte(crc, b);
    }
    crc
}

/// Reverses the bit order of a 16-bit value. A CRC unit that shifts
/// LSB-first holds the checksum bit-reversed, and this turns it into the
/// value the frame carries.
#[inline]
pub fn bitrev16(v: u16) -> u16 {
    let mut x = v as u32;
    x = ((x & 0x5555) << 1) | ((x >> 1) & 0x5555);
    x = ((x & 0x3333) << 2) | ((x >> 2) & 0x3333);
    x = ((x & 0x0f0f) << 4) | ((x >> 4) & 0x0f0f);
    (x as u16).swap_bytes()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_check_value() {
        assert_eq!(checksum(b"123456789"), 0xBB3D);
    }

    #[test]
    fn spec_vectors() {
        assert_eq!(checksum(&[0x01, 0x03, 0x10]), 0xFC50);
        assert_eq!(
            checksum(&[0x05, 0x07, 0x30, 0x80, 0x01, 0x2C, 0x01]),
            0xB3B1
        );
        assert_eq!(
            checksum(&[0x03, 0x07, 0x20, 0x00, 0x02, 0x08, 0x00]),
            0x7015
        );
        assert_eq!(checksum(&[0x02, 0x06, 0x30, 0x00, 0x01, 0xAA]), 0x0D07);
    }

    #[test]
    fn leading_zero_is_a_noop() {
        assert_eq!(
            checksum(&[0x00, 0x01, 0x03, 0x10]),
            checksum(&[0x01, 0x03, 0x10])
        );
    }

    #[test]
    fn split_anywhere_matches_whole() {
        let v = [0x05, 0x07, 0x30, 0x80, 0x01, 0x2C, 0x01];
        let whole = checksum(&v);
        for split in 0..=v.len() {
            let (a, b) = v.split_at(split);
            let crc = update(update(0, a), b);
            assert_eq!(crc, whole, "split at {split}");
        }
    }

    #[test]
    fn byte_fold_matches_span() {
        let v = [0x05, 0x07, 0x30, 0x80, 0x01, 0x2C, 0x01];
        let folded = v.iter().fold(0, |c, &b| update_byte(c, b));
        assert_eq!(folded, checksum(&v));
    }

    #[test]
    fn bitrev16_matches_an_lsb_first_unit() {
        // An LSB-first CRC unit holds 0xB93C after "12345678", the
        // bit-reversed CRC 0x3C9D.
        assert_eq!(checksum(b"12345678"), 0x3C9D);
        assert_eq!(bitrev16(0x3C9D), 0xB93C);
        assert_eq!(bitrev16(bitrev16(0x1234)), 0x1234);
    }
}
