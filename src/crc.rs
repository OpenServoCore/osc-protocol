//! Reference osc-CRC-16. Servos use the
//! SPI CRC engine for frame spans; this software flavor covers the odd-byte
//! tail fold and the ENUM slot key. Written bitwise; LLVM
//! lowers the bit loop to a 512 B byte table at O3. The span routine stays out
//! of line so the table walk exists once; only the one-byte fold inlines.
//!
//! Flavor: **CRC-16/ARC** - poly `0x8005` reflected (`0xA001`), init `0x0000`,
//! reflected input and output, no output XOR. Check: `crc("123456789") =
//! 0xBB3D`. Byte-wise and prefix-free; a leading `0x00` is a no-op (init = 0),
//! which is what lets hardware receivers feed the anchor-inclusive ring span
//! in place.

const POLY_REFLECTED: u16 = 0xA001;

/// Fold one byte into a running CRC. The servo's hot-path tail folds use
/// this so they stay inline.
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

/// osc-CRC-16 over `covered` (the frame bytes from `ID` through the last payload byte; an anchor-inclusive
/// span with its leading `0x00` yields the same value).
#[inline]
pub fn checksum(covered: &[u8]) -> u16 {
    update(0, covered)
}

/// Accumulate `chunk` into a running CRC - byte-wise, so chunks may split
/// anywhere (mirrors the hardware engine spanning DMA arms).
/// `checksum(x) == update(0, x)`.
#[inline(never)]
pub fn update(mut crc: u16, chunk: &[u8]) -> u16 {
    for &b in chunk {
        crc = update_byte(crc, b);
    }
    crc
}

/// Reverse the bit order of a 16-bit value. The V006 SPI CRC unit's register
/// holds the bit-reversed checksum in LSB-first mode: chip
/// providers apply this once per frame. Three parallel in-byte swap stages,
/// then the byte swap - no table, no multiply.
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
    fn bitrev16_matches_silicon_fingerprint() {
        // V006 SPI CRC unit, LSB-first: TCRCR("12345678") = 0xB93C = bitrev16(ARC 0x3C9D).
        assert_eq!(checksum(b"12345678"), 0x3C9D);
        assert_eq!(bitrev16(0x3C9D), 0xB93C);
        assert_eq!(bitrev16(bitrev16(0x1234)), 0x1234);
    }
}
