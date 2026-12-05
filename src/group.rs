//! Views of the GREAD and GWRITE payloads.
//!
//! Each instruction comes in a uniform and a PER_TARGET form. `parse` checks the
//! shape of the whole payload once, and the iterators then walk it. A servo
//! answers a GREAD in its turn. Its turn is its 0-based place in the list, which
//! `slot_of` and `find` return.
//!
//! An ID may be listed more than once. `find` and `slot_of` return its first
//! entry.

use crate::bytes::FrameBytes;
use crate::frame::PayloadError;
use crate::wire::Id;

/// A resolved PER_TARGET GREAD entry: one span request for one servo.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GreadTarget {
    /// The servo.
    pub id: Id,
    /// First table address.
    pub addr: u16,
    /// Bytes to read.
    pub count: u16,
}

/// A resolved PER_TARGET GWRITE entry: one servo's own span and data.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GwriteTarget<'a> {
    /// The servo.
    pub id: Id,
    /// First table address.
    pub addr: u16,
    /// The bytes to write, borrowed from the frame.
    pub data: FrameBytes<'a>,
}

/// A resolved PER_TARGET GREAD+PROFILE entry: one profile slot for one servo.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GreadProfileTarget {
    /// The servo.
    pub id: Id,
    /// The profile slot to read.
    pub slot: u8,
}

/// Uniform GREAD: `addr(2) count(2) id-list(1 each)`. Every listed servo
/// reads the same span, and the replies follow in list order.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GreadUniform<'a> {
    /// First table address.
    pub addr: u16,
    /// Bytes each servo returns.
    pub count: u16,
    ids: FrameBytes<'a>,
}

impl<'a> GreadUniform<'a> {
    /// The head and the ID list of a uniform GREAD payload.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] when the head is short or no ID is listed.
    pub fn parse(payload: FrameBytes<'a>) -> Result<Self, PayloadError> {
        let addr = payload.u16_le_at(0)?;
        let count = payload.u16_le_at(2)?;
        let ids = payload.sub(
            4,
            payload
                .len()
                .checked_sub(4)
                .ok_or(PayloadError::Malformed)?,
        )?;
        if ids.is_empty() {
            return Err(PayloadError::Malformed);
        }
        Ok(Self { addr, count, ids })
    }

    /// The listed IDs in order.
    pub fn ids(&self) -> impl Iterator<Item = Id> + 'a {
        self.ids.bytes().map(Id::new)
    }

    /// `id`'s 0-based place in the list, its turn in the status chain.
    pub fn slot_of(&self, id: Id) -> Option<u8> {
        self.ids
            .bytes()
            .position(|b| b == id.as_byte())
            .map(|p| p as u8)
    }
}

/// PER_TARGET GREAD: `[id(1) addr(2) count(2)]x`, entries of 5 bytes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GreadPerTarget<'a> {
    entries: FrameBytes<'a>,
}

impl<'a> GreadPerTarget<'a> {
    /// The entries of a PER_TARGET GREAD payload.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] for an empty payload or one that is not
    /// whole entries.
    pub fn parse(payload: FrameBytes<'a>) -> Result<Self, PayloadError> {
        if payload.is_empty() || !payload.len().is_multiple_of(5) {
            return Err(PayloadError::Malformed);
        }
        Ok(Self { entries: payload })
    }

    /// The entries in order.
    pub fn iter(&self) -> GreadPerTargetIter<'a> {
        GreadPerTargetIter { rest: self.entries }
    }

    /// The first entry for `id` and its 0-based place, its turn in the
    /// status chain.
    pub fn find(&self, id: Id) -> Option<(u8, GreadTarget)> {
        self.iter()
            .enumerate()
            .find(|(_, t)| t.id == id)
            .map(|(i, t)| (i as u8, t))
    }
}

/// Iterator over the entries of a [`GreadPerTarget`].
#[derive(Copy, Clone, Debug)]
pub struct GreadPerTargetIter<'a> {
    rest: FrameBytes<'a>,
}

impl Iterator for GreadPerTargetIter<'_> {
    type Item = GreadTarget;

    fn next(&mut self) -> Option<GreadTarget> {
        if self.rest.len() < 5 {
            return None;
        }
        let id = self.rest.get(0).ok()?;
        let addr = self.rest.u16_le_at(1).ok()?;
        let count = self.rest.u16_le_at(3).ok()?;
        self.rest = self.rest.sub(5, self.rest.len() - 5).ok()?;
        Some(GreadTarget {
            id: Id::new(id),
            addr,
            count,
        })
    }
}

/// Uniform GREAD+PROFILE: `slot(1) id-list(1 each)`. Every listed servo
/// reads the same profile slot, and the replies follow in list order.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GreadProfileUniform<'a> {
    /// The profile slot every servo reads.
    pub slot: u8,
    ids: FrameBytes<'a>,
}

impl<'a> GreadProfileUniform<'a> {
    /// The slot and the ID list of a uniform GREAD+PROFILE payload.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] when the slot byte is missing or no ID is
    /// listed.
    pub fn parse(payload: FrameBytes<'a>) -> Result<Self, PayloadError> {
        let slot = payload.get(0)?;
        let ids = payload.sub(
            1,
            payload
                .len()
                .checked_sub(1)
                .ok_or(PayloadError::Malformed)?,
        )?;
        if ids.is_empty() {
            return Err(PayloadError::Malformed);
        }
        Ok(Self { slot, ids })
    }

    /// The listed IDs in order.
    pub fn ids(&self) -> impl Iterator<Item = Id> + 'a {
        self.ids.bytes().map(Id::new)
    }

    /// `id`'s 0-based place in the list, its turn in the status chain.
    pub fn slot_of(&self, id: Id) -> Option<u8> {
        self.ids
            .bytes()
            .position(|b| b == id.as_byte())
            .map(|p| p as u8)
    }
}

/// PER_TARGET GREAD+PROFILE: `[id(1) slot(1)]x`, entries of 2 bytes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GreadProfilePerTarget<'a> {
    entries: FrameBytes<'a>,
}

impl<'a> GreadProfilePerTarget<'a> {
    /// The entries of a PER_TARGET GREAD+PROFILE payload.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] for an empty payload or one that is not
    /// whole entries.
    pub fn parse(payload: FrameBytes<'a>) -> Result<Self, PayloadError> {
        if payload.is_empty() || !payload.len().is_multiple_of(2) {
            return Err(PayloadError::Malformed);
        }
        Ok(Self { entries: payload })
    }

    /// The entries in order.
    pub fn iter(&self) -> GreadProfilePerTargetIter<'a> {
        GreadProfilePerTargetIter { rest: self.entries }
    }

    /// The first entry for `id` and its 0-based place, its turn in the
    /// status chain.
    pub fn find(&self, id: Id) -> Option<(u8, GreadProfileTarget)> {
        self.iter()
            .enumerate()
            .find(|(_, t)| t.id == id)
            .map(|(i, t)| (i as u8, t))
    }
}

/// Iterator over the entries of a [`GreadProfilePerTarget`].
#[derive(Copy, Clone, Debug)]
pub struct GreadProfilePerTargetIter<'a> {
    rest: FrameBytes<'a>,
}

impl Iterator for GreadProfilePerTargetIter<'_> {
    type Item = GreadProfileTarget;

    fn next(&mut self) -> Option<GreadProfileTarget> {
        if self.rest.len() < 2 {
            return None;
        }
        let id = self.rest.get(0).ok()?;
        let slot = self.rest.get(1).ok()?;
        self.rest = self.rest.sub(2, self.rest.len() - 2).ok()?;
        Some(GreadProfileTarget {
            id: Id::new(id),
            slot,
        })
    }
}

/// Uniform GWRITE: `addr(2) count(1) [id(1) data(count)]x`. Every entry has
/// `count` data bytes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GwriteUniform<'a> {
    /// First table address.
    pub addr: u16,
    /// Data bytes per servo.
    pub count: u8,
    entries: FrameBytes<'a>,
}

impl<'a> GwriteUniform<'a> {
    /// The head and the entries of a uniform GWRITE payload.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] for a short head, a zero `count`, no entry,
    /// or a ragged tail.
    pub fn parse(payload: FrameBytes<'a>) -> Result<Self, PayloadError> {
        let addr = payload.u16_le_at(0)?;
        let count = payload.get(2)?;
        if count == 0 {
            return Err(PayloadError::Malformed);
        }
        let entries = payload.sub(
            3,
            payload
                .len()
                .checked_sub(3)
                .ok_or(PayloadError::Malformed)?,
        )?;
        let stride = 1 + count as usize;
        // A ragged tail is found by walking in stride steps, because a small
        // chip may have no divide instruction. A payload is at most 252
        // bytes, so the walk is short.
        let mut rem = entries.len();
        if rem == 0 {
            return Err(PayloadError::Malformed);
        }
        while rem >= stride {
            rem -= stride;
        }
        if rem != 0 {
            return Err(PayloadError::Malformed);
        }
        Ok(Self {
            addr,
            count,
            entries,
        })
    }

    /// The `(id, data)` entries in order.
    pub fn iter(&self) -> GwriteUniformIter<'a> {
        GwriteUniformIter {
            rest: self.entries,
            stride: 1 + self.count as usize,
        }
    }

    /// The data of the first entry for `id`.
    pub fn find(&self, id: Id) -> Option<FrameBytes<'a>> {
        self.iter().find(|(i, _)| *i == id).map(|(_, d)| d)
    }
}

/// Iterator over the entries of a [`GwriteUniform`].
#[derive(Copy, Clone, Debug)]
pub struct GwriteUniformIter<'a> {
    rest: FrameBytes<'a>,
    stride: usize,
}

impl<'a> Iterator for GwriteUniformIter<'a> {
    type Item = (Id, FrameBytes<'a>);

    fn next(&mut self) -> Option<(Id, FrameBytes<'a>)> {
        if self.rest.len() < self.stride {
            return None;
        }
        let id = self.rest.get(0).ok()?;
        let data = self.rest.sub(1, self.stride - 1).ok()?;
        self.rest = self
            .rest
            .sub(self.stride, self.rest.len() - self.stride)
            .ok()?;
        Some((Id::new(id), data))
    }
}

/// PER_TARGET GWRITE: `[id(1) addr(2) count(1) data(count)]x`. Each entry
/// has its own address and its own `count`, which may be 0.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GwritePerTarget<'a> {
    entries: FrameBytes<'a>,
}

impl<'a> GwritePerTarget<'a> {
    /// The entries of a PER_TARGET GWRITE payload.
    ///
    /// # Errors
    ///
    /// [`PayloadError::Malformed`] for an empty payload or an entry that runs
    /// past the end.
    pub fn parse(payload: FrameBytes<'a>) -> Result<Self, PayloadError> {
        if payload.is_empty() {
            return Err(PayloadError::Malformed);
        }
        let mut rest = payload;
        while !rest.is_empty() {
            let count = rest.get(3)? as usize;
            let skip = 4 + count;
            rest = rest.sub(
                skip,
                rest.len()
                    .checked_sub(skip)
                    .ok_or(PayloadError::Malformed)?,
            )?;
        }
        Ok(Self { entries: payload })
    }

    /// The entries in order.
    pub fn iter(&self) -> GwritePerTargetIter<'a> {
        GwritePerTargetIter { rest: self.entries }
    }

    /// The first entry for `id`.
    pub fn find(&self, id: Id) -> Option<GwriteTarget<'a>> {
        self.iter().find(|t| t.id == id)
    }
}

/// Iterator over the entries of a [`GwritePerTarget`].
#[derive(Copy, Clone, Debug)]
pub struct GwritePerTargetIter<'a> {
    rest: FrameBytes<'a>,
}

impl<'a> Iterator for GwritePerTargetIter<'a> {
    type Item = GwriteTarget<'a>;

    fn next(&mut self) -> Option<GwriteTarget<'a>> {
        if self.rest.len() < 4 {
            return None;
        }
        let id = self.rest.get(0).ok()?;
        let addr = self.rest.u16_le_at(1).ok()?;
        let count = self.rest.get(3).ok()? as usize;
        let data = self.rest.sub(4, count).ok()?;
        self.rest = self
            .rest
            .sub(4 + count, self.rest.len() - (4 + count))
            .ok()?;
        Some(GwriteTarget {
            id: Id::new(id),
            addr,
            data,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fb(b: &[u8]) -> FrameBytes<'_> {
        FrameBytes::from(b)
    }

    #[test]
    fn gread_uniform_fields_and_slots() {
        // addr=0x0084 count=8, ids [1, 2, 5].
        let p = [0x84, 0x00, 0x08, 0x00, 1, 2, 5];
        let g = GreadUniform::parse(fb(&p)).unwrap();
        assert_eq!(g.addr, 0x0084);
        assert_eq!(g.count, 8);
        let ids: [Id; 3] = [Id::new(1), Id::new(2), Id::new(5)];
        assert!(g.ids().eq(ids));
        assert_eq!(g.slot_of(Id::new(1)), Some(0));
        assert_eq!(g.slot_of(Id::new(2)), Some(1));
        assert_eq!(g.slot_of(Id::new(5)), Some(2));
        assert_eq!(g.slot_of(Id::new(9)), None);
    }

    #[test]
    fn gread_uniform_rejects_empty_and_short() {
        // Head present but no IDs listed.
        assert_eq!(
            GreadUniform::parse(fb(&[0x84, 0x00, 0x08, 0x00])),
            Err(PayloadError::Malformed)
        );
        // Fewer than the 4 head bytes.
        assert_eq!(
            GreadUniform::parse(fb(&[0x84, 0x00, 0x08])),
            Err(PayloadError::Malformed)
        );
    }

    #[test]
    fn gread_per_target_iteration_and_find() {
        // id 10 addr 0x0200 count 4 * id 20 addr 0x0010 count 2.
        let p = [10, 0x00, 0x02, 0x04, 0x00, 20, 0x10, 0x00, 0x02, 0x00];
        let g = GreadPerTarget::parse(fb(&p)).unwrap();
        let got: [GreadTarget; 2] = [g.iter().next().unwrap(), g.iter().nth(1).unwrap()];
        assert_eq!(
            got,
            [
                GreadTarget {
                    id: Id::new(10),
                    addr: 0x0200,
                    count: 4
                },
                GreadTarget {
                    id: Id::new(20),
                    addr: 0x0010,
                    count: 2
                },
            ]
        );
        let (slot, entry) = g.find(Id::new(20)).unwrap();
        assert_eq!(slot, 1);
        assert_eq!(entry.addr, 0x0010);
        assert_eq!(g.find(Id::new(99)), None);
    }

    #[test]
    fn gread_per_target_rejects_ragged() {
        // 9 bytes: not a whole number of 5-byte entries.
        assert!(GreadPerTarget::parse(fb(&[0; 9])).is_err());
        assert!(GreadPerTarget::parse(fb(&[])).is_err());
    }

    #[test]
    fn gread_profile_uniform_fields_and_slots() {
        // profile slot 2, ids [1, 2, 5].
        let p = [2, 1, 2, 5];
        let g = GreadProfileUniform::parse(fb(&p)).unwrap();
        assert_eq!(g.slot, 2);
        let ids: [Id; 3] = [Id::new(1), Id::new(2), Id::new(5)];
        assert!(g.ids().eq(ids));
        assert_eq!(g.slot_of(Id::new(5)), Some(2));
        assert_eq!(g.slot_of(Id::new(9)), None);
    }

    #[test]
    fn gread_profile_uniform_rejects_empty_and_short() {
        // Slot byte present but no IDs listed.
        assert_eq!(
            GreadProfileUniform::parse(fb(&[2])),
            Err(PayloadError::Malformed)
        );
        assert_eq!(
            GreadProfileUniform::parse(fb(&[])),
            Err(PayloadError::Malformed)
        );
    }

    #[test]
    fn gread_profile_per_target_iteration_and_find() {
        // id 10 slot 0 * id 20 slot 3.
        let p = [10, 0, 20, 3];
        let g = GreadProfilePerTarget::parse(fb(&p)).unwrap();
        let got: [GreadProfileTarget; 2] = [g.iter().next().unwrap(), g.iter().nth(1).unwrap()];
        assert_eq!(
            got,
            [
                GreadProfileTarget {
                    id: Id::new(10),
                    slot: 0
                },
                GreadProfileTarget {
                    id: Id::new(20),
                    slot: 3
                },
            ]
        );
        let (chain_slot, entry) = g.find(Id::new(20)).unwrap();
        assert_eq!(chain_slot, 1);
        assert_eq!(entry.slot, 3);
        assert_eq!(g.find(Id::new(99)), None);
    }

    #[test]
    fn gread_profile_per_target_rejects_ragged() {
        assert!(GreadProfilePerTarget::parse(fb(&[10, 0, 20])).is_err());
        assert!(GreadProfilePerTarget::parse(fb(&[])).is_err());
    }

    #[test]
    fn gwrite_uniform_slices_and_find() {
        // addr 0x0180 count 4 * id 1 data [1,2,3,4] * id 2 data [5,6,7,8].
        let p = [0x80, 0x01, 4, 1, 1, 2, 3, 4, 2, 5, 6, 7, 8];
        let g = GwriteUniform::parse(fb(&p)).unwrap();
        assert_eq!(g.addr, 0x0180);
        assert_eq!(g.count, 4);
        let entries: [(Id, FrameBytes); 2] = [
            (Id::new(1), fb(&[1, 2, 3, 4])),
            (Id::new(2), fb(&[5, 6, 7, 8])),
        ];
        assert!(g.iter().eq(entries));
        assert_eq!(g.find(Id::new(2)), Some(fb(&[5, 6, 7, 8])));
        assert_eq!(g.find(Id::new(3)), None);
    }

    #[test]
    fn gwrite_uniform_rejects_ragged_and_zero_count() {
        // Trailing byte past the last whole entry.
        let ragged = [0x80, 0x01, 4, 1, 1, 2, 3, 4, 2];
        assert!(GwriteUniform::parse(fb(&ragged)).is_err());
        // A zero count, with bytes after the head that would be two IDs.
        assert!(GwriteUniform::parse(fb(&[0x80, 0x01, 0, 1, 2])).is_err());
        // A head with a good count and no entry.
        assert!(GwriteUniform::parse(fb(&[0x80, 0x01, 4])).is_err());
        // A short head.
        assert!(GwriteUniform::parse(fb(&[0x80, 0x01])).is_err());
    }

    #[test]
    fn gwrite_per_target_takes_an_entry_with_no_data() {
        // id 3 addr 0x0010 count 0, then id 4 addr 0x0100 count 1 [7].
        let p = [3, 0x10, 0x00, 0, 4, 0x00, 0x01, 1, 7];
        let g = GwritePerTarget::parse(fb(&p)).unwrap();
        assert_eq!(g.iter().count(), 2);
        let t = g.find(Id::new(3)).unwrap();
        assert_eq!((t.addr, t.data), (0x0010, fb(&[])));
        assert_eq!(g.find(Id::new(4)).unwrap().data, fb(&[7]));
    }

    /// An ID may be listed twice. The first entry is the servo's.
    #[test]
    fn a_duplicate_id_resolves_to_its_first_entry() {
        let g = GreadUniform::parse(fb(&[0x84, 0x00, 0x08, 0x00, 7, 5, 7])).unwrap();
        assert_eq!(g.slot_of(Id::new(7)), Some(0));
        assert_eq!(g.slot_of(Id::new(5)), Some(1));

        let g = GreadProfileUniform::parse(fb(&[2, 7, 5, 7])).unwrap();
        assert_eq!(g.slot_of(Id::new(7)), Some(0));

        let p = [7, 0x00, 0x02, 0x04, 0x00, 7, 0x10, 0x00, 0x02, 0x00];
        let (slot, t) = GreadPerTarget::parse(fb(&p))
            .unwrap()
            .find(Id::new(7))
            .unwrap();
        assert_eq!((slot, t.addr), (0, 0x0200));

        let g = GreadProfilePerTarget::parse(fb(&[7, 1, 7, 3])).unwrap();
        let (slot, t) = g.find(Id::new(7)).unwrap();
        assert_eq!((slot, t.slot), (0, 1));

        let g = GwriteUniform::parse(fb(&[0x80, 0x01, 1, 7, 0xAA, 7, 0xBB])).unwrap();
        assert_eq!(g.find(Id::new(7)), Some(fb(&[0xAA])));

        let p = [7, 0x00, 0x00, 1, 0xAA, 7, 0x00, 0x01, 1, 0xBB];
        let t = GwritePerTarget::parse(fb(&p))
            .unwrap()
            .find(Id::new(7))
            .unwrap();
        assert_eq!((t.addr, t.data), (0x0000, fb(&[0xAA])));
    }

    #[test]
    fn gwrite_per_target_mixed_counts() {
        // id 3 addr 0x0000 count 2 [AA BB] * id 4 addr 0x0100 count 4 [1 2 3 4].
        let p = [3, 0x00, 0x00, 2, 0xAA, 0xBB, 4, 0x00, 0x01, 4, 1, 2, 3, 4];
        let g = GwritePerTarget::parse(fb(&p)).unwrap();
        let targets: [GwriteTarget; 2] = [g.iter().next().unwrap(), g.iter().nth(1).unwrap()];
        assert_eq!(
            targets,
            [
                GwriteTarget {
                    id: Id::new(3),
                    addr: 0x0000,
                    data: fb(&[0xAA, 0xBB])
                },
                GwriteTarget {
                    id: Id::new(4),
                    addr: 0x0100,
                    data: fb(&[1, 2, 3, 4])
                },
            ]
        );
        assert_eq!(g.find(Id::new(4)).unwrap().data, fb(&[1, 2, 3, 4]));
        assert_eq!(g.find(Id::new(9)), None);
    }

    #[test]
    fn gwrite_per_target_rejects_truncated() {
        // Final entry claims count 4 but only 3 data bytes follow.
        let p = [3, 0x00, 0x00, 2, 0xAA, 0xBB, 4, 0x00, 0x01, 4, 1, 2, 3];
        assert!(GwritePerTarget::parse(fb(&p)).is_err());
        assert!(GwritePerTarget::parse(fb(&[])).is_err());
    }

    /// Every group payload parses identically no matter where the ring seam
    /// splits it: the contiguous parse equals the split parse at every point.
    #[test]
    fn group_parse_is_seam_split_invariant() {
        let gread_uniform = [0x84, 0x00, 0x08, 0x00, 1, 2, 5];
        let gread_per_target = [10, 0x00, 0x02, 0x04, 0x00, 20, 0x10, 0x00, 0x02, 0x00];
        let gwrite_uniform = [0x80, 0x01, 4, 1, 1, 2, 3, 4, 2, 5, 6, 7, 8];
        let gwrite_per_target = [3, 0x00, 0x00, 2, 0xAA, 0xBB, 4, 0x00, 0x01, 4, 1, 2, 3, 4];
        let gread_profile_uniform = [2, 1, 2, 5];
        let gread_profile_per_target = [10, 0, 20, 3];

        for k in 0..=gread_uniform.len() {
            let s = FrameBytes::new(&gread_uniform[..k], &gread_uniform[k..]);
            assert_eq!(
                GreadUniform::parse(s),
                GreadUniform::parse(fb(&gread_uniform))
            );
            let g = GreadUniform::parse(s).unwrap();
            assert_eq!(g.slot_of(Id::new(5)), Some(2));
        }
        for k in 0..=gread_per_target.len() {
            let s = FrameBytes::new(&gread_per_target[..k], &gread_per_target[k..]);
            assert_eq!(
                GreadPerTarget::parse(s),
                GreadPerTarget::parse(fb(&gread_per_target))
            );
            let g = GreadPerTarget::parse(s).unwrap();
            assert_eq!(g.find(Id::new(20)).unwrap().1.addr, 0x0010);
        }
        for k in 0..=gwrite_uniform.len() {
            let s = FrameBytes::new(&gwrite_uniform[..k], &gwrite_uniform[k..]);
            assert_eq!(
                GwriteUniform::parse(s),
                GwriteUniform::parse(fb(&gwrite_uniform))
            );
            let g = GwriteUniform::parse(s).unwrap();
            assert_eq!(g.find(Id::new(2)), Some(fb(&[5, 6, 7, 8])));
        }
        for k in 0..=gwrite_per_target.len() {
            let s = FrameBytes::new(&gwrite_per_target[..k], &gwrite_per_target[k..]);
            assert_eq!(
                GwritePerTarget::parse(s),
                GwritePerTarget::parse(fb(&gwrite_per_target))
            );
            let g = GwritePerTarget::parse(s).unwrap();
            assert_eq!(g.find(Id::new(4)).unwrap().data, fb(&[1, 2, 3, 4]));
        }
        for k in 0..=gread_profile_uniform.len() {
            let s = FrameBytes::new(&gread_profile_uniform[..k], &gread_profile_uniform[k..]);
            assert_eq!(
                GreadProfileUniform::parse(s),
                GreadProfileUniform::parse(fb(&gread_profile_uniform))
            );
            let g = GreadProfileUniform::parse(s).unwrap();
            assert_eq!(g.slot_of(Id::new(5)), Some(2));
        }
        for k in 0..=gread_profile_per_target.len() {
            let s = FrameBytes::new(
                &gread_profile_per_target[..k],
                &gread_profile_per_target[k..],
            );
            assert_eq!(
                GreadProfilePerTarget::parse(s),
                GreadProfilePerTarget::parse(fb(&gread_profile_per_target))
            );
            let g = GreadProfilePerTarget::parse(s).unwrap();
            assert_eq!(g.find(Id::new(20)).unwrap().1.slot, 3);
        }
    }
}
