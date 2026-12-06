//! The parts every frame shares: the ID, the packed `INST` byte with its
//! opcodes and result codes, the MGMT sub-ops, the length math and the
//! protocol's constants.

use core::fmt;

/// Why a byte does not convert to a wire value.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The byte is not one of the values the field takes.
    Invalid,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Error::Invalid => "the byte is not a value the field takes",
        })
    }
}

impl core::error::Error for Error {}

/// The ID byte of a frame. `0x01..=0xF9` is a unicast address and `0xFE` is
/// broadcast. The other bytes address no servo.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Id(u8);

impl Id {
    /// The broadcast address, `0xFE`.
    pub const BROADCAST: Self = Self(0xFE);

    /// Any byte, unchecked. [`is_valid`](Self::is_valid) says whether it
    /// can address a servo.
    #[inline]
    pub const fn new(b: u8) -> Self {
        Self(b)
    }

    /// An ID from a byte in `0x01..=0xF9`.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] for any other byte.
    #[inline]
    pub const fn try_unicast(b: u8) -> Result<Self, Error> {
        match b {
            0x01..=0xF9 => Ok(Self(b)),
            _ => Err(Error::Invalid),
        }
    }

    /// The raw byte.
    #[inline]
    pub const fn as_byte(self) -> u8 {
        self.0
    }

    /// True for `0xFE`.
    #[inline]
    pub const fn is_broadcast(self) -> bool {
        self.0 == 0xFE
    }

    /// True for `0x01..=0xF9`.
    #[inline]
    pub const fn is_unicast(self) -> bool {
        matches!(self.0, 0x01..=0xF9)
    }

    /// True for a unicast address or broadcast, the IDs a frame may carry.
    #[inline]
    pub const fn is_valid(self) -> bool {
        self.is_unicast() || self.is_broadcast()
    }

    /// True when a frame with this ID is for the servo whose own ID is `other`:
    /// the frame ID is broadcast or equals `other`.
    #[inline]
    pub const fn addresses(self, other: Id) -> bool {
        self.is_broadcast() || self.0 == other.0
    }
}

/// Instruction opcode, `INST` bits `[6:4]`. `0x0` is not an opcode.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Opcode {
    /// PING: no payload, the reply carries the model number and the
    /// firmware version.
    Ping = 0x1,
    /// READ: one span of the register table.
    Read = 0x2,
    /// WRITE: one span of the register table.
    Write = 0x3,
    /// COMMIT: apply the writes staged with HOLD.
    Commit = 0x4,
    /// GREAD: a group read, answered as a status chain.
    Gread = 0x5,
    /// GWRITE: a group write, never answered.
    Gwrite = 0x6,
    /// MGMT: a management sub-op.
    Mgmt = 0x7,
}

impl Opcode {
    /// The opcode for the 3-bit field of an `INST` byte.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] for 0 and for a value over 7.
    #[inline]
    pub const fn from_bits(b: u8) -> Result<Opcode, Error> {
        match b {
            0x1 => Ok(Opcode::Ping),
            0x2 => Ok(Opcode::Read),
            0x3 => Ok(Opcode::Write),
            0x4 => Ok(Opcode::Commit),
            0x5 => Ok(Opcode::Gread),
            0x6 => Ok(Opcode::Gwrite),
            0x7 => Ok(Opcode::Mgmt),
            _ => Err(Error::Invalid),
        }
    }
}

/// Status result code, `INST` bits `[6:2]`. `10..=31` are reserved.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ResultCode {
    /// The instruction was carried out.
    Ok = 0,
    /// Unknown opcode or flags.
    Instruction = 1,
    /// Address or count out of bounds, or a bad profile slot.
    Range = 2,
    /// A read-only byte, or a request the servo's state does not allow.
    Access = 3,
    /// A field rule rejected the value.
    Validation = 4,
    /// The servo cannot take the request now.
    Busy = 5,
    /// The reply would be larger than the frame ceiling.
    Limit = 6,
    /// The servo before this one in a status chain did not answer.
    PredecessorSilent = 7,
    /// A hardware fault kept the servo from carrying it out.
    Hardware = 8,
    /// A TEL burst frame, not a reply.
    Stream = 9,
}

impl ResultCode {
    /// The result code for the 5-bit field of an `INST` byte.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] for a reserved value.
    #[inline]
    pub const fn from_bits(b: u8) -> Result<ResultCode, Error> {
        match b {
            0 => Ok(ResultCode::Ok),
            1 => Ok(ResultCode::Instruction),
            2 => Ok(ResultCode::Range),
            3 => Ok(ResultCode::Access),
            4 => Ok(ResultCode::Validation),
            5 => Ok(ResultCode::Busy),
            6 => Ok(ResultCode::Limit),
            7 => Ok(ResultCode::PredecessorSilent),
            8 => Ok(ResultCode::Hardware),
            9 => Ok(ResultCode::Stream),
            _ => Err(Error::Invalid),
        }
    }
}

/// MGMT sub-op, payload byte 0.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum MgmtOp {
    /// ENUM: find servos by UID prefix.
    Enum = 0x01,
    /// ASSIGN: give the servo with a UID a new ID.
    Assign = 0x02,
    /// SAVE: store the persisted regions.
    Save = 0x03,
    /// REBOOT: restart into the application or the bootloader.
    Reboot = 0x04,
    /// FACTORY: return to the defaults.
    Factory = 0x05,
    /// CAL: clock calibration with a train of breaks.
    Cal = 0x06,
}

impl MgmtOp {
    /// The sub-op for payload byte 0 of a MGMT frame.
    ///
    /// # Errors
    ///
    /// [`Error::Invalid`] for an unknown sub-op byte.
    #[inline]
    pub const fn from_byte(b: u8) -> Result<MgmtOp, Error> {
        match b {
            0x01 => Ok(MgmtOp::Enum),
            0x02 => Ok(MgmtOp::Assign),
            0x03 => Ok(MgmtOp::Save),
            0x04 => Ok(MgmtOp::Reboot),
            0x05 => Ok(MgmtOp::Factory),
            0x06 => Ok(MgmtOp::Cal),
            _ => Err(Error::Invalid),
        }
    }
}

/// The packed `INST` byte. Bit 7 picks the layout. An instruction has the
/// opcode in bits `[6:4]` and the flags in bits `[3:0]`. A status has the
/// result code in bits `[6:2]`, a reserved bit 1 and the ALERT bit 0. Any byte
/// can be held, and `opcode` and `result` return `None` for one the protocol
/// does not define.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Inst(u8);

impl Inst {
    /// Bit 0 on writes: stage the write, COMMIT applies it.
    pub const FLAG_HOLD: u8 = 1 << 0;
    /// Bit 0 on READ/GREAD: the payload names a profile slot.
    pub const FLAG_PROFILE: u8 = Self::FLAG_HOLD;
    // Bit 1 is reserved (0) in both layouts.
    /// Bit 2: send no status frame.
    pub const FLAG_NOREPLY: u8 = 1 << 2;
    /// Bit 3: a group instruction in the per-target form.
    pub const FLAG_PER_TARGET: u8 = 1 << 3;

    const FLAG_MASK: u8 = Self::FLAG_HOLD | Self::FLAG_NOREPLY | Self::FLAG_PER_TARGET;
    const STATUS_BIT: u8 = 0x80;
    const ALERT_BIT: u8 = 1 << 0;

    /// Any byte, unchecked, as read from a frame.
    #[inline]
    pub const fn from_byte(b: u8) -> Self {
        Self(b)
    }

    /// The raw byte.
    #[inline]
    pub const fn as_byte(self) -> u8 {
        self.0
    }

    /// An instruction byte. Only the `FLAG_*` bits of `flags` are kept, so
    /// the reserved bit is always 0.
    #[inline]
    pub const fn instruction(op: Opcode, flags: u8) -> Self {
        Self(((op as u8) << 4) | (flags & Self::FLAG_MASK))
    }

    /// A status byte.
    #[inline]
    pub const fn status(result: ResultCode, alert: bool) -> Self {
        let mut b = Self::STATUS_BIT | ((result as u8) << 2);
        if alert {
            b |= Self::ALERT_BIT;
        }
        Self(b)
    }

    /// True when bit 7 is set.
    #[inline]
    pub const fn is_status(self) -> bool {
        self.0 & Self::STATUS_BIT != 0
    }

    /// The opcode of an instruction byte. `None` for a status byte and for
    /// opcode 0.
    #[inline]
    pub const fn opcode(self) -> Option<Opcode> {
        if self.is_status() {
            return None;
        }
        match Opcode::from_bits((self.0 >> 4) & 0x07) {
            Ok(op) => Some(op),
            Err(_) => None,
        }
    }

    /// The HOLD flag (bit 0) of an instruction byte. On a status byte it reads
    /// the ALERT bit.
    #[inline]
    pub const fn hold(self) -> bool {
        self.0 & Self::FLAG_HOLD != 0
    }

    /// The PROFILE flag of a READ or GREAD: the payload names a profile slot in
    /// place of an address and a count. It is the same bit as HOLD.
    #[inline]
    pub const fn profile(self) -> bool {
        self.hold()
    }

    /// The NOREPLY flag (bit 2) of an instruction byte.
    #[inline]
    pub const fn noreply(self) -> bool {
        self.0 & Self::FLAG_NOREPLY != 0
    }

    /// The PER_TARGET flag (bit 3) of an instruction byte.
    #[inline]
    pub const fn per_target(self) -> bool {
        self.0 & Self::FLAG_PER_TARGET != 0
    }

    /// The result code of a status byte. `None` for an instruction byte and
    /// for a reserved code.
    #[inline]
    pub const fn result(self) -> Option<ResultCode> {
        if !self.is_status() {
            return None;
        }
        match ResultCode::from_bits((self.0 >> 2) & 0x1F) {
            Ok(r) => Some(r),
            Err(_) => None,
        }
    }

    /// The ALERT bit (bit 0) of a status byte. The servo sets it while its
    /// alarm register is nonzero. On an instruction byte it reads the HOLD flag.
    #[inline]
    pub const fn alert(self) -> bool {
        self.0 & Self::ALERT_BIT != 0
    }
}

/// The most payload bytes a frame carries. `LEN` is one byte and counts 3
/// more.
pub const MAX_PAYLOAD: u8 = 252;

/// Bytes of the largest frame in a buffer, the anchor byte included. A
/// [`FrameBuf`](crate::buf::FrameBuf) of this size holds any frame.
pub const MAX_FRAME: usize = footprint(len_for(MAX_PAYLOAD));

/// The reply gap in microseconds: a reply starts at least this long after
/// the end of the frame it answers, at every baud rate.
pub const REPLY_GAP_US: u32 = 12;

/// The starve horizon in byte-times. A servo that holds part of a frame
/// drops it when the line stays silent this long and no break follows.
pub const STARVE_HORIZON_BYTE_TIMES: u32 = 64;

/// The shortest low a servo takes as a rescue pulse, in microseconds. A
/// servo never switches to the rescue rate on a shorter low, and it always
/// switches on an unbroken low of [`RESCUE_PULSE_ALWAYS_US`] or more. A
/// host sends at least [`RESCUE_PULSE_HOST_US`].
pub const RESCUE_PULSE_MIN_US: u32 = 250;

/// The unbroken low, in microseconds, on which every servo switches to the
/// rescue rate. Between [`RESCUE_PULSE_MIN_US`] and this a servo may switch
/// or not.
pub const RESCUE_PULSE_ALWAYS_US: u32 = 800;

/// The shortest rescue pulse a host sends, in microseconds.
pub const RESCUE_PULSE_HOST_US: u32 = 1_000;

/// The rescue rate in baud. A rescue break switches a device to this rate
/// from any configured rate.
pub const RESCUE_BAUD_HZ: u32 = 500_000;

/// Bytes in a UID. A device fills it from its chip's unique ID, least
/// significant byte first, and pads it with zeros.
pub const UID_LEN: usize = 16;

/// Slots a reply to a broadcast ENUM is spread over. A servo delays its
/// reply by `0..ENUM_REPLY_SLOTS` byte-times, so two servos that match the
/// same prefix rarely answer at the same moment.
pub const ENUM_REPLY_SLOTS: u8 = 16;

/// Bit-times per character on the wire: start, 8 data, stop.
pub const CHAR_BIT_TIMES: u32 = 10;

/// Bit-times a break takes on the wire: 10 low, then the stop bit.
pub const BREAK_BIT_TIMES: u32 = 11;

/// The anchor byte at offset 0 of a frame in a buffer. A receiver gets it
/// from the break, and a send buffer holds it in the break's place. It does
/// not change the CRC.
pub const ANCHOR_BYTE: u8 = 0x00;

/// `LEN` for a payload of `p` bytes, `3 + p`. The caller keeps `p` at most
/// [`MAX_PAYLOAD`].
#[inline]
pub const fn len_for(p: u8) -> u8 {
    3 + p
}

/// The payload length for a `LEN`, `len - 3`. The caller passes a `LEN` of
/// 3 or more.
#[inline]
pub const fn payload_len(len: u8) -> u8 {
    len - 3
}

/// Bytes a frame takes in a buffer with its anchor byte, `3 + len`.
#[inline]
pub const fn footprint(len: u8) -> usize {
    3 + len as usize
}

/// Bytes from the anchor up to the CRC, `1 + len`. The CRC is defined over
/// `ID .. payload`, and the anchor's `0x00` in front does not change it.
#[inline]
pub const fn covered_len(len: u8) -> usize {
    1 + len as usize
}

#[cfg(test)]
mod tests {
    use super::*;

    // PROFILE and HOLD are the same bit, read by the opcode.
    const _: () = assert!(Inst::FLAG_PROFILE == Inst::FLAG_HOLD);

    // A host pulse is past the band in which a servo may switch or not.
    const _: () = assert!(
        RESCUE_PULSE_MIN_US < RESCUE_PULSE_ALWAYS_US
            && RESCUE_PULSE_ALWAYS_US < RESCUE_PULSE_HOST_US
    );

    #[test]
    fn id_classes_cover_every_byte() {
        for b in 0..=u8::MAX {
            let id = Id::new(b);
            let unicast = (0x01..=0xF9).contains(&b);
            let broadcast = b == 0xFE;
            assert_eq!(id.as_byte(), b);
            assert_eq!(id.is_unicast(), unicast, "{b:#04X}");
            assert_eq!(id.is_broadcast(), broadcast, "{b:#04X}");
            assert_eq!(id.is_valid(), unicast || broadcast, "{b:#04X}");
            assert_eq!(
                Id::try_unicast(b),
                unicast.then_some(id).ok_or(Error::Invalid),
                "{b:#04X}"
            );
        }
        assert_eq!(Id::BROADCAST, Id::new(0xFE));
    }

    #[test]
    fn id_addresses() {
        assert!(Id::BROADCAST.addresses(Id::new(0x05)));
        assert!(Id::new(0x05).addresses(Id::new(0x05)));
        assert!(!Id::new(0x05).addresses(Id::new(0x06)));
    }

    #[test]
    fn opcode_from_bits_covers_every_byte() {
        use Opcode::*;
        let all = [Ping, Read, Write, Commit, Gread, Gwrite, Mgmt];
        for b in 0..=u8::MAX {
            let want = all.iter().copied().find(|op| *op as u8 == b);
            assert_eq!(Opcode::from_bits(b), want.ok_or(Error::Invalid), "{b:#04X}");
        }
        assert_eq!(all.map(|op| op as u8), [1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn result_from_bits_covers_every_byte() {
        use ResultCode::*;
        let all = [
            Ok,
            Instruction,
            Range,
            Access,
            Validation,
            Busy,
            Limit,
            PredecessorSilent,
            Hardware,
            Stream,
        ];
        for b in 0..=u8::MAX {
            let want = all.iter().copied().find(|r| *r as u8 == b);
            assert_eq!(
                ResultCode::from_bits(b),
                want.ok_or(Error::Invalid),
                "{b:#04X}"
            );
        }
        assert_eq!(all.map(|r| r as u8), [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
    }

    #[test]
    fn mgmt_from_byte_covers_every_byte() {
        use MgmtOp::*;
        let all = [Enum, Assign, Save, Reboot, Factory, Cal];
        for b in 0..=u8::MAX {
            let want = all.iter().copied().find(|op| *op as u8 == b);
            assert_eq!(MgmtOp::from_byte(b), want.ok_or(Error::Invalid), "{b:#04X}");
        }
        assert_eq!(all.map(|op| op as u8), [1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn inst_round_trips_every_opcode_and_flag() {
        use Opcode::*;
        for op in [Ping, Read, Write, Commit, Gread, Gwrite, Mgmt] {
            for flags in [
                0,
                Inst::FLAG_HOLD,
                Inst::FLAG_NOREPLY,
                Inst::FLAG_PER_TARGET,
                Inst::FLAG_HOLD | Inst::FLAG_NOREPLY | Inst::FLAG_PER_TARGET,
            ] {
                let i = Inst::instruction(op, flags);
                assert!(!i.is_status());
                assert_eq!(i.opcode(), Some(op));
                assert_eq!(i.result(), None);
                assert_eq!(i.hold(), flags & Inst::FLAG_HOLD != 0);
                assert_eq!(i.profile(), flags & Inst::FLAG_PROFILE != 0);
                assert_eq!(i.noreply(), flags & Inst::FLAG_NOREPLY != 0);
                assert_eq!(i.per_target(), flags & Inst::FLAG_PER_TARGET != 0);
                assert_eq!(Inst::from_byte(i.as_byte()), i);
            }
        }
        // The byte of a WRITE with HOLD and NOREPLY, bit by bit.
        let i = Inst::instruction(Write, Inst::FLAG_HOLD | Inst::FLAG_NOREPLY);
        assert_eq!(i.as_byte(), 0b0011_0101);
    }

    #[test]
    fn inst_instruction_keeps_only_the_defined_flags() {
        let all = Inst::FLAG_HOLD | Inst::FLAG_NOREPLY | Inst::FLAG_PER_TARGET;
        assert_eq!(Inst::instruction(Opcode::Write, 0xFF).as_byte(), 0x30 | all);
        // Bit 1 is reserved and stays 0.
        assert_eq!(Inst::instruction(Opcode::Write, 0x02).as_byte(), 0x30);
        // A flag byte with bit 7 set does not make a status.
        assert!(!Inst::instruction(Opcode::Write, 0x80).is_status());
    }

    #[test]
    fn inst_status_round_trips_every_result() {
        for bits in 0..=9 {
            let result = ResultCode::from_bits(bits).unwrap();
            for alert in [false, true] {
                let s = Inst::status(result, alert);
                assert!(s.is_status());
                assert_eq!(s.result(), Some(result));
                assert_eq!(s.alert(), alert);
                assert_eq!(s.opcode(), None);
                assert_eq!(s.as_byte(), 0x80 | (bits << 2) | alert as u8);
            }
        }
    }

    #[test]
    fn inst_rejects_what_the_protocol_does_not_define() {
        // An instruction byte with opcode 0, and a status with a reserved
        // result code.
        assert_eq!(Inst::from_byte(0x00).opcode(), None);
        for bits in 10..=31u8 {
            let s = Inst::from_byte(0x80 | (bits << 2));
            assert!(s.is_status());
            assert_eq!(s.result(), None, "{bits}");
        }
    }

    /// The three lengths of sec 8.1.
    #[test]
    fn rescue_pulse_bounds() {
        assert_eq!(RESCUE_PULSE_MIN_US, 250);
        assert_eq!(RESCUE_PULSE_ALWAYS_US, 800);
        assert_eq!(RESCUE_PULSE_HOST_US, 1_000);
    }

    #[test]
    fn span_math() {
        assert_eq!(len_for(2), 5);
        assert_eq!(payload_len(5), 2);
        assert_eq!(len_for(3), 6);
        assert_eq!(payload_len(6), 3);
        // PING: empty payload.
        assert_eq!(len_for(0), 3);
        assert_eq!(payload_len(3), 0);
        assert_eq!(covered_len(3), 4);
        assert_eq!(footprint(3), 6);
        // Largest frame.
        assert_eq!(len_for(MAX_PAYLOAD), 255);
        assert_eq!(payload_len(255), MAX_PAYLOAD);
        assert_eq!(footprint(255), 258);
        assert_eq!(MAX_FRAME, 258);
        assert_eq!(covered_len(255), 256);
    }
}
