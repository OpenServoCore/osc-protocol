//! osc-native wire primitives: ID, packed `INST` byte, and frame span math.
//! Layout only - no buffering.

use crate::bytes::FrameBytes;

/// Frame ID byte. `0x01..=0xF9` unicast, `0xFE` broadcast; `0x00`/`0xFF` and
/// `0xFA..=0xFD` never address a servo on the wire.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Id(pub u8);

impl Id {
    /// The broadcast address, `0xFE`.
    pub const BROADCAST: Self = Self(0xFE);

    /// Any byte, unchecked. [`is_valid`](Self::is_valid) says whether it
    /// can address a servo.
    #[inline]
    pub const fn new(b: u8) -> Self {
        Self(b)
    }

    /// Validated unicast constructor; accepts only `0x01..=0xF9`.
    #[inline]
    pub const fn try_unicast(b: u8) -> Option<Self> {
        match b {
            0x01..=0xF9 => Some(Self(b)),
            _ => None,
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

    /// Servo-side "is this frame for me": true when the frame ID (`self`) is
    /// broadcast or equals the servo's own `other`.
    #[inline]
    pub const fn addresses(self, other: Id) -> bool {
        self.is_broadcast() || self.0 == other.0
    }
}

/// Operational baud: four rates, default 1M. Recovery is the rescue
/// break's job, so no crawl-speed fallback exists. The discriminant
/// IS the `baud_rate_idx` config register value - wire ABI, do not reorder.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
pub enum BaudRate {
    /// 500 000 baud.
    #[default]
    B500000 = 0,
    /// 1 000 000 baud.
    B1000000 = 1,
    /// 2 000 000 baud.
    B2000000 = 2,
    /// 3 000 000 baud.
    B3000000 = 3,
}

impl BaudRate {
    /// The rescue rate: the option floor, entered only via rescue
    /// break - volatile, config register untouched.
    pub const RESCUE: Self = Self::B500000;

    /// The rate index, the `baud_rate_idx` register value.
    pub const fn as_idx(self) -> u8 {
        self as u8
    }

    /// The rate in baud.
    pub const fn as_hz(self) -> u32 {
        match self {
            BaudRate::B500000 => 500_000,
            BaudRate::B1000000 => 1_000_000,
            BaudRate::B2000000 => 2_000_000,
            BaudRate::B3000000 => 3_000_000,
        }
    }

    /// `None` unless `hz` is a catalog rate exactly.
    pub const fn from_hz(hz: u32) -> Option<Self> {
        match hz {
            500_000 => Some(BaudRate::B500000),
            1_000_000 => Some(BaudRate::B1000000),
            2_000_000 => Some(BaudRate::B2000000),
            3_000_000 => Some(BaudRate::B3000000),
            _ => None,
        }
    }

    /// `None` unless `idx` is `0..=3`.
    pub const fn from_idx(idx: u8) -> Option<Self> {
        match idx {
            0 => Some(BaudRate::B500000),
            1 => Some(BaudRate::B1000000),
            2 => Some(BaudRate::B2000000),
            3 => Some(BaudRate::B3000000),
            _ => None,
        }
    }
}

/// Instruction opcode, `INST` bits `[6:4]`. `0x0` is invalid.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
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
    /// `b` is the already-extracted 3-bit field; `0x0` and `>0x7` reject.
    #[inline]
    pub const fn from_bits(b: u8) -> Option<Opcode> {
        match b {
            0x1 => Some(Opcode::Ping),
            0x2 => Some(Opcode::Read),
            0x3 => Some(Opcode::Write),
            0x4 => Some(Opcode::Commit),
            0x5 => Some(Opcode::Gread),
            0x6 => Some(Opcode::Gwrite),
            0x7 => Some(Opcode::Mgmt),
            _ => None,
        }
    }
}

/// Status result code, `INST` bits `[6:2]`. `10..=31` reserved/invalid.
/// `Stream` marks a servo-initiated TEL burst frame (not a command ack), so
/// parsers split the two without state.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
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
    /// `b` is the already-extracted 5-bit field; `10..=31` reject.
    #[inline]
    pub const fn from_bits(b: u8) -> Option<ResultCode> {
        match b {
            0 => Some(ResultCode::Ok),
            1 => Some(ResultCode::Instruction),
            2 => Some(ResultCode::Range),
            3 => Some(ResultCode::Access),
            4 => Some(ResultCode::Validation),
            5 => Some(ResultCode::Busy),
            6 => Some(ResultCode::Limit),
            7 => Some(ResultCode::PredecessorSilent),
            8 => Some(ResultCode::Hardware),
            9 => Some(ResultCode::Stream),
            _ => None,
        }
    }
}

/// MGMT sub-op, payload byte 0.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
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
    /// `None` for an unknown sub-op byte.
    #[inline]
    pub const fn from_byte(b: u8) -> Option<MgmtOp> {
        match b {
            0x01 => Some(MgmtOp::Enum),
            0x02 => Some(MgmtOp::Assign),
            0x03 => Some(MgmtOp::Save),
            0x04 => Some(MgmtOp::Reboot),
            0x05 => Some(MgmtOp::Factory),
            0x06 => Some(MgmtOp::Cal),
            _ => None,
        }
    }
}

/// Packed `INST` byte. Bit 7 selects the layout: instruction (opcode `[6:4]` +
/// flags `[3:0]`) or status (result `[6:2]` + bit 1 reserved + ALERT bit 0).
/// Every bit pattern is representable; validity comes from the typed
/// accessors.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Inst(pub u8);

impl Inst {
    /// Bit 0 on writes: stage the write, COMMIT applies it.
    pub const FLAG_HOLD: u8 = 1 << 0;
    /// Bit 0 on READ/GREAD: the payload names a profile slot.
    pub const FLAG_PROFILE: u8 = Self::FLAG_HOLD;
    // Bit 1 is reserved (0) in both layouts - freed by the pad deletion,
    // kept for future extensions.
    /// Bit 2: send no status frame.
    pub const FLAG_NOREPLY: u8 = 1 << 2;
    /// Bit 3: a group instruction in the per-target form.
    pub const FLAG_PER_TARGET: u8 = 1 << 3;

    const STATUS_BIT: u8 = 0x80;
    const ALERT_BIT: u8 = 1 << 0;

    /// An instruction byte. Only the low four bits of `flags` are used.
    #[inline]
    pub const fn instruction(op: Opcode, flags: u8) -> Self {
        Self(((op as u8) << 4) | (flags & 0x0F))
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

    /// Opcode of an instruction frame; `None` for status frames or opcode `0`.
    #[inline]
    pub const fn opcode(self) -> Option<Opcode> {
        if self.is_status() {
            return None;
        }
        Opcode::from_bits((self.0 >> 4) & 0x07)
    }

    /// The HOLD flag (bit 0).
    #[inline]
    pub const fn hold(self) -> bool {
        self.0 & Self::FLAG_HOLD != 0
    }

    /// Bit 0's read-side meaning: on READ/GREAD the payload names a
    /// profile slot instead of addr+count. Same bit as HOLD.
    #[inline]
    pub const fn profile(self) -> bool {
        self.hold()
    }

    /// The NOREPLY flag (bit 2).
    #[inline]
    pub const fn noreply(self) -> bool {
        self.0 & Self::FLAG_NOREPLY != 0
    }

    /// The PER_TARGET flag (bit 3).
    #[inline]
    pub const fn per_target(self) -> bool {
        self.0 & Self::FLAG_PER_TARGET != 0
    }

    /// Result code of a status frame; `None` for instruction frames or a
    /// reserved code.
    #[inline]
    pub const fn result(self) -> Option<ResultCode> {
        if !self.is_status() {
            return None;
        }
        ResultCode::from_bits((self.0 >> 2) & 0x1F)
    }

    /// The ALERT bit (bit 0) of a status byte. The servo sets it while its
    /// alarm register is nonzero.
    #[inline]
    pub const fn alert(self) -> bool {
        self.0 & Self::ALERT_BIT != 0
    }
}

/// Max payload bytes; sized so the largest frame fits whole in the ring.
pub const MAX_PAYLOAD: u8 = 252;

/// Default response deadline: chain reclaim + host timeout, not a reply-time prescription.
/// Covers a servo's turnaround and the pauses inside its reply while its
/// control loop runs at a higher priority than the bus, up to the published
/// capacity.
pub const DEFAULT_RESPONSE_DEADLINE_US: u16 = 1000;

/// Byte-times of ring silence that kill a parked partial frame with
/// no break behind it, servo-side. Hosts pace one after garble as margin for
/// servos without the break stamp; a later break ends the junk on its own.
pub const STARVE_HORIZON_BYTE_TIMES: u32 = 64;

/// Rescue pulse: the servo sampler declares rescue at this much
/// continuous dominant low; hosts send ~1 ms for sampler-jitter margin.
pub const RESCUE_PULSE_MIN_US: u32 = 300;

/// UID field width in bytes: UUID-width, fixed. A chip fills it
/// LSB-first from its silicon ID and zero-pads the tail (the V006's 96-bit
/// ESIG leaves the top four bytes zero); no catalog MCU exceeds 128 bits.
pub const UID_LEN: usize = 16;

/// ENUM reply slots: a broadcast-ENUM reply delays its trigger by
/// `0..ENUM_REPLY_SLOTS` byte-times, drawn from the responder's UID CRC
/// XOR its free-running tick. Same-die matchers run cycle-identical
/// firmware and otherwise answer in unison - and two near-equal frames
/// superimposed sub-bit-aligned read back as ONE clean frame instead of
/// the collision garble the walk descends on.
pub const ENUM_REPLY_SLOTS: u8 = 16;

/// TEL burst payload flags byte (`payload[1]`) bit 0: LAST frame of the
/// burst, the line frees after it. Rest reserved 0.
pub const STREAM_FLAG_LAST: u8 = 1 << 0;

/// True iff this frame ends a TEL burst: a `Stream` status whose payload
/// flags byte carries the LAST bit.
#[inline]
pub fn stream_last(inst: Inst, payload: FrameBytes<'_>) -> bool {
    inst.result() == Some(ResultCode::Stream)
        && payload.u8_at(1).is_some_and(|f| f & STREAM_FLAG_LAST != 0)
}

/// TEL frame payload: a `STREAM_HDR`-byte head (seq, flags, the
/// first row's tick), then the rows, one per control tick, each the bytes
/// of its chunks ([`crate::tel::Chunks`]). The row count is implicit in
/// `LEN`; see [`crate::tel::StreamFrame`].
pub const STREAM_HDR: usize = 4;

/// The servo's batch: rows per frame, the burst's last frame fewer. Hosts
/// take the count from `LEN`, never from this.
pub const STREAM_SAMPLES_MAX: usize = 16;

/// Bit-times per character on the wire: start, 8 data, stop.
pub const CHAR_BIT_TIMES: u32 = 10;

/// The law break a trigger spins out: a bracketed 9-bit `0x00` through its
/// stop bit.
pub const LAW_BREAK_BIT_TIMES: u32 = 11;

/// TX-buffer alignment byte at offset 0: keeps the hardware CRC feed
/// halfword-aligned and even; a CRC no-op (leading zero, init = 0). Not part
/// of the wire checksum definition.
pub const ALIGN_BYTE: u8 = 0x00;

/// `LEN` for a `p`-byte payload: `INST + payload + CRC` = `3 + p`.
/// Caller keeps `p <= MAX_PAYLOAD`.
#[inline]
pub const fn len_for(p: u8) -> u8 {
    3 + p
}

/// Payload length recovered from `LEN`: `len - 3` (validate guarantees
/// `LEN >= 3`).
#[inline]
pub const fn payload_len(len: u8) -> u8 {
    len - 3
}

/// Ring bytes for a frame including the break byte: `3 + len` (max 258).
#[inline]
pub const fn footprint(len: u8) -> usize {
    3 + len as usize
}

/// Anchor-inclusive feed-span length (`1 + len`): the wire checksum covers
/// `ID .. payload`, but a span counted from the anchor includes the
/// break's `0x00` no-op byte - the form receivers and buffers use.
#[inline]
pub const fn covered_len(len: u8) -> usize {
    1 + len as usize
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baud_from_hz_takes_catalog_rates_only() {
        for idx in 0..4 {
            let rate = BaudRate::from_idx(idx).unwrap();
            assert_eq!(BaudRate::from_hz(rate.as_hz()), Some(rate));
        }
        assert_eq!(BaudRate::from_hz(993_103), None);
        assert_eq!(BaudRate::from_hz(0), None);
    }

    #[test]
    fn id_classification() {
        assert!(Id::BROADCAST.is_broadcast());
        assert!(Id::BROADCAST.is_valid());
        assert!(!Id::BROADCAST.is_unicast());
        assert!(Id::new(0x01).is_unicast());
        assert!(Id::new(0xF9).is_unicast());
        assert!(!Id::new(0x00).is_valid());
        assert!(!Id::new(0xFF).is_valid());
        assert!(!Id::new(0xFA).is_valid());
    }

    #[test]
    fn id_try_unicast() {
        assert_eq!(Id::try_unicast(0x00), None);
        assert_eq!(Id::try_unicast(0x01), Some(Id::new(0x01)));
        assert_eq!(Id::try_unicast(0xF9), Some(Id::new(0xF9)));
        assert_eq!(Id::try_unicast(0xFA), None);
        assert_eq!(Id::try_unicast(0xFE), None);
    }

    #[test]
    fn id_addresses() {
        assert!(Id::BROADCAST.addresses(Id::new(0x05)));
        assert!(Id::new(0x05).addresses(Id::new(0x05)));
        assert!(!Id::new(0x05).addresses(Id::new(0x06)));
    }

    #[test]
    fn opcode_from_bits() {
        assert_eq!(Opcode::from_bits(0x0), None);
        assert_eq!(Opcode::from_bits(0x1), Some(Opcode::Ping));
        assert_eq!(Opcode::from_bits(0x7), Some(Opcode::Mgmt));
    }

    #[test]
    fn result_from_bits() {
        assert_eq!(ResultCode::from_bits(0), Some(ResultCode::Ok));
        assert_eq!(
            ResultCode::from_bits(7),
            Some(ResultCode::PredecessorSilent)
        );
        assert_eq!(ResultCode::from_bits(8), Some(ResultCode::Hardware));
        assert_eq!(ResultCode::from_bits(9), Some(ResultCode::Stream));
        assert_eq!(ResultCode::from_bits(10), None);
        assert_eq!(ResultCode::from_bits(31), None);
    }

    #[test]
    fn mgmt_from_byte() {
        assert_eq!(MgmtOp::from_byte(0x00), None);
        assert_eq!(MgmtOp::from_byte(0x01), Some(MgmtOp::Enum));
        assert_eq!(MgmtOp::from_byte(0x05), Some(MgmtOp::Factory));
        assert_eq!(MgmtOp::from_byte(0x06), Some(MgmtOp::Cal));
        assert_eq!(MgmtOp::from_byte(0x07), None);
    }

    #[test]
    fn inst_instruction_roundtrip() {
        let i = Inst::instruction(Opcode::Write, Inst::FLAG_HOLD | Inst::FLAG_NOREPLY);
        assert!(!i.is_status());
        assert_eq!(i.opcode(), Some(Opcode::Write));
        assert!(i.hold());
        assert!(i.noreply());
        assert!(!i.per_target());
        assert_eq!(i.result(), None);
    }

    #[test]
    fn inst_profile_is_bit0_read_side() {
        let r = Inst::instruction(Opcode::Read, Inst::FLAG_PROFILE);
        assert!(r.profile());
        assert!(r.hold());
        let plain = Inst::instruction(Opcode::Read, 0);
        assert!(!plain.profile());
    }

    #[test]
    fn inst_status_roundtrip() {
        let s = Inst::status(ResultCode::Range, true);
        assert!(s.is_status());
        assert_eq!(s.result(), Some(ResultCode::Range));
        assert!(s.alert());
        assert_eq!(s.opcode(), None);
    }

    #[test]
    fn inst_status_no_flags() {
        let s = Inst::status(ResultCode::Ok, false);
        assert_eq!(s.0, 0x80);
        assert!(!s.alert());
        assert_eq!(s.result(), Some(ResultCode::Ok));
    }

    #[test]
    fn stream_last_detects_the_burst_end() {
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

    #[test]
    fn span_math() {
        assert_eq!(len_for(2), 5);
        assert_eq!(payload_len(5), 2);
        // Odd payload: no pad, LEN even-legal.
        assert_eq!(len_for(3), 6);
        assert_eq!(payload_len(6), 3);
        // PING: empty payload.
        assert_eq!(len_for(0), 3);
        // Largest frame.
        assert_eq!(len_for(MAX_PAYLOAD), 255);
        assert_eq!(footprint(255), 258);
        assert_eq!(covered_len(255), 256);
    }

    #[test]
    fn span_covered_matches_vectors() {
        // "00 05 07 30 80 01 2C 01" - WRITE id 5, p=4 payload, LEN 7.
        assert_eq!(len_for(4), 7);
        assert_eq!(covered_len(7), 8);
        assert_eq!(footprint(7), 10);
    }
}
