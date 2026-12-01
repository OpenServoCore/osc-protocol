# OSC-Native Protocol Specification

The normative specification of the osc-native servo-bus protocol:
break-framed, 5 overhead bytes per frame, hardware-CRC-friendly, designed
to run whole on sub-$0.20 MCUs. Every physical-layer behavior the design
leans on was measured on real silicon (V006 servo, V203 HSE host).

## 1. Goals and non-goals

The philosophy in one line: **an efficient wire and a quick turnaround -
low latency as the product of both.** Spend the fewest bytes per exchange,
and never make the wire wait on the CPU. Simplicity is the mechanism, not
a trade-off: every byte and every microsecond this protocol saves over
DXL comes from deleting machinery, not adding it.

Goals, in priority order:

1. **Simplicity** - the servo-side transport should be a two-state framer, a
   counted DMA ring, and a dispatcher. No per-byte parsing, no byte stuffing,
   no unstuffing pass, no hardware-timed reply grid, no RDT tuning surface.
2. **Wire efficiency and turnaround** - 5 overhead bytes + a break per
   frame (DXL: 10-12 plus stuffing), and length is known two bytes in, so
   dispatch and reply staging overlap the instruction's own wire time; the
   reply's first byte waits on nothing - not a completed encode (streaming
   TX), not a folded CRC (hardware CRC engine), not a reply grid
   (enable-when-ready).
3. **Cheap-MCU fit** - everything must run on the V006 tier: one UART, one
   DMA ring, the SPI block as a CRC engine, no input capture, no crystal.
4. **Recoverability in the field** - a servo must be reachable regardless of
   its configured baud or ID (rescue break, UID enumeration).

Non-goals: DXL wire compatibility; multi-host arbitration (a single host
schedules the bus); encryption/auth.

## 2. Physical layer

Single-wire half-duplex TTL bus, 3.3 V, host-scheduled (exactly one talker
at any time by protocol construction). Two bus roles, and the names mean
the roles: the **host** is the end that schedules every exchange; a
**servo** is any addressable device that responds - a bus-device role, not
a motor (a sensor node or a downstream gateway speaks the servo role
unchanged).

- **Servo pin**: the USART TX pin with `HDSEL` (single-wire mode). RX is
  internally tied to the pin; the wire needs no dedicated RX pin and no
  direction buffer. Bus side: series R + pull-up (+ optional TVS); a
  buffer's roles collapse into the drive discipline below.
- **Drive discipline**: a servo pin is AF open-drain for good, transmitting
  included (the half-duplex TX configuration). A servo only
  ever pulls the line low; the host-end pull-up (plus a weak keeper on each
  servo board) holds mark. A servo therefore has no release deadline and
  writes no GPIO per frame. The osc adapter's pin is AF open-drain for good
  too, so its rising edges ride the pull-up, which must sit at its end. A
  host may instead drive its own frames push-pull for fast edges, releasing
  to open drain within the reply gap (sec 6). A node that idles push-pull
  clamps every other talker: this rule is the buffer replacement, not
  an optimization.
- **Own-TX echo**: none on V006 - HDSEL gates RX during TX. Firmware
  never needs echo masking. The osc adapter runs full duplex (its TX and
  RX pins both on the wire) and turns its receiver off while it holds the
  wire, so neither its own bytes nor its own breaks reach its ring.
  The protocol itself is agnostic.
- **Baud**: each device stores its operational rate, and the device decides
  which rates it offers. A device that cannot be reached at its rate is
  recovered with the rescue break (sec 8.1). Servos run HSI; the host must
  be crystal-clocked.
  Measured margin: the V006 cannot be detuned far enough (±3.4 % full
  HSITRIM throw) to break 3 M framing or data in either direction -
  ≥3× the trimmed-HSI ±1 % budget, and lower rates only widen it.
- **Rescue baud**: 0.5 M on every device, whatever rates it offers.
  Entered only via rescue break (sec 8.1).

## 3. Framing

A frame is delimited by a **UART break**. **Protocol law: a transmitted
break is exactly 10 bit-times dominant - one character time.** The shape
is one 9-bit `0x00` character (M=1, bit 8 = 0): start + 9 data lows =
10 low bit-times, then a clean stop bit. Unforgeable by data (every UART
byte contains a high stop bit within 10 bit-times); no sync header, no
byte stuffing, no content restrictions.

Why a law and not a floor: break ≡ one character time keeps every
timing model exact - the framer's footprint algebra counts the break as
one byte slot, so an over-long break is a constant error tax on every
span - and the law shape is
precisely the LIN break definition (LBDL=0), so any LIN-capable
receiver gets hardware break detection with a deterministic 10-bit
anchor. Bridge-class hosts use exactly that: the osc adapter frames
every reply at its detected breaks. The servo cannot: its bus is
one pin under HDSEL, which disables the USART's LIN break detector on the
target silicon, so it times the low on the pin instead - a
detector that qualifies at 9.5 bit-times, past the longest data low (9)
and inside the law break (10), sec 3.4. The half bit above 9 absorbs
the open-drain rise that lengthens every low (sec 2). Hardware `SBK` is off-law
(~14 bit-times measured).

**Receivers stay length-tolerant**: any ≥10-bit dominant span is one
break (rescue pulses, garble, and long breaks all require this). Both ends
transmit the law shape: the host sends it directly, and the V006 reply
path sends the bracketed-M `0x00` character rather than hardware `SBK`
(same blocking shifter contract, 3 bits shorter).

Measured break behavior that the framer relies on:

- The break detector fires 1:1 per law break, and the break rings
  as exactly one `0x00` byte via DMA.
- A break of _any_ length is exactly one event - the detector re-arms only
  on the rising edge that ends it, so long breaks cannot spam.
- A mid-frame framing error does not halt reception: the garbled byte
  rings and the stream continues - and it raises nothing at all
  (lows under 9.5 bit-times are invisible to the detector, and no
  interrupt is enabled on the error flags, sec 3.4). Ring + NDTR are
  the only ground truth.
- Hardware `SBK` sends ~14-bit breaks (4.7 µs at 3 M, zero variance,
  both chip families) - which is why the law shape is a 9-bit
  `0x00` character, not `SBK`; receivers accept both (≥10 = break).

### 3.1 Frame anatomy

Both directions use one shape (symmetric framing keeps the framer identical
for hosts, servos, and chain-snooping peers):

```
BREAK | ID | LEN | INST | payload[0..p] | CRC_lo | CRC_hi
```

- `ID` - 1 byte. `0x01..0xF9` unicast, `0xFE` broadcast, `0x00`/`0xFF`
  invalid (never valid on the wire: `0x00` is the break's ring byte, `0xFF`
  is idle-line noise), `0xFA..0xFD` reserved. In status frames, `ID` is the
  responder's ID.
- `LEN` - u8: count of bytes following it (`INST` + payload + CRC =
  `3 + p`, any value ≥ 3). Frame end is knowable at byte 2:
  `end = len_pos + 1 + LEN`. Max payload is 252 bytes - deliberately
  sized so the largest legal frame (258 ring bytes) fits whole in the RX
  ring, which deletes chunked consumption from the framer and all
  per-transfer capability limits (sec 4.1). Fleet-scale group ops fit
  comfortably (sec 4.1); bigger transfers split into frames. A corrupted
  `LEN` cannot wedge the framer: the frame fails CRC at its computed end, and
  any subsequent break re-anchors (the break wake fires mid-frame too).
- `INST` - bit 7: `0` = instruction, `1` = status (snoopers classify frames
  without state; there is no status opcode). Instructions: bits [6:4]
  opcode, bits [3:0] flags (sec 4). Status: bits [6:2] result code, bit 1
  reserved (0), bit 0 = ALERT (sec 4.3).
- `CRC` - little-endian osc-CRC-16 (sec 3.2) over the frame bytes
  `ID .. payload`.

### 3.2 osc-CRC-16

The covered bytes are **the frame bytes `ID, LEN, INST, payload`** -
`3 + p` bytes, any parity, in natural wire order. Over that span:

**CRC-16/ARC**: poly `0x8005` reflected (table form `0xA001`), init
`0x0000`, reflected input and output, no output XOR. Check value:
`crc("123456789") = 0xBB3D`. This is the textbook CRC-16 - any catalog
implementation works verbatim; no prefix, no byte swapping, no framing
quirks.

Hardware rationale: the V006 SPI CRC unit in **16-bit LSB-first mode**
(poly register `0x8005`) shifts each little-endian halfword low byte
first, low bit first - the exact bit order the UART itself puts on the
wire - so DMA feeds the byte buffer unmodified and the engine computes
the reflected CRC natively, accumulating across split DMA arms (ring
wrap), at ~0.36 µs/B wall and ~zero CPU. The engine's register
holds the **bit-reversed** checksum (its shifter mirrors the reflected
algorithm); the chip bit-reverses the 16-bit result once per frame
(~40 cycles via the multiply trick - no table) when patching TX bytes or
comparing an RX verdict. Verified on silicon:
`TCRCR("12345678") = 0xB93C = bitrev16(ARC = 0x3C9D)`.

The engine's halfword DMA appetite (even start address, whole
halfwords) is satisfied **by construction, at any frame parity**, because a
leading `0x00` is a mathematical no-op under this flavor (`init = 0`:
zero state shifting zero bits stays zero):

- **Feed start** - the covered span begins at `ID = anchor + 1`, and one
  of `anchor` / `anchor + 1` is always even. Even anchor: feed from the
  anchor, the break's ring byte leads as a no-op. Odd anchor: feed from
  `ID` directly. The break byte is a free alignment shim, included or
  excluded as parity demands.
- **Feed end** - a span with a trailing odd byte feeds its even bulk by
  DMA; the last byte is folded into the read-back CRC state in software
  (8 reflected shift steps, ~30 cycles - the only software CRC that
  exists on the servo).

On TX the frame buffer keeps a literal `0x00` at offset 0 for the same
alignment (CRC DMA reads from offset 0, UART TX DMA from offset 1: one
buffer, two channel MARs, no copies); an odd payload feeds `p − 1` bytes
by DMA and folds the last at CRC-patch time. These are silicon
conveniences, **not protocol**: the wire checksum is defined purely over
`ID .. payload`, and nothing at the wire level constrains length or
position parity.

Consequences worth naming: frame anchors may land at any ring parity
(there is no even-anchor invariant); the RX ring is armed once at boot
and **never reloaded**; a bare break on the bus is harmless (its lone
ring byte shifts parity, which does not matter); and a mid-frame FE
costs at most the one garbled frame.

Test vectors (covered bytes → CRC):

```
01 03 10                 → 0xFC50  (PING id 1)
05 07 30 80 01 2C 01     → 0xB3B1  (WRITE id 5, addr 0x0180, data 2C 01)
03 07 20 00 02 08 00     → 0x7015  (READ id 3, addr 0x0200, count 8)
02 06 30 00 01 AA        → 0x0D07  (WRITE id 2, addr 0x0100, data AA; p=3, LEN even-legal)
```

### 3.3 Resync

Any CRC failure, LEN overrun, or framing anomaly drops the frame and
returns the framer to HUNT, the state that waits for a break; the next
break is a hardware resync point.
There is no FF-FF-FD-style hunting cold path - the break _is_ the hunt.
A mid-frame FE costs one frame (CRC rejects it), never the stream.
What a framing anomaly may and may not tell the implementation is
normative - see sec 3.4.

### 3.4 Fault contract (normative)

The receive side has two distinct signals, and the protocol binds them
to two distinct roles:

- **The break detector is the wake.** It is length-qualified - only a
  dominant span held past 9.5 bit-times fires it, a length valid data
  never reaches (9 at most) and the sec 3 law break always does (10) - and
  any-length span raises exactly one event, **fired a break-length into
  the span**. That can be before the stop-bit sample rings the break's
  `0x00`: a wake may beat its own byte into the ring, so its
  ring-dependent service waits on the ring, never on the wake. On the
  target silicon HDSEL disables the USART's LIN break detector, so
  the detector is a timer on the bus pin that counts only while the line
  is low and is zeroed by every rising edge, so its overflow can only be
  a break. It is the ONLY receive interrupt an implementation
  enables, and it is deaf to the implementation's own break.
- **The per-character error flags (FE/ORE/NE) are not events at all.**
  They are latched, positionless, coalescing, and unsafe to retire
  mid-stream - so no interrupt is ever enabled on them. They latch
  silently, self-clear incidentally under DMA drain traffic, and MAY be
  polled from a cold path as line-noise telemetry; nothing else may read
  them, and no decision may derive from them.

A real error therefore never interrupts anything. Its consequences
surface exactly where data-driven handling already looks: a corrupted
byte fails its frame's CRC verdict (drop + count, no reply, host
timeout+retry); a noise byte between frames rings into junk the next
break's resolution scans off; a corrupted LEN mis-strides and dies at
the next geometry check or CRC. Reception itself never halts on an
error character.

The contract, binding on every implementation of this protocol:

- **Positions come from ring data**, with one exception: a
  break's position MAY be taken from a hardware latch at the detector's
  fire (the ring position the detector's DMA stamps), never from a
  wake's service time. Such a position may only END candidates - a frame
  never straddles a break, so a candidate a later break lies inside is
  junk - and never accepts one: the CRC remains the sole acceptance
  authority. No frame may be dropped, killed, or rejected on wake
  evidence. The death authorities are CRC verdicts, geometry checks, a
  later break's latched position, and the starve horizon.
- **Times come from data-cadence projections only** (`now + missing
  byte-times`). A wake's arrival time MUST NOT enter any timing grid.
  (The sec 8.3 CAL ruler times breaks too, by the detector's hardware
  stamp, never by the wake.)
- **Breaks are not countable events.** Service can lag the wire, and N
  breaks can coalesce into one service; all break handling MUST be
  idempotent, and freshness (did bytes ring since the last service?)
  MUST be derived from the ring, never assumed. Latched positions
  coalesce too: only the newest is used, and it is enough.

Bytes before a break never delay the frame after it: whatever they
spelt (noise, faster- or slower-baud garble, another protocol's traffic,
a frame cut mid-send), the break's latched position ends every candidate
that straddles it, so the next frame is answered as fast as on a quiet
bus. **The accepted limitation** (the price of break-framed delimiting)
is what no later break bounds: a plausible junk header with nothing but
silence behind it, or garble inside a frame, parks the resolver until
data kills it - footprint-fill CRC (≤ 258 bytes) or the starve horizon
(64 byte-times of ring silence), whichever comes first - or until the
next break arrives. The length qualification shrinks the wake surface:
only garble containing a dominant span past 9.5 bit-times (slower-baud
traffic heard at a faster-configured servo) can wake the resolver into
junk at all - noise and faster-baud garble ring silently and cost
nothing until the next real break.

## 4. Instruction set

`INST` bit 7 = 0; opcode in bits [6:4], flags in bits [3:0]:

| flag  | name           | meaning                                                                        |
| ----- | -------------- | ------------------------------------------------------------------------------ |
| bit 0 | HOLD / PROFILE | writes: staged, applied by COMMIT · reads: payload names a profile slot (sec 4.2) |
| bit 1 | -              | reserved (0) - future extension                                                |
| bit 2 | NOREPLY        | suppress the status frame                                                      |
| bit 3 | PER_TARGET     | group op uses per-target addressing                                            |

| op  | name    | payload                                                              | reply                                 |
| --- | ------- | -------------------------------------------------------------------- | ------------------------------------- |
| 0x0 | invalid | (INST 0x00 never valid, like ID 0x00)                                |                                       |
| 0x1 | PING    | -                                                                    | status: model(2), fw(2) - no UID: 16 more bytes on the hottest liveness check; the UID is an internal value and MGMT ENUM (sec 8.2) is its only reader |
| 0x2 | READ    | addr(2), count(2)                                                    | status: data(count)                   |
| 0x3 | WRITE   | addr(2), data(n)                                                     | status: empty (ack)                   |
| 0x4 | COMMIT  | - (usually broadcast)                                                | broadcast: none; unicast: empty status |
| 0x5 | GREAD   | addr(2), count(2), id-list - or PER_TARGET: [id, addr(2), count(2)]× | status chain (sec 5)                     |
| 0x6 | GWRITE  | addr(2), count(1), [id, data(count)]× - or PER_TARGET: [id, addr(2), count(1), data(count)]× | none (NOREPLY implied)                |
| 0x7 | MGMT    | sub-op byte + args (sec 8)                                              | per sub-op                            |

Notes:

- Every integer in a payload is little-endian.
- A GREAD or GWRITE names its servos in the payload. A servo looks for
  its own ID there and does not look at the frame's `ID`. A host sends the
  frame to broadcast.
- A group payload lists at least one servo, and its entries are whole. A
  uniform GWRITE has a `count` of at least 1. A PER_TARGET GWRITE entry
  may have a `count` of 0, like a WRITE with no data. A servo that cannot
  parse a group payload cannot know whether it is listed, so it stays
  silent.
- An ID may be listed more than once. The servo takes its first entry.
- READ/WRITE collapse DXL's five read variants and three write variants:
  a single-target read is a one-slot GREAD; WRITE+HOLD is RegWrite; COMMIT
  is Action; GWRITE is SyncWrite; GWRITE+HOLD+COMMIT is the atomic fleet
  update. Addressing mode is one flag, and it stops there.
- Status result codes: see sec 4.3.
- The control table is flat (address == offset); `addr` is
  2 bytes, `count` is 2 bytes for reads (kept u16 for field alignment in
  the payload view; values cap at 252, sec 4.1) and 1 byte per GWRITE slice.
- **READ/GREAD addressing is unconstrained** - any `addr`, any `count`.
  WRITE addressing is likewise unconstrained: inbound payloads validate
  through the ring anchor, not the table address.
- A read never delivers a field torn: every field it covers whole is
  copied in one access, whatever its width. Fields of one read may come
  from different control ticks. In a profile read (sec 4.2) the promise
  holds for the first span, for every span of up to 7 bytes, and for a
  longer span that starts at a 4-byte boundary when every span ahead of it
  starts at one too and runs a multiple of 4 bytes; other longer spans
  promise nothing, read such fields alone or through a TEL row. Values
  that must be consistent with each other are read through a TEL row
  (sec 4.4). Reads over 252 B split into multiple frames (sec 4.1), each
  independently snapshotted and CRC'd.

### 4.1 Size limits

`LEN` is the only size limit - one ceiling, no capability registers:

- Payload caps at 252 B. Fleet-scale group ops fit in one frame: a
  uniform GREAD lists 248 IDs - one shy of the full 249-ID unicast space
  (sec 3.1) - a PER_TARGET GREAD 50 targets, a uniform 4 B-data GWRITE 49
  targets.
- Every frame sits whole in the ring until its CRC passes, so
  nothing is applied from an unverified frame - no partial-apply, no
  rollback, and no per-transfer staging caps or capability registers.
- Larger transfers split into multiple frames; a WRITE+HOLD sequence
  with one COMMIT keeps a multi-frame update atomic. Reads are status
  frames under the same ceiling.

### 4.2 Read profiles (indirect addressing, span-granular)

DXL's byte-granular indirect registers are deliberately not replicated:
a byte remap forces the reply through a per-byte pointer chase, defeating
both the copy-once TX path and the hardware CRC. The scattered-telemetry
need they serve (position + velocity + current + temperature live in
different table sections) is met span-granularly instead:

- A **profile region** in the device's table holds slots of span words,
  configured once with ordinary WRITEs - no new instruction, no hidden
  state. Where the region sits, how many slots it has and how a span word
  packs its address and length are up to the device.
- READ/GREAD with the PROFILE flag name a slot instead of addr+count
  (uniform GREAD: `slot, id-list`; PER_TARGET: `[id, slot]×`). The
  hot-loop instruction stays minimal; the span list costs wire bytes once
  at setup and zero per cycle (the reason profiles beat inline
  scatter-gather lists for cyclic telemetry).
- Execution is copy-once: each span is snapshotted at its cumulative
  offset and the wire and CRC arms stream the one contiguous copy,
  engine accumulating across arms - a scattered read costs the same
  one-copy-per-reply as a single-span read. Spans carry **no parity
  constraint** (addresses and lengths may be odd): only the total's
  parity engages the standard tail fold (sec 3.2) - same as sec 4's
  unconstrained plain reads. Alignment decides only how whole the fields
  arrive: the frame is shifted for the first span, so a later span lands
  at its own address mod 4 only when the spans ahead of it add up to
  that.
- Errors are read-time (sec 4.3): a slot index past the region, an empty
  slot, or a span leaving the table is `range`; a slot totalling past the
  252 B reply ceiling (sec 4.1) is `limit`.
- Scattered _writes_ need no counterpart: `WRITE+HOLD` per span plus one
  `COMMIT` is already atomic - inline scatter-writes would add cross-span
  validation complexity for no capability gain.

Implementation note (tearing): a span of up to 7 bytes is copied by the
CPU at any alignment, one natural load per field. A longer later span
whose payload offset matches its address mod 4 copies like a plain read,
every field whole. A longer mismatched span is copied in halfword beats
when both ends have the same parity, which can tear its 4-byte fields,
and in byte beats otherwise, which can tear any of its multi-byte
fields. Hence the sec 4 promise: read such fields alone or through a
TEL row (sec 4.4).

### 4.3 Errors: three layers

There is no status opcode - a status frame is INST bit 7, and its result
code shares the byte (bits [6:2], 32 values). Errors split by layer:

1. **Frame-level** (CRC fail, malformed): **no reply, ever** - a corrupt
   frame's ID is untrustworthy, so a servo cannot know it was addressed.
   The host sees a timeout; the servo increments a diagnostics counter in
   the telemetry region (CRC-fail count, framing-drop count) readable on
   any later read. A latched "I saw a bad frame" reply code would be
   answering a question nobody can safely ask.
2. **Instruction-level** (valid frame, rejected request): the 5-bit result
   code, empty payload - `OK`, `instruction` (unknown op/flags), `range`
   (addr/count out of bounds, or a PROFILE read naming a bad, empty, or
   table-overrunning slot - sec 4.2), `access` (read-only, or SAVE with
   torque enabled),
   `validation` (value rejected by field rules), `busy`, `limit`
   (requested reply exceeds the frame ceiling, sec 4.1), `predecessor-silent`
   (sec 5),
   `hardware`. One more code is not an error at all: `stream` marks the
   unsolicited TEL burst frames of sec 4.4. The numbers are in the table
   below.
3. **Device-level** (alarms: overtemperature, overcurrent, encoder fault):
   orthogonal to any one instruction's result, so it takes no result-code
   space - status bit 0 (**ALERT**) is set on *every* status frame while
   the alarm register is nonzero, prompting the host to read it. The same
   alert-bit semantics as DXL, because they're right. Which alarms exist
   is per model.

The result codes, in status bits [6:2]:

| code     | name                 |
| -------- | -------------------- |
| 0        | `OK`                 |
| 1        | `instruction`        |
| 2        | `range`              |
| 3        | `access`             |
| 4        | `validation`         |
| 5        | `busy`               |
| 6        | `limit`              |
| 7        | `predecessor-silent` |
| 8        | `hardware`           |
| 9        | `stream`             |
| 10 to 31 | reserved             |

### 4.4 Telemetry stream (TEL bursts)

High-rate telemetry rides the bus as a bounded burst of status frames
the servo emits on its own schedule - no extra wire, no side channel,
and every frame under the same CRC as the rest of the protocol. A device
streams a burst only at the rates where a frame of its longest row clears
the wire inside its batch.

A row is a copy of the control table: up to two chunks of it, each a
run of table bytes at its own layout, copied whole once per control
tick. Five registers arm a burst, in the device's own table space at
addresses the device picks, in this order:

| name              | width | access | notes                                              |
| ----------------- | ----- | ------ | -------------------------------------------------- |
| `tel_chunk0_addr` | u16   | RW     | table byte address                                 |
| `tel_chunk0_len`  | u16   | RW     | bytes                                              |
| `tel_chunk1_addr` | u16   | RW     | as chunk 0                                         |
| `tel_chunk1_len`  | u16   | RW     | 0 = one chunk                                      |
| `tel_count`       | u16   | RW     | a committed nonzero write streams that many rows   |

The chunks sit right ahead of the count, so one 10 B WRITE at
`tel_chunk0_addr` sets the row and arms. The arm admits a row whose
first chunk is nonempty and whose chunks lie inside the table and inside
the device's own limits on a row. A row that does not, or an arm at a
rate the device does not stream at, disarms instead of streaming. The
write itself acks (the ack precedes the commit that arms), so a host
checks the row and the rate first. The arm composes with HOLD/COMMIT, so
a goal write and the arm commit together. Every row lands on its own
tick; none is skipped. A committed `tel_count` of 0 disarms.

`tel_count` reads nonzero only while a burst is armed or streams: the
servo zeroes it once the burst's LAST frame is off the wire, and at once
for an arm that does not stream (a row that is no row, a rate the device
does not stream at, an arming ack the host's next frame cut short). A
host that reads it 0 after a burst knows the line is free.

Burst frames are ordinary status frames with result code `stream` - the
one result code that marks a frame no instruction directly owes.
Payload, all LE: a head, then the rows.

```
[0]    stream_seq  u8, increments per frame, wraps
[1]    flags       bit 0 = LAST frame of the burst; rest reserved 0
[2..4] tick        u16, the first row's sample_tick, low 16 bits
[4..]  rows        per row chunk 0's bytes, then chunk 1's
```

`sample_tick` counts the device's control ticks. The row count is
implicit in `LEN`: `(payload - 4) / row bytes`. A frame carries at least
one row; a host accepts any count the payload holds and never assumes a
batch size. Batching is what makes the CRC affordable: framing overhead
amortizes to well under a byte per row.

A host decodes a row by its chunks and the device's table layout: a field
rides in a row when its bytes lie wholly inside one chunk, at the
chunk's offset in the row plus its offset in the chunk
(`osc-protocol::tel::Chunks::offset`). Every field keeps its width and
encoding from the table.

The wire contract during a burst: the host is silent. The servo owns the
line from the arm's ack (or the arming COMMIT's silence) through the
LAST-flagged frame, then the line frees on its own - no polling, no
handshake. There is no abort: the servo ignores breaks and bytes that
reach it in that window, and whatever a host sends there is lost, along
with any burst frame it collides with (a CRC fail and a `stream_seq`
hole). A host waits for LAST, or for its own timeout, before it speaks
again; the first instruction after LAST is served normally, a fresh
re-arm included. The window is bounded by `tel_count`: any count the u16
holds arms. A drive under a long burst is bounded by the servo's own
limits (soft limits, stall timer, current limit), not by the host.

Integrity is the point: a corrupted burst frame fails CRC and is
dropped whole by the host framer - it can never decode as plausible
data - and the drop is visible as a hole in the `stream_seq` numbering
and as a jump in the next frame's `tick`. A host times rows by the
stamps, never by `stream_seq` times a batch size: row i of a frame is
tick `tick + i`. ALERT on a burst frame is the device's fault state at
its first row, per the sec 4.3 device-level contract; faults latch and
the host is silent through a burst, so a fault in any later row shows
in the next frame's ALERT.

The producer never blocks: a row that finds both frame buffers waiting
for the wire is dropped, with no hole in `stream_seq`; the next frame's
`tick` jumps over it. Safety through the silent window is the servo's
own - the current limit, soft-position clamps, the stall timer and fault
latches run in firmware regardless of the bus - and the host's
supervisory reads resume between bursts.

## 5. Coordinated reads (status chains)

GREAD replies arrive as a chain of ordinary status frames, one per listed
servo, in list order. Sequencing is snoop-driven and break-framed, which
makes it cheap and robust:

- Slot 0 replies to the instruction like a unicast read (≥ reply gap after
  instruction end, sec 6).
- Slot k>0 counts _status_ frames (INST bit 7) on the wire since the
  GREAD; when frame k−1 completes (its end is known at its LEN byte - no
  timing inference), slot k starts after reply gap. Snoopers do **not**
  CRC-validate predecessor statuses - the chain consumes nothing from the
  body, only the framing-level end. The end comes from LEN, so a uniform
  GREAD's slot checks it: a predecessor status is either the span the
  GREAD read or an empty error status (sec 4.3), and any other LEN is a
  dropped frame that does not count, leaving the slot to the reclaim
  below. A corrupt status otherwise mis-times one slot at worst, bounded
  by the reclaim window. A servo no slot of which waits on the status
  checks its CRC like any frame's, since its LEN still moves the framer.
- **Reclaim deadline** (DXL chains collapse silently past a dead
  responder; here the recovery is specified): if slot k's predecessor
  produces no break within RESPONSE_DEADLINE of the later of its due
  trigger and the moment slot k is ready (has dispatched the GREAD, or
  has seen the predecessor's predecessor end), slot k takes the slot and
  sets `predecessor-silent` in its status error field. The host sees
  both the gap and the flag. Counting from readiness matters because
  every servo works through the same backlog: absolute lateness can
  exceed any fixed window while the lateness between neighbors stays
  small. The window covers the trigger-to-break lead only - once the
  predecessor's break is observed it is alive, and the window suspends
  for the largest frame's wire time plus RESPONSE_DEADLINE (which covers
  the pauses inside a reply, sec 6) while its frame plays out
  (completion re-sequences the chain; a frame that garbles or wedges
  lets the suspended deadline fire as the reclaim). Keying on the break
  rather than the frame end is what keeps the window baud-independent:
  a frame's wire time grows as the baud falls, its break lead does not.
- Error statuses keep the chain alive; only silence triggers reclaim.

There is no FAST/regular split and no per-block checkpoint CRC: each chain
element is a complete, independently CRC'd status frame, and the break
delimiter gives every snooper hardware resync per element - the problem the
DXL checkpoint format solved does not exist here.

## 6. Timing rules

| parameter               | value                                      | rationale                                                                                  |
| ----------------------- | ------------------------------------------ | ------------------------------------------------------------------------------------------ |
| reply gap               | 12 µs after frame end, at every baud       | host TC→release margin - a register poke, i.e. a time-domain quantity: fixed µs neither balloons at 0.5 M (2 byte-times was 40 µs of mandated silence) nor thins at 3 M |
| RESPONSE_DEADLINE       | stored by each device, one value at all bauds | chain reclaim (trigger-to-break lead, sec 5) + host timeout; covers the servo's turnaround and the idle gaps inside its reply under traffic up to the published capacity; NOT a reply-time prescription - a servo replies when ready |
| break length (TX)       | exactly 10 bit-times (sec 3 law; 9-bit 0x00 character) | break ≡ 1 character: exact span algebra + LIN-detectable; SBK (~14 bits) is off-law |
| inter-frame gap (host)  | none required                              | breaks self-delimit; back-to-back host frames are legal                                    |

Each device stores its own RESPONSE_DEADLINE where a host can read and
set it.

Turnaround (instruction wire-end to status break fall) is a derived
quantity, checked against RESPONSE_DEADLINE, not a budget of its own.
Measured on the osc-servo with the motor at rest (torque off), ping p50
is about 70 us at 1 M and 77 us at 3 M (p99 99 us), a 32 B READ 81 us
and a goal WRITE 166 us at 3 M. The instruction's own bytes cost nothing
on top, since dispatch overlaps their arrival.

A reply may pause between its bytes while the device runs work of a
higher priority than the bus. Each pause stays far inside the starve
horizon (sec 3.4), and RESPONSE_DEADLINE covers it.

The intended hot loop leans on writes being free of turnaround entirely:
`GWRITE(HOLD|NOREPLY) × groups → COMMIT (broadcast, silent) → GREAD
telemetry chain` - writes cost pure wire time (back-to-back frames are
legal), the apply instant is one broadcast, and the telemetry chain is
the implicit ack: a rejected write surfaces within one cycle as the
ALERT bit on that servo's status (sec 4.3).

## 7. Host requirements

- Crystal-clocked UART with break send (the osc-adapter, or any
  USB-serial with SBK).
- A break detector that places every received break in the RX stream: a
  frame starts only at a break, and a claimed frame that spans a later
  break is junk. The osc adapter reads its DMA ring count in the LIN break
  detector's interrupt, which preempts everything else so it lands within
  a byte-time of the break.
- osc-CRC (textbook CRC-16/ARC, sec 3.2).
- The bus pull-up, at the host end: servos only pull low (sec 2).
- Drive discipline if on a buffer-less bus (release when idle).
- Schedule the bus: one outstanding instruction / chain at a time;
  timeout = RESPONSE_DEADLINE + frame time, plus per chain slot the
  larger of RESPONSE_DEADLINE and the slots' readiness lag (a silent
  slot's successor reclaims one RESPONSE_DEADLINE after it is ready, sec
  5, and readiness trails the GREAD by the bus backlog every servo works
  through, stretched by its kernel: for the osc-servo a host allows
  5 ms, sized at its moving kernel load).

## 8. Management plane (MGMT sub-ops)

The first payload byte of a MGMT frame is the sub-op, and its args follow:

| byte         | sub-op  | args                                   | section |
| ------------ | ------- | -------------------------------------- | ------- |
| 0x01         | ENUM    | prefix_len(1), prefix(0 to 16)         | 8.2     |
| 0x02         | ASSIGN  | uid(16), new_id(1)                     | 8.2     |
| 0x03         | SAVE    | none                                   | 8.4     |
| 0x04         | REBOOT  | mode(1), and baud(1) when mode is 1    | 8.5     |
| 0x05         | FACTORY | none                                   | 8.5     |
| 0x06         | CAL     | gap_us(2), gaps(1)                     | 8.3     |
| 0x00, 0x07.. | -       | reserved                               |         |

The rescue break of sec 8.1 is a line signal and not a sub-op.

### 8.1 Rescue break

A dominant low ≥ 300 µs at _any_ configured baud commands: switch the UART
to the 0.5 M rescue rate - volatile only; ID retained, config registers
untouched, nothing persisted. A reboot exits rescue back to the configured
baud. The signal itself is baud-agnostic (raw GPIO low suffices at the
host), so it reaches a servo whose rate is unknown, and it unifies a
mixed-rate bus onto one channel in a single pulse. Detection is the slow
loop's job, not the transport's: the break detector fires once per
span, a break-length in, so no receive wake can measure a pulse -
the servo's main loop samples the line pin and the RX ring's DMA counter
once per idle wake (~50 µs cadence off the ADC tick metronome) and
declares rescue after ≥300 µs of continuous low with the ring frozen. The
frozen-ring requirement is what makes the window aliasing-proof at any
host baud: data cannot hold the line low a whole byte-time without
completing a character, and a completed character rings and moves the
counter - the pulse's own ringed `0x00` (it chars ~a byte-time in)
re-anchors the window and everything after it is provably byte-less. The
servo's own TX is the one low the counter cannot see: HDSEL keeps own
bytes out of the ring, so a sample landing on a low bit of an own
byte finds the ring frozen. A sample taken while the servo transmits
therefore restarts the window, and the pin, the TX state and the
declaration share one critical section, so a TX ending between sample
and declaration cannot slip through. Sample spacing needs no bound:
every new fall of the line rings a character within a byte-time, so
ring progress, not sample density, proves the low continuous. The
declaration lands while the pulse still holds the line, so the transport
resyncs at a provably-still ring position. No EXTI storm, no edge
capture, no wake-path branches. Hosts should send pulses of ~1 ms (the
300 µs floor plus generous sampler-jitter margin under load; repeats are
free and idempotent). Recovery flow: rescue break →
talk at 0.5 M → fix the baud register → SAVE (sec 8.4). Limitation: it
cannot interrupt a servo wedged mid-transmit (RX is muted during own
TX) - it is config recovery, not a babble killer.

### 8.2 UID enumeration and ID assignment

The UID is a **fixed 16-byte field** - UUID-width, because the wire format
is the long-lived ABI and no catalog MCU burns in more than 128 bits
(64/96/128 all exist; 96 dominates the STM32-clone pool). A chip fills it
LSB-first from its silicon ID and zero-pads the tail: the V006's
factory-burned 96-bit ESIG lands in the low 12 bytes, UNIID1's
low byte first. Read once at bringup and held as an internal value - not a
table register (it would spend 16 read-only table bytes on something only
discovery reads; ENUM is its sole consumer). The pad costs the prefix tree
nothing: descent depth is driven by where UIDs differ, and same-silicon
chips differ in the low bits.

A UART has no bit arbitration (a servo does not hear its own TX), so
simultaneous responses are garbage - and garbage _is_ the collision signal:

- `MGMT ENUM [prefix_len, prefix…]` (broadcast): `prefix_len` counts bits,
  0..=128; the prefix carries `ceil(prefix_len/8)` bytes. The stream is
  LSB-first - bit k of the UID is `uid[k/8] >> (k%8) & 1`, the same order
  the UART shifts bits onto the wire. A servo whose UID begins with the
  prefix replies `OK` with its full 16-byte UID; everyone else stays
  silent. Mismatches and malformed queries draw no reply on the broadcast
  wire - a nack storm is the one reply a broadcast must never produce
  (unicast keeps the sec 4.3 layer-2 `instruction` verdict). Matching servos
  are same-die replicas running cycle-identical firmware, so an unguarded
  collision is a lie waiting to happen: they answer in unison, and two
  near-equal frames superimposed sub-bit-aligned read back as ONE clean
  frame - the walk records a unique match and the loser's subtree goes
  invisible (measured: superimposed pair probes usually decode as the
  dominant servo verbatim; the residue is literal wire-AND bytes).
  Two rules keep the collision signal honest:
  - **Kill exemption** - colliding IS a matcher's contract, so a staged
    ENUM reply is exempt from any transport wire-safety kill a peer
    matcher's leading reply-break would trigger.
  - **Reply slot draw** - an ENUM reply delays its trigger by
    `(fold(osc-CRC(uid)) XOR tick) mod ENUM_REPLY_SLOTS` byte-times
    (16 slots). The UID term separates same-reel sequential serials; the
    free-running tick term (boot-offset + drift entropy) makes every draw
    fresh, so equal keys cannot hide a pair persistently - unison is a
    per-probe 1-in-16 accident, never a property of the pair.

  Host algorithm: clean reply with a quiet tail → unique match, CONFIRMED
  by probing both one-bit children once (twins differing at that bit
  split deterministically; twins agreeing re-roll their slot draws);
  trailing energy behind a clean frame, garble, or CRC-fail → collision,
  descend one bit and retry; timeout → empty subtree. O(bits · N)
  exchanges plus two confirm probes per servo, boot-time only.
- `MGMT ASSIGN [uid(16), new_id]` (broadcast): the servo whose UID matches
  takes `new_id` - validated 1..=249 (the sole matcher may nack
  `validation` without colliding), applied immediately so the ack already
  leaves from the new id, and mirrored into the config ID register so a
  later SAVE persists it; volatile until then. Solves the
  duplicate-default-ID field pain.

### 8.3 Clock discipline: the CAL break-pair ruler

Most consumers of clock discipline are covered by design:

- Reply timing is event-driven (break-led, when-ready) - nothing is
  scheduled against a clock, so there is no grid for drift to skew.
- HOST↔SERVO comms integrity has ≥3× margin over the worst possible HSI
  state, measured: the chip cannot be detuned far enough to break framing
  or data at 3 M.
- Cross-servo simultaneity is an *event* problem, not a clock problem:
  broadcast COMMIT applies a fleet's held writes in the same instant on
  the shared wire.
- Residual ±1 % scale error (velocity estimates, timeouts, PWM rate) is
  far below what any consumer cares about.

One consumer is NOT covered by the single-sided margin of sec 2: **servo→servo
snoop**. A chain slot fires off its predecessor's *status frame* (sec 5), so
one HSI receives another HSI - the clock budget is PAIRWISE, and factory
spread reaches 7k+ ppm. At 3 M that garbles snooped status tails
(crc/framing counters on every chained servo); trimming a fleet to a
1.4 k ppm worst pair zeroes them, causally.

A passive estimator of host byte cadence has neither reliable food nor
hardware-anchored stamps; the reference is therefore explicit and
hardware-anchored:

**`MGMT CAL [gap_us(2 LE), gaps(1)]` (broadcast ONLY).** The host follows
the frame with `gaps + 1` bare breaks spaced exactly `gap_us` apart, its
crystal (any timer/DMA pacing) keeping the spacing. Each servo times every
break by a stamp its hardware latches at the break detector, never by the
wake's service: every stamp sits the same offset into its break, so the
offset cancels in the difference, and what remains is clock skew plus the
latch's jitter. Service lag, however long, never enters. Contract and
hygiene:

- Broadcast-only: a unicast CAL decodes as an instruction error - its ack
  would put the replier's own break on the wire where the train starts.
  The whole fleet measures one train simultaneously.
- The train follows the announce immediately; no frames inside the train.
  Per-gap gate `|Δ − gap| ≤ gap/16` (wider than any legal clock state,
  far under a missed/spurious break); a train with fewer than half its
  announced gaps valid decides NOTHING. A silent train is abandoned by a
  2-gap watchdog; a stray FE mid-train costs its gap, never the train.
- The train's break bytes are ring noise the resolver's hunt scans off
  silently (sec 3.3) - CAL is invisible to the link counters.
- Breaks decode threshold-free across the entire HSITRIM throw, so
  CAL also *rescues* a servo railed by a bad trim - the ruler works below
  the layer a bad trim breaks.

CAL is the only input to the trim: frame traffic never trims, so nothing
the host sends between trains (any shape, any rate, any seam) moves a
servo's clock. Each train feeds the oscillator-trim loop
(`steps = round(err/step_effect)`, clamped +/-4 per train), applied by the
main loop between frames; the device keeps the applied total where a
host can read it. The step effect is self-measured - chip trim
steps are nonuniform, 1.4-3.2 k ppm/step measured - from one CAL's reading
to the next, over the steps the earlier train applied. Volatile by design.

The host owns the schedule (~4 ms of bus per train): it CALs when it
detects a servo (boot, a servo joining the bus), then periodically to
follow thermal drift (bench fleet offsets grew over a ~1.5 h warm-up);
the interval is the host's choice. A rate change needs no CAL: the trim corrects the
oscillator's frequency, which no baud setting moves.

**Boot guidance: send at least two trains.** Full convergence is a
two-point identification, not a precision problem: the first train's
correction divides by the seeded nominal step effect, and a chip's true
ppm-per-step is only knowable from the apply→remeasure pair - so chips
whose steps are weaker than nominal land one step short on the first
train and finish on the second. Longer trains cannot buy this back
(train noise ~±260 ppm is already a tenth of the smallest step); more
trains can. Converged = the read-back total stable between trains;
two suffice in practice, a third confirms.

### 8.4 Config persistence (SAVE)

DXL gates all EEPROM-region writes behind torque-off - a category error
that conflates the storage medium with the data's mutability. The actual
mid-motion hazard is the **flash program operation** (it stalls
instruction fetch for milliseconds - lethal under a live control loop),
so that is what gets gated:

- Config- and calib-region writes are always allowed (normal field
  validation applies) and hit only the live RAM table - volatile until
  saved.
- `MGMT SAVE` is the only flash-touching operation: requires torque
  disabled (else `access`), programs the persisted images (power-safe
  A/B alternation on the reserved pages), and acks **after**
  completion - the servo is genuinely stalled during program, so hosts
  use a SAVE-specific timeout. A failed program nacks `hardware`.
  FACTORY shares the stall and the timeout.
- No write is torque-gated - there is no section lock. Field validation
  rules still apply to every write; anything genuinely unsafe to change
  mid-motion is the control kernel's job to sequence, not the table's to
  forbid.

Each device states how long its SAVE and FACTORY stall, so a host can
size the timeout.

Side effects: flash wear drops from program-per-write to
program-per-session, and the write stall stops ambushing hosts on
ordinary config writes - it happens exactly once, at a moment the user
chose, with torque provably off.

### 8.5 Reboot / factory

`MGMT REBOOT`, `MGMT FACTORY` - conventional semantics (as in DXL).
REBOOT names where the servo goes, with no default:

| args              | effect                                           |
| ----------------- | ------------------------------------------------ |
| `0`               | reset into the app                               |
| `1 baud_idx`      | reset into the bootloader at that rate (sec 8.6) |

The device defines what each `baud_idx` means. An index it does not
have, or any other args, nack `range` and the servo stays up. The ack
drains at the old rate before the reset. FACTORY takes no args and
always comes back as the app. FACTORY erases every slot of the saved
images, not just the live table, then stages the reboot: the erased
store is the factory state, and the servo comes back on its defaults. It
shares SAVE's torque gate, and a failed wipe nacks `hardware` without
rebooting.

### 8.6 Firmware update

The bootloader and the traffic of an update belong to the device and are
outside this protocol. App servos never frame the bootloader's traffic,
and nothing else uses the bus while it runs.

- Entry: `MGMT REBOOT 1 baud_idx` (sec 8.5). The host always names the
  bootloader's rate, so it can pick a slower one where the wiring is
  unknown, as in a field update.
