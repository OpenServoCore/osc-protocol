# OSC-Native Protocol Specification

This document specifies osc-native, a servo bus protocol on a single-wire
half-duplex UART. It holds what a device needs in order to work with every
other device on the bus: the electrical and bit-level requirements, the
framing, the CRC, the instructions and their payloads, the result codes,
the management operations, and the timing and fault rules. The reasons
behind the design are in [rationale.md](rationale.md).

## 1. Scope and conventions

Every statement in this document is a rule. It binds every device, host
or servo, on any hardware. The one exception is a paragraph that starts
with "Note:". A note explains a rule and binds nobody.

The protocol leaves these to each device, and the device's own
documentation states them:

- the rates it offers and the `baud_idx` of each (sec 2, sec 8.5)
- the layout of its control table, with the places of what this document
  names: the profile region (sec 4.2), the five TEL registers and the
  limits on a row (sec 4.4), RESPONSE_DEADLINE (sec 6), the applied clock
  trim (sec 8.3) and its alarms (sec 4.3)
- the rates at which it streams TEL bursts (sec 4.4)
- the traffic it serves within RESPONSE_DEADLINE (sec 6) and its readiness
  lag in a chain (sec 7)
- how long its SAVE and FACTORY stall (sec 8.4)
- its bootloader and the traffic of a firmware update (sec 8.6)

## 2. Physical layer

Single-wire half-duplex TTL bus, 3.3 V, idle high. A character is one
start bit, 8 data bits with the least significant first, no parity and
one stop bit. There are two bus roles, and the names mean the roles: the **host**
is the end that schedules every exchange, and a **servo** is any
addressable device that responds. A device that is not a motor, such as
a sensor node, speaks the servo role unchanged. The host schedules the
bus so that one device transmits at a time. ENUM is the one exception
(sec 8.2).

- **Drive discipline**: a servo transmits open-drain. It only ever pulls
  the line low and never drives it high, transmitting included. A pull-up
  at the host end holds the line high. A host may drive its own frames
  push-pull, and then releases the line within the reply gap (sec 6) after
  the end of its frame. No device drives the line high while it is idle.
- **Own transmission**: a device does not take its own transmission as
  received traffic. Whether its receiver is off while it sends, or it
  drops what it hears of itself, is up to the device.
- **Baud**: each device stores its operational rate, and the device decides
  which rates it offers. A device that cannot be reached at its rate is
  recovered with the rescue break (sec 8.1). A servo needs no crystal. The
  host's clock is the reference of the bus (sec 8.3), so the host is
  crystal-clocked.
- **Rescue baud**: 0.5 M on every device, whatever rates it offers.
  Entered only via rescue break (sec 8.1).

## 3. Framing

A frame is delimited by a **UART break**. **Protocol law: a transmitted
break is exactly 10 bit-times low - one character time.** The shape is
one `0x00` character with 9 data bits: start + 9 data lows = 10 low
bit-times, then a stop bit. Data cannot forge it, because every character
has a high stop bit within 10 bit-times of its start, so the longest low
in data is 9 bit-times. There is no sync header and no byte stuffing, and
a payload may hold any bytes. Both ends transmit the law shape.

**Receivers stay length-tolerant**:

- A low of 10 bit-times or more is one break, whatever its length. A
  longer break, a rescue pulse (sec 8.1) and a low from a line fault are
  each one break.
- A low of 9 bit-times or less is never a break.
- A framing error in the middle of a frame does not stop reception
  (sec 3.4).

Note: both lengths are in the sender's bit-times, and an open-drain line
rises slowly, so a receiver sees every low a little longer than it was
sent. A threshold near 9.5 of the receiver's own bit-times leaves room on
both sides.

### 3.1 Frame anatomy

Both directions use one shape:

```
BREAK | ID | LEN | INST | payload[0..p] | CRC_lo | CRC_hi
```

- `ID` - 1 byte. `0x01..0xF9` unicast, `0xFE` broadcast, `0x00`/`0xFF`
  never valid, `0xFA..0xFD` reserved. In status frames, `ID` is the
  responder's ID.
- `LEN` - u8: count of bytes following it (`INST` + payload + CRC =
  `3 + p`, any value ≥ 3). The frame ends `LEN` bytes after the `LEN`
  byte, so its end is known two bytes in. Max payload is 252 bytes
  (sec 4.1), so the largest frame is a break and 257 bytes: 258
  byte-times on the wire, the break counted as one. A corrupted `LEN`
  cannot stall a receiver: the frame fails CRC at its computed end, and
  any later break starts a new frame, inside the span the frame claims
  too.
- `INST` - bit 7: `0` = instruction, `1` = status. There is no status
  opcode. Instructions: bits [6:4] opcode, bits [3:0] flags (sec 4).
  Status: bits [6:2] result code, bit 1 reserved (0), bit 0 = ALERT
  (sec 4.3).
- `CRC` - little-endian osc-CRC-16 (sec 3.2) over the frame bytes
  `ID .. payload`.

Note: a UART delivers a break as one `0x00` byte ahead of `ID`. This
document counts the bytes of a frame from `ID`. The codec crate counts
from that `0x00` byte, which it calls the anchor, so its largest frame is
258 bytes.

### 3.2 osc-CRC-16

The covered bytes are **the frame bytes `ID, LEN, INST, payload`** -
`3 + p` bytes, in wire order. Over that span:

**CRC-16/ARC**: poly `0x8005` reflected (table form `0xA001`), init
`0x0000`, reflected input and output, no output XOR. Check value:
`crc("123456789") = 0xBB3D`. Any catalog implementation of CRC-16/ARC
gives it, with no prefix and no byte swap.

Note: a leading `0x00` does not change this CRC, so a CRC taken from the
break's `0x00` byte on has the same value.

Test vectors (covered bytes → CRC):

```
01 03 10                 → 0xFC50  (PING id 1)
05 07 30 80 01 2C 01     → 0xB3B1  (WRITE id 5, addr 0x0180, data 2C 01)
03 07 20 00 02 08 00     → 0x7015  (READ id 3, addr 0x0200, count 8)
02 06 30 00 01 AA        → 0x0D07  (WRITE id 2, addr 0x0100, data AA; p=3)
```

### 3.3 Resync

A receiver drops a frame that fails its CRC, a frame whose header is not
valid (a `LEN` under 3, an `ID` or an `INST` that is never valid), and a
frame that is cut short. It then waits for the next break. Every break is
a point where reception starts again, so a framing error in the middle of
a frame costs that frame (the CRC rejects it) and no frame after it. A
break with no frame behind it is harmless: a receiver drops it. What a
line fault may and may not tell a receiver is in sec 3.4.

### 3.4 Fault contract (normative)

This section says what a receiver concludes from a faulty line and what
it never concludes. It binds every implementation, whatever its UART.

A receiver has two kinds of signal, and they have different roles:

- **A break starts a frame.** Sec 3 says which low is a break. One low is
  one break, whatever its length. A device's own break is not a received
  break.
- **A character error is not an event.** A framing error, a noise error
  or an overrun that a UART reports on a character changes nothing.
  Reception does not stop or restart on it, and no decision follows from
  it: no frame is accepted, dropped or delayed because of it. A device
  may count such errors as a measure of line noise.

A line fault therefore shows only where the data is checked. A corrupted
byte fails the CRC of its frame: the frame is dropped with no reply, and
the host times out and retries. A noise byte between two frames is junk
that the next break ends. A corrupted `LEN` points at a wrong end, and
the frame fails its header check or its CRC there.

The contract:

- **A frame is accepted by its header check and its CRC, and by nothing
  else.** The bytes behind a break stay a candidate until then. A
  candidate is dropped for one of four reasons only: its CRC fails at the
  end its `LEN` gives, its header is not valid, a later break lies inside
  the span it claims (a frame never contains a break), or the starve
  horizon passes. The starve horizon is 64 byte-times with no byte
  received while the candidate is incomplete.
- **Positions come from the received data.** Where a frame starts in the
  received bytes comes from the bytes themselves, or from a position that
  hardware records in the byte stream at the moment of the break. It
  never comes from the count of bytes received when software served the
  break, which is later by an unknown time. A recorded break position
  only ends candidates. It never accepts one.
- **Times come from the received data.** A device times what it sends
  from the wire: a reply from the end of the frame it answers (sec 6), a
  chain slot from the end of the status ahead of it (sec 5). It works out
  that end from the bytes received and the bytes still due at the bit
  rate, and never from the moment its software served a break. A servo
  that measures a CAL train times each break by a hardware capture
  (sec 8.3).
- **Breaks are not counted.** Software can serve a break late, and
  several breaks can reach it as one. Break handling is idempotent: a
  break served twice, or several served as one, loses no frame. Whether
  bytes arrived since the last service is read from the received data
  and never assumed.

What follows from the contract:

- Bytes ahead of a break never delay the frame behind it. Whatever they
  were (noise, traffic at a faster or a slower rate, another protocol's
  traffic, a frame cut mid-send), the break ends every candidate that
  spans it, and the frame behind it is answered as fast as on a quiet
  bus.
- No frame is lost because a receiver's software served its break late,
  or served several breaks as one.
- **The accepted limitation** is what no later break bounds. Junk that
  reads as a header with only silence behind it, and a fault inside a
  frame, hold a receiver on that candidate until the end it claims (258
  bytes at most), the starve horizon or the next break, whichever comes
  first.

## 4. Instruction set

`INST` bit 7 = 0; opcode in bits [6:4], flags in bits [3:0]:

| flag  | name           | meaning                                                                        |
| ----- | -------------- | ------------------------------------------------------------------------------ |
| bit 0 | HOLD / PROFILE | writes: staged, applied by COMMIT · reads: payload names a profile slot (sec 4.2) |
| bit 1 | -              | reserved (0)                                                                   |
| bit 2 | NOREPLY        | suppress the status frame                                                      |
| bit 3 | PER_TARGET     | group op uses per-target addressing                                            |

| op  | name    | payload                                                              | reply                                 |
| --- | ------- | -------------------------------------------------------------------- | ------------------------------------- |
| 0x0 | invalid | (INST 0x00 never valid, like ID 0x00)                                |                                       |
| 0x1 | PING    | -                                                                    | status: model(2), fw(2)               |
| 0x2 | READ    | addr(2), count(2)                                                    | status: data(count)                   |
| 0x3 | WRITE   | addr(2), data(n)                                                     | status: empty (ack)                   |
| 0x4 | COMMIT  | -                                                                    | broadcast: none; unicast: empty status |
| 0x5 | GREAD   | addr(2), count(2), id-list - or PER_TARGET: [id, addr(2), count(2)]× | status chain (sec 5)                     |
| 0x6 | GWRITE  | addr(2), count(1), [id, data(count)]× - or PER_TARGET: [id, addr(2), count(1), data(count)]× | none (NOREPLY implied)                |
| 0x7 | MGMT    | sub-op byte + args (sec 8)                                              | per sub-op                            |

Notes:

- Every integer in a payload is little-endian.
- A PING reply does not carry the UID. MGMT ENUM (sec 8.2) is its only
  reader.
- A GREAD or GWRITE names its servos in the payload. A servo looks for
  its own ID there and does not look at the frame's `ID`. A host sends the
  frame to broadcast.
- A group payload lists at least one servo, and its entries are whole. A
  uniform GWRITE has a `count` of at least 1. A PER_TARGET GWRITE entry
  may have a `count` of 0, like a WRITE with no data. A servo that cannot
  parse a group payload cannot know whether it is listed, so it stays
  silent.
- An ID may be listed more than once. The servo takes its first entry.
- A WRITE with HOLD is staged, and COMMIT applies every staged write at
  once. A GWRITE with HOLD and one broadcast COMMIT update a fleet in the
  same instant.
- Status result codes: see sec 4.3.
- The control table is flat (address == offset); `addr` is
  2 bytes, `count` is 2 bytes for reads (values cap at 252, sec 4.1) and
  1 byte per GWRITE slice.
- **READ, GREAD and WRITE addressing has no alignment rule** - `addr` and
  `count` may be odd.
- A read never delivers a field torn: every field it covers whole is
  delivered as one value, whatever its width. Fields of one read may come
  from different control ticks. In a profile read (sec 4.2) the promise
  holds for the first span, and each device states for which later spans
  it holds. A field outside the promise is read alone or through a TEL
  row. Values that must be consistent with each other are read through a
  TEL row (sec 4.4). Reads over 252 B split into multiple frames
  (sec 4.1), each with its own CRC.

### 4.1 Size limits

`LEN` is the only size limit:

- Payload caps at 252 B. Fleet-scale group ops fit in one frame: a
  uniform GREAD lists 248 IDs - one shy of the full 249-ID unicast space
  (sec 3.1) - a PER_TARGET GREAD 50 targets, a uniform 4 B-data GWRITE 49
  targets.
- A device applies nothing from a frame until its CRC has passed, so a
  frame that fails changes nothing. Every device takes every frame up to
  the ceiling: no device has a smaller limit of its own.
- Larger transfers split into multiple frames; a WRITE+HOLD sequence
  with one COMMIT keeps a multi-frame update atomic. Reads are status
  frames under the same ceiling.

### 4.2 Read profiles (indirect addressing, span-granular)

A profile lets one read return several spans of the table:

- A **profile region** in the device's table holds slots of span words,
  configured once with ordinary WRITEs. Where the region sits, how many
  slots it has and how a span word packs its address and length are up to
  the device.
- READ/GREAD with the PROFILE flag name a slot instead of addr+count
  (uniform GREAD: `slot, id-list`; PER_TARGET: `[id, slot]×`).
- The reply carries the spans of the slot back to back, in slot order.
  Spans carry **no parity constraint** (addresses and lengths may be
  odd).
- Errors are read-time (sec 4.3): a slot index past the region, an empty
  slot, or a span leaving the table is `range`; a slot totalling past the
  252 B reply ceiling (sec 4.1) is `limit`.
- There is no profile for writes: `WRITE+HOLD` per span plus one
  `COMMIT` is already atomic.

### 4.3 Errors: three layers

There is no status opcode - a status frame is INST bit 7, and its result
code shares the byte (bits [6:2], 32 values). Errors split by layer:

1. **Frame-level** (CRC fail, malformed): **no reply, ever** - a corrupt
   frame's ID is untrustworthy, so a servo cannot know it was addressed.
   The host sees a timeout.
2. **Instruction-level** (valid frame, rejected request): the 5-bit result
   code, empty payload - `OK`, `instruction` (unknown op/flags), `range`
   (addr/count out of bounds, or a PROFILE read naming a bad, empty, or
   table-overrunning slot - sec 4.2), `access` (read-only, or a request
   the device's state does not allow, such as SAVE with torque enabled),
   `validation` (value rejected by field rules), `busy`, `limit`
   (requested reply exceeds the frame ceiling, sec 4.1), `predecessor-silent`
   (sec 5),
   `hardware`. One more code is not an error at all: `stream` marks the
   unsolicited TEL burst frames of sec 4.4. The numbers are in the table
   below.
3. **Device-level** (alarms such as overtemperature or overcurrent): an
   alarm is not the result of one instruction, so it takes no result-code
   space - status bit 0 (**ALERT**) is set on *every* status frame while
   the device has an alarm, prompting the host to read it. Which alarms
   exist is per model.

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
the servo emits on its own schedule, every frame under the same CRC as
the rest of the protocol. A device decides at which rates it streams a
burst.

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
batch size.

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
holds arms. What a servo does under a long burst is bounded by the
servo's own protections, not by the host.

A corrupted burst frame fails CRC and is dropped whole by the host - it
can never decode as plausible data - and the drop is visible as a hole
in the `stream_seq` numbering and as a jump in the next frame's `tick`.
A host times rows by the stamps, never by `stream_seq` times a batch
size: row i of a frame is tick `tick + i`. ALERT on a burst frame is the
device's fault state at its first row, per the sec 4.3 device-level
contract; faults latch and the host is silent through a burst, so a
fault in any later row shows in the next frame's ALERT.

The servo never waits for the wire: a row it cannot queue for sending is
dropped, with no hole in `stream_seq`; the next frame's `tick` jumps
over it. Safety through the silent window is the servo's own - its
protections run regardless of the bus - and the host's supervisory reads
resume between bursts.

## 5. Coordinated reads (status chains)

GREAD replies arrive as a chain of ordinary status frames, one per listed
servo, in list order. A servo's slot is its place in the list, from 0.
Each servo follows the chain by the status frames it sees on the wire:

- Slot 0 replies to the instruction like a unicast read (≥ reply gap after
  instruction end, sec 6).
- Slot k>0 waits for k turns, one per slot ahead of it. A turn passes
  when a _status_ frame (INST bit 7) ends on the wire, or when its
  reclaim window runs out (below). When the last turn passes with a
  status, slot k starts after reply gap. When it passes by reclaim,
  slot k starts at once.
- A status ends where its LEN says, with no timing inference. A waiting
  slot takes only that end from the status and does **not** CRC-validate
  it. The end comes from LEN, so a uniform GREAD's slot checks it: a
  status ahead of it is either the span the GREAD read or an empty error
  status (sec 4.3), and any other LEN is a dropped frame that passes no
  turn, leaving the turn to the reclaim below. A servo no slot of which
  waits on the status checks its CRC like any frame's.
- **Reclaim deadline**: a waiting slot gives each turn a window of
  RESPONSE_DEADLINE for the break of that turn's status. The window
  starts when the status is due: one reply gap after the end of the frame
  ahead of it, or at once when the turn ahead of it passed by reclaim.
  The window of the first turn starts no earlier than the moment the slot
  is ready, which is when it has dispatched the GREAD. If no break
  arrives in the window, the turn passes by reclaim. A slot that saw a
  turn pass by reclaim sets `predecessor-silent` as the result code of
  its status, which still carries its data. The host sees both the gap
  and the code. The window covers the lead to the break only: once a
  break arrives the servo ahead is alive, and the window suspends for the
  largest frame's wire time plus RESPONSE_DEADLINE (which covers the
  pauses inside a reply, sec 6) while its frame plays out. A status that
  ends in that time passes the turn. A frame that garbles or stalls lets
  the suspended window run out as the reclaim.
- Error statuses keep the chain alive; only silence triggers reclaim.

Each chain element is a complete status frame with its own CRC.

## 6. Timing rules

| parameter               | value                                                  |
| ----------------------- | ------------------------------------------------------ |
| reply gap               | 12 µs after frame end, at every baud                   |
| RESPONSE_DEADLINE       | stored by each device, one value at all bauds          |
| break length (TX)       | exactly 10 bit-times (sec 3 law)                       |
| inter-frame gap (host)  | none required: back-to-back host frames are legal      |

A reply starts no earlier than the reply gap after the end of the frame
it answers or follows. The gap is a time and not a count of bit-times.

Each device stores its own RESPONSE_DEADLINE where a host can read and
set it. It serves the chain reclaim (sec 5) and the host's timeout
(sec 7). It covers the servo's turnaround and the pauses inside its
reply, under traffic up to the capacity the device states. It is a bound
and not a schedule: a servo replies when it is ready.

Turnaround (instruction wire-end to status break fall) is a derived
quantity, checked against RESPONSE_DEADLINE, not a budget of its own.

A reply may pause between its bytes. Each pause stays inside the starve
horizon (sec 3.4), and RESPONSE_DEADLINE covers it.

## 7. Host requirements

- A crystal-clocked UART that sends the break of sec 3.
- A receiver that places every received break in its byte stream: a
  frame starts only at a break, and a claimed frame that spans a later
  break is junk (sec 3.4).
- osc-CRC (CRC-16/ARC, sec 3.2).
- The bus pull-up, at the host end: servos only pull low (sec 2).
- Drive discipline: the host releases the line when idle (sec 2).
- Schedule the bus: one outstanding instruction / chain at a time;
  timeout = RESPONSE_DEADLINE + frame time, plus per chain slot the
  larger of RESPONSE_DEADLINE and the slots' readiness lag. A silent
  slot's successor reclaims one RESPONSE_DEADLINE after it is ready
  (sec 5), and readiness trails the GREAD by the traffic every servo
  still has to work through. Each device states its readiness lag.

Note: a low of 300 µs or more is a rescue pulse (sec 8.1). A break
that host software times, such as one from a serial port's break call,
is far longer than that and cannot start a frame.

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

A low ≥ 300 µs at _any_ configured baud commands: switch the UART to the
0.5 M rescue rate - volatile only; ID retained, config registers
untouched, nothing persisted. A reboot exits rescue back to the configured
baud. The signal itself is baud-agnostic (a pin held low suffices at the
host), so it reaches a servo whose rate is unknown, and it brings a
mixed-rate bus onto one rate in a single pulse.

A servo switches only on a low that is unbroken for 300 µs. Traffic never
reads as a rescue pulse, whatever its bytes, and neither does the servo's
own transmission. A servo that is transmitting does not see a pulse, so
the rescue break recovers a wrong configuration and cannot stop a servo
that never stops sending.

Hosts send pulses of ~1 ms. Repeats are free: a servo at the rescue rate
stays there. Recovery flow: rescue break → talk at 0.5 M → fix the baud
register → SAVE (sec 8.4).

### 8.2 UID enumeration and ID assignment

The UID is a **fixed 16-byte field**, unique to the device. A device
fills it LSB-first from its chip's unique ID and zero-pads the tail.
ENUM is its only reader.

A UART bus has no bit arbitration, so simultaneous responses are garbage -
and garbage _is_ the collision signal:

- `MGMT ENUM [prefix_len, prefix…]` (broadcast): `prefix_len` counts bits,
  0..=128; the prefix carries `ceil(prefix_len/8)` bytes. The stream is
  LSB-first - bit k of the UID is `uid[k/8] >> (k%8) & 1`, the same order
  the UART shifts bits onto the wire. A servo whose UID begins with the
  prefix replies `OK` with its full 16-byte UID; everyone else stays
  silent. Mismatches and malformed queries draw no reply on the broadcast
  wire (unicast keeps the sec 4.3 layer-2 `instruction` verdict). Two
  near-equal frames that overlap bit for bit can read back as ONE clean
  frame, so two rules keep the collision signal honest:
  - **Kill exemption** - a matching servo sends its reply even when
    another matcher's reply has already started. It does not drop its
    reply because it saw a break.
  - **Reply slot draw** - an ENUM reply starts 0 to 15 byte-times
    (`ENUM_REPLY_SLOTS` = 16 slots) later than the reply gap. The delay
    differs between servos with different UIDs, and a servo draws it
    afresh for every ENUM, so two servos never answer in unison probe
    after probe.

  Note: one draw with both properties is `(k XOR t) mod 16`, where k is
  the osc-CRC of the UID folded to one byte and t is a free-running
  counter of the servo.

  Note: a host walks the prefix tree. A clean reply with a quiet tail is
  one match, which the host confirms by probing both one-bit children
  once. Trailing traffic behind a clean frame, garble or a CRC fail is a
  collision: the host descends one bit and retries. A timeout is an empty
  subtree.
- `MGMT ASSIGN [uid(16), new_id]` (broadcast): the servo whose UID matches
  takes `new_id` - validated 1..=249 (the sole matcher may nack
  `validation` without colliding), applied immediately so the ack already
  leaves from the new id, and kept where a later SAVE persists it;
  volatile until then.

### 8.3 Clock discipline: the CAL break-pair ruler

A servo without a crystal trims its clock to the host's with CAL. In a
chain a servo receives the status frames of other servos (sec 5), so the
clocks of two servos have to agree, and CAL is how they get there.

**`MGMT CAL [gap_us(2 LE), gaps(1)]` (broadcast ONLY).** The host follows
the frame with `gaps + 1` bare breaks spaced exactly `gap_us` apart, its
crystal keeping the spacing. Each servo times every break by a hardware
capture, never by its software's service of the break (sec 3.4). The
contract:

- Broadcast-only: a unicast CAL decodes as an instruction error. The
  whole fleet measures one train simultaneously.
- The train follows the announce immediately; no frames inside the train.
  Per-gap gate `|Δ − gap| ≤ gap/16`; a train with fewer than half its
  announced gaps valid decides NOTHING. A servo abandons a train when no
  break arrives for 2 gaps. A stray break mid-train costs its gap, never
  the train.
- The train's breaks are bare breaks (sec 3.3): no receiver counts them
  as errors.
- CAL is the only input to the trim: frame traffic never trims, so nothing
  the host sends between trains moves a servo's clock. The trim is
  volatile. The device keeps the applied total where a host can read it.
- The host owns the schedule: it CALs when it detects a servo (boot, a
  servo joining the bus), then periodically to follow drift; the interval
  is the host's choice. A rate change needs no CAL.

Note: a servo can need two trains to converge, because it learns the
effect of its own trim steps from one train to the next. A host sends at
least two trains to a new servo. The trim has converged when the applied
total reads the same after two trains in a row.

### 8.4 Config persistence (SAVE)

- Writes to persisted fields are always allowed (normal field validation
  applies) and change only the live table - volatile until saved.
- `MGMT SAVE` is the only operation that stores the table: requires torque
  disabled (else `access`), and acks **after** completion - the servo may
  stall while it stores, so hosts use a SAVE-specific timeout. A failed
  store nacks `hardware`. FACTORY shares the stall and the timeout.
- No write is torque-gated - there is no section lock. Field validation
  rules still apply to every write.

Each device states how long its SAVE and FACTORY stall, so a host can
size the timeout.

### 8.5 Reboot / factory

`MGMT REBOOT` restarts the device and `MGMT FACTORY` returns it to its
defaults. REBOOT names where the servo goes, with no default:

| args              | effect                                           |
| ----------------- | ------------------------------------------------ |
| `0`               | reset into the app                               |
| `1 baud_idx`      | reset into the bootloader at that rate (sec 8.6) |

The device defines what each `baud_idx` means. An index it does not
have, or any other args, nack `range` and the servo stays up. The ack
drains at the old rate before the reset. FACTORY takes no args and
always comes back as the app. FACTORY erases everything SAVE has stored,
not just the live table, then stages the reboot: the erased store is the
factory state, and the servo comes back on its defaults. It shares SAVE's
torque gate, and a failed wipe nacks `hardware` without rebooting.

### 8.6 Firmware update

The bootloader and the traffic of an update belong to the device and are
outside this protocol. App servos never frame the bootloader's traffic,
and nothing else uses the bus while it runs.

- Entry: `MGMT REBOOT 1 baud_idx` (sec 8.5). The host always names the
  bootloader's rate.
