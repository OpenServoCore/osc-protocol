# OSC Protocol Specification

This document specifies the OSC protocol, a servo bus protocol on a single-wire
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
- the traffic it serves within RESPONSE_DEADLINE and the readiness lag
  (sec 6)
- how long its SAVE and FACTORY stall (sec 8.4)
- its bootloader and the traffic of a firmware update (sec 8.6)

Sections are cited as "sec N.N". A range written `a..=b` includes both
ends.

### 1.1 Terms

- **Host, servo, device.** The host is the end that schedules every
  exchange. A servo is any addressable device that responds, with or
  without a motor. "Device" means either. A host reaches the bus through
  a bus controller, which runs the wire and keeps the timing.
- **Low, high.** The line idles high. Low is the level a transmitter
  pulls it to.
- **Rate.** The bit rate in baud. "0.5 M" is 500 000 baud.
- **Bit-time, byte-time.** A bit-time is the length of one bit at the
  current rate. A byte-time is 10 bit-times, the length of one character.
- **Break.** A low of 10 bit-times or more (sec 3). A bare break is a
  break with no frame behind it. Implementations call the break of
  exactly 10 bit-times, which a sender sends, the law break.
- **Anchor.** The `0x00` byte a UART receives for a break. The codec
  crate counts the offsets of a frame from it (sec 3.1).
- **Frame, instruction, status.** A frame is a break and the bytes from
  `ID` to the CRC (sec 3.1). An instruction is a frame from the host. A
  status is a frame from a servo.
- **Unicast, broadcast.** A unicast frame carries the ID of one servo. A
  broadcast frame carries `0xFE` and is for every servo.
- **Ack, nack.** An ack is a status with the result code `OK` and no
  payload. A nack is a status with an error result code (sec 4.3).
- **Candidate.** The bytes behind a break, until a receiver accepts them
  as a frame or drops them (sec 3.4).
- **Starve horizon.** 64 byte-times with no byte received. A receiver
  then drops an incomplete candidate (sec 3.4).
- **Control table, field, span.** The control table is the registers of
  a device as one flat array of bytes. A field is one register in it. A
  span is a run of its bytes, given by an address and a count.
- **Uniform, PER_TARGET.** The two forms of a group instruction. The
  uniform form has one address and one count for every listed servo. The
  PER_TARGET form has its own for each servo.
- **Slot.** The word has three uses, and each is named with its
  qualifier: a profile slot (sec 4.2), a chain slot (sec 5) and an ENUM
  reply slot (sec 8.2).
- **Reclaim.** In a status chain, the slot behind a servo that stays
  silent reclaims: it answers after RESPONSE_DEADLINE and marks its
  status `predecessor-silent` (sec 5).
- **Reply gap, turnaround, RESPONSE_DEADLINE, readiness lag.** The
  timing terms of sec 6.
- **Control tick.** One cycle of a device's control loop. TEL rows are
  taken once per control tick (sec 4.4).
- **Row, chunk, burst.** The terms of the telemetry stream (sec 4.4).
- **Train.** The breaks a host sends behind a CAL (sec 8.3).
- **Torque.** Torque is on while a servo drives its motor.
- **UID.** The unique 16-byte identifier of a device (sec 8.2).

## 2. Physical layer

The bus is one wire, half-duplex, at 3.3 V TTL levels, and it idles high.
A character is one start bit, 8 data bits with the least significant
first, no parity and one stop bit.

The host schedules the bus so that one device transmits at a time. ENUM
is the one exception (sec 8.2).

- **Drive discipline.** A servo transmits open-drain. It pulls the line
  low and never drives it high, also while it transmits. A pull-up at the
  host end holds the line high. A host may drive its own frames
  push-pull. It then releases the line within the reply gap (sec 6) after
  the end of its frame. No device drives the line high while it is idle.
- **Own transmission.** A device does not take its own transmission as
  received traffic. Whether its receiver is off while it sends, or it
  drops what it hears of itself, is up to the device.
- **Rate.** Each device stores its operational rate and decides which
  rates it offers. A device that cannot be reached at its rate is
  recovered with the rescue break (sec 8.1). A servo needs no crystal.
  The host's clock is the reference of the bus (sec 8.3), so the host is
  crystal-clocked.
- **Rescue rate.** 0.5 M on every device, whatever rates it offers. A
  device enters it only through the rescue break (sec 8.1).

## 3. Framing

A frame starts with a break. A transmitted break is exactly 10 bit-times
low, which is one character time. Its shape is one `0x00` character with
9 data bits. A start bit and 9 low data bits make 10 low bit-times, and a
stop bit follows. Data cannot imitate a break, because every character
has a high stop bit within 10 bit-times of its start. The longest low in
data is therefore 9 bit-times. There is no sync header and no byte
stuffing, and a payload may hold any bytes. A host and a servo send the
same break.

A receiver is tolerant of the length of a break:

- A low of 10 bit-times or more is one break, whatever its length. A
  longer break, a rescue pulse (sec 8.1) and a low from a line fault are
  each one break.
- A low of 9 bit-times or less is never a break.

Note: both lengths are in the sender's bit-times, and an open-drain line
rises slowly, so a receiver sees every low a little longer than it was
sent. A threshold near 9.5 of the receiver's own bit-times leaves room on
both sides.

### 3.1 Frame anatomy

Both directions use one shape:

```
BREAK | ID | LEN | INST | payload[0..p] | CRC_lo | CRC_hi
```

- `ID` is 1 byte. `0x01..=0xF9` is a unicast address and `0xFE` is
  broadcast. `0x00` and `0xFF` are never valid, and `0xFA..=0xFD` are
  reserved. In a status, `ID` is the ID of the servo that sends it.
- `LEN` is 1 byte. It counts the bytes that follow it, which are `INST`,
  the payload and the CRC, so `LEN = 3 + p`. Any value of 3 or more is
  valid. The frame ends `LEN` bytes after the `LEN` byte, so its end is
  known two bytes in. The payload is at most 252 bytes (sec 4.1). The
  largest frame is therefore a break and 257 bytes, which take 258
  byte-times on the wire with the break counted as one.
- `INST` is 1 byte. Bit 7 is 0 in an instruction and 1 in a status, and
  there is no status opcode. An instruction has its opcode in bits [6:4]
  and its flags in bits [3:0] (sec 4). A status has its result code in
  bits [6:2], a reserved bit 1 that is 0, and ALERT in bit 0 (sec 4.3).
- `CRC` is the osc-CRC-16 (sec 3.2) of the bytes from `ID` to the end of
  the payload, low byte first.

Note: a UART delivers a break as one `0x00` byte ahead of `ID`. This
document counts the bytes of a frame from `ID`. The codec crate counts
from that `0x00` byte, the anchor, so its largest frame is 258 bytes.

### 3.2 osc-CRC-16

The CRC covers the frame bytes `ID`, `LEN`, `INST` and the payload, which
are `3 + p` bytes, in wire order.

It is CRC-16/ARC: polynomial `0x8005` reflected (table form `0xA001`),
initial value `0x0000`, reflected input and output, no output XOR. The
check value is `crc("123456789") = 0xBB3D`. Any catalog implementation of
CRC-16/ARC gives it, with no prefix and no byte swap.

Note: a leading `0x00` does not change this CRC, so a CRC that starts at
the anchor has the same value.

Test vectors (covered bytes → CRC):

```
01 03 10                 → 0xFC50  (PING id 1)
05 07 30 80 01 2C 01     → 0xB3B1  (WRITE id 5, addr 0x0180, data 2C 01)
03 07 20 00 02 08 00     → 0x7015  (READ id 3, addr 0x0200, count 8)
02 06 30 00 01 AA        → 0x0D07  (WRITE id 2, addr 0x0100, data AA)
```

### 3.3 Resync

A receiver drops a frame that fails its CRC, a frame whose header is not
valid, and a frame that is cut short. A header is not valid when its
`LEN` is under 3 or its `ID` or `INST` is a value that is never valid. The
receiver then waits for the next break. Every break is a point where
reception starts again, so a fault inside a frame costs that frame and no
frame after it. A bare break is harmless, and a receiver drops it. What a
receiver may conclude from a line fault is in sec 3.4.

### 3.4 Fault contract

This section says what a receiver concludes from a faulty line and what
it never concludes. It binds every implementation, whatever its UART.

A receiver has two kinds of signal, and they have different roles:

- **A break starts a frame.** Sec 3 says which low is a break. One low is
  one break, whatever its length. A device's own break is not a received
  break.
- **A character error is not an event.** A UART can report a framing
  error, a noise error or an overrun on a character. Such a report
  changes nothing. Reception does not stop or restart on it, and no
  decision follows from it. No frame is accepted, dropped or delayed
  because of it. A device may count the reports as a measure of line
  noise.

A line fault therefore shows only where the data is checked. A corrupted
byte fails the CRC of its frame. The frame is dropped with no reply, and
the host times out and retries. A noise byte between two frames is junk
that the next break ends. A corrupted `LEN` points at a wrong end, and
the frame fails its CRC there. It cannot stall a receiver, because any
later break starts a new frame, also inside the span the frame claims.

The contract has four rules:

- **A frame is accepted by its header check and its CRC, and by nothing
  else.** Until then the bytes behind a break are a candidate. A
  candidate is dropped for one of four reasons only. Its header is not
  valid. Its CRC fails at the end its `LEN` gives. A later break lies
  inside the span it claims, because a frame never contains a break. Or
  the starve horizon passes, which is 64 byte-times with no byte received
  while the candidate is incomplete.
- **Positions come from the received data.** Where a frame starts in the
  received bytes comes from the bytes themselves, or from a position that
  hardware records in the byte stream at the moment of the break. It
  never comes from the count of bytes received when software served the
  break, which is later by an unknown time. A recorded break position
  only ends candidates. It never accepts one.
- **Times come from the received data.** A device times what it sends
  from the wire. A reply is timed from the end of the frame it answers
  (sec 6), and a chain slot from the end of the status ahead of it
  (sec 5). The device works out that end from the bytes received and the
  bytes still due at the bit rate. It never takes it from the moment its
  software served a break. A servo that measures a CAL train times each
  break by a hardware capture (sec 8.3).
- **Breaks are not counted.** Software can serve a break late, and
  several breaks can reach it as one. Break handling is idempotent, so a
  break served twice, or several served as one, loses no frame. Whether
  bytes arrived since the last service is read from the received data
  and never assumed.

Three things follow from the contract:

- Bytes ahead of a break never delay the frame behind it. They can be
  noise, traffic at a faster or a slower rate, the traffic of another
  protocol or a frame cut mid-send. The break ends every candidate that
  spans it, and the frame behind it is answered as fast as on a quiet
  bus.
- No frame is lost because a receiver's software served its break late,
  or served several breaks as one.
- One limitation is accepted. Junk that reads as a header with only
  silence behind it, and a fault inside a frame, hold a receiver on that
  candidate. It is released at the end the candidate claims, which is at
  most 258 byte-times away, at the starve horizon or at the next break,
  whichever comes first.

## 4. Instruction set

An instruction has `INST` bit 7 clear, its opcode in bits [6:4] and its
flags in bits [3:0].

| flag  | name           | meaning                                                              |
| ----- | -------------- | -------------------------------------------------------------------- |
| bit 0 | HOLD / PROFILE | on a write: staged, applied by COMMIT. On a read: the payload names a profile slot (sec 4.2) |
| bit 1 | -              | reserved (0)                                                         |
| bit 2 | NOREPLY        | no status frame is sent                                              |
| bit 3 | PER_TARGET     | the group instruction is in the PER_TARGET form                      |

| op  | name    | payload                                                              | reply                                  |
| --- | ------- | -------------------------------------------------------------------- | -------------------------------------- |
| 0x0 | -       | never valid                                                          |                                        |
| 0x1 | PING    | none                                                                 | status: model(2), fw(2)                |
| 0x2 | READ    | addr(2), count(2)                                                    | status: data(count)                    |
| 0x3 | WRITE   | addr(2), data(n)                                                     | status: empty (ack)                    |
| 0x4 | COMMIT  | none                                                                 | broadcast: none. Unicast: empty status |
| 0x5 | GREAD   | uniform: addr(2), count(2), id-list. PER_TARGET: [id, addr(2), count(2)]× | status chain (sec 5)              |
| 0x6 | GWRITE  | uniform: addr(2), count(1), [id, data(count)]×. PER_TARGET: [id, addr(2), count(1), data(count)]× | none (NOREPLY implied) |
| 0x7 | MGMT    | sub-op byte, args (sec 8)                                            | per sub-op                             |

The rules for the payloads:

- Every integer in a payload is little-endian.
- The control table is flat: an address is a byte offset into it. `addr`
  is 2 bytes. `count` is 2 bytes in a READ and a GREAD, with a value of
  at most 252 (sec 4.1), and 1 byte in a GWRITE.
- A READ, a GREAD and a WRITE have no alignment rule. `addr` and `count`
  may be odd.
- A WRITE with HOLD is staged, and a COMMIT applies every staged write at
  once. A GWRITE with HOLD and one broadcast COMMIT update a fleet in the
  same instant.
- A GREAD or GWRITE names its servos in the payload. A servo looks for
  its own ID there and does not look at the frame's `ID`. A host sends the
  frame to broadcast.
- A group payload lists at least one servo, and its entries are whole. A
  uniform GWRITE has a `count` of at least 1. A PER_TARGET GWRITE entry
  may have a `count` of 0, like a WRITE with no data. A servo that cannot
  parse a group payload cannot know whether it is listed, so it stays
  silent.
- An ID may be listed more than once. The servo takes its first entry.
- A PING reply does not carry the UID (sec 8.2).
- A read never delivers a field torn. Every field that the read covers
  whole is delivered as one value, whatever its width. Fields of one read
  may come from different control ticks. In a profile read (sec 4.2) the
  promise holds for the first span, and each device states for which
  later spans it holds. A field outside the promise is read alone or
  through a TEL row. Values that must be consistent with each other are
  read through a TEL row (sec 4.4).

### 4.1 Size limits

`LEN` gives the only size limit:

- A payload is at most 252 bytes. A uniform GREAD lists up to 248 IDs,
  one short of the 249 unicast IDs. A PER_TARGET GREAD lists up to 50
  targets. A uniform GWRITE of 4 data bytes lists up to 49 targets.
- A device applies nothing from a frame until its CRC has passed, so a
  frame that fails changes nothing. Every device takes every frame up to
  the limit. No device has a smaller limit of its own.
- A larger transfer takes several frames. WRITEs with HOLD and one COMMIT
  keep an update of several frames atomic. A read reply is a status frame
  under the same limit, so a read of more than 252 bytes takes several
  frames, each with its own CRC.

### 4.2 Read profiles

A profile lets one read return several spans of the table:

- A profile region in the device's table holds profile slots. A slot is
  a list of span words, set once with ordinary WRITEs. Where the region
  sits, how many slots it has and how a span word packs its address and
  length are up to the device.
- A READ or GREAD with the PROFILE flag names a slot in place of an
  address and a count. The payload of a uniform GREAD is `slot, id-list`,
  and that of a PER_TARGET GREAD is `[id, slot]×`.
- The reply carries the spans of the slot back to back, in slot order.
  The addresses and lengths of the spans may be odd.
- The errors are found when the slot is read (sec 4.3). A slot index
  past the region, an empty slot and a span that leaves the table are
  `range`. A slot whose spans total more than 252 bytes is `limit`.
- There is no profile for writes. A WRITE with HOLD per span and one
  COMMIT are already atomic.

### 4.3 Errors: three layers

A status carries its result code in `INST` bits [6:2], which gives 32
values. Errors come in three layers:

1. **Frame level** (a CRC failure, a malformed frame). No reply is ever
   sent. The `ID` of a corrupt frame cannot be trusted, so no servo can
   know that it was addressed. The host sees a timeout.
2. **Instruction level** (a valid frame, a request that is refused). The
   servo sends a nack, which is a status with an error result code and an
   empty payload. The codes are in the table below.
3. **Device level** (an alarm, such as overtemperature or overcurrent).
   An alarm is not the result of one instruction, so it has no result
   code. Status bit 0, ALERT, is set on every status frame while the
   device has an alarm, and tells the host to read it. Which alarms a
   device has is up to the device.

The result codes:

| code     | name                 | meaning                                                         |
| -------- | -------------------- | --------------------------------------------------------------- |
| 0        | `OK`                 | the instruction was carried out                                 |
| 1        | `instruction`        | unknown opcode or flags                                         |
| 2        | `range`              | an address or count out of bounds, or a PROFILE read that names a bad or empty slot or one with a span that leaves the table (sec 4.2) |
| 3        | `access`             | a read-only field, or a request the device's state does not allow, such as SAVE with torque on |
| 4        | `validation`         | the rules of a field reject the value                           |
| 5        | `busy`               | the device cannot take the request now                          |
| 6        | `limit`              | the reply would be larger than a frame (sec 4.1)                |
| 7        | `predecessor-silent` | the servo ahead of this one in a status chain did not answer (sec 5). The status still carries this servo's data |
| 8        | `hardware`           | a hardware fault kept the device from carrying it out           |
| 9        | `stream`             | a TEL burst frame (sec 4.4). Not an error and not a reply       |
| 10 to 31 | reserved             |                                                                 |

### 4.4 Telemetry stream (TEL bursts)

A servo can stream telemetry as a burst. A burst is a bounded run of
status frames that the servo sends on its own schedule, each under the
same CRC as any other frame. A device decides at which rates it streams.

A row is a copy of the control table. It has up to two chunks, each a run
of table bytes, and the whole row is copied once per control tick. Five
registers arm a burst. They sit in the device's table at addresses the
device picks, in this order:

| name              | width | access | notes                                              |
| ----------------- | ----- | ------ | -------------------------------------------------- |
| `tel_chunk0_addr` | u16   | RW     | table byte address                                 |
| `tel_chunk0_len`  | u16   | RW     | bytes                                              |
| `tel_chunk1_addr` | u16   | RW     | as chunk 0                                         |
| `tel_chunk1_len`  | u16   | RW     | 0 = one chunk                                      |
| `tel_count`       | u16   | RW     | a committed nonzero write streams that many rows   |

The chunks sit right ahead of the count, so one WRITE of 10 bytes at
`tel_chunk0_addr` sets the row and arms the burst. The arm is accepted
for a row whose first chunk is not empty and whose chunks lie inside the
table and inside the device's own limits on a row. Any other row disarms
and does not stream, and so does an arm at a rate the device does not
stream at. The write is acked in every case, because the ack comes before
the commit that arms. A host therefore checks the row and the rate first.
The arm works with HOLD and COMMIT, so a goal write and the arm can
commit together. Every row is taken on its own tick and no tick is
skipped. A committed `tel_count` of 0 disarms.

`tel_count` reads nonzero only while a burst is armed or streams. The
servo sets it to 0 once the LAST frame of the burst is off the wire. It
sets it to 0 at once for an arm that does not stream, which is a row that
is not accepted, a rate the device does not stream at, or an arming ack
that the host's next frame cut short. A host that reads 0 after a burst
knows the line is free.

A burst frame is a status frame with the result code `stream`. No
instruction owes it directly. Its payload is a head and then the rows:

```
[0]    stream_seq  u8, increments per frame, wraps
[1]    flags       bit 0 = LAST frame of the burst, the other bits reserved (0)
[2..4] tick        u16, the low 16 bits of the first row's sample_tick
[4..]  rows        per row the bytes of chunk 0, then those of chunk 1
```

`sample_tick` counts the device's control ticks. The number of rows
follows from `LEN` and is `(p - 4) / row bytes`. A frame carries at least
one row. A host accepts any number of rows the payload holds and never
assumes a batch size.

A host decodes a row by its chunks and the device's table layout. A field
is in a row when its bytes lie wholly inside one chunk. Its place is the
chunk's offset in the row plus the field's offset in the chunk
(`osc-protocol::tel::Chunks::offset`). Every field keeps its width and
encoding from the table.

The host is silent during a burst. The servo owns the line from the ack
of the arm, or from the silence behind an arming COMMIT, through the
frame with the LAST flag. The line is then free without a poll or a
handshake. A burst cannot be aborted. The servo ignores breaks and bytes
that reach it in that window, so whatever a host sends there is lost.
A burst frame that the host's traffic collides with is lost too, and
shows as a CRC failure and a hole in `stream_seq`. A host waits for LAST,
or for its own timeout, before it sends again. The first instruction
after LAST is served as usual, a new arm included. `tel_count` bounds the
window, and any count the u16 holds is accepted. The host cannot stop a
servo during a burst, so the servo's own protections bound what it does
in that window, and they run whatever the bus does.

A corrupted burst frame fails its CRC and the host drops it whole, so it
never decodes as data. The drop shows as a hole in `stream_seq` and as a
jump in the `tick` of the next frame. A host times rows by `tick` and
never by `stream_seq` times a batch size. Row i of a frame is tick
`tick + i`. ALERT on a burst frame is the device's alarm state at the
frame's first row (sec 4.3). Alarms latch and the host is silent through
a burst, so an alarm in a later row shows in the ALERT of the next frame.

A servo never waits for the wire. A row that it cannot queue for sending
is dropped. `stream_seq` shows no hole for it, and the `tick` of the next
frame jumps over it.

## 5. Coordinated reads (status chains)

A GREAD is answered by a chain of status frames, one per listed servo, in
list order. A servo's chain slot is its place in the list, from 0. Each
servo follows the chain by the status frames it sees on the wire:

- Slot 0 answers the GREAD like a unicast read, at least the reply gap
  after the end of the instruction (sec 6).
- Slot k > 0 counts the status frames (`INST` bit 7 set) on the wire
  since the GREAD. When the status of slot k-1 ends, slot k starts its
  reply one reply gap later.
- A status ends where its `LEN` says, and nothing is inferred from
  timing. A waiting slot takes only that end from the status and does not
  check its CRC. In a uniform GREAD without PROFILE every reply has a
  known size, so a waiting slot checks the `LEN`. A status ahead of it is
  either the span the GREAD reads or a nack with an empty payload
  (sec 4.3). A status with any other `LEN` is a dropped frame and is not
  counted, which leaves the slot to the reclaim. A servo that waits in no
  slot checks the CRC of a status like that of any frame.
- **Reclaim.** Slot k waits RESPONSE_DEADLINE for the break of the status
  ahead of it. The wait starts at the later of two moments. One is the
  moment that status is due. The other is the moment slot k is ready,
  which is when it has dispatched the GREAD or has seen the status before
  that one end. If no break arrives in that time, slot k reclaims. It
  sends its own status with the result code `predecessor-silent`, and the
  status still carries its data. The host sees both the gap and the code.
- The wait covers only the time up to the break. Once the break arrives,
  the servo ahead is alive, and the wait is suspended for the wire time
  of the largest frame plus RESPONSE_DEADLINE. A status that ends in that
  time continues the chain. A frame that is garbled or stalls lets the
  suspended wait run out, and slot k reclaims.
- A nack keeps the chain going. Only silence leads to a reclaim.

Each element of a chain is a complete status frame with its own CRC.

## 6. Timing rules

| parameter               | value                                                   |
| ----------------------- | ------------------------------------------------------- |
| reply gap               | 12 µs after the end of a frame, at every rate           |
| RESPONSE_DEADLINE       | stored by each device, one value at all rates           |
| readiness lag           | at most 5 ms from the end of a GREAD                    |
| break length (sent)     | exactly 10 bit-times (sec 3)                            |
| gap between host frames | none required. Back-to-back host frames are legal       |

- **Reply gap.** A reply starts no earlier than 12 µs after the end of
  the frame it answers or follows. The gap is a time and does not change
  with the rate.
- **RESPONSE_DEADLINE.** Each device stores its own RESPONSE_DEADLINE
  where a host can read and set it. The chain reclaim (sec 5) and the
  host's timeout (sec 7) use it. It covers the servo's turnaround and the
  pauses inside its reply, under traffic up to the capacity the device
  states. It is a bound and not a schedule. A servo replies when it is
  ready.
- **Turnaround.** The time from the end of an instruction on the wire to
  the fall of the status break. It has no budget of its own and is
  checked against RESPONSE_DEADLINE.
- **Readiness lag.** A servo is ready for its chain slot (sec 5) within
  5 ms of the end of the GREAD, under traffic up to the capacity the
  device states. A host allows 5 ms for it (sec 7).
- **Pauses.** A reply may pause between its bytes. Each pause is shorter
  than the starve horizon (sec 3.4).

## 7. Host requirements

- A crystal-clocked UART that sends the break of sec 3.
- A receiver that knows where every received break lies in its byte
  stream, as sec 3.4 requires.
- osc-CRC-16 (sec 3.2).
- The pull-up of the bus and the drive discipline of sec 2.
- The host schedules the bus. One instruction or one chain is
  outstanding at a time. The timeout for a reply is RESPONSE_DEADLINE
  plus the time of the reply frame. A chain adds, per chain slot, the
  largest of RESPONSE_DEADLINE, the readiness lag of 5 ms (sec 6) and the
  wire time of the largest frame (sec 3.1). The successor of a silent
  slot reclaims one RESPONSE_DEADLINE after it is ready (sec 5), and it
  can be ready up to 5 ms after the end of the GREAD, because of the
  traffic it still has to work through. A predecessor that sends its
  break and then stalls holds its successor for the wire time of the
  largest frame plus RESPONSE_DEADLINE (sec 5).

Note: [hardware.md](hardware.md) describes hardware that meets these
requirements, for a host and for a servo.

Note: a low of 250 µs or more can switch a servo to the rescue rate, and
one of 800 µs or more always does (sec 8.1). A break that host software
times, such as one from a serial port's break call, is far longer than
that and cannot start a frame.

## 8. Management plane

The management plane is the rescue break of sec 8.1, which is a line
signal, and the MGMT sub-ops. The first payload byte of a MGMT frame is
the sub-op, and its args follow:

| byte         | sub-op  | args                                   | section |
| ------------ | ------- | -------------------------------------- | ------- |
| 0x01         | ENUM    | prefix_len(1), prefix(0 to 16)         | 8.2     |
| 0x02         | ASSIGN  | uid(16), new_id(1)                     | 8.2     |
| 0x03         | SAVE    | none                                   | 8.4     |
| 0x04         | REBOOT  | mode(1), and baud_idx(1) when mode is 1 | 8.5    |
| 0x05         | FACTORY | none                                   | 8.5     |
| 0x06         | CAL     | gap_us(2), gaps(1)                     | 8.3     |
| 0x00, 0x07.. | -       | reserved                               |         |

### 8.1 Rescue break

The rescue break is a long low that tells a servo to switch its UART to
the rescue rate of 0.5 M, at any configured rate. Three lengths bound it:

- A servo never switches on a low shorter than 250 µs.
- A servo always switches on an unbroken low of 800 µs or more. Between
  250 µs and 800 µs it may do either.
- A host sends a pulse of at least 1 ms.

The switch is volatile. The ID stays, no register changes and nothing is
stored. A reboot returns the servo to its configured rate. The pulse
needs no bit rate, and a pin held low is enough at the host. It therefore
reaches a servo whose rate is unknown, and one pulse brings a bus of
mixed rates onto one rate.

A servo measures only an unbroken low. Any high level on the line, such
as the stop bit of a character, starts the measure again. A servo does
not measure its own transmission, and while it transmits it does not see
a pulse. It also does not see one while a SAVE or a FACTORY stalls it
(sec 8.4). The rescue break therefore recovers a wrong configuration, and
it cannot stop a servo that never stops sending.

A pulse may be repeated, because a servo at the rescue rate stays there.
The recovery is a rescue break, then traffic at 0.5 M that writes the
right rate, then a SAVE (sec 8.4).

### 8.2 UID enumeration and ID assignment

The UID is a fixed field of 16 bytes that is unique to the device. A
device fills it from the unique ID of its chip, least significant byte
first, and pads the tail with zeros. ENUM is the only instruction that
returns it.

A UART bus has no bit arbitration, so replies sent at the same moment
collide into garbage, and the garbage is the collision signal.

**`MGMT ENUM [prefix_len, prefix…]`**, broadcast. `prefix_len` counts
bits and is `0..=128`. The prefix has `ceil(prefix_len / 8)` bytes. Bits
are taken least significant first, so bit k of the UID is
`uid[k/8] >> (k%8) & 1`, the order in which a UART sends them. A servo
whose UID begins with the prefix replies `OK` with its full 16-byte UID.
Every other servo stays silent. A query that does not match or is
malformed draws no reply on broadcast. A malformed unicast ENUM is
nacked `instruction` (sec 4.3).

Two nearly equal replies that overlap bit for bit can read as one clean
frame. Two rules keep a collision visible:

- **Kill exemption.** A matching servo sends its reply even when the
  reply of another servo has already started. It does not drop its reply
  because it saw a break.
- **Reply slot draw.** An ENUM reply starts 0 to 15 byte-times later than
  the reply gap, which makes 16 ENUM reply slots. The delay differs
  between servos with different UIDs, and a servo draws it anew for every
  ENUM. Two servos therefore do not answer in unison probe after probe.

Note: one draw with both properties is `(k XOR t) mod 16`, where k is the
osc-CRC-16 of the UID folded to one byte and t is a free-running counter
of the servo.

Note: a host walks the prefix tree. A clean reply with a quiet line
behind it is one match, and the host confirms it by probing both one-bit
children once. More traffic behind a clean frame, garbage or a CRC
failure is a collision, and the host extends the prefix by one bit. A
timeout is an empty subtree.

**`MGMT ASSIGN [uid(16), new_id]`**, broadcast. The servo whose UID
matches takes `new_id`. The servo checks that `new_id` is `1..=249` and
nacks `validation` otherwise, which cannot collide because only one servo
matches. The new ID applies at once, so the ack already carries it. It is
volatile until a SAVE stores it.

### 8.3 Clock discipline: the CAL break-pair ruler

A servo without a crystal trims its clock to the host's with CAL. In a
chain a servo receives the status frames of other servos (sec 5), so the
clocks of two servos have to agree, and CAL brings them there.

**`MGMT CAL [gap_us(2), gaps(1)]`**, broadcast only. The host follows the
frame with a train of `gaps + 1` bare breaks, exactly `gap_us` apart by
its own clock.

- A unicast CAL is nacked `instruction`. The whole fleet measures one
  train at the same time.
- The train follows the CAL frame at once, and the host sends no frame
  inside the train.
- A servo times every break by a hardware capture, never by its
  software's service of the break (sec 3.4). It accepts a gap Δ when
  `|Δ − gap_us| ≤ gap_us / 16`. A train with fewer than half of its
  announced gaps accepted changes nothing. A stray break inside a train
  costs its gap and not the train. A servo gives up on a train when no
  break arrives for 2 gaps.
- The breaks of a train are bare breaks (sec 3.3). No receiver counts
  them as errors.
- CAL is the only input to the trim. No other traffic moves the clock of
  a servo, whatever the host sends between trains. The trim is volatile.
  The device keeps the total it has applied where a host can read it.
- The host owns the schedule. It sends CAL when it detects a servo, at
  boot or when one joins the bus, and then as often as it chooses in
  order to follow drift. A change of rate needs no CAL.

Note: a servo can need two trains to converge, because it learns the
effect of its own trim steps from one train to the next. A host sends at
least two trains to a new servo. The trim has converged when the applied
total reads the same after two trains in a row.

### 8.4 Config persistence (SAVE)

- A write to a persisted field is always allowed and changes only the
  live table. Field validation applies as for any write. The change is
  volatile until it is saved.
- `MGMT SAVE` is the only operation that stores the table. It requires
  torque off and is nacked `access` otherwise. The servo acks after the
  store is complete, and it may stall for that time, so a host uses a
  longer timeout for SAVE. A store that fails is nacked `hardware`.
- No write is refused because torque is on, and no part of the table is
  locked. Field validation still applies to every write.

Each device states how long its SAVE and FACTORY stall, so a host can
size the timeout.

### 8.5 Reboot / factory

`MGMT REBOOT` restarts the device. Its args name where the servo goes,
and there is no default:

| args              | effect                                           |
| ----------------- | ------------------------------------------------ |
| `0`               | reset into the app                               |
| `1 baud_idx`      | reset into the bootloader at that rate (sec 8.6) |

The device defines what each `baud_idx` means. An index the device does
not have, and any other args, are nacked `range`, and the servo stays up.
The ack is sent in full at the old rate before the reset.

`MGMT FACTORY` returns the device to its defaults. It takes no args. It
erases everything SAVE has stored, not only the live table, and then
reboots into the app, where the servo comes up on its defaults. FACTORY
requires torque off, as SAVE does, and has the same stall and timeout. A
wipe that fails is nacked `hardware`, and the servo does not reboot.

### 8.6 Firmware update

The bootloader and the traffic of an update belong to the device and are
outside this protocol. A servo that runs its app never takes the
bootloader's traffic as frames, and nothing else uses the bus while an
update runs.

A host enters the bootloader with `MGMT REBOOT 1 baud_idx` (sec 8.5), so
it always names the bootloader's rate.
