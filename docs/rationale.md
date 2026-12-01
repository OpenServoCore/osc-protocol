# OSC-Native Protocol Rationale

This document gives the reasons behind the osc-native protocol. It is not normative. The rules are in the [specification](specification.md), and the section numbers below ("sec N.N") refer to it.

Some choices are easier to explain against Dynamixel Protocol 2.0, the best known protocol for smart servos on a half-duplex UART bus. It is called DXL below and it appears only as a contrast.

## Goals and non-goals

The protocol aims for low latency. Latency has two parts. One is the bytes an exchange puts on the wire, and the other is the time the wire waits for a device's CPU. The design cuts both by leaving machinery out.

The goals, in order of priority:

1. **Simplicity.** A servo's receiver can be a framer with two states over a receive buffer, and a dispatcher. It parses nothing byte by byte, there is no byte stuffing to undo, and no reply delay has to be configured.
2. **Wire efficiency and turnaround.** A frame costs a break and 5 bytes of overhead. DXL costs 10 to 12 bytes plus stuffing. A frame's length is known two bytes in, so a servo can prepare its reply while the instruction is still arriving.
3. **Fit for a small microcontroller.** A servo needs one UART. It needs no crystal, no input capture and no direction buffer on the bus pin.
4. **Recovery in the field.** A servo can be reached whatever rate and ID it is configured with.

The non-goals are wire compatibility with DXL, more than one host on a bus, and encryption or authentication.

## Break framing

A UART break is a low longer than any character, so no data can imitate it. That removes the sync header, the byte stuffing and every limit on what a payload may hold. It also makes every frame start a point where a receiver can start again after a fault. DXL has no delimiter outside the data, so its receiver searches the bytes for a header pattern and its sender has to stuff payloads that contain it.

The break is exactly one character long for two reasons. A receiver that projects timing from the bytes it has received can count the break as one byte slot. A UART with a 10-bit break detector, as LIN defines it, detects the break in hardware. Receivers still accept a longer low, because the rescue pulse and line faults produce one.

A UART delivers a break as one `0x00` byte. That is why `0x00` is not a valid ID. `0xFF` is not one either, because it is what a glitch on an idle line reads as.

`LEN` comes second so that the end of a frame is known early. The payload limit of 252 bytes follows from the one-byte `LEN`. The largest frame is then small enough to sit whole in the receive buffer of a small microcontroller, so a receiver never handles a frame in pieces and no device needs to declare a smaller limit of its own.

Both directions use one frame shape, so the same framer serves a host, a servo and a servo that follows a chain. The status bit in `INST` lets a listener tell an instruction from a status without keeping any state.

The fault contract (sec 3.4) exists because of how small UARTs report errors. An error flag has no position in the byte stream, several errors merge into one flag, and under load the software that serves an interrupt runs late by an unknown time. A receiver that acts on such signals drops good frames exactly when the bus is busy. So the contract allows only the received data and the CRC to decide, and it limits what a break's service may be used for. The cost is the limit named in sec 3.4: junk that no later break bounds holds a receiver until the data runs out. The first implementation measured the behaviors this relies on, such as one event per break of any length and reception that continues through a framing error, on its own hardware.

## The CRC

CRC-16/ARC is the CRC-16 found in every catalog, so any existing implementation works unchanged. It is reflected, which is the bit order a UART puts on the wire. A hardware CRC unit that is fed the bytes in wire order therefore computes it without any byte shuffling, and a servo can compute the CRC of a reply while it sends the reply.

The initial value is 0, so a leading `0x00` does not change the result. An implementation may start its CRC at the break's `0x00` byte or at `ID`, whichever suits the alignment of its buffer.

## The instruction set

Seven opcodes and three flags replace the read and write variants of DXL. A single read is the plain case of a group read. WRITE with HOLD is DXL's RegWrite and COMMIT is its Action. GWRITE is its SyncWrite. The addressing mode of a group operation is one flag.

The intended control loop is `GWRITE (HOLD, NOREPLY)` once per group, one broadcast `COMMIT`, then one `GREAD` chain. The writes cost only their wire time, because nothing answers them and frames may follow each other without a gap. The COMMIT applies them in the same instant on every servo. The chain is the acknowledgment, because a write that was refused shows as the ALERT bit in that servo's status within one cycle.

`LEN` is the only size limit. A frame is applied only after its CRC has passed, so there is no partial apply and no rollback, and no device needs a register that declares what it can take.

A read's `count` is 2 bytes although it never exceeds 252. That keeps the payload fields aligned for an implementation that reads them in place.

DXL's indirect registers remap single bytes, which makes a servo build a reply byte by byte. A read profile remaps whole spans. The span list is written once at setup and costs no wire bytes per cycle, which is why it is not sent inline with every read. Writes need no profile, because held writes and one COMMIT are already atomic.

An error at the frame level draws no reply, because the ID of a corrupt frame cannot be trusted. Alarms are separate from result codes because an alarm is not the result of one instruction. The ALERT bit works as DXL's does.

A TEL burst uses the same wire and the same CRC as every other frame, so telemetry cannot arrive corrupted and look valid. Several rows share one frame, which brings the framing overhead to under a byte per row. A burst cannot be aborted because a servo does not listen while it sends. Its length is fixed when it is armed, and the servo's own protections cover the time the host is silent.

## Group reads and status chains

Each element of a chain is a complete status frame with its own CRC, and its break lets every listener start again. DXL's fast sync read needs a CRC per block inside one long reply for the same purpose.

A slot follows the chain by frame ends, and a frame's end is known from its `LEN`. No slot infers anything from timing, and a waiting slot does not check the CRC of the frames ahead of it, so following a chain takes a servo little work.

A DXL chain stops at the first servo that does not answer. Here the next servo reclaims after RESPONSE_DEADLINE, and its result code tells the host that the reply came after a gap. The wait counts from the moment a slot is ready, because every servo on the bus works through the same traffic. All of them can be late together while the difference between neighbors stays small. The wait is for the break and not for the end of the frame, so one RESPONSE_DEADLINE fits every rate. A frame takes longer at a low rate, and the lead to its break does not.

## Timing

The reply gap is the time a host needs to release the line after its last stop bit. That is a time and not a number of bits, so it is 12 µs at every rate.

Nothing else is scheduled. A servo replies when it is ready, and RESPONSE_DEADLINE only bounds how late that may be. There is no return delay to configure, and a host needs no gap between its frames because every frame starts with a break.

## The management plane

**Rescue break.** A pulse on the line needs no bit rate, so it reaches a servo whose rate is unknown and brings a bus of mixed rates onto one rate. A servo can detect the pulse by sampling its pin, with no extra hardware. A servo that samples cannot time the low exactly, which is why the specification gives it a band from 250 µs to 800 µs and has the host send 1 ms. The lower bound leaves room for a servo whose clock runs fast, because a servo that needs rescue may not be trimmed.

**UID.** The field is 16 bytes because chips carry unique IDs of 64, 96 or 128 bits and a wire format outlives a chip. The zero padding sits at the tail and costs an enumeration nothing. The walk goes only as deep as the bits where two UIDs differ, and chips of one type differ in the low bits. PING does not return the UID because PING is the most frequent check on the bus and the UID would add 16 bytes to it.

**ENUM.** A UART bus has no bit arbitration, so the walk uses collisions as its signal. Servos of the same design answer at the same instant, however, and two nearly equal frames that overlap bit for bit can read as one clean frame, which hides a servo. The reply slot draw makes such an overlap a matter of chance per probe and never a property of a pair. A matching servo also has to send its reply when another reply has already started, or the collision would never happen.

**CAL.** Most of the protocol does not depend on a servo's clock. Replies are sent when ready, and a broadcast COMMIT gives every servo the same instant. The exception is a chain. A servo receives another servo's frame there, so the errors of two uncalibrated oscillators add up. In the first implementation that pair error was large enough to corrupt frames at the highest rate. CAL gives every servo the host's crystal as its reference. It uses bare breaks because a servo can time a break in hardware, and ordinary traffic gives no such reference.

**SAVE.** DXL refuses writes to its stored registers while torque is on. The hazard is the store operation, which can stall a small microcontroller for milliseconds, and an ordinary write to the live table has no such stall. So every write goes to the live table at any time, and only SAVE, which a host sends at a moment it chooses, requires torque off. This also wears the storage once per session and not once per write. What is unsafe to change during motion is for the device to sequence, and the table does not forbid it.

**Firmware update.** The bootloader is the device's own. The protocol only defines how a host sends a servo there and at which rate, so a host can choose a slow rate when the wiring is unknown.
