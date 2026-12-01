# Hardware for an OSC-Native Device

This document describes the hardware a device needs in order to implement the osc-native protocol. It is for someone who chooses a microcontroller for a servo or wires a host. It is not normative. The rules are in the [specification](specification.md), and the section numbers below ("sec N.N") refer to it.

## The UART

A device needs one UART that runs at the rates the device offers and at 0.5 M, the rescue rate. Characters are plain 8N1.

The UART has to send a break of exactly 10 bit-times (sec 3). There are two ways to do it:

- **A 9-bit character.** The UART is switched to 9 data bits, sends one `0x00` and is switched back. The start bit and the 9 data bits make 10 low bit-times, and the stop bit follows.
- **A break generator.** Many UARTs have a "send break" bit. It can be used only when it sends 10 bit-times. Some generators send a longer low, and those of the first implementation's chips send about 14 bit-times. Receivers accept that as a break, but it is not the break a sender is required to send.

A break that software times does not work. A serial port's break call on a computer holds the line low for far longer than 300 µs, which switches every servo to the rescue rate (sec 8.1). A computer therefore reaches the bus through a microcontroller, as the adapter of the first implementation does.

## Finding the break in the received bytes

A receiver has to know where each break lies in its byte stream, and it may not take that from the time its software noticed the break (sec 3.4). A UART receives a break as one `0x00` byte with a framing error, so the byte itself is in the stream. The question is which `0x00` it was. Two arrangements work:

- **A break interrupt that is served at once.** The received bytes go to a ring buffer by DMA, and a break detector raises an interrupt. The handler reads the DMA count on entry. This is right only while the interrupt is served within one byte-time, so it needs the highest priority.
- **A hardware record.** A timer watches the bus pin, counts only while the line is low and is cleared by every rising edge. When it passes about 9.5 bit-times, the low is a break, and the same event makes a DMA channel copy the receive count into memory. Software can then be late by any amount.

A LIN break detector is the obvious choice for the first arrangement, and it does not always fit. Some UARTs do not run it in single-wire half-duplex mode. A detector set to 11 bit-times never fires on a 10-bit break. The error flags of the UART are no substitute, because they carry no position and several errors merge into one flag. Their interrupts are best left off.

A detector can fire before the UART has delivered the break's `0x00` byte. Code that reads the ring on that event has to allow for the byte not being there yet.

## Wiring

The bus is one wire with a pull-up at the host end (sec 2).

- **Servo.** One UART pin in single-wire half-duplex mode is enough. A UART without that mode ties its TX and RX pins together. The output is open-drain in both cases, so no direction buffer and no direction pin are needed. A series resistor and an optional TVS diode sit between the pin and the bus, and a weak pull-up on the servo board may help to hold the line high.
- **Host.** The host carries the bus pull-up. Its output is open-drain like a servo's, or push-pull while it sends its own frames. A push-pull host has to release the line within the reply gap of 12 µs after its last stop bit, and an output that stays push-pull while idle blocks every other device.
- **Own echo.** A device with TX and RX on the same wire hears itself. It turns its receiver off while it sends, or drops what it hears of itself. Some single-wire modes mute the receiver during transmission.

An open-drain line rises through the pull-up, so the pull-up and the bus capacitance set the highest rate the wiring carries.

## Clock and timers

- **Host.** The host needs a crystal. Its clock is the reference for every servo, and it spaces the breaks of a CAL train (sec 8.3) with a timer.
- **Servo.** A servo can run from an RC oscillator when software can trim it. CAL does the trimming. Without it, two servos on untrimmed oscillators can be too far apart to receive each other's frames in a chain at a high rate.
- **Timing a CAL train.** A servo times the breaks of a train in hardware. A free-running timer that is captured at each break does this, either by input capture or by a DMA copy that the break detector triggers. A time taken in an interrupt handler is not good enough.
- **Deadlines.** A device needs one timer with a compare interrupt for the reply gap, the chain waits and its own timeouts.
- **Rescue pulse.** A servo can detect it by sampling the bus pin from its main loop, with no extra hardware. The samples have to come often enough to catch a low of 800 µs (sec 8.1).

## CRC

The CRC is CRC-16/ARC (sec 3.2). In software it is a short loop or a table of 256 entries.

A hardware CRC unit can replace it when it offers the polynomial `0x8005`, an initial value of 0 and LSB-first shifting. Such a unit can be fed the frame bytes in wire order, also while the UART sends them. Two details differ between units. Some hold the result bit-reversed, which one 16-bit reversal per frame corrects. Some take only whole 16-bit words from an even address. A leading `0x00` does not change this CRC, so the feed can start at the break's byte or at `ID`, whichever is aligned, and software adds an odd last byte.

## Memory and storage

A receiver holds the largest frame whole, which is 258 bytes with the break's byte. A larger buffer lets frames that arrive back to back wait until they are served.

SAVE needs non-volatile storage for the persisted part of the control table (sec 8.4). On a small microcontroller, erasing and programming flash can stall the processor for milliseconds. That is why SAVE requires torque off and why a device states how long it stalls. Two storage slots that are written in turn keep the previous copy valid when power fails during a save.

## The first implementation

The protocol was first built on these parts, as one example of each choice:

- **Servo: CH32V006.** One UART pin in single-wire half-duplex mode, open-drain, with no echo of its own bytes. It sends the break as a 9-bit `0x00`, because its break generator sends about 14 bit-times. Its LIN break detector does not run in single-wire mode, so a timer on the bus pin detects breaks at 9.5 bit-times and records the DMA count. The CRC comes from the CRC unit of its SPI block. Its RC oscillator is trimmed by CAL. Its receive ring is 512 bytes, and the saved table is in flash slots that are written in turn.
- **Host adapter: CH32V305.** A crystal clock, TX and RX pins both on the wire, an open-drain output and the receiver off while it sends. Its LIN break detector interrupt reads the DMA count at the highest priority.
