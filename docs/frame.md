# The frame

A frame starts with a UART break. In a receive buffer the break shows up as one `0x00` byte, the anchor, and every offset in this crate counts from it.

```text
offset   0      1    2     3      4 .. 4+p    4+p .. 6+p
         0x00   ID   LEN   INST   payload     CRC, little-endian
```

- `ID` is the servo address. `0x01..=0xF9` names one servo and `0xFE` is broadcast ([`wire::Id`]).
- `LEN` counts `INST`, the payload and the CRC, so `LEN = 3 + p` ([`wire::len_for`]).
- `INST` is one packed byte ([`wire::Inst`]). With bit 7 clear it is an instruction, with the opcode in bits 6 to 4 and four flag bits. With bit 7 set it is a status, with the result code in bits 6 to 2 and the ALERT bit.
- The CRC is osc-CRC-16 ([`crc`]) over `ID .. payload`. Its value does not change with a leading `0x00`, so the span from the anchor gives the same CRC.

A payload is at most 252 bytes ([`wire::MAX_PAYLOAD`]), so a frame takes at most 258 bytes counting the anchor ([`wire::MAX_FRAME`]). A send buffer ([`buf::FrameBuf`]) has the same layout. Its `0x00` at offset 0 stands for the break, and the UART sends the frame from offset 1 after it sends the break.

Integers in a payload are little-endian.
