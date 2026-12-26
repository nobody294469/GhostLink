# GhostLink wire protocol (single source of truth for firmware + PC)

UART 115200 8N1, no flow control. Board: NUCLEO-G0B1RE, USART2 via ST-LINK VCP (COM10 on this PC).
All multi-byte fields little-endian.

## Frame
| off | size | field |
|---|---|---|
| 0 | 2 | start A5 5A |
| 2 | 1 | VER = 1 |
| 3 | 1 | TYPE |
| 4 | 2 | SEQ (u16) |
| 6 | 2 | LEN (u16, 0..64) |
| 8 | LEN | PAYLOAD |
| 8+LEN | 4 | CRC32 over bytes VER..PAYLOAD (not the start marker) |

CRC-32/IEEE (zlib): poly 0xEDB88320 reflected, init 0xFFFFFFFF, final xor 0xFFFFFFFF. crc("123456789") = 0xCBF43926.

## Types
| TYPE | name | dir | payload |
|---|---|---|---|
| 0x01 | DATA | PC->MCU | 1..64 data bytes |
| 0x02 | ACK | MCU->PC | empty; SEQ = acked seq |
| 0x03 | NACK | MCU->PC | 1 byte reason; SEQ = received seq (untrusted for reason 1) |
| 0x10 | STATS_REQ | PC->MCU | empty |
| 0x11 | STATS_RSP | MCU->PC | 13 x u32 (52 bytes), order below |
| 0x20 | RESET | PC->MCU | empty -> ACK (SEQ echoed) |
| 0x30 | FILE_START | PC->MCU | u32 file size -> ACK, or NACK 7 (size > 16384), NACK 8 (size 0 / bad len) |
| 0x40 | READ_REQ | PC->MCU | u16 offset, u16 count (1..60) |
| 0x41 | READ_RSP | MCU->PC | u16 offset + count data bytes; SEQ echoed |

Control frames (STATS_REQ, RESET, FILE_START, READ_REQ) do not use or change the DATA sequence state; their SEQ is just echoed in the reply.

## NACK reasons
1 CRC mismatch, 4 unknown type, 6 unexpected seq, 7 too big, 8 bad range.

## STATS_RSP counter order (u32 each)
0 frames_ok (CRC-valid frames), 1 crc_errors, 2 invalid_packets, 3 duplicates, 4 seq_errors,
5 timeouts (partial frame abandoned after 200 ms), 6 acks_sent, 7 nacks_sent,
8 stored_chunks, 9 stored_bytes, 10 data_crc (running CRC32 of accepted DATA payloads, this session),
11 ring_drops, 12 uart_overruns.
(Note: `uart_framing_errors`, `uart_noise_errors`, and `uart_parity_errors` are also detected, cleared, and counted in `uart.c`; `STATS_RSP` keeps the 13-field layout above.)
RESET clears: expected seq=0, last seq=none, file (size 0, inactive), stored_chunks, stored_bytes, data_crc.
Error counters (0-7, 11, 12) are cumulative since boot; the PC diffs them.

## Firmware behaviour
- Byte state machine: wait A5 -> wait 5A (another A5 stays) -> collect. After 6 header bytes: VER!=1 or LEN>64 -> invalid_packets++, silently back to wait.
- Partial frame idle > 200 ms -> timeouts++, drop.
- DATA: `len == 0` -> NACK 8. `seq==expected` -> store (if a file is active and offset+len > size -> NACK 7, not stored), update data_crc, last=seq, expected++, ACK.
  seq==last -> duplicates++, ACK, not stored. Else seq_errors++, NACK 6.
  With no file active, DATA is still accepted/ACKed and counted (data_crc, stored_chunks/bytes) but bytes are not kept.
- READ_REQ: offset+count > stored_bytes or count 0 or count > 60 -> NACK 8.
- Boot banner (plain text, outside frames): "GHOSTLINK READY\r\n", or "GHOSTLINK CRC SELFTEST FAIL\r\n".

## PC sender rules
Timeout 0.3 s, max 6 attempts (1 + 5 retries). ACK with right seq = success. NACK reason 1 (any seq) = retransmit.
Other NACK = SendFailed immediately. All attempts exhausted = SendFailed.
