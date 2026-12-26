# GhostLink

Bare-metal STM32G0B1RE UART reliable file transfer receiver paired with a Python/Tkinter PC host and a 5-mode fault-injection test harness.

## Overview

GhostLink implements a custom Stop-and-Wait ARQ protocol over a raw 115200 8N1 UART link (`PC -> USB -> ST-LINK VCP -> USART2 -> STM32G0B1RE`). The firmware is written in register-level C with zero HAL, CMSIS, or RTOS dependencies. The PC host verifies end-to-end integrity by computing SHA-256 over the original payload and the bytes read back from MCU SRAM, while exposing 13 live telemetry counters.

## Architecture & Key Specifications

| Component | Specification |
|---|---|
| Target Board / MCU | `NUCLEO-G0B1RE` (`STM32G0B1RE`, ARM Cortex-M0+, 512 KB Flash, 144 KB SRAM) |
| Clock | `16 MHz` internal `HSI16` (`SYSCLK = PCLK = 16 MHz`), `1 ms` `SysTick` |
| UART Interface | `USART2` (`PA2` TX, `PA3` RX, `AF1`) via ST-LINK VCP at `115200` baud `8N1` |
| RX / TX Buffering | Interrupt-driven RX (`USART2_LPUART2_IRQHandler`) into 256-byte ring buffer; polling TX; `ORE`/`FE`/`NE`/`PE` hardware error tracking |
| Firmware Footprint | Minimal `.text` (bare-metal C), 0 B `.data`, ~16.6 KB `.bss` (16,384 B `file_buf` + 256 B UART ring + protocol/error state) |
| Dependencies | Firmware: bare-metal C (`-ffreestanding -nostartfiles`); PC: Python 3 + `pyserial>=3.5` + `tkinter` |

## Protocol Summary

- **Framing:** `A5 5A | VER(1) | TYPE(1) | SEQ(u16 LE) | LEN(u16 LE, 0..64) | PAYLOAD | CRC32(u32 LE)`
- **Integrity:** Bit-wise CRC-32/IEEE (`0xEDB88320`, init/final XOR `0xFFFFFFFF`) verified against `"123456789" -> 0xCBF43926` on boot (`GHOSTLINK READY`).
- **Reliability:** Stop-and-Wait ARQ (`0.3 s` timeout, up to 6 attempts on PC; `200 ms` partial-frame timeout on MCU), duplicate suppression via last-accepted `SEQ`, and explicit `NACK` reason codes (`1` CRC, `4` unknown type, `6` unexpected seq, `7` too big, `8` bad range).
- **Verification & Telemetry:** `STATS_REQ`/`STATS_RSP` reports 13 `u32` counters (`frames_ok`, `crc_errors`, `invalid_packets`, `duplicates`, `seq_errors`, `timeouts`, `acks_sent`, `nacks_sent`, `stored_chunks`, `stored_bytes`, `data_crc`, `ring_drops`, `uart_overruns`). `READ_REQ`/`READ_RSP` reads stored SRAM bytes back in 60-byte chunks for PC-side SHA-256 comparison.

See [`docs/PROTOCOL.md`](docs/PROTOCOL.md) for the full wire specification and [`docs/USER_MANUAL.md`](docs/USER_MANUAL.md) for GUI and troubleshooting details.

## Quickstart

### 1. Run Offline Tests (No Hardware Required)

```powershell
python -B pc/test_offline.py
```

Exercises framing, resynchronization, all 5 fault-injection modes (`corruption`, `loss`, `duplicate`, `ack_loss`, `interruption`), and NACK rejection paths against an in-memory `FakeBoard` emulator (21/21 checks).

### 2. Launch the PC GUI

```powershell
pip install -r pc/requirements.txt
python pc/ghostlink_app.py
```

On Windows, you can also double-click `Start GhostLink.bat`.

### 3. Build & Flash Firmware

Requires `arm-none-eabi-gcc` (Arm GNU Toolchain) and `openocd` on `PATH`:

```powershell
powershell -ExecutionPolicy Bypass -File firmware/build.ps1 -Flash
```

### 4. Hardware Verification (With Board Connected)

```powershell
python pc/hw_test.py COM10
```

Replace `COM10` with your ST-LINK Virtual COM Port. Close the GUI before running CLI hardware tests.

## Known Limitations

- **UART Hardware Error Telemetry:** `USART2_LPUART2_IRQHandler` detects, clears, and counts `ORE`, `FE`, `NE`, and `PE`; `STATS_RSP` reports `uart_overruns` in its 13-field layout while `FE`/`NE`/`PE` counters are maintained internally in `uart.c`.
- **Local Toolchain Availability:** `arm-none-eabi-gcc` is not installed locally in the development environment; clean firmware compilation is verified via GitHub Actions CI (`.github/workflows/ci.yml`).
- **Volatile Storage:** Received files are stored in a fixed 16 KB SRAM buffer (`file_buf`) and are lost on reset or power loss.
- **Software Fault Injection:** `FaultyLink` injects faults on the PC side (e.g., `ack_loss` ignores a received ACK; `interruption` closes/reopens the COM port); physical USB unplugging cuts board power on Nucleo.
- **No Watchdog:** No `IWDG` watchdog timer or peripheral reset recovery is implemented; unhandled core faults spin in `Default_Handler`.

## License

[MIT](LICENSE)
