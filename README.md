# GhostLink

Bare-metal STM32G0B1RE UART reliable file transfer receiver paired with a Python/Tkinter host, deterministic fault injection, and end-to-end SHA-256 readback verification.

## Problem & Motivation

Raw UART links provide a byte stream with no packet boundaries, no delivery guarantees, and no built-in integrity checks—bytes can be dropped, corrupted, duplicated, or split across reads. Validating embedded communication stacks also requires deterministic fault injection and proof that the MCU actually stored every byte intact, not just an optimistic `ACK`.

GhostLink solves this with a minimal, zero-HAL STM32G0 firmware (~2.7 KB flash) and a PC test/GUI suite that injects five distinct link faults and proves recovery by reading the full payload back from MCU SRAM and verifying its SHA-256 digest.

## Architecture

```text
+-----------------------------------+          USB / ST-LINK VCP (115200 8N1)          +-----------------------------------+
|            PC Host (Python)       | -----------------------------------------------> |       STM32G0B1RE (16 MHz)        |
|                                   |   A5 5A | VER TYPE SEQ LEN | PAYLOAD | CRC32    |                                   |
|  ghostlink_app.py (Tkinter GUI)   |                                                  |  USART2_LPUART2_IRQHandler (PA3)  |
|  gl_sender.py (Stop-and-Wait ARQ) | <----------------------------------------------- |    - 256 B RX ring buffer         |
|  gl_faults.py (5-mode injector)   |   ACK / NACK(reason) / READ_RSP / STATS_RSP      |    - ORE, FE, NE, PE ISR counters |
|  gl_file.py   (SHA-256 readback)  |                                                  |  gl_poll() -> on_byte() state m/c |
+-----------------------------------+                                                  |    - 16 KB SRAM file_buf          |
                                                                                       |    - 13 telemetry counters        |
                                                                                       |    - 2.0 s IWDG + HardFault reset |
                                                                                       +-----------------------------------+
```

## How It Works

1. **Framing (`A5 5A`):** Every message is framed as `A5 5A | VER(1) | TYPE(1) | SEQ(u16 LE) | LEN(u16 LE, 0..64) | PAYLOAD | CRC32(u32 LE)`. Both the MCU byte-state machine (`on_byte`) and PC `StreamParser` handle split and concatenated reads and resynchronize after noise or invalid headers (`VER != 1` or `LEN > 64`). Partial frames on the MCU time out after `200 ms` (`SysTick`).
2. **Integrity (`CRC-32/IEEE`):** Bit-wise CRC-32 (`0xEDB88320`, init/final XOR `0xFFFFFFFF`) covers `VER..PAYLOAD`. On boot, the MCU runs a self-test against `"123456789"` (`0xCBF43926`) and prints `GHOSTLINK READY`.
3. **Reliability (Stop-and-Wait ARQ):** The PC sends one 64-byte `DATA` chunk at a time (`0.3 s` timeout, up to 6 attempts). The MCU accepts `seq == expected`, re-`ACK`s `seq == last` without re-storing (duplicate suppression after lost `ACK`s), and rejects bad frames with explicit `NACK` codes (`1` CRC, `4` unknown type, `6` unexpected seq, `7` too big, `8` bad range / 0-length `DATA`).
4. **Readback & SHA-256 Proof:** After transfer, the PC queries `STATS_REQ` (13 cumulative/per-session `u32` counters), reads the entire stored buffer back from MCU SRAM via `READ_REQ` (60 bytes/frame), and compares `SHA-256(original) == SHA-256(readback)`.
5. **Hardware ISR Error Tracking & Fault Recovery:** `USART2_LPUART2_IRQHandler` snapshots `USART2_ISR`, clears and counts hardware Overrun (`ORE`), Framing (`FE`), Noise (`NE`), and Parity (`PE`) errors, and pushes received bytes into a lock-free single-producer/single-consumer 256-byte ring buffer. A `2.0 s` nominal Independent Watchdog (`IWDG`, LSI 32 kHz / 64, `RLR = 999`) is kicked each `main()` loop iteration, and `HardFault_Handler` triggers a clean `SCB->AIRCR` system reset.

## Repository Layout

```text
GhostLink/
├── .github/workflows/ci.yml   # GitHub Actions CI: Python offline suite + -Werror arm-none-eabi-gcc build
├── firmware/                  # Bare-metal STM32G0B1RE C firmware (zero HAL/CMSIS/RTOS)
│   ├── board.h                # Register map (RCC, GPIOA, USART2, NVIC, SysTick, IWDG)
│   ├── startup.c              # Cortex-M0+ vector table, .data copy, .bss zeroing, HardFault reset
│   ├── stm32g0b1.ld           # Linker script (512 KB Flash, 144 KB SRAM)
│   ├── uart.c / uart.h        # USART2 RX/error ISR, 256 B ring buffer, polling TX, 1 ms SysTick
│   ├── ghostlink.c / .h       # Framing state machine, CRC-32, ARQ, 16 KB file_buf, stats
│   ├── main.c                 # Entry point and super-loop
│   └── build.ps1              # Windows build & OpenOCD ST-LINK flash script
├── pc/                        # Python 3 host software & test suites
│   ├── gl_protocol.py         # Frame codec, CRC-32, StreamParser, STATS decoder
│   ├── gl_sender.py           # Stop-and-Wait ARQ link driver
│   ├── gl_faults.py           # 5-mode first-attempt fault injector (FaultyLink)
│   ├── gl_file.py             # Chunked transfer, READ_REQ readback, SHA-256 verification
│   ├── ghostlink_app.py       # Tkinter GUI (live counters, fault toggles, 7-case demo)
│   ├── test_offline.py        # 21-check offline suite using in-memory FakeBoard emulator
│   ├── hw_test.py             # 13-check hardware integration test against NUCLEO-G0B1RE
│   └── requirements.txt       # Python dependencies (pyserial>=3.5)
├── docs/                      # Protocol spec, user manual, optimization & product analysis
├── logs/                      # Reference offline, hardware, and GUI demo test logs
└── Start GhostLink.bat        # Windows launcher for pc/ghostlink_app.py
```

## Quickstart

### 1. Run Offline Tests (No Hardware Required)

```powershell
python -B pc/test_offline.py
```

Runs 22 checks against an in-memory `FakeBoard` emulator covering framing, resync, all 5 fault modes (`corruption`, `loss`, `duplicate`, `ack_loss`, `interruption`), and `NACK` rejections.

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

### 4. Run Hardware Integration Tests

Close the GUI first (only one process can hold the COM port), then run:

```powershell
python pc/hw_test.py COM10
```

Replace `COM10` with your ST-LINK Virtual COM Port.

## Design Scope & Verification

- **Hardware Validation (Pre-Refactor Baseline):** The GhostLink protocol and `NUCLEO-G0B1RE` UART transfer path were validated on real hardware—`13/13` checks in [`logs/2_hardware_tests.log`](logs/2_hardware_tests.log) (`4000`-byte clean transfer, all 5 fault modes, and `NACK 6/7/8` rejections) and `7/7` GUI demo cases in [`logs/4_app_run_demo.log`](logs/4_app_run_demo.log).
- **CI & Pending Board Re-Flash:** GitHub Actions CI #1 passed (`offline-tests` + `firmware-build` with `gcc-arm-none-eabi`). The subsequent hardening additions—`FE`/`NE`/`PE` ISR counters in `uart.c`, `0`-length `GL_DATA` rejection in `ghostlink.c`, `HardFault_Handler` `SCB->AIRCR` reset, and `2.0 s` `IWDG` watchdog—are verified offline (`22/22` in `pc/test_offline.py`) and ready for a quick `build.ps1 -Flash` + `hw_test.py` check on silicon.
- **Architectural Scope:**
  - **Volatile SRAM Buffer:** Received payloads are staged in a fixed `16 KB` SRAM buffer (`file_buf`) for zero-dependency readback verification rather than persisted to internal/external flash.
  - **PC-Side Fault Injection:** `FaultyLink` deterministically simulates link faults at the host boundary (`ack_loss` ignores a received `ACK`; `interruption` closes/reopens the COM port, since physical USB unplugging cuts board power on Nucleo).
  - **Error Counter Exposure:** `uart_framing_errors`, `uart_noise_errors`, and `uart_parity_errors` are tracked internally in `uart.c` (inspectable via SWD), while `STATS_RSP` preserves its 13-field wire layout (`uart_overruns` at index 12).

## License

[MIT](LICENSE)
