# RobotFirmware

Firmware for an STM32G474RE based controller board that drives up to six
Trinamic TMC5240 stepper drivers and reports their state to a host (laptop)
over a second UART link.

## Overview

- **MCU**: STM32G474RETx (Cortex-M4F, LQFP64), configured via STM32CubeMX
  (`Firmware.ioc`).
- **Driver bus** (`USART1`, half-duplex single-wire, PA9): talks the
  Trinamic UART register protocol to up to `DRV_COUNT` (6) TMC5240 nodes.
- **Host link** (`LPUART1`, 115200 8N1, PA2/PA3): a small binary protocol
  that accepts motion commands from a laptop and streams driver status back,
  so the host never has to poll.
- **Watchdog**: IWDG is active; `app_init()` / `app_service()` must keep
  running every main-loop pass.
- Extra I/O: status LED (PA5), driver enable `DRV_ENN` (PA8, open-drain),
  `DIAG0` fault input (PB10, falling-edge EXTI), user button `B1` (PC13).

## Architecture

```
host (laptop) <-- LPUART1 --> GuiUartDriver --> TmcManager --> TmcUartDriver <-- USART1 --> TMC5240 x6
```

- `TmcUartDriver` (`Core/Inc/tmc_uart_driver.h`) — register-level
  transactions (read/write) over the TMC5240 UART bus, driven from
  `service()`.
- `TmcManager` (`Core/Inc/tmc5240.h`) — owns the shadow state of all six
  drivers, turns host commands (`cmd_t`) into register writes, and decodes
  status bits from polled registers.
- `GuiUartDriver` (`Core/Inc/gui.h`) — frames/unframes the host protocol on
  LPUART1: parses incoming command frames, forwards them to `TmcManager`,
  and periodically emits status and event frames.

`app_init()` / `app_service()` in `Core/Src/callback.cpp` wire these three
together and are called once and every main-loop iteration respectively
from `Core/Src/main.c`.

### Host protocol (LPUART1, 115200 8N1)

All multi-byte fields are little-endian; the CRC is CRC-8 (poly `0x07`,
LSB-first) over every preceding byte of the frame.

| Direction | Bytes | Layout | Format |
|---|---|---|---|
| host → MCU | 6 | `A5 \| node \| cmd \| val_lo \| val_hi \| crc8` | `<BBBHB` |
| MCU → host | 16, per driver | `5A \| node \| flags \| xactual[4] \| drv_status[4] \| ramp_stat[4] \| crc8` | `<BBBiIIB` |
| MCU → host | 4, on events | `5B \| code \| detail \| crc8` | `<BBBB` |

Command opcodes (`CmdType` in `tmc5240.h`):

| Code | Name | Meaning |
|---|---|---|
| `0x01` | `MV` | relative move by `value` microsteps |
| `0x02` | `SP` | soft stop (pulls `XTARGET` to `XACTUAL`) |
| `0x03` | `DR` | flip direction applied to the next `MV` |
| `0x04` | `EN` | energise (restore chopper, clear `GSTAT`) |
| `0x05` | `DI` | de-energise (freewheel) |
| `0x06` | `CU` | set IRUN/IHOLD current (bits 0‑4 / 8‑12) |
| `0x07` | `VM` | set ramp max velocity (`VMAX = value * 8`) |
| `0x08` | `AC` | set ramp acceleration/deceleration |

A status frame is pushed for every driver every 50 ms (20 Hz/driver)
regardless of change, so the host only ever reads. Frames are
self-delimiting: a receiver that loses sync scans for the next sync byte
and re-checks the CRC. See `GuiFlag` / `GuiEvent` in `Core/Inc/gui.h` for
the status-flag bits and event codes.

## Repository layout

```
Core/Inc, Core/Src     application code (tmc_uart_driver, tmc5240, gui, callback) + CubeMX-generated main/HAL glue
Drivers/               STM32 CMSIS + HAL sources (CubeMX managed)
cmake/                 toolchain file + CubeMX-generated CMakeLists for Drivers/startup
Firmware.ioc           STM32CubeMX project description (regenerate Drivers/cmake/startup from this)
CMakeLists.txt         top-level build: links the CubeMX library, adds user sources
CMakePresets.json      Debug/Release presets (Ninja + arm-none-eabi-gcc)
STM32G474xx_FLASH.ld   linker script
startup_stm32g474xx.s  startup code
```

## Building

Requires `arm-none-eabi-gcc`/`g++` on `PATH`, CMake ≥ 3.22, and Ninja.

```sh
cmake --preset Debug      # or Release
cmake --build --build-preset Debug
```

The resulting `Firmware.elf` is written to `build/Debug/` (or
`build/Release/`).

## Flashing / debugging

The project is set up for STM32CubeIDE's ST-Link GDB server integration
(see `.vscode/launch.json`); any ST-Link-compatible flasher (STM32CubeIDE,
STM32CubeProgrammer, OpenOCD) also works against the built `.elf`.

## Regenerating from CubeMX

`Firmware.ioc` is the source of truth for pin/clock/peripheral
configuration. Re-running STM32CubeMX's code generation only touches the
CubeMX-managed regions (`Drivers/`, `cmake/stm32cubemx/`, the
`USER CODE BEGIN/END` blocks in `Core/`) — hand-written application code in
`tmc_uart_driver.*`, `tmc5240.*`, `gui.*` and `callback.cpp` is untouched.
