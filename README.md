# Simple AVR Bootloader Tutorial

[![Firmware](https://github.com/m3y54m/simple-avr-bootloader/actions/workflows/firmware.yml/badge.svg)](https://github.com/m3y54m/simple-avr-bootloader/actions/workflows/firmware.yml)
[![Python tools](https://github.com/m3y54m/simple-avr-bootloader/actions/workflows/python.yml/badge.svg)](https://github.com/m3y54m/simple-avr-bootloader/actions/workflows/python.yml)
[![C format](https://github.com/m3y54m/simple-avr-bootloader/actions/workflows/format.yml/badge.svg)](https://github.com/m3y54m/simple-avr-bootloader/actions/workflows/format.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

This repository is designed to teach you, step by step, how bootloaders work and how to write your own customized bootloader for an AVR microcontroller.

If you are new to AVR programming stop here and first read this: [Getting started with AVR programming](https://github.com/m3y54m/start-avr)

> [!CAUTION]
> The code and materials in this repository are provided for **educational purposes only**. They are **not intended for production use** and may lack necessary safety, security, or efficiency features. Use at your own risk.

## What is a Bootloader?

A **bootloader** is a small, specialized program that runs when your microcontroller first powers up or resets. Unlike your main application (which does the actual work), the bootloader has one primary job: decide what happens next. It can either jump to your main application to run normally, or enter a special mode to update the firmware over a communication interface like UART, USB, or Ethernet - no external programmer needed!

Think of it as the gatekeeper between power-on and your actual program. This separation is crucial because it provides a safe way to update your device's firmware remotely, even if the main application gets corrupted.


## Why Do We Need Bootloaders?

Imagine you've deployed hundreds of devices in the field and discover a bug in your firmware. Without a bootloader, you'd need to physically retrieve each device and reprogram it with a dedicated programmer (like an ISP programmer). With a bootloader, you can update the firmware remotely over UART, SPI, I2C, USB, etc. or even wirelessly!


## How Does an AVR Bootloader Work?

AVR microcontrollers have a clever feature called **self-programming** - they can modify their own flash memory while running. Here's the magic:

1. **Memory Layout**: Flash memory is divided into two sections:
   - **Application Section** (`0x0000` ~ `[Boot Reset Vector] - 1`): Your main program lives here
   - **Boot Section** (`[Boot Reset Vector]` ~ `[Flash End Address]`): The bootloader lives here (protected from accidental overwrites)

2. **Boot Process**: When the MCU resets, it can be configured (via fuse bits) to start from the bootloader section instead of address 0x0000.

3. **Decision Time**: The bootloader runs first and decides:
   - Should I update the firmware? → Enter programming mode
   - Everything looks good? → Jump to the user application

4. **Self-Programming**: Using special SPM (Store Program Memory) instructions, the bootloader can erase and write the application section page by page.

## Repository Layout

```
.
├── cmake/                  Toolchain file, board/fuse/memory-map config, build helpers
├── lib/
│   ├── sup/                Simple UART Protocol — MCU-side C library
│   └── boot_sync/          Shared SRAM flag between app and bootloader
├── tutorials/              Step-by-step examples, each with its own README
│   ├── 01-blinky/
│   ├── 02-hardcoded-bootloader/
│   └── 03-uart-protocol/   mcu/ (AVR side) and pc/ (host script)
├── firmware/
│   ├── bootloader/         Complete UART bootloader
│   └── app/                Sample user application that can request an update
├── tools/uploader/         Python package: SUP host library + `avr-sup-upload` CLI
├── tests/host/             Unit tests for lib/ built with the native compiler
├── docs/                   Protocol spec, memory map, FAQ
├── .github/workflows/      CI: firmware build, host tests, Python, clang-format, releases
├── CMakeLists.txt          Top-level build (adds lib/, tutorials/, firmware/)
└── CMakePresets.json       `default` (and `windows-mingw`) configure/build presets
```

## Learning Path

| Step | What you learn |
|------|----------------|
| [01 — Blinky](tutorials/01-blinky/README.md) | Toolchain check; the path from C source → ELF → HEX/BIN |
| [02 — Hardcoded Bootloader](tutorials/02-hardcoded-bootloader/README.md) | Self-programming flash with SPM, page erase/write, jumping to the app |
| [03 — UART Protocol](tutorials/03-uart-protocol/README.md) | A reliable, frame-based host ↔ MCU protocol (SUP) |
| [Complete Bootloader](firmware/README.md) | Firmware updates over UART, app ↔ bootloader handoff |

Reference documentation:

- [SUP protocol specification](docs/protocol.md)
- [Memory map and fuse configuration](docs/memory-map.md)
- [FAQ](docs/faq.md)

## Hardware and Software Requirements

- **Compiler**: AVR-GCC toolchain
- **Target MCU**: ATmega328P with 16MHz external crystal (Arduino Uno, Nano, or compatible ATmega328P board)
- **Programmer**: USBasp (or any AVRDUDE-compatible programmer)
- **Build tools**: CMake ≥ 3.21, Python ≥ 3.9 (for the host tools)

On Debian/Ubuntu: `sudo apt install gcc-avr binutils-avr avr-libc avrdude cmake`

## Quick Start

```bash
# Build everything (tutorials + firmware); outputs .elf/.hex/.bin/.map under build/
cmake --preset default
cmake --build --preset default
```

> [!TIP]
> On Windows with MinGW, use the `windows-mingw` preset instead:
> `cmake --preset windows-mingw && cmake --build --preset windows-mingw`.

Every image `<name>` has a matching `<name>_flash` target. Board settings (MCU, clock, baud rate,
programmer, fuses, addresses) live in [`cmake/board-config.cmake`](cmake/board-config.cmake) and can
be overridden on the command line:

```bash
cmake --preset default -DAVRDUDE_PROGRAMMER=arduino -DAVRDUDE_PORT=/dev/ttyUSB0
cmake --build build --target blinky_flash
```

| Target | Description |
|--------|-------------|
| `blinky`, `hardcoded_bootloader`, `uart_protocol_demo` | Tutorial images |
| `bootloader`, `app` | Final bootloader and sample application |
| `<name>_flash` | Flash one image with avrdude |
| `firmware_flash` | Flash bootloader + app together |
| `write_fuses`, `read_fuses`, `erase_chip` | Chip maintenance |

### First-time setup of the complete bootloader

```bash
# With an ISP programmer (USBasp by default), once per chip:
cmake --build build --target write_fuses      # BOOTRST=0, 2 KB boot section
cmake --build build --target firmware_flash   # bootloader + sample app

# From then on, update the application over UART (no programmer needed):
pip install -e tools/uploader
avr-sup-upload --port /dev/ttyUSB0 --file build/firmware/app.bin
```

See [firmware/README.md](firmware/README.md) for how the update works.

## Development

```bash
# C unit tests for lib/ (native compiler)
cmake -S tests/host -B build-host-tests && cmake --build build-host-tests
ctest --test-dir build-host-tests --output-on-failure

# Python tools
pip install -e "tools/uploader[dev]"
pytest tools/uploader && ruff check . && ruff format --check .
```

See [CONTRIBUTING.md](CONTRIBUTING.md) for coding conventions.

## Resources

- [ATmega48A/PA/88A/PA/168A/PA/328/P Datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega48A-PA-88A-PA-168A-PA-328-P-DS-DS40002061B.pdf)
- [<avr/boot.h>: Bootloader Support Utilities](https://www.nongnu.org/avr-libc/user-manual/group__avr__boot.html)
- [AVR Libc - Memory Sections](https://www.nongnu.org/avr-libc/user-manual/mem_sections.html)
- [AVR109: Using Self Programming on tinyAVR and megaAVR devices](https://www.microchip.com/en-us/application-notes/an1644)
- [Basics to Developing Bootloader for Arduino](https://www.electronicwings.com/arduino/basics-to-developing-bootloader-for-arduino)
- [Optiboot Bootloader for Arduino and Atmel AVR](https://github.com/Optiboot/optiboot)
- [AVR Bootloader in C - eine einfache Anleitung](https://www.mikrocontroller.net/articles/AVR_Bootloader_in_C_-_eine_einfache_Anleitung)
- [How To Write a Simple Bootloader For AVR In C language- (Part 35/46)](https://www.engineersgarage.com/how-to-write-a-simple-bootloader-for-avr-in-c-language-part-35-46/)
- [AVR Fuse Calculator](https://www.engbedded.com/fusecalc/)

## License

This project is licensed under the [MIT License](LICENSE).
