# Memory Map and Fuse Configuration

All values below are defined once in [`cmake/board-config.cmake`](../cmake/board-config.cmake) and can be overridden at configure time (e.g. `-DBOOTLOADER_START_ADDRESS=0x7000`).

To make our bootloader work, we need to configure the microcontroller's memory layout and tell it to start from the bootloader section instead of the normal application area.

## Configuring Fuse Bits

**Fuse bits** are special configuration bytes that control how the microcontroller behaves. For bootloader operation, we need to set:

1. **BOOTRST = 0** (programmed): Start from bootloader section on reset instead of 0x0000
![image](https://github.com/m3y54m/simple-avr-bootloader/assets/1549028/42900b44-b6f0-4371-b181-afd68e7d34f4)

2. **BOOTSZ1:BOOTSZ0**: Configure boot section size
![image](https://github.com/m3y54m/simple-avr-bootloader/assets/1549028/974ef4eb-b016-4100-91b5-719db5d217f1)
![image](https://github.com/m3y54m/simple-avr-bootloader/assets/1549028/43a6f9f8-abd5-4ee9-9da1-82fe69b287c5)

The hardcoded bootloader from tutorial 02 is 568 bytes and would fit in a 512-word (1 KB) boot section, but the complete UART bootloader in [`firmware/bootloader`](../firmware/bootloader) is about 1.7 KB, so we allocate 1024 words (2048 bytes). Check the size printed after each build (`avr-size`) if you change the bootloader: it must stay below 2048 bytes.

| BOOTSZ1 | BOOTSZ0 | Boot Section Size | Boot Start Address (in bytes) |
|---------|---------|-------------------|-------------------|
| 0       | 1       | 1024 words (2KB) | 0x7800 |

After setting the fuse bits (which determine the boot section size via the BOOTSZ bits), the resulting memory layout for the ATmega328P flash memory (addresses shown in bytes) will be as follows:

| Section | Address Range | Size | Purpose |
|---------|---------------|------|---------|
| **Application Section** | 0x0000 - 0x77FF | 30KB | Your main program |
| **Boot Section** | 0x7800 - 0x7FFF | 2KB | Bootloader code |

The boot section is **write-protected** by default, making it much safer from accidental corruption.

## Programming the Fuses

> [!WARNING]
> Incorrect fuse settings can brick your microcontroller! Double-check before programming.

**Check current fuse settings:**
```bash
avrdude -c usbasp -p m328p -U lfuse:r:-:h -U hfuse:r:-:h -U efuse:r:-:h
```

**Program bootloader-compatible fuses:**
```bash
avrdude -c usbasp -p m328p -U lfuse:w:0xFF:m -U hfuse:w:0xDA:m -U efuse:w:0xFD:m
```

**What these fuse values do**:
- `lfuse:0xFF` - Clock settings (external 16MHz crystal, no divide-by-8)
- `hfuse:0xDA` - **BOOTRST=0** (start from bootloader), **BOOTSZ=01** (2KB boot section)
- `efuse:0xFD` - Brown-out detection settings

You can verify these settings using the [AVR Fuse Calculator](https://www.engbedded.com/fusecalc/).

### Using CMake instead

The same operations are available as build targets that use the values from `board-config.cmake`:

```bash
cmake --build build --target read_fuses
cmake --build build --target write_fuses
cmake --build build --target erase_chip
```

## Compiling for the Boot Section

The bootloader must be compiled to run from address 0x7800, not the default 0x0000:

```bash
# Compile bootloader source (e.g. in tutorials/02-hardcoded-bootloader)
avr-gcc -Wall -Os -mmcu=atmega328p -std=c11 -DF_CPU=16000000UL -o build/main.o -c main.c

# Link with bootloader start address
avr-gcc -Wall -Os -mmcu=atmega328p -std=c11 -Wl,--section-start=.text=0x7800 -o build/bootloader.elf build/main.o
```

**What `-Wl,--section-start=.text=0x7800` does**:
- Tells the linker to place program code starting at address 0x7800
- This matches the boot section start address we configured with fuses
- Without this, the bootloader would be compiled for address 0x0000 and wouldn't work
- In CMake this is the `START_ADDRESS ${BOOTLOADER_START_ADDRESS}` argument of `avr_add_executable()`

## Shared SRAM Boot Flag

The user application asks the bootloader for a firmware update through a 32-bit flag
(`boot_sync_flag`, see [`lib/boot_sync/include/boot_sync.h`](../lib/boot_sync/include/boot_sync.h))
placed in a dedicated `.bootflag` section at a fixed SRAM address:

| Setting | Default | Defined in |
|---------|---------|------------|
| `BOOT_FLAG_ADDRESS` | `0x08F8` | `cmake/board-config.cmake` |

Any target that links the `boot_sync` CMake library automatically gets
`-Wl,--section-start=.bootflag=${BOOT_FLAG_ADDRESS}`, so the bootloader and the application
always agree on the address. The flag is not initialised by the C runtime, so it survives a
watchdog/software reset but is lost on power-on.
