# ---------------------------------------------------------------------------
# Board / MCU configuration — single source of truth for hardware settings.
#
# Every value is a cache variable, so it can be overridden at configure time:
#   cmake --preset default -DAVRDUDE_PROGRAMMER=arduino -DAVRDUDE_PORT=/dev/ttyUSB0
# ---------------------------------------------------------------------------

set(MCU "atmega328p" CACHE STRING "Target AVR MCU (passed to -mmcu and avrdude)")
set(F_CPU "16000000UL" CACHE STRING "CPU clock frequency in Hz")
set(BAUD "57600" CACHE STRING "UART baud rate")

set(AVRDUDE_PROGRAMMER "usbasp" CACHE STRING "avrdude programmer id (-c)")
set(AVRDUDE_PORT "" CACHE STRING "avrdude port (-P); leave empty for USB programmers")

# ---------------------------------------------------------------------------
# Memory map (see docs/memory-map.md)
# ---------------------------------------------------------------------------

# Boot Reset Vector byte address. Must match the BOOTSZ fuse bits:
# BOOTSZ1=0, BOOTSZ0=1 -> 1024-word (2 KB) boot section starting at 0x7800.
set(BOOTLOADER_START_ADDRESS "0x7800" CACHE STRING "Bootloader start byte address")

# Fixed SRAM address of the .bootflag section shared by bootloader and app.
# Placed near the top of SRAM for the ATmega328P; adjust for other MCUs.
set(BOOT_FLAG_ADDRESS "0x08F8" CACHE STRING "SRAM address of the .bootflag section")

# ---------------------------------------------------------------------------
# Fuse bits — 16 MHz external crystal, BOOTRST=0, 2 KB boot section.
# CAUTION: Wrong fuse values can brick the MCU. https://www.engbedded.com/fusecalc/
# ---------------------------------------------------------------------------
set(LFUSE "0xFF" CACHE STRING "Low fuse byte")
set(HFUSE "0xDA" CACHE STRING "High fuse byte")
set(EFUSE "0xFD" CACHE STRING "Extended fuse byte")
