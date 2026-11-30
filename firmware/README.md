# Complete UART Bootloader

This is the final project: a bootloader that receives a new application over UART using
[SUP](../docs/protocol.md), plus a sample user application that can hand control back to it.

| Component | Location | CMake target |
|-----------|----------|--------------|
| Bootloader | [`bootloader/main.c`](bootloader/main.c) | `bootloader` (linked at `BOOTLOADER_START_ADDRESS`) |
| User application | [`app/main.c`](app/main.c) | `app` (linked at `0x0000`) |
| SUP protocol | [`lib/sup`](../lib/sup) | `sup` |
| Boot flag shared in SRAM | [`lib/boot_sync`](../lib/boot_sync) | `boot_sync` |

## How it works

1. On reset the bootloader checks the shared SRAM boot flag (see [docs/memory-map.md](../docs/memory-map.md)).
2. **No flag:** it jumps straight to the user application at `0x0000`.
3. **Flag set:** it clears the flag, ACKs `CMD_FW_UPDATE`, receives the image size and data, writes flash page by page and then jumps to the new application.
4. The user application blinks the LED and listens on UART. When it receives `CMD_FW_UPDATE`, it sets the flag and resets itself with the watchdog, which starts the bootloader.

See the [firmware update sequence](../docs/protocol.md#firmware-update-sequence) for the full exchange.

## Build, flash and update

```bash
cmake --preset default && cmake --build --preset default

# One-time, with an ISP programmer (USBasp by default)
cmake --build build --target write_fuses      # BOOTRST=0, 2 KB boot section
cmake --build build --target firmware_flash   # bootloader + app in one go

# From now on, update over UART: no programmer needed
pip install -e tools/uploader
avr-sup-upload --port /dev/ttyUSB0 --file build/firmware/app.bin
```

> [!TIP]
> Upload `app.bin` (or another application that handles `CMD_FW_UPDATE`) to keep the device
> updatable over UART. Applications like `blinky.bin` cannot start the bootloader themselves, so
> you will need the ISP programmer again to recover.

## Testing without hardware

`mise run test-sim` runs the real `bootloader` and `app` images in the simavr simulator and updates them with the
real uploader: successful updates of many sizes, repeated updates, an oversized image, corrupted frames and more.
See [docs/testing.md](../docs/testing.md).
