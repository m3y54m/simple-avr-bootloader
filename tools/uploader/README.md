# avr-sup — host tools for the AVR bootloader

Python implementation of the [Simple UART Protocol (SUP)](../../docs/protocol.md) and a
firmware uploader that talks to the bootloader in [`firmware/bootloader`](../../firmware/bootloader).

## Install

```bash
pip install -e tools/uploader            # from the repository root
pip install -e "tools/uploader[dev]"     # + pytest and ruff
```

## Usage

Upload a raw binary (built with `cmake --build --preset default`):

```bash
avr-sup-upload --port /dev/ttyUSB0 --file build/tutorials/01-blinky/blinky.bin
avr-sup-upload --port COM9 --baud 57600 --file build/firmware/app.bin --trace
```

The user application must first request an update (it sets the boot flag and resets
into the bootloader), see [`firmware/app/main.c`](../../firmware/app/main.c).

Offline demo of frame encoding/decoding (no hardware needed):

```bash
avr-sup-demo
```

## Use as a library

```python
from avr_sup import sup

frame = sup.create_data_frame(b"\x01\x02")
parser = sup.SupParser()
for b in frame:
    result = parser.handle_rx_byte(b)
```

## Tests

```bash
pytest tools/uploader
ruff check tools/uploader
```
