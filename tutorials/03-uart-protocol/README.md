# Tutorial 03 — Talking to the MCU: Simple UART Protocol (SUP)

Before a bootloader can receive firmware, the host and the MCU need a reliable way to exchange
data. This tutorial introduces the **Simple UART Protocol (SUP)**, a small frame-based protocol
with start/end markers and a checksum. The full specification is in [docs/protocol.md](../../docs/protocol.md).

| Part | Location |
|------|----------|
| MCU demo | [`mcu/main.c`](mcu/main.c) — CMake target `uart_protocol_demo` |
| SUP library (C) | [`lib/sup`](../../lib/sup) — shared with the final bootloader |
| Host script | [`pc/main.py`](pc/main.py) — uses the shared [`avr_sup`](../../tools/uploader) Python package |

## What the demo does

1. The MCU initialises UART (interrupt-driven RX) and the SUP parser.
2. Every received byte is fed into the SUP state machine.
3. When a complete frame arrives, the MCU replies with an ACK.
4. If the frame is the expected DATA frame (`44 55 66 77`), it echoes the payload back and blinks the LED.

## Run it

```bash
# Build and flash the MCU side
cmake --build build --target uart_protocol_demo_flash

# Install the host package once, then run the script
pip install -e tools/uploader
python tutorials/03-uart-protocol/pc/main.py --port /dev/ttyUSB0   # or COM9 on Windows
```

Expected output:

```
Sending frame:
  A1 03 04 44 55 66 77 7D E9
Received ACK: 03
Received DATA: 44 55 66 77
```

## Things to try

- Corrupt the checksum in `pc/main.py` and observe that the MCU ignores the frame.
- Run `avr-sup-demo` to see the parser handle valid and corrupted frames without hardware.
- Read [`lib/sup/src/sup.c`](../../lib/sup/src/sup.c) and the host-side tests in
  [`tests/host/test_sup.c`](../../tests/host/test_sup.c).

---

← Previous: [02 — Hardcoded Bootloader](../02-hardcoded-bootloader/README.md) | [Back to README](../../README.md) | Next: [Complete bootloader](../../firmware/README.md) →
