# Simple UART Protocol (SUP) Specification

SUP is a minimal, frame-based protocol used between the host PC and the AVR over UART
(8N1, default 57600 baud). It is implemented twice and both implementations must follow
this document:

| Side | Implementation | Tests |
|------|----------------|-------|
| MCU (C) | [`lib/sup`](../lib/sup) | [`tests/host/test_sup.c`](../tests/host/test_sup.c) |
| Host (Python) | [`tools/uploader/src/avr_sup/sup.py`](../tools/uploader/src/avr_sup/sup.py) | [`tools/uploader/tests`](../tools/uploader/tests) |

The complete update sequence below is tested end to end, with the real bootloader and uploader, by the
[simulation tests](testing.md#simulation-tests).

## Frame format

```
+-----+----+------+-----------------+----------+-----+
| SOF | ID | SIZE |     PAYLOAD     | CHECKSUM | EOF |
+-----+----+------+-----------------+----------+-----+
| 1B  | 1B |  1B  | 0..128 bytes    |    1B    | 1B  |
+-----+----+------+-----------------+----------+-----+
```

| Field | Value |
|-------|-------|
| SOF | `0xA1` |
| ID | Frame identifier (see below) |
| SIZE | Number of payload bytes, `0`..`128` (`SUP_MAX_PAYLOAD_SIZE`) |
| PAYLOAD | `SIZE` bytes |
| CHECKSUM | `(ID + SIZE + sum(PAYLOAD)) mod 256` |
| EOF | `0xE9` |

**Example:** a DATA frame with payload `44 55` is `A1 03 02 44 55 9E E9`.

> [!NOTE]
> There is no byte stuffing. SOF/EOF values may appear inside the payload; the receiver relies
> on SIZE to find the end of the payload. A corrupted SIZE byte is detected by the checksum or EOF check.

## Frame IDs

| ID | Name | Direction | Payload |
|----|------|-----------|---------|
| `0x01` | ACK | both | `[acked_id]` or `[acked_id, info]`; empty = final ACK |
| `0x02` | NACK | both | `[nacked_id]` or `[nacked_id, error/state]` |
| `0x03` | DATA | both | arbitrary data |
| `0x11` | CMD_FW_UPDATE | host → MCU | empty |

When sent by the bootloader, the optional second ACK/NACK byte is the bootloader's
internal update state (`fw_update_state_t` in [`firmware/bootloader/main.c`](../firmware/bootloader/main.c)):
`0` IDLE, `1` READY, `2` RECEIVING, `3` FINISHED, `4` ERROR.

## Receiver state machine

```
WAIT_SOF --SOF--> WAIT_ID --> WAIT_SIZE --(SIZE>0)--> GET_PAYLOAD --(all bytes)--> WAIT_CHECKSUM --> WAIT_EOF
                                  |--(SIZE==0)---------------------------------------^
```

Errors (`SIZE > 128`, checksum mismatch, missing EOF) abort the frame and return to `WAIT_SOF`.
Bytes received while waiting for SOF are ignored.

## Firmware update sequence

```
Host                         User app                     Bootloader
 |--- CMD_FW_UPDATE ----------->|                              |
 |                              | set boot flag, WDT reset ---->|
 |<-------------------------------------- ACK [0x11, READY] ----|
 |--- DATA [size_lo, size_hi] ---------------------------------->|
 |<----------------------------------- ACK [0x03, RECEIVING] ---|
 |--- DATA [up to 128 bytes] ---------------------------------->|  (repeat until all bytes sent;
 |<----------------------------------------------- ACK [0x03] ---|   flash written page by page)
 |<--------------------------------------------- ACK [] (final) -|
 |                                                              | jump to new app at 0x0000
```

- The firmware size is a 16-bit little-endian value; it must be `> 0` and `<= MAX_USER_APP_SIZE`
  (the bootloader start address).
- Any unexpected frame or size violation is answered with NACK and the bootloader enters the ERROR state.
- The host retries a frame up to 3 times if no response arrives within 2 seconds.
