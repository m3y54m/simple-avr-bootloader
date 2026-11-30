"""Tutorial 03 — talk to the MCU demo over the Simple UART Protocol (SUP).

Sends one DATA frame and prints every SUP frame the MCU sends back.

Requires the shared host package:  pip install -e tools/uploader
Usage:                             python main.py --port /dev/ttyUSB0
"""

import argparse
import time

import serial

from avr_sup import sup


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM9 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=57600, help="Baud rate (default: 57600)")
    args = parser.parse_args()

    with serial.Serial(port=args.port, baudrate=args.baud, timeout=0.1) as ser:
        print(f"Connected to {ser.name}")

        tx_frame = sup.create_data_frame(bytes([0x44, 0x55, 0x66, 0x77]))
        print(f"Sending frame:\n  {tx_frame.hex(' ').upper()}")
        ser.write(tx_frame)

        rx_parser = sup.SupParser()
        deadline = time.time() + 1.0
        received = 0
        while time.time() < deadline:
            for byte in ser.read(64):
                frame = rx_parser.handle_rx_byte(byte)
                if frame is not None:
                    received += 1
                    print(f"Received {frame.frame_id.name}: {frame.payload.hex(' ').upper()}")

        if received == 0:
            print(f"No valid frame received (last parser state: {rx_parser.get_last_error()})")


if __name__ == "__main__":
    main()
