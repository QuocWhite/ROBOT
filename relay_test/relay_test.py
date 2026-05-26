#!/usr/bin/env python3
"""
Relay Test — sends 1,2,3 in sequence to test BT1, BT2, BOM.
Usage:  python relay_test.py [PORT]
"""

import sys
import serial
import serial.tools.list_ports
import time


def find_port():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        if 'USB' in p.description.upper() or 'ACM' in p.description.upper() or 'usb' in p.device.lower():
            return p.device
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if not port:
        print("No USB port found. Specify: python relay_test.py /dev/ttyXXX")
        sys.exit(1)

    ser = serial.Serial(port, 115200, timeout=2)
    time.sleep(2)

    print(f"Connected to {port}")
    print("Sending: 1 (BT1) -> 2 (BT2) -> 3 (BOM)")
    print("Each relay ON for 2 seconds, then OFF.")

    for cmd, name in [("1", "BT1"), ("2", "BT2"), ("3", "BOM")]:
        print(f"\n--- Testing {name} ---")
        print(f"  Sending '{cmd}'")
        ser.write(f"{cmd}\n".encode())
        time.sleep(2)
        print(f"  Sending '{cmd}' (OFF)")
        ser.write(f"{cmd}\n".encode())
        time.sleep(1)

    print("\nDone. All relays tested.")
    ser.close()


if __name__ == "__main__":
    main()
