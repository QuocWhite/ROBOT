#!/usr/bin/env python3
"""
Auto Pick-and-Place Cycle — conveyor + arm coordinated cycle.

Hardcoded pick/place positions. CONV1 runs with CB1 edge detection
(like conveyor_test.ino). When object arrives at pick position, arm
picks → places → conveyor resumes.

Flow:
  1. CONV1 + CONV2 run
  2. CB2 LOW (pallet arrives) → CONV2 stops
  3. CB1 fall→rise (object at pick position) → CONV1 stops
  4. Arm moves to PICK → pump ON → arm returns HOME → moves to PLACE
     → pump OFF → arm returns HOME
  5. CONV1 resumes
  6. After N objects per pallet → CONV2 ejects → wait for next pallet

Usage:
    python auto_cycle.py
    python auto_cycle.py --port /dev/ttyACM0
    python auto_cycle.py --objects-per-pallet 2
"""

import serial
import serial.tools.list_ports
import sys
import time
import argparse

BAUD = 115200
POLL_INTERVAL_S = 0.05
MOVE_TIMEOUT_S = 30
HOME_TIMEOUT_S = 60
VACUUM_ON_DELAY_S = 3.0
VACUUM_OFF_DELAY_S = 3.0

PICK_J1 = 970
PICK_J2 = 440
PICK_J3 = 660
PLACE_J1 = 0
PLACE_J2 = 109
PLACE_J3 = 827


def find_port():
    ports = serial.tools.list_ports.comports()
    usb = [p.device for p in ports if 'USB' in p.description.upper() or 'ACM' in p.description.upper() or 'usb' in p.device.lower()]
    return usb[0] if usb else (ports[0].device if ports else None)


def connect(port):
    ser = serial.Serial(port, BAUD, timeout=1)
    time.sleep(2)
    ser.reset_input_buffer()
    ser.write(b"STATUS\n")
    time.sleep(0.3)
    return ser


def send(ser, cmd, delay=0.05):
    ser.write((cmd + "\n").encode())
    time.sleep(delay)
    return ser.read(ser.in_waiting).decode(errors="replace")


def read_status(ser):
    raw = send(ser, "STATUS", delay=0.1)
    data = {}
    for line in raw.strip().split("\n"):
        if line.startswith("STATE="):
            for pair in line.split("|"):
                if "=" in pair:
                    k, v = pair.split("=", 1)
                    data[k.strip()] = v.strip()
    return data


def wait_mov_done(ser, timeout_s=MOVE_TIMEOUT_S):
    start = time.time()
    while time.time() - start < timeout_s:
        s = read_status(ser)
        if s.get("EMG", "0") == "1":
            print("\n  [EMG] Emergency active!")
            return None
        if int(s.get("MOV", "0")) == 0:
            return s
        time.sleep(POLL_INTERVAL_S)
    return None


def wait_home_done(ser, timeout_s=HOME_TIMEOUT_S):
    start = time.time()
    while time.time() - start < timeout_s:
        s = read_status(ser)
        if s.get("EMG", "0") == "1":
            print("\n  [EMG] Emergency active!")
            return None
        h = all(s.get(f"J{i+1}H", "0") == "1" for i in range(3))
        mov = int(s.get("MOV", "0"))
        if h and mov == 0:
            return s
        time.sleep(POLL_INTERVAL_S)
    return None


def ensure_manual_and_home(ser):
    s = read_status(ser)
    if s.get("EMG", "0") == "1":
        print("  [EMG] Resetting...")
        send(ser, "RESET", delay=0.3)
        s = read_status(ser)

    print("Switching to Manual mode...")
    send(ser, "MODE", delay=0.3)
    status = read_status(ser)
    if status.get("MODE") == "AUTO":
        send(ser, "MODE", delay=0.3)
        status = read_status(ser)
    if status.get("MODE") == "AUTO":
        print("  [ERROR] Could not switch to Manual")
        return False
    print("  Mode: MANUAL")

    if not all(status.get(f"J{i+1}H", "0") == "1" for i in range(3)):
        print("  Homing...")
        send(ser, "HOME", delay=0.05)
        s = wait_home_done(ser)
        if s is None:
            print("  [ERROR] Homing timed out")
            return False
        print("  Homed OK")
    else:
        print("  Already homed")
    return True


def move_joint_to(ser, joint, target):
    send(ser, f"MOVEJ{joint} {target}", delay=0.02)
    s = wait_mov_done(ser)
    if s is None:
        return False
    got = int(s.get(f"J{joint}P", "0"))
    if abs(got - target) > 50:
        print(f"    J{joint} err: target={target} got={got}")
        return False
    return True


def read_status_fast(ser):
    """Quick STATUS read (20ms delay) for sensor polling loops."""
    ser.write(b"STATUS\n")
    time.sleep(0.02)
    raw = ser.read(ser.in_waiting).decode(errors="replace")
    data = {}
    for line in raw.strip().split("\n"):
        if line.startswith("STATE="):
            for pair in line.split("|"):
                if "=" in pair:
                    k, v = pair.split("=", 1)
                    data[k.strip()] = v.strip()
    return data


def wait_for_cb1_rise(ser):
    """Wait for object to pass through CB1 sensor (1→0 edge = passed).
    
    Step 1: wait for S1=1 (object arrives at sensor)
    Step 2: wait for S1=0 (object passes sensor) → stop conveyor
    Matches conveyor_test.ino logic: falling edge flags, rising edge triggers.
    """
    print("  Waiting for object on conveyor...")

    # Step 1: wait for object to arrive (S1 becomes 1)
    listen_start = time.time()
    while True:
        if time.time() - listen_start > 300:
            print("  [TIMEOUT] No object detected for 5 minutes")
            return False
        s = read_status_fast(ser)
        if s.get("EMG", "0") == "1":
            print("  [EMG] Emergency during conveyor wait")
            return False
        if int(s.get("S1", "0")):
            print("  Object arrived at sensor")
            break

    # Step 2: wait for object to pass (S1 becomes 0)
    while True:
        s = read_status_fast(ser)
        if s.get("EMG", "0") == "1":
            print("  [EMG] Emergency during conveyor wait")
            return False
        if int(s.get("S1", "0")) == 0:
            print("  Object passed sensor → at pick position")
            return True
        if time.time() - listen_start > 300:
            print("  [TIMEOUT] Object never passed sensor")
            return False


def run_pick_place_cycle(ser, pick, place, settle_s, vac_on_s, vac_off_s):
    print("\n  ── Arm cycle ──")

    print("  Move to PICK...")
    for i in range(3):
        if not move_joint_to(ser, i + 1, pick[i]):
            return False

    print(f"  Settle at pick ({settle_s}s)...")
    time.sleep(settle_s)

    print("  Pump ON")
    send(ser, "VON", delay=0.02)
    print(f"  Waiting for vacuum ({vac_on_s}s)...")
    time.sleep(vac_on_s)

    print("  Return HOME (with object)...")
    send(ser, "HOME", delay=0.05)
    if wait_home_done(ser) is None:
        print("  [FAIL] Home after pick timed out")
        return False

    print("  Move to PLACE...")
    for i in range(3):
        if not move_joint_to(ser, i + 1, place[i]):
            return False

    print("  Pump OFF")
    send(ser, "VOFF", delay=0.02)
    print(f"  Waiting for release ({vac_off_s}s)...")
    time.sleep(vac_off_s)

    print("  Return HOME...")
    send(ser, "HOME", delay=0.05)
    if wait_home_done(ser) is None:
        print("  [FAIL] Final home timed out")
        return False

    print("  Cycle done")
    return True


def sensor_monitor(ser):
    """Print live S1/S2 values to debug sensor behavior."""
    print("\n── Sensor Monitor ──")
    print("  Move an object past CB1 and CB2 sensors.")
    print("  Press Ctrl+C to stop.\n")
    try:
        while True:
            s = read_status(ser)
            s1 = int(s.get("S1", "0"))
            s2 = int(s.get("S2", "0"))
            cb1_str = "DETECT" if s1 else "clear"
            cb2_str = "DETECT" if s2 else "clear"
            sys.stdout.write(f"\r  CB1={cb1_str}  CB2={cb2_str}  ")
            sys.stdout.flush()
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n")


def main():
    parser = argparse.ArgumentParser(description="Auto Pick-and-Place Cycle")
    parser.add_argument("--port", help="Serial port (auto-detect)")
    parser.add_argument("--test-sensors", action="store_true", help="Monitor CB1/CB2 sensor readings")
    parser.add_argument("--objects-per-pallet", type=int, default=1, help="Objects per pallet before eject")
    parser.add_argument("--settle", type=float, default=1.0, help="Settle delay at pick before pump (s)")
    parser.add_argument("--vacuum-on", type=float, default=VACUUM_ON_DELAY_S, help="Vacuum ON delay (s)")
    parser.add_argument("--vacuum-off", type=float, default=VACUUM_OFF_DELAY_S, help="Vacuum OFF delay (s)")
    args = parser.parse_args()

    pick = [PICK_J1, PICK_J2, PICK_J3]
    place = [PLACE_J1, PLACE_J2, PLACE_J3]
    objs_per_pallet = max(1, args.objects_per_pallet)

    port = args.port or find_port()
    if not port:
        print("[ERROR] No serial port found")
        sys.exit(1)

    print(f"Connecting to {port}...")
    ser = connect(port)
    print("  Connected")

    if not ensure_manual_and_home(ser):
        ser.close()
        sys.exit(1)

    if args.test_sensors:
        sensor_monitor(ser)
        ser.close()
        return

    print(f"\nPick:  J1={pick[0]}  J2={pick[1]}  J3={pick[2]}")
    print(f"Place: J1={place[0]}  J2={place[1]}  J3={place[2]}")
    print(f"Objects per pallet: {objs_per_pallet}")

    # Validate limits
    limits = [(-10000, 10000), (-500, 2000), (-4000, 4000)]
    for i, (lo, hi) in enumerate(limits):
        for name, pos in [("Pick", pick), ("Place", place)]:
            if not (lo <= pos[i] <= hi):
                print(f"  [WARN] {name} J{i+1}={pos[i]} outside limit [{lo},{hi}]")

    cycle_count = 0

    print(f"\n── Auto Cycle Ready ──")
    print("  Type 'start' and press ENTER to run one pick-and-place cycle.")
    print("  Type 'exit' to quit.\n")

    try:
        while True:
            cmd = input("> ").strip().lower()
            if cmd == "exit":
                break
            if cmd != "start":
                continue

            cycle_count += 1
            print(f"\n── Cycle {cycle_count} ──")

            print("  CONV1 + CONV2 starting...")
            send(ser, "C1ON", delay=0.02)
            send(ser, "C2ON", delay=0.02)

            # Pallet on CONV2: check sensor, or run briefly and stop
            s = read_status_fast(ser)
            if int(s.get("S2", "0")):
                send(ser, "C2OFF", delay=0.01)
                print("  Pallet already at CB2, CONV2 stopped")
            else:
                print("  CONV2 running, waiting for pallet...")
                pallet_wait_start = time.time()
                while True:
                    s = read_status_fast(ser)
                    if int(s.get("S2", "0")):
                        send(ser, "C2OFF", delay=0.01)
                        print("  Pallet detected, CONV2 stopped")
                        break
                    if time.time() - pallet_wait_start > 2.0:
                        send(ser, "C2OFF", delay=0.01)
                        print("  CONV2 timeout (2s), stopped")
                        break

            # Wait for object on CONV1
            if not wait_for_cb1_rise(ser):
                print("  [ABORT] No object, conveyors stopped")
                send(ser, "C1OFF", delay=0.02)
                send(ser, "C2OFF", delay=0.02)
                continue

            # Stop conveyor
            send(ser, "C1OFF", delay=0.02)

            # Pick and place
            ok = run_pick_place_cycle(ser, pick, place, args.settle, args.vacuum_on, args.vacuum_off)
            if not ok:
                print("  [ABORT] Pick/place failed")
                send(ser, "C1OFF", delay=0.02)
                send(ser, "C2OFF", delay=0.02)
                continue

            # Eject pallet
            print("  Ejecting pallet...")
            send(ser, "C2ON", delay=0.02)
            eject_start = time.time()
            while True:
                s = read_status(ser)
                if int(s.get("S2", "0")) == 0:
                    print("  Pallet cleared")
                    break
                if time.time() - eject_start > 60:
                    print("  [WARN] Pallet clear timeout")
                    break
                time.sleep(POLL_INTERVAL_S)
            send(ser, "C2OFF", delay=0.02)

            print(f"  Cycle {cycle_count} done. Ready for next.\n")

    except KeyboardInterrupt:
        print("\n[STOP]")
    finally:
        send(ser, "C1OFF", delay=0.02)
        send(ser, "C2OFF", delay=0.02)
        print(f"\nConveyors stopped. {cycle_count} cycle(s) completed.")
        ser.close()


if __name__ == "__main__":
    main()
