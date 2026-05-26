#!/usr/bin/env python3
"""
Pick-and-Place Test for Robot Arm

Tests the arm cycle: home → move to pick → pump ON → move to place → pump OFF → home

Usage:
    python pick_place_test.py                          # use stored positions
    python pick_place_test.py --setup                  # interactive: jog & save pick/place, then test
    python pick_place_test.py --port /dev/ttyACM0      # specify port
    python pick_place_test.py --pick-j1 1000 --pick-j2 200 --pick-j3 50  # override pick
    python pick_place_test.py --cycles 3               # run 3 cycles
"""

import serial
import serial.tools.list_ports
import sys
import time
import argparse
import threading

BAUD = 115200
VACUUM_ON_DELAY_MS = 500
VACUUM_OFF_DELAY_MS = 2000
HOME_TIMEOUT_S = 60
MOVE_TIMEOUT_S = 30
POLL_INTERVAL_S = 0.2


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
    resp = ser.read(ser.in_waiting).decode(errors="replace")
    if "STATE=" not in resp:
        print("[WARN] No STATUS response on first try, continuing...")
    return ser


def send_cmd(ser, cmd, wait_ms=100):
    ser.write((cmd + "\n").encode())
    time.sleep(wait_ms / 1000.0)
    return ser.read(ser.in_waiting).decode(errors="replace")


def read_status(ser):
    ser.write(b"STATUS\n")
    time.sleep(0.15)
    raw = ser.read(ser.in_waiting).decode(errors="replace")
    data = {}
    for line in raw.strip().split("\n"):
        if line.startswith("STATE="):
            for pair in line.split("|"):
                if "=" in pair:
                    k, v = pair.split("=", 1)
                    data[k.strip()] = v.strip()
    return data


def wait_for_condition(ser, check_fn, timeout_s, poll_s=POLL_INTERVAL_S):
    start = time.time()
    while time.time() - start < timeout_s:
        status = read_status(ser)
        result = check_fn(status)
        if result is not None:
            return result
        time.sleep(poll_s)
    return None


def wait_mov_done(ser, timeout_s=MOVE_TIMEOUT_S):
    return wait_for_condition(ser, lambda s: s if int(s.get("MOV", "0")) == 0 else None, timeout_s)


def wait_home_done(ser, timeout_s=HOME_TIMEOUT_S):
    def check(status):
        h = all(status.get(f"J{i+1}H", "0") == "1" for i in range(3))
        mov = int(status.get("MOV", "0"))
        return status if (h and mov == 0) else None
    return wait_for_condition(ser, check, timeout_s)


def get_positions(ser):
    resp = send_cmd(ser, "GETPOS", wait_ms=300)
    pick = [0, 0, 0]
    place = [0, 0, 0]
    for line in resp.strip().split("\n"):
        line = line.strip()
        if line.startswith("PICK="):
            vals = line[5:].split(",")
            if len(vals) == 3:
                pick = [int(v) for v in vals]
        elif line.startswith("PLACE0="):
            vals = line[7:].split(",")
            if len(vals) == 3:
                place = [int(v) for v in vals]
    return pick, place


def move_joints_seq(ser, targets):
    for i in range(3):
        cmd = f"MOVEJ{i+1} {targets[i]}"
        resp = send_cmd(ser, cmd, wait_ms=50)
        if "LIMIT_REJECT" in resp or "LIMIT_REJECT" in ser.read(ser.in_waiting).decode(errors="replace"):
            ser.reset_input_buffer()
            print(f"  [FAIL] J{i+1} target {targets[i]} rejected (out of limits)")
            return False
        result = wait_mov_done(ser)
        if result is None:
            print(f"  [FAIL] J{i+1} move timed out")
            return False
        jp = int(result.get(f"J{i+1}P", "0"))
        ok = abs(jp - targets[i]) < 50
        print(f"  J{i+1} → {targets[i]} (at {jp}) {'✓' if ok else '⚠ err=' + str(jp - targets[i])}")
        time.sleep(0.1)
    return True


def print_joint_status(ser):
    s = read_status(ser)
    j1 = s.get("J1P", "?")
    j2 = s.get("J2P", "?")
    j3 = s.get("J3P", "?")
    h1 = s.get("J1H", "0")
    h2 = s.get("J2H", "0")
    h3 = s.get("J3H", "0")
    mov = s.get("MOV", "0")
    return f"J1={j1}[{'H' if h1=='1' else ' '}]  J2={j2}[{'H' if h2=='1' else ' '}]  J3={j3}[{'H' if h3=='1' else ' '}]  MOV={mov}"


def interactive_save(ser, label):
    """Show live joint positions and wait for user to press Enter to save current pos."""
    print(f"\n--- SET {label} POSITION ---")
    print("Use physical jog switches (or HMI jog buttons) to move the arm.")
    input_thread_stop = threading.Event()

    def reporter():
        while not input_thread_stop.is_set():
            sys.stdout.write(f"\r  Live: {print_joint_status(ser)}  ")
            sys.stdout.flush()
            time.sleep(0.3)

    t = threading.Thread(target=reporter, daemon=True)
    t.start()
    try:
        input("  Press ENTER to save current position as {label}...\n".format(label=label))
    except KeyboardInterrupt:
        input_thread_stop.set()
        print()
        return None
    input_thread_stop.set()
    time.sleep(0.2)
    sys.stdout.write("\r" + " " * 60 + "\r")
    sys.stdout.flush()
    s = read_status(ser)
    pos = [int(s.get("J1P", "0")), int(s.get("J2P", "0")), int(s.get("J3P", "0"))]
    print(f"  Saved: J1={pos[0]}  J2={pos[1]}  J3={pos[2]}")
    return pos


def run_cycle(ser, pick, place, cycle_num, off_delay_ms):
    print(f"\n{'='*50}")
    print(f"CYCLE {cycle_num}")
    print(f"{'='*50}")

    print(f"\n[1/5] Move to PICK ({pick[0]}, {pick[1]}, {pick[2]})")
    if not move_joints_seq(ser, pick):
        return False

    print(f"\n[2/5] Pump ON")
    send_cmd(ser, "VON", wait_ms=50)
    time.sleep(VACUUM_ON_DELAY_MS / 1000.0)

    print(f"\n[3/5] Move to PLACE ({place[0]}, {place[1]}, {place[2]})")
    if not move_joints_seq(ser, place):
        return False

    print(f"\n[4/5] Pump OFF")
    send_cmd(ser, "VOFF", wait_ms=50)
    time.sleep(off_delay_ms / 1000.0)

    print(f"\n[5/5] Return HOME")
    send_cmd(ser, "HOME", wait_ms=50)
    result = wait_home_done(ser)
    if result is None:
        print("  [FAIL] Home timed out")
        return False
    homed = all(result.get(f"J{i+1}H", "0") == "1" for i in range(3))
    print(f"  Homed: {'✓' if homed else '✗'}")

    # stop conveyors that may have been started by state machine after homing
    send_cmd(ser, "C1OFF")
    send_cmd(ser, "C2OFF")

    print(f"\n✓ CYCLE {cycle_num} COMPLETE")
    return True


def ensure_mode_and_home(ser):
    """Ensure manual mode and homed state. Returns True on success."""
    print("Switching to Manual mode...")
    send_cmd(ser, "MODE", wait_ms=300)

    status = read_status(ser)
    mode = status.get("MODE", "")
    if mode == "AUTO":
        send_cmd(ser, "MODE", wait_ms=300)
        status = read_status(ser)
    print(f"  Mode: {'MANUAL' if status.get('MODE') != 'AUTO' else 'AUTO'}")

    print("Checking homing...")
    if not all(status.get(f"J{i+1}H", "0") == "1" for i in range(3)):
        print("  Homing all joints...")
        send_cmd(ser, "HOME", wait_ms=50)
        result = wait_home_done(ser)
        if result is None:
            print("[FAIL] Homing timed out.")
            return False
        print("  Homed ✓")
    else:
        print("  Already homed ✓")
    return True


def main():
    parser = argparse.ArgumentParser(description="Pick-and-Place Test for Robot Arm")
    parser.add_argument("--port", help="Serial port")
    parser.add_argument("--setup", action="store_true", help="Interactive setup: jog & save pick/place positions, then test")
    parser.add_argument("--pick-j1", type=int, help="Override pick J1")
    parser.add_argument("--pick-j2", type=int, help="Override pick J2")
    parser.add_argument("--pick-j3", type=int, help="Override pick J3")
    parser.add_argument("--place-j1", type=int, help="Override place J1")
    parser.add_argument("--place-j2", type=int, help="Override place J2")
    parser.add_argument("--place-j3", type=int, help="Override place J3")
    parser.add_argument("--cycles", type=int, default=1, help="Number of cycles (default: 1)")
    parser.add_argument("--off-delay", type=int, default=VACUUM_OFF_DELAY_MS, help="Pump off delay ms (default: 2000)")
    args = parser.parse_args()

    port = args.port or find_port()
    if not port:
        print("[ERROR] No serial port found. Use --port.")
        sys.exit(1)
    print(f"Connecting to {port}...")
    ser = connect(port)
    print("Connected.")

    if not ensure_mode_and_home(ser):
        ser.close()
        sys.exit(1)

    pick, place = get_positions(ser)
    print(f"  Stored pick:  J1={pick[0]}  J2={pick[1]}  J3={pick[2]}")
    print(f"  Stored place: J1={place[0]}  J2={place[1]}  J3={place[2]}")

    if args.setup:
        pick = interactive_save(ser, "PICK")
        if pick is None:
            ser.close()
            sys.exit(1)
        send_cmd(ser, "SETPICK")
        print("  Saved to firmware (SETPICK).")

        # Return home between pick and place setup
        print("  Returning home before place setup...")
        send_cmd(ser, "HOME", wait_ms=50)
        wait_home_done(ser)

        place = interactive_save(ser, "PLACE")
        if place is None:
            ser.close()
            sys.exit(1)
        send_cmd(ser, "SETPLACE0")
        print("  Saved to firmware (SETPLACE0).")

    # Apply command-line overrides
    if args.pick_j1 is not None: pick[0] = args.pick_j1
    if args.pick_j2 is not None: pick[1] = args.pick_j2
    if args.pick_j3 is not None: pick[2] = args.pick_j3
    if args.place_j1 is not None: place[0] = args.place_j1
    if args.place_j2 is not None: place[1] = args.place_j2
    if args.place_j3 is not None: place[2] = args.place_j3

    overrides = [args.pick_j1, args.pick_j2, args.pick_j3, args.place_j1, args.place_j2, args.place_j3]
    if any(v is not None for v in overrides) or args.setup:
        print(f"\n  Using:")
        print(f"    Pick:  J1={pick[0]}  J2={pick[1]}  J3={pick[2]}")
        print(f"    Place: J1={place[0]}  J2={place[1]}  J3={place[2]}")

    # Validate limits
    limits = [(-10000, 10000), (-500, 2000), (-4000, 4000)]
    for i, (lo, hi) in enumerate(limits):
        for name, pos in [("Pick", pick), ("Place", place)]:
            if not (lo <= pos[i] <= hi):
                print(f"  [WARN] {name} J{i+1}={pos[i]} outside limit [{lo},{hi}]")

    print(f"\nRunning {args.cycles} cycle(s)...")
    for c in range(1, args.cycles + 1):
        ok = run_cycle(ser, pick, place, c, args.off_delay)
        if not ok:
            print(f"\n[FAIL] Cycle {c} aborted.")
            ser.close()
            sys.exit(1)

    print(f"\n{'='*50}")
    print(f"ALL {args.cycles} CYCLE(S) PASSED ✓")
    print(f"{'='*50}")
    ser.close()


if __name__ == "__main__":
    main()
