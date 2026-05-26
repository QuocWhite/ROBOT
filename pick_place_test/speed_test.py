#!/usr/bin/env python3
"""
Speed Test for Pick-and-Place — test different step speeds on pick/place joints.

Usage:
    # Default: test speeds 250, 500, 750, 1000 on all joints with stored positions
    python speed_test.py

    # Custom speeds and positions
    python speed_test.py --speeds 300 500 800 \
        --pick-j1 935 --pick-j2 442 --pick-j3 720 \
        --place-j1 0 --place-j2 84 --place-j3 782

    # Test a single speed
    python speed_test.py --speeds 290 --cycles 3

    # Specify port
    python speed_test.py --port /dev/ttyACM0 --speeds 400 600

    # Init mode: home → pick → place → home, no vacuum, per-joint timing
    python speed_test.py --init --speeds 300 500 800
"""

import serial
import serial.tools.list_ports
import sys
import time
import argparse

BAUD = 115200
POLL_INTERVAL_S = 0.1
MOVE_TIMEOUT_S = 60
HOME_TIMEOUT_S = 60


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


def check_emg(ser, s=None):
    if s is None:
        s = read_status(ser)
    return s.get("EMG", "0") == "1"


def wait_mov_done(ser, timeout_s=MOVE_TIMEOUT_S):
    start = time.time()
    while time.time() - start < timeout_s:
        s = read_status(ser)
        if check_emg(ser, s):
            print("\n  [EMG] Emergency active during move!")
            return None
        if int(s.get("MOV", "0")) == 0:
            return s
        time.sleep(POLL_INTERVAL_S)
    return None


def wait_home_done(ser, timeout_s=HOME_TIMEOUT_S):
    start = time.time()
    while time.time() - start < timeout_s:
        s = read_status(ser)
        if check_emg(ser, s):
            print("\n  [EMG] Emergency active during homing!")
            return None
        h = all(s.get(f"J{i+1}H", "0") == "1" for i in range(3))
        mov = int(s.get("MOV", "0"))
        if h and mov == 0:
            return s
        time.sleep(POLL_INTERVAL_S)
    return None


def set_speed(ser, j1, j2, j3):
    send(ser, f"SPEEDJ1 {j1}", delay=0.02)
    send(ser, f"SPEEDJ2 {j2}", delay=0.02)
    send(ser, f"SPEEDJ3 {j3}", delay=0.02)
    time.sleep(0.05)


def move_joint(ser, joint, target):
    send(ser, f"MOVEJ{joint} {target}", delay=0.02)
    s = wait_mov_done(ser)
    if s is None:
        return None
    return int(s.get(f"J{joint}P", "0"))


def run_pick_place(ser, pick, place):
    for i in range(3):
        pos = move_joint(ser, i + 1, pick[i])
        if pos is None:
            return False, f"J{i+1} to PICK timed out"
        if abs(pos - pick[i]) > 50:
            return False, f"J{i+1} PICK err: target={pick[i]} got={pos}"

    send(ser, "VON", delay=0.5)

    for i in range(3):
        pos = move_joint(ser, i + 1, place[i])
        if pos is None:
            return False, f"J{i+1} to PLACE timed out"
        if abs(pos - place[i]) > 50:
            return False, f"J{i+1} PLACE err: target={place[i]} got={pos}"

    send(ser, "VOFF", delay=0.5)

    send(ser, "HOME", delay=0.05)
    s = wait_home_done(ser)
    if s is None:
        return False, "Home timed out"

    send(ser, "C1OFF", delay=0.02)
    send(ser, "C2OFF", delay=0.02)
    return True, "OK"


def ensure_manual_and_home(ser):
    """Ensure manual mode and homed state. Returns True on success."""
    if check_emg(ser):
        print("  [EMG] Emergency active! Sending RESET...")
        send(ser, "RESET", delay=0.3)
        time.sleep(0.2)
        if check_emg(ser):
            print("  [ERROR] EMG still active. Check EMG wiring (D26).")
            return False

    print("Switching to Manual mode...")
    send(ser, "MODE", delay=0.3)

    status = read_status(ser)
    mode = status.get("MODE", "")
    if mode == "AUTO":
        send(ser, "MODE", delay=0.3)
        status = read_status(ser)
    print(f"  Mode: {'MANUAL' if status.get('MODE') != 'AUTO' else 'AUTO'}")
    if status.get("MODE") == "AUTO":
        print("  [ERROR] Could not switch to Manual mode")
        return False

    if not all(status.get(f"J{i+1}H", "0") == "1" for i in range(3)):
        print("  Homing...")
        send(ser, "HOME", delay=0.05)
        s = wait_home_done(ser)
        if s is None:
            print("  [ERROR] Homing timed out")
            return False
        print("  Homed ✓")
    else:
        print("  Already homed ✓")
    return True


def run_init_test(ser, pick, place):
    """Home → pick (J1, J2, J3) → place (J1, J2, J3) → home, measuring per-joint time."""
    timings = {}

    # Home first (make sure we start from home)
    send(ser, "HOME", delay=0.05)
    s = wait_home_done(ser)
    if s is None:
        return False, "Initial home timed out", {}
    timings["home_start"] = 0

    # Move to PICK: J1, then J2, then J3
    t0 = time.time()
    for i in range(3):
        pos = move_joint(ser, i + 1, pick[i])
        if pos is None:
            return False, f"J{i+1} to PICK timed out", timings
        if abs(pos - pick[i]) > 50:
            return False, f"J{i+1} PICK err: target={pick[i]} got={pos}", timings
        timings[f"pick_J{i+1}"] = time.time() - t0
    t_pick = time.time() - t0

    # Move to PLACE: J1, then J2, then J3
    t0 = time.time()
    for i in range(3):
        pos = move_joint(ser, i + 1, place[i])
        if pos is None:
            return False, f"J{i+1} to PLACE timed out", timings
        if abs(pos - place[i]) > 50:
            return False, f"J{i+1} PLACE err: target={place[i]} got={pos}", timings
        timings[f"place_J{i+1}"] = time.time() - t0
    t_place = time.time() - t0

    # Return home
    t0 = time.time()
    send(ser, "HOME", delay=0.05)
    s = wait_home_done(ser)
    if s is None:
        return False, "Final home timed out", timings
    t_home = time.time() - t0
    timings["home_return"] = t_home

    send(ser, "C1OFF", delay=0.02)
    send(ser, "C2OFF", delay=0.02)

    timings["total"] = t_pick + t_place + t_home
    return True, "OK", timings


def main():
    parser = argparse.ArgumentParser(
        description="Speed Test for Pick-and-Place",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument("--port", help="Serial port (auto-detect if omitted)")
    parser.add_argument("--speeds", type=int, nargs="+", default=[250, 500, 750, 1000],
                        help="Step speeds (us/step) to test, e.g. --speeds 300 500 800")
    parser.add_argument("--pick-j1", type=int, help="Pick J1 position")
    parser.add_argument("--pick-j2", type=int, help="Pick J2 position")
    parser.add_argument("--pick-j3", type=int, help="Pick J3 position")
    parser.add_argument("--place-j1", type=int, help="Place J1 position")
    parser.add_argument("--place-j2", type=int, help="Place J2 position")
    parser.add_argument("--place-j3", type=int, help="Place J3 position")
    parser.add_argument("--cycles", type=int, default=1,
                        help="Cycles per speed (default: 1)")
    parser.add_argument("--init", action="store_true",
                        help="Init mode: home → pick → place → home (no vacuum, per-joint timing)")
    args = parser.parse_args()

    port = args.port or find_port()
    if not port:
        print("[ERROR] No serial port found")
        sys.exit(1)

    print(f"Connecting to {port}...")
    ser = connect(port)
    print("  Connected ✓")

    if not ensure_manual_and_home(ser):
        ser.close()
        sys.exit(1)
    print("  Manual mode + homed ✓")

    # Get stored positions
    resp = send(ser, "GETPOS", delay=0.3)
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

    # Override from CLI
    if args.pick_j1 is not None: pick[0] = args.pick_j1
    if args.pick_j2 is not None: pick[1] = args.pick_j2
    if args.pick_j3 is not None: pick[2] = args.pick_j3
    if args.place_j1 is not None: place[0] = args.place_j1
    if args.place_j2 is not None: place[1] = args.place_j2
    if args.place_j3 is not None: place[2] = args.place_j3

    print(f"\n  Pick:  J1={pick[0]}  J2={pick[1]}  J3={pick[2]}")
    print(f"  Place: J1={place[0]}  J2={place[1]}  J3={place[2]}")
    print(f"  Speeds to test: {args.speeds}")
    if args.init:
        print(f"  Mode: INIT (home → pick → place → home, per-joint timing)")
    else:
        print(f"  Cycles per speed: {args.cycles}")
    print()

    # Validate limits
    limits = [(-10000, 10000), (-500, 2000), (-4000, 4000)]
    for i, (lo, hi) in enumerate(limits):
        for name, pos in [("Pick", pick), ("Place", place)]:
            if not (lo <= pos[i] <= hi):
                print(f"  [WARN] {name} J{i+1}={pos[i]} outside limit [{lo},{hi}]")

    if args.init:
        # ── INIT MODE ──
        print(f"{'='*70}")
        print(f"  {'Speed':>8}  {'':>8}  {'── Pick ──':>20}  {'── Place ──':>20}  {'Home':>6}  {'Total':>7}")
        print(f"  {'(us/step)':>8}  {'Status':>8}  {'J1':>6} {'J2':>6} {'J3':>6}  {'J1':>6} {'J2':>6} {'J3':>6}  {'(s)':>6}  {'(s)':>7}")
        print(f"  {'-'*70}")

        for speed in args.speeds:
            speed = max(100, min(5000, speed))
            set_speed(ser, speed, speed, speed)

            ok, msg, timings = run_init_test(ser, pick, place)

            if ok:
                pj1 = timings.get("pick_J1", 0)
                pj2 = timings.get("pick_J2", 0) - timings.get("pick_J1", 0)
                pj3 = timings.get("pick_J3", 0) - timings.get("pick_J2", 0)
                plj1 = timings.get("place_J1", 0)
                plj2 = timings.get("place_J2", 0) - timings.get("place_J1", 0)
                plj3 = timings.get("place_J3", 0) - timings.get("place_J2", 0)
                hm = timings.get("home_return", 0)
                total = timings.get("total", 0)
                print(f"  {speed:>8}  {'OK':>8}  {pj1:>6.1f} {pj2:>6.1f} {pj3:>6.1f}  {plj1:>6.1f} {plj2:>6.1f} {plj3:>6.1f}  {hm:>6.1f}  {total:>7.1f}")
            else:
                print(f"  {speed:>8}  {'FAIL':>8}  {msg}")

        print(f"  {'-'*70}")
        print()
    else:
        # ── FULL CYCLE MODE ──
        results = []
        for speed in args.speeds:
            speed = max(100, min(5000, speed))
            print(f"{'='*55}")
            print(f"  SPEED = {speed} us/step")
            print(f"{'='*55}")

            set_speed(ser, speed, speed, speed)

            for cycle in range(1, args.cycles + 1):
                print(f"    Cycle {cycle}/{args.cycles}...", end=" ")
                sys.stdout.flush()

                t0 = time.time()
                ok, msg = run_pick_place(ser, pick, place)
                elapsed = time.time() - t0

                if ok:
                    print(f"OK  ({elapsed:.1f}s)")
                else:
                    print(f"FAIL - {msg}")
                    if cycle < args.cycles:
                        print("    Re-homing before retry...")
                        send(ser, "HOME", delay=0.05)
                        wait_home_done(ser)
                    break

            results.append((speed, ok, elapsed if ok else None))
            print()

        print(f"\n{'='*55}")
        print(f"  RESULTS SUMMARY")
        print(f"{'='*55}")
        print(f"  {'Speed':>8}  {'Status':>8}  {'Time':>8}")
        print(f"  {'(us/step)':>8}  {'':>8}  {'(s)':>8}")
        print(f"  {'-'*28}")
        for speed, ok, elapsed in results:
            status = "OK" if ok else "FAIL"
            t = f"{elapsed:.1f}" if elapsed else "-"
            print(f"  {speed:>8}  {status:>8}  {t:>8}")
        print(f"  {'-'*28}")
        print()

    ser.close()


if __name__ == "__main__":
    main()
