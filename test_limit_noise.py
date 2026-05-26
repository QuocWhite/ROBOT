#!/usr/bin/env python3
"""
Limit switch noise analysis tool.

Measures noise on CTHT1-3 (limit switch inputs) by polling TEST_LIMIT
from the Arduino as fast as possible for 20 seconds.

Phases:
  0-10s:  Arduino-only power (no 220V system power)
          Press each of the 3 limit switches one at a time
  10-20s: Full 220V system power (motors running)
          Press each of the 3 limit switches one at a time

Usage:
  python3 test_limit_noise.py [port]
"""

import sys
import time
import csv
import re
import serial
import serial.tools.list_ports
from collections import defaultdict

DURATION_PHASE1 = 10
DURATION_PHASE2 = 10
POLL_INTERVAL = 0.01  # 10ms

CTHT_RE = re.compile(r"CTHT(\d) raw=(\d) deb=(\d)")


def find_port():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        desc = p.description.lower()
        if "arduino" in desc or "mega" in desc:
            return p.device
    if len(ports) == 1:
        return ports[0].device
    return None


def drain(ser, duration=2):
    """Drain serial buffer for `duration` seconds."""
    deadline = time.time() + duration
    while time.time() < deadline:
        ser.readline()


def parse_line(line):
    """Parse a CTHT line, return (joint_index, raw, deb) or None."""
    m = CTHT_RE.match(line)
    if m:
        return int(m.group(1)) - 1, int(m.group(2)), int(m.group(3))
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if not port:
        print("Usage: python3 test_limit_noise.py <port>")
        print("Available ports:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device} - {p.description}")
        sys.exit(1)

    print(f"Connecting to {port} ...")
    ser = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.1)
    time.sleep(2)
    ser.reset_input_buffer()
    drain(ser, 2)
    ser.reset_input_buffer()

    rows = []
    t_start = time.time()
    last_print = 0
    phase_msg_shown = {1: False, 2: False}
    poll_count = 0

    t_phase1_end = t_start + DURATION_PHASE1
    t_phase2_end = t_start + DURATION_PHASE1 + DURATION_PHASE2

    while time.time() < t_phase2_end:
        now = time.time()
        elapsed = now - t_start
        phase = 1 if now < t_phase1_end else 2

        if not phase_msg_shown[phase]:
            label = "Arduino power only (no 220V)" if phase == 1 else "Full 220V system power"
            print(f"\n--- Phase {phase}: {label} ---")
            print("Press each limit switch ONE AT A TIME in order J1→J2→J3")
            phase_msg_shown[phase] = True

        if int(elapsed) > last_print + 2:
            remaining = max(0, (t_phase1_end if phase == 1 else t_phase2_end) - now)
            rate = len(rows) / elapsed if elapsed > 0 else 0
            print(f"  [{elapsed:5.1f}s] Phase {phase} — {remaining:.0f}s left  "
                  f"({len(rows)} samples, {rate:.0f} Hz)")
            last_print = int(elapsed)

        # Send TEST_LIMIT — response is 3 lines: CTHT1, CTHT2, CTHT3
        # (STATUS lines may interleave; we ignore non-CTHT lines)
        ser.write(b"TEST_LIMIT\n")

        ctht_vals = {}
        read_deadline = time.time() + 0.15  # max 150ms to collect 3 lines
        while time.time() < read_deadline and len(ctht_vals) < 3:
            try:
                raw_line = ser.readline().decode(errors="replace").strip()
            except:
                break
            if not raw_line:
                continue
            parsed = parse_line(raw_line)
            if parsed is not None:
                j, r, d = parsed
                ctht_vals[j] = (r, d)

        if len(ctht_vals) == 3:
            ts_ms = elapsed * 1000
            row = [ts_ms, phase]
            for j in range(3):
                r, d = ctht_vals.get(j, (-1, -1))
                row.extend([r, d])
            rows.append(tuple(row))

        # Drain any leftover line from this cycle so next poll starts clean
        ser.reset_input_buffer()
        poll_count += 1

    ser.close()
    print(f"\nDone. Collected {len(rows)} samples ({len(rows)/(DURATION_PHASE1+DURATION_PHASE2):.0f} Hz)\n")

    # === ANALYSIS ===
    if not rows:
        print("No data collected!")
        return

    phase_data = {1: [], 2: []}
    for r in rows:
        phase_data[r[1]].append(r)

    # Phase-level noise stats
    print("=" * 65)
    print("NOISE ANALYSIS — raw=0 counts (LOW = triggered)")
    print("=" * 65)
    for p in [1, 2]:
        data = phase_data[p]
        label = f"Phase {p}: {'Arduino-only' if p == 1 else 'Full 220V'}"
        print(f"\n{label} ({len(data)} samples):")
        for j in range(3):
            col_raw = 2 + j * 2  # j1_raw=2, j1_deb=3, j2_raw=4, ...
            col_deb = 3 + j * 2
            raw_vals = [r[col_raw] for r in data]
            deb_vals = [r[col_deb] for r in data]
            rz = sum(1 for v in raw_vals if v == 0)
            dz = sum(1 for v in deb_vals if v == 0)
            total = len(raw_vals)
            if rz:
                print(f"  J{j+1}: raw=0 {rz}/{total} ({rz/total*100:.1f}%)"
                      f"  deb=0 {dz}/{total}")
            else:
                print(f"  J{j+1}: raw=0 {rz}/{total} (clean)  deb=0 {dz}/{total}")

    # Detect sustained switch presses (debounced LOW sequences)
    print("\n" + "=" * 65)
    print("SWITCH PRESS DETECTION")
    print("=" * 65)
    for p in [1, 2]:
        data = phase_data[p]
        if not data:
            continue
        label = f"Phase {p}"
        found = False
        for j in range(3):
            col_deb = 3 + j * 2
            deb_vals = [(r[0], r[col_deb]) for r in data]  # (ts_ms, deb_value)
            # Find sustained LOW runs
            in_press = False
            press_start = 0
            press_count = 0
            for ts, v in deb_vals:
                if v == 0 and not in_press:
                    in_press = True
                    press_start = ts
                elif v == 1 and in_press:
                    in_press = False
                    dur = ts - press_start
                    if dur >= 50:  # ignore brief debounced glitches
                        press_count += 1
                        if not found:
                            print(f"\n{label}:")
                            found = True
                        print(f"  J{j+1} press #{press_count} at {press_start:.0f}ms, duration {dur:.0f}ms")
            if in_press:
                # Press still active at end of data
                dur = data[-1][0] - press_start
                if dur >= 50:
                    if not found:
                        print(f"\n{label}:")
                        found = True
                    press_count += 1
                    print(f"  J{j+1} press #{press_count} at {press_start:.0f}ms, duration {dur:.0f}ms (ongoing)")
        if not found:
            print(f"\n{label}: No sustained presses detected")

    # === SAVE CSV ===
    csv_path = "limit_noise_data.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_ms", "phase",
                     "j1_raw", "j1_deb",
                     "j2_raw", "j2_deb",
                     "j3_raw", "j3_deb"])
        for r in sorted(rows):
            w.writerow(r)

    print(f"\n{'=' * 65}")
    print(f"Raw data saved to {csv_path}")
    print("=" * 65)


if __name__ == "__main__":
    main()
