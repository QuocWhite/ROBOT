import serial, sys, time, re
from datetime import datetime

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
baud = 115200

ser = serial.Serial(port, baud, timeout=1)
time.sleep(2)

STATES = {
    "IDLE":0,"HOMING":1,"CONV1":2,"PICK":3,"VAC_ON":4,"LIFT":5,"PLACE":6,
    "VAC_OFF":7,"LIFT_PL":8,"CONV2":9,"H_J1":10,"BO_J1":11,"H_J23":12,"BO_J23":13,
    "DONE":14,"EJECT":15,"WAIT_PAL":16,"EMERGENCY":17,"MANUAL":18
}

prev_state = -1
cycle = 0
logfile = "log.txt"

with open(logfile, "w") as f:
    f.write(f"=== Logger started at {datetime.now()} ===\n")
    while True:
        try:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if not line:
                continue
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            out = f"[{ts}] {line}"
            print(out)
            f.write(out + "\n")

            s = re.search(r"STATE=(\w+)", line)
            if s:
                st = s.group(1)
                stn = STATES.get(st, -1)
                if stn < prev_state and st == "WAIT_PAL":
                    cycle += 1
                    print(f"  >>> CYCLE {cycle} COMPLETE <<<")
                    f.write(f"  >>> CYCLE {cycle} COMPLETE <<<\n")
                prev_state = stn

            f.flush()
        except KeyboardInterrupt:
            print(f"\nSaved to {logfile}")
            break
        except serial.SerialException as e:
            print(f"Serial error: {e}")
            break
