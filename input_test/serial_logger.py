import serial, sys, time, os
from datetime import datetime

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
baud = 115200
logfile = sys.argv[2] if len(sys.argv) > 2 else "log.txt"
quiet = "--quiet" in sys.argv  # không in ra màn hình

ser = serial.Serial(port, baud, timeout=1)
time.sleep(2)

print(f"Logging {port} at {baud} -> {logfile}")
print("Ctrl+C to stop")

with open(logfile, "w") as f:
    while True:
        try:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if not line:
                continue
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            out = f"[{ts}] {line}"
            if not quiet:
                print(out)
            f.write(out + "\n")
            f.flush()
        except KeyboardInterrupt:
            print(f"\nSaved to {os.path.abspath(logfile)}")
            break
        except serial.SerialException as e:
            print(f"Serial error: {e}")
            break
