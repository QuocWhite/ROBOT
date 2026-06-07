import serial, sys, time
from datetime import datetime

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
baud = 115200

ser = serial.Serial(port, baud, timeout=1)
time.sleep(2)

with open("log.txt", "w") as f:
    while True:
        try:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                out = f"[{ts}] {line}"
                print(out)
                f.write(out + "\n")
                f.flush()
        except KeyboardInterrupt:
            print("\nSaved to log.txt")
            break
        except serial.SerialException as e:
            print(f"Serial error: {e}")
            break
