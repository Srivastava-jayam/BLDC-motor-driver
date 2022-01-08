"""Send timed commands to the board and save the speed data.

python log.py COM5 step.csv "0:speed 1000" 0.2:run "6:speed 2000" 12:stop
"""
import sys
import time

import serial

port, path = sys.argv[1:3]
steps = []
for arg in sys.argv[3:]:
    at, cmd = arg.split(":", 1)
    steps.append((float(at), cmd))
steps.sort(key=lambda s: s[0])

with serial.Serial(port, 115200, timeout=0.05) as ser, open(path, "w") as out:
    out.write("ms,target,rpm,duty,ma,temp,fault\n")
    ser.reset_input_buffer()
    start = time.time()
    end = steps[-1][0] + 2 if steps else float("inf")
    buf = b""
    try:
        while time.time() - start < end:
            while steps and time.time() - start >= steps[0][0]:
                ser.write(steps.pop(0)[1].encode() + b"\n")
            buf += ser.read(ser.in_waiting or 1)
            *lines, buf = buf.split(b"\n")
            for line in lines:
                line = line.decode(errors="replace").strip()
                if line.count(",") == 6:
                    out.write(line + "\n")
                else:
                    print(line)
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"\nstop\n")
