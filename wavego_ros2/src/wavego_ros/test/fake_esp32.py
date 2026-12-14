"""Fake WAVEGO ESP32 for tests without the robot.

Creates a virtual serial port, prints its path, logs every JSON line received and sends the
periodic battery feedback {"T":1001,...,"v":8.12} like the firmware does.

    python3 fake_esp32.py /tmp/esp32.log &      # prints e.g. /dev/pts/3
    ros2 run wavego_ros wavego_driver --ros-args -p port:=/dev/pts/3
"""
import os
import pty
import select
import sys
import time

log_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/esp32.log"
master, slave = pty.openpty()
os.system(f"stty -F {os.ttyname(slave)} raw -echo")
print(os.ttyname(slave), flush=True)

buf, last_fb = b"", 0.0
with open(log_path, "w") as log:
    while True:
        r, _, _ = select.select([master], [], [], 0.1)
        if r:
            buf += os.read(master, 1024)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                log.write(line.decode() + "\n")
                log.flush()
                if b'"T":106' in line:  # joint positions: 511 +- noise, joint 8 (front-right WAVE) "weak"
                    import random
                    fb = [511 + random.randint(-2, 2) for _ in range(12)]
                    fb[8] += random.randint(-25, 25)
                    os.write(master, ('{"T":-106,"fb":%s}\r\n' % fb).replace(" ", "").encode())
        if time.monotonic() - last_fb > 1.0:
            os.write(master, b'{"T":1001,"L":0,"R":0,"r":0,"p":0,"v":8.12,"pan":0,"tilt":0}\r\n')
            last_fb = time.monotonic()
