import glob
import sys
import time

import serial

OUT = "/tmp/e200_boot.log"
DEADLINE = time.time() + 150  # 2.5 min window
s = None
last_port = None

with open(OUT, "wb", buffering=0) as f:
    while time.time() < DEADLINE:
        if s is None:
            ports = sorted(glob.glob("/dev/cu.usbserial*"))
            if ports:
                try:
                    s = serial.Serial()
                    s.port = ports[0]
                    s.baudrate = 115200
                    s.timeout = 0.1
                    s.dsrdtr = False
                    s.rtscts = False
                    s.open()
                    s.dtr = False
                    s.rts = False
                    last_port = ports[0]
                    f.write(("\n=== opened %s ===\n" % ports[0]).encode())
                except Exception as exc:
                    f.write(("open failed: %s\n" % exc).encode())
                    s = None
        if s is not None:
            try:
                # Any key interrupts U-Boot autoboot; Ctrl+C is also harmless there.
                s.write(b"\x03")
                data = s.read(16384)
                if data:
                    f.write(data)
            except Exception as exc:
                f.write(("\n=== serial lost: %s ===\n" % exc).encode())
                try:
                    s.close()
                except Exception:
                    pass
                s = None
        time.sleep(0.15)

if s is not None:
    try:
        s.close()
    except Exception:
        pass
print("capture done: %s" % OUT)
