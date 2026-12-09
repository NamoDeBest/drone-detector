#!/usr/bin/env python3
"""Check a GY-GPS6MV2 / NEO-6M GPS from the Mac over USB serial.

Use this after flashing gps/pico_main.py to the W55RP20-EVB-Pico (the Pico
echoes the GPS UART to its USB serial port), or with any USB-TTL adapter
wired directly to the GPS.

Examples:
    python3 host_check.py                          # auto-detect the port
    python3 host_check.py /dev/cu.usbmodem1101     # explicit port
    python3 host_check.py --seconds 120            # wait up to 2 min
    python3 host_check.py --list                   # show serial ports

Exit status: 0 if valid NMEA was received, 1 otherwise.
"""

import argparse
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing. Install it with: python3 -m pip install pyserial")

# RP2040 native USB (MicroPython/CircuitPython/Arduino) shows up as usbmodem;
# CH340/FTDI/CP210x USB-TTL adapters use usbserial/wchusbserial/SLAB names.
SKIP = ("Bluetooth", "debug-console")


def serial_ports():
    ports = []
    for info in list_ports.comports():
        dev = info.device
        if not dev.startswith("/dev/cu."):
            continue
        if any(s in dev for s in SKIP):
            continue
        ports.append(dev)
    return ports


def checksum_ok(line):
    if not line.startswith("$") or "*" not in line:
        return False
    body, tail = line[1:].rsplit("*", 1)
    try:
        want = int(tail[:2], 16)
    except ValueError:
        return False
    got = 0
    for ch in body:
        got ^= ord(ch)
    return got == want


def field(parts, index):
    return parts[index] if index < len(parts) else ""


def coord(value, hemisphere):
    if not value:
        return None
    try:
        number = float(value)
    except ValueError:
        return None
    degrees = int(number // 100)
    result = degrees + (number - degrees * 100) / 60.0
    return -result if hemisphere in ("S", "W") else result


class Fix:
    def __init__(self):
        self.fix = False
        self.lat = None
        self.lon = None
        self.sats = 0
        self.quality = 0
        self.alt = None
        self.time = ""
        self.rmc = False
        self.gga = False

    def feed(self, line):
        """Update state from a checksum-valid NMEA sentence."""
        parts = line.split(",")
        kind = line[3:6]

        if kind == "RMC" and len(parts) > 6:
            self.rmc = True
            self.time = field(parts, 1)
            if field(parts, 2) == "A":
                self.fix = True
                self.lat = coord(field(parts, 3), field(parts, 4))
                self.lon = coord(field(parts, 5), field(parts, 6))
            elif not self.gga:
                self.fix = False

        elif kind == "GGA" and len(parts) > 8:
            self.gga = True
            self.time = field(parts, 1)
            try:
                self.quality = int(field(parts, 6) or 0)
            except ValueError:
                self.quality = 0
            try:
                self.sats = int(field(parts, 7) or 0)
            except ValueError:
                self.sats = 0
            if self.quality > 0:
                self.fix = True
                self.lat = coord(field(parts, 2), field(parts, 3))
                self.lon = coord(field(parts, 4), field(parts, 5))
                self.alt = field(parts, 9)
            else:
                self.fix = False


def main():
    ap = argparse.ArgumentParser(description="Verify NMEA output from a GPS module.")
    ap.add_argument("port", nargs="?", help="serial port, e.g. /dev/cu.usbmodem1101")
    ap.add_argument("--baud", type=int, default=9600,
                    help="baud rate (default 9600; USB CDC ignores this)")
    ap.add_argument("--seconds", type=float, default=30,
                    help="how long to listen (default 30)")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    args = ap.parse_args()

    available = serial_ports()
    if args.list:
        print("\n".join(available) if available else "no serial ports found")
        return 0

    port = args.port
    if port is None:
        if not available:
            print("No serial port found. Is the Pico/USB-TTL plugged in?", file=sys.stderr)
            print("macOS ports look like /dev/cu.usbmodem* or /dev/cu.usbserial*",
                  file=sys.stderr)
            return 1
        port = available[0]
        if len(available) > 1:
            print("Multiple ports found, using %s (others: %s)"
                  % (port, ", ".join(p for p in available if p != port)))
    elif port not in available and not port.startswith("/dev/"):
        print("Port %s not found. Available: %s" % (port, ", ".join(available) or "none"),
              file=sys.stderr)
        return 1

    print("Listening on %s @ %d baud for %.0f s ..." % (port, args.baud, args.seconds))
    print("(Raw NMEA is printed; a fix needs a clear sky view.)\n")

    total = 0
    bad = 0
    talkers = set()
    fix = Fix()
    deadline = time.time() + args.seconds
    started = time.time()

    try:
        ser = serial.Serial(port, args.baud, timeout=0.5)
    except serial.SerialException as exc:
        print("Could not open %s: %s" % (port, exc), file=sys.stderr)
        print("Close any serial monitor using it and try again.", file=sys.stderr)
        return 1

    try:
        ser.reset_input_buffer()
        while time.time() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            if not line:
                continue

            if not line.startswith("$"):
                print(line)          # Pico status lines ("# ...") or boot text
                continue

            total += 1
            if not checksum_ok(line):
                bad += 1
                print("BAD  " + line)
                continue

            talkers.add(line[1:3])
            print(line)
            fix.feed(line)

            if fix.fix and fix.lat is not None and fix.lon is not None:
                print("     -> fix: lat %.6f, lon %.6f, sats %d"
                      % (fix.lat, fix.lon, fix.sats))

            if time.time() - started > 8 and total >= 10:
                # Plenty of evidence; stop early only once a fix is known.
                if fix.fix:
                    break
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()

    print("\n--- GPS check result ---")
    print("NMEA sentences: %d (checksums OK: %d, bad: %d)"
          % (total, total - bad, bad))
    if talkers:
        print("Talkers: %s" % ", ".join(sorted(talkers)))

    if total == 0:
        print("RESULT: no NMEA data. Check wiring/power/port/baud.")
        print("  GPS TX -> GP5, GPS GND -> GND, GPS VCC -> 3V3")
        return 1
    if bad == total:
        print("RESULT: data received but every checksum failed. Check baud rate/wiring.")
        return 1

    if fix.fix and fix.lat is not None and fix.lon is not None:
        print("RESULT: GPS is working AND has a position fix.")
        print("  lat=%.6f lon=%.6f sats=%d quality=%d alt=%s m utc=%s"
              % (fix.lat, fix.lon, fix.sats, fix.quality, fix.alt, fix.time))
    else:
        print("RESULT: GPS is alive (valid NMEA received) but has NO position fix.")
        print("  This is normal indoors or with a cold start. Put the antenna")
        print("  outside with a clear sky view and wait 1-5 minutes.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
