#!/usr/bin/env python3
"""GPS check dashboard for a GY-GPS6MV2 on a W55RP20-EVB-Pico.

The Pico forwards the GPS's 9600-baud NMEA stream over its USB serial port.
This process reads that stream and serves a local dashboard:

    python3 web.py --open
    # -> http://127.0.0.1:8120/

Only dependency: pyserial (python3 -m pip install pyserial).
"""

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from gps_state import GpsState, nmea_checksum

BASE_DIR = Path(__file__).resolve().parent
SITE_DIR = BASE_DIR / "site"
SKIP_PORT_MARKERS = ("Bluetooth", "debug-console")

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # demo mode still works without pyserial
    serial = None
    list_ports = None


# --------------------------------------------------------------------------
# Serial port discovery
# --------------------------------------------------------------------------

def find_port(preferred=None):
    """Return (device, description) for the most likely Pico serial port."""
    if preferred:
        return preferred, preferred
    if list_ports is None:
        return None, None

    candidates = []
    for info in list_ports.comports():
        device = info.device
        if not device.startswith("/dev/cu."):
            continue
        if any(marker.lower() in device.lower() for marker in SKIP_PORT_MARKERS):
            continue
        description = (info.description or "").strip() or "USB serial device"
        candidates.append((device, description, info.vid))

    if not candidates:
        return None, None

    def score(item):
        device, description, vid = item
        # Raspberry Pi / MicroPython USB CDC gets top priority.
        return (
            0 if vid == 0x2E8A else 1,
            0 if "usbmodem" in device else 1,
            0 if "pico" in description.lower() or "micropython" in description.lower() else 1,
            device,
        )

    device, description, _ = min(candidates, key=score)
    return device, description


def port_holder(port):
    """Best-effort answer to 'which app is holding the serial port?'."""
    if sys.platform != "darwin" or not port:
        return None
    try:
        result = subprocess.run(
            ["/usr/sbin/lsof", "-t", port],
            capture_output=True, text=True, timeout=2,
        )
        pids = [pid for pid in result.stdout.split() if pid.isdigit()]
        for pid in pids[:2]:
            proc = subprocess.run(
                ["/bin/ps", "-p", pid, "-o", "comm="],
                capture_output=True, text=True, timeout=2,
            )
            name = os.path.basename(proc.stdout.strip())
            if name:
                return name
    except (OSError, subprocess.SubprocessError):
        pass
    return None


def reader_loop(state, stop, preferred_port, baud):
    ser = None
    last_report = None
    while not stop.is_set():
        if ser is None:
            port, label = find_port(preferred_port)
            if not port:
                message = "No USB serial port found. Plug in the Pico."
                state.set_connection(None, False, message)
                if message != last_report:
                    print("[gps] " + message)
                    last_report = message
                stop.wait(1.5)
                continue

            try:
                ser = serial.Serial(port, baud, timeout=0.5)
                ser.reset_input_buffer()
                state.set_connection(port, True, port_label=label)
                print("[gps] reading %s (%s) at %d baud" % (port, label, baud))
                last_report = None
            except (serial.SerialException, OSError) as exc:
                ser = None
                holder = port_holder(port)
                if holder:
                    message = ("Serial port is busy — %s has it open. "
                               "Close its GPS tab and this page will reconnect."
                               % holder)
                else:
                    message = "Cannot open %s: %s" % (port, exc)
                state.set_connection(port, False, message, holder=holder,
                                     port_label=label)
                if message != last_report:
                    print("[gps] " + message)
                    last_report = message
                stop.wait(2.0)
                continue

        try:
            raw = ser.readline()
            if not raw:
                # On macOS the /dev node disappears immediately on unplug.
                if not os.path.exists(ser.port):
                    raise serial.SerialException("port disappeared")
                continue
            line = raw.decode("ascii", "replace").strip()
            if not line:
                continue
            if line.startswith("$"):
                state.sentence(line)
            else:
                state.serial_text(line)
        except (serial.SerialException, OSError) as exc:
            port = ser.port
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            message = "Disconnected from %s: %s" % (port, exc)
            state.set_connection(port, False, message)
            if message != last_report:
                print("[gps] " + message)
                last_report = message
            stop.wait(1.5)

    if ser is not None:
        try:
            ser.close()
        except Exception:
            pass


# --------------------------------------------------------------------------
# Demo source (useful for checking the page without hardware)
# --------------------------------------------------------------------------

def nmea(body):
    return "$%s*%s" % (body, nmea_checksum(body))


def nmea_coord(value, latitude):
    hemisphere = ("S" if value < 0 else "N") if latitude else ("W" if value < 0 else "E")
    value = abs(value)
    degrees = int(value)
    minutes = (value - degrees) * 60.0
    width = 2 if latitude else 3
    return ("%0*d%07.4f" % (width, degrees, minutes), hemisphere)


def demo_loop(state, stop):
    lat0, lon0 = 10.756331, 20.501765  # Bangkok; clearly marked DEMO in the UI
    state.set_connection("demo", True, port_label="Demo receiver (no hardware)")
    state.set_demo(True)
    cycle = 0
    while not stop.is_set():
        now = time.gmtime()
        utc = time.strftime("%H%M%S", now) + ".00"
        date = time.strftime("%d%m%y", now)
        lat = lat0 + 0.00035 * math.sin(cycle / 20.0)
        lon = lon0 + 0.00035 * math.cos(cycle / 20.0)
        lat_s, lat_h = nmea_coord(lat, True)
        lon_s, lon_h = nmea_coord(lon, False)
        fixed = cycle >= 5

        if fixed:
            sats_used = 8
            gga = nmea("GPGGA,%s,%s,%s,%s,%s,1,08,0.9,12.4,M,0.0,M,," %
                       (utc, lat_s, lat_h, lon_s, lon_h))
            rmc = nmea("GPRMC,%s,A,%s,%s,%s,%s,0.8,235.0,%s,,,A" %
                       (utc, lat_s, lat_h, lon_s, lon_h, date))
            gsa = nmea("GPGSA,A,3,01,03,07,08,10,15,18,23,,,,,1.2,0.9,1.1")
            sats = "01,42,061,45,03,15,118,33,07,68,312,48,08,33,205,38"
            sats2 = "10,24,078,28,15,55,190,41,18,12,337,22,23,48,255,36"
        else:
            sats_used = 0
            gga = nmea("GPGGA,%s,,,,,0,00,,,M,,M,," % (utc,))
            rmc = nmea("GPRMC,%s,V,,,,,,,%s,,,N" % (utc, date))
            gsa = nmea("GPGSA,A,1,,,,,,,,,,,,,,,")
            sats = "01,12,061,,03,8,118,,07,22,312,,08,15,205,"
            sats2 = "10,9,078,,15,18,190,,18,,,,,23,5,255,"

        lines = [
            gga,
            gsa,
            nmea("GPGSV,2,1,08," + sats),
            nmea("GPGSV,2,2,08," + sats2),
            rmc,
            nmea("GPVTG,235.0,T,,M,0.8,N,1.5,K,A"),
        ]
        for line in lines:
            if stop.is_set():
                return
            state.sentence(line)
        cycle += 1
        stop.wait(1.0)


# --------------------------------------------------------------------------
# Web server
# --------------------------------------------------------------------------

class Handler(SimpleHTTPRequestHandler):
    state = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(SITE_DIR), **kwargs)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/api/gps":
            self._json(self.state.snapshot())
            return
        if path == "/api/log":
            body = self.state.raw_log().encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Disposition", 'attachment; filename="gps-log.nmea"')
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/api/health":
            self._json({"ok": True, "time": time.time()})
            return
        if path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
            return
        super().do_GET()

    def _json(self, payload):
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def end_headers(self):
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        super().end_headers()

    def log_message(self, fmt, *args):
        # Keep the terminal readable: only report server-side errors.
        if args and str(args[1]).startswith(("4", "5")):
            super().log_message(fmt, *args)


def parse_args():
    parser = argparse.ArgumentParser(description="Live GPS check dashboard.")
    parser.add_argument("--port", help="serial port (default: auto-detect the Pico)")
    parser.add_argument("--baud", type=int, default=9600,
                        help="GPS baud rate, default 9600 (USB CDC ignores this)")
    parser.add_argument("--host", default="127.0.0.1",
                        help="bind address, default 127.0.0.1 (0.0.0.0 for LAN)")
    parser.add_argument("--listen", type=int, default=8120,
                        help="HTTP port, default 8120")
    parser.add_argument("--open", action="store_true",
                        help="open the dashboard in the default browser")
    parser.add_argument("--demo", action="store_true",
                        help="serve simulated GPS data (no hardware needed)")
    return parser.parse_args()


def main():
    args = parse_args()
    if not args.demo and serial is None:
        sys.exit("pyserial is missing. Install it with:\n"
                 "  python3 -m pip install pyserial\n"
                 "Or preview the page with --demo.")

    state = GpsState()
    state.baud = args.baud
    stop = threading.Event()

    if args.demo:
        print("[gps] DEMO mode: no serial port is used")
        threading.Thread(target=demo_loop, args=(state, stop), daemon=True).start()
    else:
        print("[gps] serial: %s @ %d baud" % (args.port or "auto-detect", args.baud))
        threading.Thread(target=reader_loop,
                         args=(state, stop, args.port, args.baud),
                         daemon=True).start()

    Handler.state = state
    try:
        server = ThreadingHTTPServer((args.host, args.listen), Handler)
    except OSError as exc:
        sys.exit("Cannot listen on %s:%d: %s" % (args.host, args.listen, exc))

    url = "http://%s:%d/" % (args.host, args.listen)
    if args.host == "0.0.0.0":
        url = "http://127.0.0.1:%d/" % args.listen
    print("[gps] dashboard: %s" % url)
    print("[gps] Ctrl-C to stop")
    if args.open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[gps] bye")
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
