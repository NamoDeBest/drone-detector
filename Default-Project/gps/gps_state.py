"""Thread-safe GPS state and NMEA parsing for the GPS check dashboard.

The parser is deliberately dependency-free (apart from the Python standard
library) so it can be unit-tested without a serial port or a GPS receiver.
"""

import math
import threading
import time
from collections import Counter, deque


NMEA_STALE_S = 5.0
TRAIL_MIN_INTERVAL_S = 2.0


def checksum_ok(line):
    """Return True when *hh matches the XOR checksum of the sentence body."""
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
    return parts[index].strip() if index < len(parts) else ""


def number(value, cast=float):
    try:
        result = cast(value)
    except (TypeError, ValueError):
        return None
    if isinstance(result, float) and not math.isfinite(result):
        return None
    return result


def coordinate(value, hemisphere, latitude):
    """Convert NMEA ddmm.mmmm / dddmm.mmmm to decimal degrees."""
    raw = number(value)
    if raw is None:
        return None
    limit = 90.0 if latitude else 180.0
    degrees = int(raw // 100)
    minutes = raw - degrees * 100
    if minutes >= 60 or degrees > limit:
        return None
    result = degrees + minutes / 60.0
    if hemisphere in ("S", "W"):
        result = -result
    return round(result, 7)


def format_utc(value):
    digits = value.split(".")[0]
    if len(digits) < 6 or not digits.isdigit():
        return None
    return "%s:%s:%s" % (digits[0:2], digits[2:4], digits[4:6])


def format_date(value):
    if len(value) != 6 or not value.isdigit():
        return None
    yy = int(value[4:6])
    century = 1900 if yy >= 80 else 2000
    return "%d-%s-%s" % (century + yy, value[2:4], value[0:2])


TALKERS = {
    "GP": "GPS",
    "GL": "GLONASS",
    "GA": "Galileo",
    "GB": "BeiDou",
    "BD": "BeiDou",
    "GN": "GNSS",
    "GQ": "QZSS",
}


class GpsState:
    """Latest GPS state plus a short trail, satellite list and NMEA log."""

    def __init__(self, log_size=400):
        self.lock = threading.Lock()
        self.log_size = log_size
        self.demo = False
        self.baud = 9600
        self._reset_all()

    # ------------------------------------------------------------------
    # Connection / lifetime
    # ------------------------------------------------------------------

    # Callers must hold self.lock.
    def _reset_all(self):
        self.connected = False
        self.port = None
        self.port_label = None
        self.error = "starting"
        self.holder = None
        self.last_serial = None        # monotonic, any bytes from the board
        self.last_rx = None            # monotonic, last NMEA sentence
        self.started = time.monotonic()
        self.log = deque(maxlen=self.log_size)
        self.boot_log = deque(maxlen=20)
        self.trail = deque(maxlen=600)
        self._rx_times = deque(maxlen=400)
        self._sats = {}
        self._gsv_seen = {}
        self._last_trail = None
        self.sentences = 0
        self.valid = 0
        self.bad = 0
        self.talkers = set()
        self.types = Counter()
        self._reset_fields()

    # Callers must hold self.lock.
    def _reset_fields(self):
        self.fix = False
        self.fix_type = 0
        self.quality = 0
        self.lat = None
        self.lon = None
        self.alt = None
        self.geoid = None
        self.sats_used = 0
        self.sats_view = 0
        self.hdop = None
        self.pdop = None
        self.vdop = None
        self.speed_kmh = None
        self.speed_knots = None
        self.course = None
        self.utc = None
        self.date = None
        self.used_sats = set()
        self._sats.clear()
        self._gsv_seen.clear()

    def set_connection(self, port, connected, error=None, holder=None,
                       port_label=None):
        with self.lock:
            demo, baud = self.demo, self.baud
            self._reset_all()
            self.connected = bool(connected)
            self.port = port
            self.port_label = port_label
            self.error = None if connected else error
            self.holder = None if connected else holder
            self.demo = demo
            self.baud = baud

    def set_demo(self, enabled=True):
        with self.lock:
            self.demo = bool(enabled)

    # ------------------------------------------------------------------
    # Feed
    # ------------------------------------------------------------------

    def serial_text(self, line):
        """Record a non-NMEA line from the board (boot text, status lines)."""
        line = "".join(ch for ch in line if ch == "\t" or 32 <= ord(ch) < 127)
        line = line.strip()
        if not line:
            return
        with self.lock:
            self.last_serial = time.monotonic()
            self.boot_log.append(line[:300])

    def sentence(self, line):
        """Feed one complete NMEA sentence."""
        now = time.monotonic()
        line = line.strip()
        if not line:
            return
        with self.lock:
            self.last_serial = now
            self.last_rx = now
            self._rx_times.append(now)
            self.sentences += 1
            self.log.append(line[:512])
            if not checksum_ok(line):
                self.bad += 1
                return
            self.valid += 1
            self.talkers.add(line[1:3])
            self.types[line[3:6]] += 1
            self._parse(line, now)

    def _parse(self, line, now):
        parts = line.split(",")
        kind = line[3:6]

        if kind == "GGA":
            # time, lat, N/S, lon, E/W, quality, sats, hdop, alt, M,
            # geoid, M, age, station
            self.utc = format_utc(field(parts, 1)) or self.utc
            quality = number(field(parts, 6), int) or 0
            self.quality = quality
            self.sats_used = number(field(parts, 7), int) or 0
            self.hdop = number(field(parts, 8))
            if quality > 0:
                lat = coordinate(field(parts, 2), field(parts, 3), True)
                lon = coordinate(field(parts, 4), field(parts, 5), False)
                if lat is not None and lon is not None:
                    self.lat, self.lon = lat, lon
                    self.fix = True
                    if self.fix_type not in (2, 3):
                        self.fix_type = 3 if number(field(parts, 9)) is not None else 2
                else:
                    self.fix = False
                self.alt = number(field(parts, 9))
                self.geoid = number(field(parts, 11))
            else:
                self.fix = False
                self.lat = self.lon = self.alt = self.geoid = None

        elif kind == "RMC":
            # time, status, lat, N/S, lon, E/W, knots, course, date,
            # magvar, magvar dir, mode
            self.utc = format_utc(field(parts, 1)) or self.utc
            status = field(parts, 2)
            if status == "A":
                lat = coordinate(field(parts, 3), field(parts, 4), True)
                lon = coordinate(field(parts, 5), field(parts, 6), False)
                if lat is not None and lon is not None:
                    self.lat, self.lon = lat, lon
                    self.fix = True
                    if self.fix_type not in (2, 3):
                        self.fix_type = 3 if self.alt is not None else 2
                    knots = number(field(parts, 7))
                    if knots is not None:
                        self.speed_knots = knots
                        self.speed_kmh = knots * 1.852
                    course = number(field(parts, 8))
                    if course is not None:
                        self.course = course
                else:
                    self.fix = False
            elif status == "V":
                self.fix = False
                self.lat = self.lon = None
                self.speed_kmh = self.speed_knots = self.course = None
            self.date = format_date(field(parts, 9)) or self.date

        elif kind == "VTG":
            # course, T, course M, speed knots, N, speed kmh, K, mode
            course = number(field(parts, 1))
            if course is not None:
                self.course = course
            knots = number(field(parts, 5))
            kmh = number(field(parts, 7))
            if knots is not None:
                self.speed_knots = knots
            if kmh is not None:
                self.speed_kmh = kmh

        elif kind == "GSA":
            # mode, fix type, 12 x PRN, pdop, hdop, vdop, system id
            fix_type = number(field(parts, 2), int) or 0
            self.fix_type = fix_type
            self.pdop = number(field(parts, 15))
            self.hdop = number(field(parts, 16)) or self.hdop
            self.vdop = number(field(parts, 17))
            used = set()
            for index in range(3, 15):
                prn = number(field(parts, index), int)
                if prn:
                    used.add(prn)
            self.used_sats = used
            if fix_type == 1:
                self.fix = False
                self.lat = self.lon = None

        elif kind == "GSV":
            # total msgs, msg number, sats in view, then 4 fields per sat
            total = number(field(parts, 1), int) or 0
            msg = number(field(parts, 2), int) or 0
            in_view = number(field(parts, 3), int)
            if in_view is not None and (msg == 1 or not self.sats_view):
                self.sats_view = in_view
            if total and msg == 1:
                self._gsv_seen = {}
            system = TALKERS.get(line[1:3], line[1:3])
            for offset in (4, 8, 12, 16):
                prn = number(field(parts, offset), int)
                if not prn:
                    continue
                key = (line[1:3], prn)
                self._gsv_seen[key] = True
                self._sats[key] = {
                    "prn": prn,
                    "system": system,
                    "elev": number(field(parts, offset + 1), int),
                    "azim": number(field(parts, offset + 2), int),
                    "snr": number(field(parts, offset + 3), int),
                    "seen": now,
                }

        # A fix trail point every couple of seconds keeps the map useful
        # without growing without bound.
        if (self.fix and self.lat is not None and self.lon is not None and
                (self._last_trail is None or
                 now - self._last_trail >= TRAIL_MIN_INTERVAL_S)):
            self.trail.append([self.lat, self.lon])
            self._last_trail = now

    # ------------------------------------------------------------------
    # Snapshot
    # ------------------------------------------------------------------

    def raw_log(self):
        with self.lock:
            return "".join(line + "\n" for line in self.log)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            while self._rx_times and now - self._rx_times[0] > 5.0:
                self._rx_times.popleft()

            age = round(now - self.last_rx, 2) if self.last_rx else None
            serial_age = (round(now - self.last_serial, 2)
                          if self.last_serial else None)
            fresh = age is not None and age <= NMEA_STALE_S

            if len(self._rx_times) >= 2:
                span = max(self._rx_times[-1] - self._rx_times[0], 0.5)
                rate = round((len(self._rx_times) - 1) / span, 1)
            else:
                rate = 0.0

            sats = []
            if fresh:
                for sat in self._sats.values():
                    if now - sat["seen"] > 10:
                        continue
                    sats.append({
                        "prn": sat["prn"],
                        "system": sat["system"],
                        "elev": sat["elev"],
                        "azim": sat["azim"],
                        "snr": sat["snr"],
                        "used": sat["prn"] in self.used_sats,
                    })
                sats.sort(key=lambda item: (item["system"], item["prn"]))

            return {
                "connected": self.connected,
                "port": self.port,
                "port_label": self.port_label,
                "error": self.error,
                "holder": self.holder,
                "baud": self.baud,
                "demo": self.demo,
                "age_s": age,
                "serial_age_s": serial_age,
                "rate": rate,
                "sentences": self.sentences,
                "valid": self.valid,
                "bad": self.bad,
                "talkers": sorted(self.talkers),
                "types": dict(self.types),
                "fix": bool(self.fix and fresh),
                "fix_type": self.fix_type,
                "quality": self.quality,
                "lat": self.lat if fresh else None,
                "lon": self.lon if fresh else None,
                "alt": self.alt if fresh else None,
                "geoid": self.geoid if fresh else None,
                "sats_used": self.sats_used,
                "sats_view": self.sats_view if fresh else 0,
                "hdop": self.hdop,
                "pdop": self.pdop,
                "vdop": self.vdop,
                "speed_kmh": self.speed_kmh,
                "speed_knots": self.speed_knots,
                "course": self.course,
                "utc": self.utc,
                "date": self.date,
                "satellites": sats,
                "trail": list(self.trail),
                "log": list(self.log)[-120:],
                "boot_log": list(self.boot_log)[-8:],
                "updated_at": time.time(),
            }


def nmea_checksum(body):
    value = 0
    for ch in body:
        value ^= ord(ch)
    return "%02X" % value
