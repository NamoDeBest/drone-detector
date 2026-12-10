#!/usr/bin/env python3
"""Tiny local web dashboard: is a DJI DroneID broadcast present or not?

Subscribes to the ZMQ feed published by antsdr_dji_droneid/dji_receiver.py
(default tcp://127.0.0.1:4221), tracks every drone heard, and shows a large
DETECTED / CLEAR banner.

Run:
    python3 droneid_web.py
Open:
    http://127.0.0.1:8110

No dependencies beyond pyzmq (same as dji_receiver.py).
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from camera_settings import POINTING_VERSION

try:
    import zmq
except ImportError:  # pragma: no cover
    raise SystemExit("pyzmq is required: python3 -m pip install --user pyzmq")


def valid_latlon(lat, lon):
    try:
        lat = float(lat)
        lon = float(lon)
    except (TypeError, ValueError):
        return False
    return (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0
            and (abs(lat) > 1e-7 or abs(lon) > 1e-7))


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing_deg(lat1, lon1, lat2, lon2):
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def wrap180(angle):
    """Shortest signed angle, -180..+180."""
    return (float(angle) + 180.0) % 360.0 - 180.0


def sdr_pan_command(pan_error, pan_sign, deadband=2.0):
    """Return (PTZ x command, physical turn direction).

    ``turn`` is +1 for a right turn when looking along the lens and -1 for a
    left turn. ``pan_sign`` maps that physical direction onto the motor axis.
    The heading estimate must use ``turn``, not the motor command, so a mount
    that needs a negative command to turn right still increases its heading.
    """
    if pan_error > deadband:
        turn = 1.0
    elif pan_error < -deadband:
        turn = -1.0
    else:
        turn = 0.0
    return turn * pan_sign, turn


def camera_ellipsoid_alt(camera):
    """Camera altitude in WGS84 ellipsoid metres, or None if unknown."""
    if not camera or camera.get("lat") is None or camera.get("lon") is None:
        return None
    alt = finite_number(camera.get("alt"))
    if alt is None:
        return None
    if camera.get("alt_datum") == "ellipsoid":
        return float(alt)
    geoid = finite_number(camera.get("geoid"))
    if geoid is None:
        return None
    return float(alt) + float(geoid)


def finite_number(value):
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (TypeError, ValueError):
        return None


def camera_relative(camera, drone, cam_height=None):
    """ENU vector, range, azimuth from north, elevation, and pan delta."""
    if not camera or not valid_latlon(camera.get("lat"), camera.get("lon")):
        return None
    if camera.get("ready") is False:
        return None
    if not valid_latlon(drone.get("latitude"), drone.get("longitude")):
        return None

    clat = float(camera["lat"])
    clon = float(camera["lon"])
    dlat = float(drone["latitude"])
    dlon = float(drone["longitude"])
    rng = haversine_m(clat, clon, dlat, dlon)
    az = bearing_deg(clat, clon, dlat, dlon)
    rad = math.radians(az)
    east = rng * math.sin(rad)
    north = rng * math.cos(rad)

    up = None
    elev = None
    basis = None
    cam_alt = camera_ellipsoid_alt(camera)
    drone_alt = finite_number(drone.get("geodetic_altitude"))
    cam_height = finite_number(camera.get("takeoff_height_m", cam_height))
    drone_height = finite_number(drone.get("height_agl"))
    if cam_alt is not None and drone_alt is not None:
        up = float(drone_alt) - cam_alt
        elev = math.degrees(math.atan2(up, rng)) if rng or up else None
        basis = "geodetic"
    elif drone_height is not None and cam_height is not None:
        # Both heights must share the drone's takeoff surface as their datum.
        # A lens height above some other floor/ground level is not equivalent.
        up = drone_height - cam_height
        elev = math.degrees(math.atan2(up, rng)) if rng or up else None
        basis = "agl"

    pan = None
    pan_dir = None
    if camera.get("heading") is not None:
        pan = wrap180(az - float(camera["heading"]))
        pan_dir = "right" if pan >= 0 else "left"

    return {
        "east_m": round(east, 1),
        "north_m": round(north, 1),
        "up_m": None if up is None else round(up, 1),
        "range_m": round(rng, 1),
        "azimuth_deg": round(az, 1),
        "elevation_deg": None if elev is None else round(elev, 1),
        "pan_delta_deg": None if pan is None else round(pan, 1),
        "pan_direction": pan_dir,
        "up_basis": basis,
    }


# --------------------------------------------------------------------------
# Shared state
# --------------------------------------------------------------------------
class State:
    def __init__(self, timeout, endpoints, title, receiver_port=52002, camera=None,
                 camera_file=None, e200_ip="192.168.1.10"):
        self.lock = threading.Lock()
        self.timeout = timeout
        self.endpoints = endpoints
        self.title = title
        self.receiver_port = receiver_port
        self.e200_ip = e200_ip
        self.camera_file = camera_file
        self.camera = {}
        # A portable camera may have moved since the saved file was written.
        # Only explicit coordinates supplied this run confirm the manual site.
        self.manual_site_confirmed = bool(camera)
        if camera:
            self.camera = self._normalize_camera(camera)
        elif camera_file and os.path.exists(camera_file):
            try:
                with open(camera_file) as f:
                    self.camera = self._normalize_camera(json.load(f))
            except Exception as exc:
                print("[camera] could not load %s: %s" % (camera_file, exc))
        self.drones = OrderedDict()  # key -> dict
        self.events = []  # newest first, max 50
        self.messages = 0
        self.parse_errors = 0
        self.last_msg_mono = None
        self.last_msg_wall = None
        self.link_connected = False
        self.link_peer = None
        self.link_checked = False
        self.e200_reachable = None
        self.gps = {
            "available": False,
            "connected": False,
            "fix": False,
            "lat": None,
            "lon": None,
            "alt": None,
            "age_s": None,
            "sats_used": 0,
            "error": "not checked",
            "source": None,
            "checked_at": None,
        }
        self.cam_loop_enabled = False
        self.cam_loop_status = "off"
        self.cam_loop_message = "Camera auto-point off"
        self.cam_loop_detected = False
        self.cam_loop_centered = False
        self.cam_loop_target = None
        self.cam_loop_error = None
        self.cam_loop_frame = None
        self.cam_loop_frame_seq = 0
        self.cam_loop_frame_mono = None
        self.started = time.time()

    @staticmethod
    def _normalize_camera(data):
        out = {}
        for key in ("lat", "lon", "alt", "geoid", "heading", "tilt", "takeoff_height_m"):
            value = data.get(key)
            if value is None or value == "":
                out[key] = None
            else:
                out[key] = finite_number(value)
                if out[key] is None:
                    raise ValueError("%s must be a finite number" % key)
        out["alt_datum"] = data.get("alt_datum") or "msl"
        if out["alt_datum"] not in ("msl", "ellipsoid"):
            raise ValueError("alt_datum must be msl or ellipsoid")
        out["source"] = data.get("source") or "auto"
        if out["source"] not in ("auto", "manual"):
            raise ValueError("source must be auto or manual")
        if out["lat"] is not None and not (-90.0 <= out["lat"] <= 90.0):
            raise ValueError("lat out of range")
        if out["lon"] is not None and not (-180.0 <= out["lon"] <= 180.0):
            raise ValueError("lon out of range")
        if out["heading"] is not None:
            out["heading"] = out["heading"] % 360.0
        if out["tilt"] is not None and not -90 <= out["tilt"] <= 90:
            raise ValueError("tilt must be between -90 and 90 degrees")
        return out

    def _effective_camera_locked(self):
        """Camera config as used for geometry; GPS wins in auto mode."""
        cam = dict(self.camera)
        gps = dict(self.gps)
        cam["manual_lat"] = cam.get("lat")
        cam["manual_lon"] = cam.get("lon")
        cam["manual_alt"] = cam.get("alt")
        cam["manual_alt_datum"] = cam.get("alt_datum")
        source = cam.get("source") or "auto"
        checked = finite_number(gps.get("checked_at"))
        reported_age = finite_number(gps.get("age_s"))
        poll_age = None if checked is None else time.time() - checked
        gps_fresh = (poll_age is not None and 0 <= poll_age <= 5
                     and reported_age is not None and reported_age >= 0
                     and reported_age + poll_age <= 5)
        use_gps = (source != "manual"
                   and gps.get("available")
                   and gps.get("fix")
                   and gps_fresh
                   and valid_latlon(gps.get("lat"), gps.get("lon")))
        if use_gps:
            cam["lat"] = gps.get("lat")
            cam["lon"] = gps.get("lon")
            cam["alt"] = finite_number(gps.get("alt"))
            cam["alt_datum"] = "msl"
            cam["position_source"] = "gps"
        elif self.manual_site_confirmed and valid_latlon(cam.get("lat"), cam.get("lon")):
            cam["position_source"] = "manual"
        else:
            cam["position_source"] = "none"
        cam["gps"] = gps
        cam["manual_site_confirmed"] = self.manual_site_confirmed
        cam["ready"] = cam["position_source"] != "none"
        cam["position_warning"] = (None if cam["ready"] else
            "SDR pointing paused: no fresh camera GPS fix. Enter the CURRENT camera location and save camera site.")
        cam["ellipsoid_alt"] = camera_ellipsoid_alt(cam)
        return cam

    def camera_public(self):
        with self.lock:
            return self._effective_camera_locked()

    def set_camera(self, data, save=True):
        with self.lock:
            merged = dict(self.camera)
        merged.update(data or {})
        cam = self._normalize_camera(merged)
        with self.lock:
            self.camera = cam
            if "lat" in (data or {}) and "lon" in (data or {}):
                self.manual_site_confirmed = valid_latlon(cam.get("lat"), cam.get("lon"))
        if save and self.camera_file:
            try:
                with open(self.camera_file, "w") as f:
                    json.dump(cam, f, indent=2)
            except Exception as exc:
                print("[camera] save failed: %s" % exc)
        return self.camera_public()

    def update_gps(self, **fields):
        with self.lock:
            for key, value in fields.items():
                self.gps[key] = value

    def update_cam_loop(self, **fields):
        with self.lock:
            for key, value in fields.items():
                setattr(self, "cam_loop_" + key, value)

    def set_cam_frame(self, frame):
        with self.lock:
            self.cam_loop_frame = frame
            self.cam_loop_frame_seq += 1
            self.cam_loop_frame_mono = time.monotonic()

    def add_event(self, kind, text):
        self.events.insert(0, {
            "kind": kind,
            "text": text,
            "wall": time.strftime("%H:%M:%S"),
        })
        del self.events[50:]

    def ingest(self, payload):
        """payload = one ZMQ message: list of DroneID message dicts."""
        try:
            if isinstance(payload, bytes):
                payload = payload.decode("utf-8", "replace")
            if isinstance(payload, str):
                payload = json.loads(payload)
        except (ValueError, UnicodeDecodeError):
            with self.lock:
                self.parse_errors += 1
            return False

        if isinstance(payload, dict):
            payload = [payload]
        if not isinstance(payload, list):
            with self.lock:
                self.parse_errors += 1
            return False

        basic = loc = self_id = freq = system = None
        for item in payload:
            if not isinstance(item, dict):
                continue
            if "Basic ID" in item:
                basic = item["Basic ID"]
            elif "Location/Vector Message" in item:
                loc = item["Location/Vector Message"]
            elif "Self-ID Message" in item:
                self_id = item["Self-ID Message"]
            elif "Frequency Message" in item:
                freq = item["Frequency Message"]
            elif "System Message" in item:
                system = item["System Message"]

        if not isinstance(basic, dict):
            with self.lock:
                self.parse_errors += 1
            return False

        serial = str(basic.get("id") or "unknown")
        now_mono = time.monotonic()
        now_wall = time.time()

        with self.lock:
            self.messages += 1
            self.last_msg_mono = now_mono
            self.last_msg_wall = now_wall

            drone = self.drones.get(serial)
            if drone is None:
                drone = {
                    "serial": serial,
                    "first_seen_mono": now_mono,
                    "first_seen_wall": now_wall,
                    "sightings": 0,
                    "active": False,
                }
                self.drones[serial] = drone

            was_active = drone["active"]
            drone["active"] = True
            drone["last_seen_mono"] = now_mono
            drone["last_seen_wall"] = now_wall
            drone["sightings"] += 1
            drone["id_type"] = basic.get("id_type")
            drone["rssi"] = basic.get("RSSI")
            drone["transport"] = basic.get("transport")
            drone["description"] = basic.get("description")
            if isinstance(self_id, dict) and self_id.get("text"):
                drone["self_id"] = self_id["text"]
            if isinstance(loc, dict):
                drone["position_time"] = (now_wall if valid_latlon(
                    loc.get("latitude"), loc.get("longitude")) else None)
                drone["latitude"] = loc.get("latitude")
                drone["longitude"] = loc.get("longitude")
                drone["geodetic_altitude"] = loc.get("geodetic_altitude")
                drone["height_agl"] = loc.get("height_agl") if drone["position_time"] else None
                if drone["position_time"] is not None:
                    drone["last_valid_position"] = {
                        k: drone[k] for k in ("latitude", "longitude", "geodetic_altitude",
                                              "height_agl", "position_time")
                    }
                drone["speed"] = loc.get("speed")
                drone["vert_speed"] = loc.get("vert_speed")
            if isinstance(freq, dict):
                drone["frequency"] = freq.get("frequency")
            if isinstance(system, dict):
                drone["pilot_lat"] = system.get("latitude")
                drone["pilot_lon"] = system.get("longitude")
                drone["home_lat"] = system.get("home_lat")
                drone["home_lon"] = system.get("home_lon")

            if not was_active:
                verb = "detected" if drone["sightings"] == 1 else "reacquired"
                self.add_event("detected", "%s: %s" % (verb, serial))
        return True

    def expire(self):
        """Mark drones with no recent frames as lost (for the event log)."""
        now = time.monotonic()
        with self.lock:
            for drone in self.drones.values():
                if drone["active"] and (now - drone["last_seen_mono"]) > self.timeout:
                    drone["active"] = False
                    self.add_event("lost", "lost: %s" % drone["serial"])

    def snapshot(self):
        self.expire()
        now = time.monotonic()
        with self.lock:
            cam_info = self._effective_camera_locked()
            gps_info = dict(self.gps)
            drones = []
            for d in self.drones.values():
                age = None
                if d.get("last_seen_mono") is not None:
                    age = round(now - d["last_seen_mono"], 2)
                gps_fix = valid_latlon(d.get("latitude"), d.get("longitude"))
                row = {
                    "serial": d["serial"],
                    "description": d.get("description") or "",
                    "id_type": d.get("id_type") or "",
                    "transport": d.get("transport") or "",
                    "self_id": d.get("self_id") or "",
                    "rssi": d.get("rssi"),
                    "frequency": d.get("frequency"),
                    "latitude": d.get("latitude"),
                    "longitude": d.get("longitude"),
                    "geodetic_altitude": d.get("geodetic_altitude"),
                    "height_agl": d.get("height_agl"),
                    "speed": d.get("speed"),
                    "vert_speed": d.get("vert_speed"),
                    "pilot_lat": d.get("pilot_lat"),
                    "pilot_lon": d.get("pilot_lon"),
                    "home_lat": d.get("home_lat"),
                    "home_lon": d.get("home_lon"),
                    "first_seen": d["first_seen_wall"],
                    "last_seen": d.get("last_seen_wall"),
                    "position_time": d.get("position_time"),
                    "age_s": age,
                    "sightings": d["sightings"],
                    "gps_fix": gps_fix,
                    "active": bool(d.get("active")) and age is not None and age <= self.timeout,
                }
                if not gps_fix and d.get("last_valid_position"):
                    last = d["last_valid_position"]
                    row["last_valid_position"] = dict(last, relative=camera_relative(cam_info, last))
                rel = camera_relative(cam_info, d) if gps_fix else None
                if rel:
                    row["relative"] = rel
                    # Backwards-compatible aliases for the existing UI/API.
                    row["distance_m"] = rel["range_m"]
                    row["bearing_deg"] = rel["azimuth_deg"]
                    row["elevation_deg"] = rel["elevation_deg"]
                    row["pan_delta_deg"] = rel["pan_delta_deg"]
                drones.append(row)
            drones.sort(key=lambda x: x["age_s"] if x["age_s"] is not None else 9e9)
            active = [d for d in drones if d["active"]]
            last_age = None
            if self.last_msg_mono is not None:
                last_age = round(now - self.last_msg_mono, 2)
            cam_loop_info = {
                "enabled": self.cam_loop_enabled,
                "status": self.cam_loop_status,
                "message": self.cam_loop_message,
                "detected": self.cam_loop_detected,
                "centered": self.cam_loop_centered,
                "target": self.cam_loop_target,
                "error": self.cam_loop_error,
                "frame_seq": self.cam_loop_frame_seq,
                "frame_age_s": (None if self.cam_loop_frame_mono is None
                                else round(now - self.cam_loop_frame_mono, 2)),
            }
            return {
                "title": self.title,
                "pointing_version": POINTING_VERSION,
                "server_time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "present": bool(active),
                "active_count": len(active),
                "tracked_count": len(drones),
                "timeout_s": self.timeout,
                "camera": cam_info,
                "gps": gps_info,
                "camera_loop": cam_loop_info,
                "receiver": {
                    "endpoints": self.endpoints,
                    "ever_received": self.messages > 0,
                    "messages": self.messages,
                    "parse_errors": self.parse_errors,
                    "last_msg_age_s": last_age,
                    "last_msg_wall": self.last_msg_wall,
                    "link": {
                        "checked": self.link_checked,
                        "connected": self.link_connected,
                        "peer": self.link_peer,
                        "port": self.receiver_port,
                        "e200_ip": self.e200_ip,
                        "e200_reachable": self.e200_reachable,
                    },
                },
                "drones": drones,
                "events": self.events[:12],
                "uptime_s": round(time.time() - self.started, 1),
            }


# --------------------------------------------------------------------------
# ZMQ subscriber
# --------------------------------------------------------------------------
class Subscriber(threading.Thread):
    def __init__(self, state, endpoints):
        super().__init__(daemon=True, name="zmq-sub")
        self.state = state
        self.endpoints = endpoints
        self.stop_flag = threading.Event()

    def run(self):
        ctx = zmq.Context.instance()
        sock = ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.RCVTIMEO, 200)
        for ep in self.endpoints:
            try:
                sock.connect(ep)
                print("[zmq] subscribed to %s" % ep)
            except Exception as exc:
                print("[zmq] cannot connect %s: %s" % (ep, exc))
        while not self.stop_flag.is_set():
            try:
                payload = sock.recv()
            except zmq.Again:
                continue
            except Exception as exc:
                print("[zmq] recv error: %s" % exc)
                time.sleep(1)
                continue
            self.state.ingest(payload)
        sock.close(0)


# --------------------------------------------------------------------------
# E200 TCP link watcher (dji_receiver listens on 52002 for new firmware)
# --------------------------------------------------------------------------
class LinkWatcher(threading.Thread):
    def __init__(self, state, port, e200_ip=None):
        super().__init__(daemon=True, name="link-watch")
        self.state = state
        self.port = port
        self.e200_ip = e200_ip
        self.stop_flag = threading.Event()
        self.lsof = shutil.which("lsof")
        self.ping = shutil.which("ping")

    def _reachable(self):
        if not self.e200_ip or not self.ping:
            return None
        try:
            probe = subprocess.run(
                [self.ping, "-c", "1", "-W", "600", self.e200_ip],
                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, timeout=3)
            if any(message in probe.stderr.lower() for message in ("operation not permitted", "permission denied")):
                return None
            return probe.returncode == 0
        except OSError:
            return None
        except subprocess.TimeoutExpired:
            return False

    def run(self):
        if not self.lsof:
            return
        while not self.stop_flag.is_set():
            connected = False
            peer = None
            try:
                out = subprocess.check_output(
                    [self.lsof, "-nP", "-iTCP:%d" % self.port, "-sTCP:ESTABLISHED"],
                    stderr=subprocess.DEVNULL, text=True, timeout=3)
                for line in out.splitlines()[1:]:
                    for part in line.split():
                        if "->" in part and (not self.e200_ip or part.split("->", 1)[1].rsplit(":", 1)[0] == self.e200_ip):
                            peer = part.split("->", 1)[1]
                            break
                    if peer:
                        break
                connected = bool(peer)
            except Exception:
                connected = False
                peer = None

            # A stale ESTABLISHED socket can survive after the Mac loses its
            # static IP. Verify the E200 is actually reachable before calling
            # the link healthy.
            reachable = self._reachable()
            if reachable is False:
                connected = False

            with self.state.lock:
                self.state.link_checked = True
                fresh = (self.state.last_msg_mono is not None and
                         time.monotonic() - self.state.last_msg_mono <= self.state.timeout)
                connected = connected and (reachable is True or fresh)
                self.state.link_connected = connected
                self.state.link_peer = peer if connected else None
                self.state.e200_reachable = reachable
            self.stop_flag.wait(2.0)


# --------------------------------------------------------------------------
# GPS watcher: poll the GPS dashboard's /api/gps
# --------------------------------------------------------------------------
class GpsWatcher(threading.Thread):
    def __init__(self, state, url, interval=1.0):
        super().__init__(daemon=True, name="gps-watch")
        self.state = state
        self.url = url
        self.interval = max(0.25, float(interval))
        self.stop_flag = threading.Event()

    def run(self):
        while not self.stop_flag.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=2.0) as response:
                    data = json.loads(response.read().decode("utf-8"))
                lat = data.get("lat")
                lon = data.get("lon")
                age = data.get("age_s")
                fix = (bool(data.get("fix"))
                       and valid_latlon(lat, lon)
                       and finite_number(age) is not None and 0 <= float(age) <= 5.0)
                connected = bool(data.get("connected"))
                error = data.get("error")
                if not fix:
                    if connected:
                        error = error or "Camera GPS position unavailable"
                    else:
                        error = error or "No GPS data - switch to manual camera location"
                self.state.update_gps(
                    available=True,
                    connected=connected,
                    fix=fix,
                    lat=(float(lat) if fix else None),
                    lon=(float(lon) if fix else None),
                    alt=(data.get("alt") if fix else None),
                    age_s=age,
                    sats_used=data.get("sats_used") or 0,
                    error=error,
                    source=self.url,
                    checked_at=time.time(),
                )
            except Exception as exc:
                self.state.update_gps(
                    available=False,
                    connected=False,
                    fix=False,
                    lat=None,
                    lon=None,
                    alt=None,
                    age_s=None,
                    sats_used=0,
                    error="No GPS data at %s - switch to manual camera location"
                          % self.url,
                    source=self.url,
                    checked_at=time.time(),
                )
            self.stop_flag.wait(self.interval)


# --------------------------------------------------------------------------
# Camera loop: feed the visual tracker, and nudge PTZ toward SDR bearing
# --------------------------------------------------------------------------
class CameraLoop(threading.Thread):
    """Compatibility adapter for the radar API. Wired Camera owns all PTZ."""
    def __init__(self, state, dashboard_url):
        super().__init__(daemon=True, name="camera-status")
        self.state = state
        self.dashboard = dashboard_url.rstrip("/")
        self.stop_flag = threading.Event()
        self.enabled = False
        self.session = "radar-" + os.urandom(16).hex()
        self.frame_id = None

    def _request(self, path, post=True):
        headers = {"X-Session": self.session, "X-Auto-Track": "1", "X-Annotated": "1"}
        req = urllib.request.Request(self.dashboard + path, data=b"" if post else None,
                                     headers=headers)
        with urllib.request.urlopen(req, timeout=30) as response:
            return response.read()

    def set_enabled(self, enabled):
        if enabled:
            result = json.loads(self._request("/start"))
            if not result.get("owner"):
                raise ValueError("Detection is already controlled by the Wired Camera tab")
        elif self.enabled:
            self._request("/stop")
        self.enabled = bool(enabled)
        self.state.update_cam_loop(enabled=self.enabled, status="starting" if enabled else "off",
                                   detected=False, centered=False, target=None,
                                   message="Starting detection" if enabled else "Camera auto-point off")

    def run(self):
        while not self.stop_flag.wait(0.15):
            if not self.enabled:
                continue
            try:
                data = json.loads(self._request("/latest"))
                if not self.enabled:
                    continue
                box = data.get("box")
                centered = bool(box and all(abs((box[i] + box[i + 2]) / 2 - 0.5) <= 0.06
                                            for i in (0, 1)))
                self.state.update_cam_loop(status=data.get("state", "waiting"),
                                           message=data.get("message") or data.get("error"),
                                           target=data.get("sdr_target"), detected=bool(data.get("detected")),
                                           centered=centered, error=data.get("error"))
                frame_id = data.get("frame_id")
                if frame_id is not None and frame_id != self.frame_id:
                    image = self._request("/annotated", post=False)
                    if image:
                        self.state.set_cam_frame(image)
                    self.frame_id = frame_id
            except (ValueError, OSError) as exc:
                self.state.update_cam_loop(status="camera unavailable", message=str(exc), error=str(exc))


# --------------------------------------------------------------------------
# HTTP server
# --------------------------------------------------------------------------
PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
  :root{
    --bg:#101216; --panel:#20242b; --line:#414953; --txt:#f4f5ef;
    --dim:#c5ced8; --red:#ff3b4e; --green:#2ee6a8; --amber:#ffc247;
  }
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);
       color:var(--txt);font:16px/1.5 system-ui,sans-serif;
       min-height:100vh}
  .wrap{max-width:1600px;margin:0 auto;padding:26px 22px 50px}
  header{display:flex;align-items:center;justify-content:space-between;gap:16px;margin-bottom:22px;flex-wrap:wrap}
  .brand{display:flex;align-items:center;gap:12px}
  .logo{width:36px;height:36px;border-radius:10px;background:#354138;
        display:grid;place-items:center;font-size:19px}
  h1{font-size:clamp(22px,3vw,32px);margin:0;line-height:1.2;letter-spacing:-.02em}
  .sub{color:var(--dim);font-size:14px}
  .conn{display:flex;align-items:center;gap:8px;font-size:14px;color:var(--dim);
        background:var(--panel);border:1px solid var(--line);border-radius:999px;padding:7px 12px}
  .dot{width:8px;height:8px;border-radius:50%;background:var(--amber)}
  .dot.on{background:var(--green);box-shadow:0 0 10px var(--green)}
  .dot.off{background:var(--red);box-shadow:0 0 10px rgba(255,59,78,.5)}
  .hero{border:1px solid var(--line);background:var(--panel);
        border-radius:18px;padding:34px 28px;text-align:center;position:relative;overflow:hidden;
        transition:border-color .3s, box-shadow .3s}
  .hero.detected{border-color:rgba(255,59,78,.55);box-shadow:0 0 60px rgba(255,59,78,.16) inset}
  .hero.clear{border-color:rgba(46,230,168,.4)}
  .hero.offline{background:#321d24;border:1px solid #ad485b;border-left:6px solid #ff677a;text-align:left}
  .hero.offline .status{color:#ff8796}
  .hero.waiting{border-color:rgba(255,194,71,.35)}
  .pulse{position:absolute;left:50%;top:50%;width:340px;height:340px;margin:-170px 0 0 -170px;
         border-radius:50%;border:1px solid rgba(255,59,78,.25);opacity:0}
  .hero.detected .pulse{animation:pulse 2s ease-out infinite}
  .hero.detected .pulse:nth-child(2){animation-delay:1s}
  @keyframes pulse{0%{transform:scale(.55);opacity:.9}100%{transform:scale(1.35);opacity:0}}
  .status{position:relative;font-size:clamp(34px,6vw,58px);font-weight:800;letter-spacing:1px;margin:6px 0 6px}
  .hero.detected .status{color:var(--red)}
  .hero.clear .status{color:var(--green)}
  .hero.waiting .status{color:var(--amber)}
  .status-note{position:relative;color:var(--dim);font-size:14px}
  .stats{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin:16px 0 20px}
  .stat{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:13px 15px}
  .stat b{display:block;font-size:22px;margin-top:2px;font-variant-numeric:tabular-nums}
  .stat span{color:var(--dim);font-size:14px;text-transform:none;letter-spacing:.01em}
  .posgrid{display:grid;grid-template-columns:repeat(3,1fr);gap:1px;background:var(--line)}
  .poscell{background:var(--panel);padding:13px 16px}
  .poscell span{display:block;color:var(--dim);font-size:14px;text-transform:none;letter-spacing:.7px}
  .poscell b{display:block;font-size:17px;margin-top:4px;font-variant-numeric:tabular-nums;
             font-family:ui-monospace,SFMono-Regular,Menlo,monospace;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
  .poscell b.nofix{color:var(--amber);font-family:inherit;font-size:14px;letter-spacing:.5px}
  .poscell b.ok{color:var(--green);font-family:inherit;font-size:15px;letter-spacing:.5px}
  .posnote{padding:11px 16px;color:var(--dim);font-size:14px;border-top:1px solid var(--line)}
  .posnote.warn{color:var(--amber)}
  .posnote.ok{color:var(--green)}
  .camform{display:grid;grid-template-columns:repeat(6,minmax(0,1fr));gap:10px;padding:14px 16px}
  .camform label{display:flex;flex-direction:column;gap:4px;color:var(--dim);font-size:14px;
                 text-transform:none;letter-spacing:.01em}
  .gpsline{padding:10px 16px;font-size:14px;border-top:1px solid var(--line);line-height:1.45}
  .gpsline.error{color:#ff8894;font-weight:600}
  .gpsline.ok{color:var(--green)}
  .gpsline.warn{color:var(--amber)}
  .camform input,.camform select{background:#15181d;border:1px solid var(--line);border-radius:8px;
                 color:var(--txt);padding:8px 9px;font-size:15px;font-variant-numeric:tabular-nums;width:100%}
  .camform input:focus,.camform select:focus{outline:2px solid #bcf697}
  .camactions{grid-column:1/-1;display:flex;gap:10px;flex-wrap:wrap}
  .camactions button{background:#2b3240;border:1px solid #536071;color:var(--txt);border-radius:8px;
                 padding:8px 12px;font-size:14px;cursor:pointer}
  .camactions button:hover{background:#374151}
  .camactions button.primary{background:#bcf697;color:#172411;border-color:#bcf697}
  .h2link{color:#bcf697;text-decoration:none;font-size:14px;text-transform:none;letter-spacing:.2px;
    border:1px solid rgba(216,230,166,.35);border-radius:999px;padding:3px 9px;margin-top:-2px}
  .h2link:hover{background:rgba(216,230,166,.1)}
  .wiredframe{display:block;width:100%;height:560px;border:0;background:#050b12}
  .camcontrol{position:relative;display:block}
  .camfeedwrap{position:relative;display:flex;align-items:center;justify-content:center;
    min-height:560px;height:560px;background:#050b12;overflow:hidden}
  #camfeed{display:none;width:100%;height:560px;object-fit:cover;transform:rotate(180deg)}
  .camfeedempty{color:var(--dim);font-size:14px;padding:20px;text-align:center}
  .camstatus{padding:10px 16px;display:flex;flex-wrap:wrap;align-items:center;
    gap:6px 18px;background:var(--panel);border-top:1px solid var(--line)}
  .camrow{display:flex;align-items:baseline;gap:6px;font-size:14px}
  .camrow span{color:var(--dim);font-size:14px;text-transform:none;letter-spacing:.01em}
  .camrow b{text-align:right;font-weight:600}
  .camrow b.warn{color:var(--amber)}
  .toggle{display:flex;align-items:center;gap:8px;color:var(--txt);
    font-size:15px;margin-left:auto}
  .camstart{background:#2ee6a8;color:#07110c;border:0;border-radius:8px;
    padding:8px 13px;font:700 12px -apple-system,BlinkMacSystemFont,Segoe UI,Roboto,sans-serif;
    cursor:pointer;margin-left:auto}
  .camstart.stop{background:#ffc247;color:#1a1300}
  .toggle input{width:16px;height:16px;accent-color:#1f8fff}
  .map-stage{position:relative;height:560px;background:#050b12;overflow:hidden;border-top:1px solid var(--line)}
  #map3d{position:absolute;inset:0}
  #map3d canvas{display:block}
  .map-scale,.map-help,.map-foot{position:absolute;z-index:2;pointer-events:none;
    font-family:ui-monospace,SFMono-Regular,Menlo,monospace;letter-spacing:.5px}
  .map-hud{padding:12px 18px;border-left:4px solid #f2bb58;background:#25282c;
    color:#fae6bc;font:500 15px/1.45 system-ui,sans-serif;overflow-wrap:anywhere}
  .map-hud[data-state="located"]{border-color:#62cfac;background:#182c29;color:#d1f6e9}
  .map-compass{position:absolute;top:12px;right:16px;z-index:2;pointer-events:none;
    color:#b9d7ee;font:600 10.5px ui-monospace,SFMono-Regular,Menlo,monospace;
    background:rgba(5,11,18,.7);border:1px solid rgba(59,111,147,.55);border-radius:999px;
    padding:5px 10px;letter-spacing:1px}
  .map-scale{left:16px;bottom:44px;color:#9fb2c4;font-size:14px;text-transform:none}
  .map-help{right:16px;bottom:44px;color:#b4bec7;font-size:14px}
  .map-foot{left:16px;right:16px;bottom:10px;color:#b4bec7;font-size:14px}
  .maingrid{display:grid;grid-template-columns:repeat(6,minmax(0,1fr));gap:16px;align-items:start}
  .maingrid .panel{margin-bottom:0}
  .maingrid .view3d{grid-column:1/4;grid-row:1}
  .maingrid .camview{grid-column:4/7;grid-row:1}
  .maingrid .pos{grid-column:1/3;grid-row:2}
  .maingrid .drones{grid-column:3/5;grid-row:2}
  .maingrid .events{grid-column:5/7;grid-row:2}
  .panel{background:var(--panel);border:1px solid var(--line);border-radius:14px;overflow:hidden;margin-bottom:16px}
  .panel h2{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:8px;font-size:19px;letter-spacing:0;color:var(--txt);
            margin:0;padding:13px 16px;border-bottom:1px solid var(--line);font-weight:600}
  .tablewrap{overflow-x:auto}
  table{width:100%;border-collapse:collapse;font-size:15px}
  th,td{padding:10px 12px;text-align:left;border-bottom:1px solid rgba(34,48,63,.65);white-space:nowrap}
  th{color:var(--dim);font-size:14px;text-transform:none;letter-spacing:.7px;font-weight:600}
  tr:last-child td{border-bottom:0}
  td.num{font-variant-numeric:tabular-nums}
  .tag{display:inline-block;padding:2px 8px;border-radius:999px;font-size:14px;font-weight:700;letter-spacing:.4px}
  .tag.live{background:rgba(255,59,78,.14);color:#ff7b89;border:1px solid rgba(255,59,78,.35)}
  .tag.lost{background:rgba(142,163,184,.1);color:var(--dim);border:1px solid var(--line)}
  .empty{padding:26px 16px;color:var(--dim);text-align:center;font-size:15px}
  .events{list-style:none;margin:0;padding:6px 16px 12px}
  .events li{display:flex;gap:12px;padding:7px 0;border-bottom:1px solid rgba(34,48,63,.5);font-size:15px}
  .events li:last-child{border-bottom:0}
  .events time{color:var(--dim);font-variant-numeric:tabular-nums;min-width:62px}
  .events .k{width:8px;height:8px;border-radius:50%;margin-top:5px;flex:0 0 auto;background:var(--dim)}
  .events li.detected .k{background:var(--red)}
  .events li.lost .k{background:var(--dim)}
  footer{color:#b4bec7;font-size:14px;text-align:center;margin-top:18px;line-height:1.6}
  .mono{font-family:ui-monospace,SFMono-Regular,Menlo,monospace}
  :root{color-scheme:dark}
  .panel,.maingrid>*{min-width:0}
  .camform input,.camform select,.camactions button{font:inherit;min-height:44px}
  .camform{gap:14px}
  .camactions button{font-weight:600}
  :is(button,a,input,select):focus-visible{outline:2px solid #bcf697;outline-offset:2px}
  .map-stage :is(.map-hud,.map-help,.map-scale,.map-foot,.map-compass){font:500 13px/1.4 system-ui,sans-serif;letter-spacing:0}
  @media(prefers-reduced-motion:reduce){.hero.detected .pulse{animation:none}}
  @media(max-width:1200px){
    .camform{grid-template-columns:repeat(3,minmax(0,1fr))}
    .maingrid{grid-template-columns:repeat(2,minmax(0,1fr))}
    .maingrid .view3d{grid-column:1;grid-row:1}
    .maingrid .camview{grid-column:2;grid-row:1}
    .maingrid .pos{grid-column:1;grid-row:2}
    .maingrid .drones{grid-column:2;grid-row:2}
    .maingrid .events{grid-column:1/-1;grid-row:3}
    .camfeedwrap{min-height:460px;height:460px}
    #camfeed{height:460px}
    .wiredframe{height:460px}
    .map-stage{height:460px}
    .map-help{display:none}
    .map-hud{font-size:14px}
  }
  @media(max-width:760px){
    .maingrid{grid-template-columns:1fr}
    .maingrid .view3d,.maingrid .camview,.maingrid .pos,
    .maingrid .drones,.maingrid .events{grid-column:1;grid-row:auto}
    .maingrid .view3d{order:1}
    .maingrid .camview{order:2}
    .maingrid .pos{order:3}
    .maingrid .drones{order:4}
    .maingrid .events{order:5}
    .camcontrol{display:block}
    .camfeedwrap{min-height:320px;height:320px}
    #camfeed{height:320px}
    .wiredframe{height:410px}
    .camstatus{display:block;padding:12px 16px}
    .camrow{padding:3px 0}
    .toggle{margin:8px 0 0}
    .map-stage{height:320px}
  }
  @media(max-width:720px){
    .stats{grid-template-columns:repeat(2,1fr)}
    .posgrid{grid-template-columns:repeat(2,1fr)}
    .camform{grid-template-columns:repeat(2,1fr)}
    .camcontrol{grid-template-columns:1fr}
    .camfeedwrap{border-right:0;border-bottom:1px solid var(--line)}
    .map-help{display:none}
    .wrap{padding:16px 12px 32px}
  }
  @media(max-width:420px){.camform{grid-template-columns:1fr}.map-scale{bottom:64px}.map-foot{bottom:6px}.hero{padding:20px 14px}}
  :root{--bg:#101316;--panel:#191e24;--line:#303841;--txt:#edf1f5;--dim:#abb6c1}
  .hero{padding:16px 20px;text-align:left;border-radius:12px}
  .status{font-size:clamp(23px,3vw,36px);letter-spacing:0}
  .site-settings>summary{cursor:pointer;padding:12px 18px;font-weight:650}
  .map-head{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:12px 16px;flex-wrap:wrap;border-bottom:1px solid var(--line)}
  .map-head h2{border:0;margin:0;padding:0}
  .map-tools{display:flex;gap:12px;align-items:center;flex-wrap:wrap;color:var(--dim);font-size:14px}
  .map-switch{display:flex;padding:2px;border:1px solid var(--line);border-radius:8px}
  .map-switch button{min-height:36px;padding:3px 12px;background:transparent;border:0;border-radius:6px;color:var(--dim);cursor:pointer}
  .map-switch button[aria-pressed=true]{color:#9deaff;background:#203843}
  .range-zoom{position:absolute;bottom:8px;right:8px;z-index:5;background:var(--panel)}
  .range-zoom button:disabled{opacity:.4;cursor:default}
  #range-map{display:block;width:100%;height:clamp(290px,39vw,480px)}
  /* From Uiverse.io by ommanav_2060 - https://uiverse.io/ommanav_2060/pretty-cougar-78
     MIT License, Copyright (c) ommanav_2060 (Om Manav) */
  .range-radar-pattern {
    position:relative; isolation:isolate; overflow:hidden;
    background-color:#09090b;
    background-image:linear-gradient(rgba(139,92,246,.1) .1em, transparent .1em),
                     linear-gradient(90deg, rgba(139,92,246,.1) .1em, transparent .1em);
    background-size:3em 3em;
  }
  .range-radar-pattern::after, .range-radar-center {
    position:absolute; top:50%; left:50%; pointer-events:none;
  }
  .range-radar-pattern::after {
    content:""; width:40em; height:40em; margin:-20em 0 0 -20em; border-radius:50%; z-index:2;
    background:conic-gradient(from 0deg, transparent 75%, rgba(139,92,246,.5) 100%);
    animation:range-radar-spin 4s linear infinite;
  }
  .range-radar-center {
    width:1em; height:1em; transform:translate(-50%,-50%); border-radius:50%; z-index:3;
    background:#a78bfa; animation:range-radar-pulse 2s ease-in-out infinite;
  }
  .range-radar-overlay { position:absolute; inset:0; width:100%; height:100%; z-index:4 }
  @keyframes range-radar-spin { from { transform:rotate(0deg) } to { transform:rotate(360deg) } }
  @keyframes range-radar-pulse {
    0%,100% { box-shadow:0 0 .8em .2em rgba(139,92,246,.6) }
    50% { box-shadow:0 0 2em .5em rgba(139,92,246,1) }
  }
  @media(prefers-reduced-motion:reduce) {
    .range-radar-pattern::after, .range-radar-center { animation:none }
  }
  #range-map text{font:14px system-ui,sans-serif;fill:#b6c1cb;paint-order:stroke;stroke:var(--panel);stroke-width:3px}
  #range-map[hidden],#orbit-stage[hidden]{display:none}

  :root{--accent:#70d9fa;--green:#c2d4df;--amber:#d7c6ad}
  .wrap{max-width:1560px;padding:14px clamp(12px,2vw,32px) 20px}
  header{min-height:48px;margin-bottom:12px;border-bottom:1px solid var(--line);padding-bottom:10px}
  header h1{font-size:21px}.sub{font-size:12px}
  .topnav{display:flex;align-self:stretch;gap:4px;align-items:center;margin-right:auto}
  .topnav a{padding:6px 15px;color:var(--dim);text-decoration:none;border-radius:6px}
  .topnav a[aria-current=page]{background:#22363e;color:var(--accent)}
  :focus-visible{outline:2px solid var(--accent);outline-offset:2px}
  .dot,.dot.off{border:1.5px solid currentColor;background:transparent;box-shadow:none}.dot.on{background:currentColor;box-shadow:none}
  .hero,.hero.offline,.hero.clear,.hero.waiting,.hero.detected{display:flex;gap:12px;align-items:baseline;flex-wrap:wrap;padding:8px 14px;border:1px solid var(--line);box-shadow:none;border-radius:8px;margin-bottom:12px}
  .hero .status{font-size:16px;margin:0}.hero.detected .status{color:var(--accent)}
  .hero.offline{border-left:3px solid #ff8796}.pulse{display:none}
  .panel{border-radius:9px}.panel h2{font-size:16px;padding:9px 14px;margin:0}
  .h2link{font-size:13px;color:var(--dim);border:1px solid var(--line);margin:0}
  .camview h2{justify-content:flex-start}.camview h2 a:first-child{margin-left:auto}
  .maingrid{gap:12px;grid-template-columns:minmax(0,3fr) minmax(0,2fr)}
  .maingrid .camview{grid-area:1/1}.maingrid .view3d{grid-area:1/2}
  .maingrid .drones{grid-area:2/1/3/-1}.maingrid .pos{grid-area:3/1/4/-1}
  .wiredframe.expanded{position:fixed;inset:0;width:100%;height:100%;z-index:100}
  .wiredframe{height:var(--camera-height,clamp(400px,45vw,800px))}
  #range-map,.map-stage{height:clamp(235px,calc(48vh - 66px),474px)}
  @media(min-width:761px){
    .maingrid .view3d{display:flex;flex-direction:column;align-self:stretch}
    .view3d #range-map,.view3d .map-stage{flex:1 1 0;height:0;min-height:240px}
    .view3d .map-head,.view3d .map-hud{flex:none}
  }
  @media(max-width:760px){#range-map,.map-stage{height:clamp(300px,82vw,500px)}}
  .map-head{padding:6px 12px}.map-head h2{padding:0}
  .map-hud,.map-hud[data-state="located"]{font-size:13px;padding:6px 12px;background:#1d252c;border:0;border-top:1px solid var(--line);color:var(--dim)}
  .tablewrap{overflow:auto}table{font-variant-numeric:tabular-nums}
  .posgrid{grid-template-columns:repeat(6,minmax(0,1fr))}
  .position-details summary{cursor:pointer;padding:8px 14px;font-weight:650}
  .camactions button.primary{background:var(--accent);color:#11232b;border-color:var(--accent)}
  html:not([data-view=setup]) .site-panel,html:not([data-view=log]) :is(.stats,.events.panel,footer),
  html:not([data-view=live]) :is(.hero,.camview,.view3d,.pos.panel,.drones.panel){display:none}
  html[data-view=log] .maingrid{display:block}
  html[data-view=log] ul.events{max-height:65vh}
  @media(max-width:760px){
    header{gap:8px}.topnav{order:3;width:100%}.conn{font-size:12px;margin-left:auto}
    .maingrid{display:flex;flex-direction:column}.maingrid .panel{width:100%}
    .maingrid .camview{order:0}.maingrid .view3d{order:1}.maingrid .drones{order:2}.maingrid .pos{order:3}
    .posgrid{grid-template-columns:repeat(2,minmax(0,1fr))}.hero{gap:4px}
  }
</style>
<script>document.documentElement.dataset.view = location.pathname.slice(1) || "live";</script>
</head>
<body>
<div class="wrap">
  <header>
    <div class="brand">
      <div>
        <h1>Regent-ADS</h1>
        <div class="sub">DJI DroneID &middot; ANTSDR E200 &middot; local only</div>
      </div>
    </div>
    <nav class="topnav" aria-label="Dashboard"><a href="/">Live</a><a href="/setup">Setup</a><a href="/log">Log</a></nav><div class="conn"><span class="dot" id="dot"></span><span id="conn">connecting&hellip;</span></div>
  </header>

  <section class="hero waiting" id="hero">
    <div class="pulse"></div><div class="pulse"></div>
    <div class="status" id="status">WAITING FOR RECEIVER</div>
    <div class="status-note" id="note">No DroneID frames seen yet.</div>
  </section>

  <section class="stats">
    <div class="stat"><span>Active drones</span><b id="active">0</b></div>
    <div class="stat"><span>Tracked this session</span><b id="tracked">0</b></div>
    <div class="stat"><span>RF frames</span><b id="frames">0</b></div>
    <div class="stat"><span>Last frame</span><b id="lastframe">&mdash;</b></div>
  </section>

  <section class="panel site-panel">
    <h2>Camera site settings</h2>
    <form class="camform" id="camform">
      <label>Position source
        <select id="cam-source">
          <option value="auto">Auto: GPS first</option>
          <option value="manual">Manual only</option>
        </select>
      </label>
      <label>Manual latitude<input id="cam-lat" type="number" step="any" placeholder="0.00000"></label>
      <label>Manual longitude<input id="cam-lon" type="number" step="any" placeholder="0.00000"></label>
      <label>Altitude (m)<input id="cam-alt" type="number" step="0.1" placeholder="MSL"></label>
      <label>Altitude datum
        <select id="cam-datum">
          <option value="msl">MSL</option>
          <option value="ellipsoid">WGS84 ellipsoid</option>
        </select>
      </label>
      <label>Geoid N (m)<input id="cam-geoid" type="number" step="0.1" placeholder="-25.0"></label>
      <label>Heading (&deg;)<input id="cam-heading" type="number" step="0.1" placeholder="0 = N"></label>
      <label>Home preset tilt (&deg;)<input id="cam-tilt" type="number" step="0.1" placeholder="0 = horizon"></label>
      <label>Lens above drone takeoff surface (m)<input id="cam-takeoff-height" type="number" step="0.01" placeholder="e.g. 0.80 for 80 cm"></label>
      <div class="camactions">
        <button type="submit" class="primary">Save camera site</button>
        <button type="button" id="cam-lock">Camera is pointing at the drone</button>
      </div>
    </form>    <div class="posnote" id="cam-note">
      Camera position comes from GPS when a fix is available. If GPS is absent,
      the manual latitude/longitude below are used as the fallback. Switch
      Position source to <b>Manual only</b> to force the manual site.
      For elevation without absolute altitude, enter the lens height relative to
      the drone's takeoff surface in metres (80 cm = 0.80 m). Negative means the lens is below that surface.
      The upper tilt limit is 85° above level. Use a home preset below the limit and save its measured tilt. Start detection restores it after north alignment.
      Use 0&deg; for a level lens. Update this angle if you change the preset or tilt the stand.
      After moving the setup, update its coordinates and height. Saved manual
      coordinates must be confirmed with Save camera site each time you launch.
    </div>
    <div class="gpsline warn" id="cam-gps">GPS: checking&hellip;</div>

  </section>

  <div class="maingrid">
  <section class="panel camview">
    <h2>Camera <a class="h2link" href="__DASHBOARD_ROOT__" target="_blank">Open dashboard</a> <a class="h2link" href="__CONTROLLER_URL__" target="_blank" rel="noopener">Camera controller</a></h2>
    <iframe allowfullscreen class="wiredframe" src="__DASHBOARD_EMBED__" title="Wired Camera dashboard"></iframe>
    <div class="camcontrol" style="display:none">
      <div class="camfeedwrap">
        <img id="camfeed" alt="camera feed">
        <div class="camfeedempty" id="camfeed-empty">Camera loop off &mdash; no frame</div>
      </div>
      <div class="camstatus">
        <div class="camrow"><span>Status</span><b id="cam-status">Off</b></div>
        <div class="camrow"><span>Message</span><b id="cam-message">&mdash;</b></div>
        <div class="camrow"><span>SDR target</span><b id="cam-target">&mdash;</b></div>
        <input id="cam-auto" type="checkbox" style="display:none">
        <button id="cam-start" class="camstart">Stop detection</button>
      </div>
    </div>
  </section>

  <section class="panel pos">
    <details class="position-details"><summary>Last known drone position</summary>
    <div class="posgrid">
      <div class="poscell"><span>Latitude</span><b id="pos-lat">&mdash;</b></div>
      <div class="poscell"><span>Longitude</span><b id="pos-lon">&mdash;</b></div>
      <div class="poscell"><span>Geodetic altitude</span><b id="pos-alt">&mdash;</b></div>
      <div class="poscell"><span>Height AGL</span><b id="pos-agl">&mdash;</b></div>
      <div class="poscell"><span>Range from camera</span><b id="pos-range">&mdash;</b></div>
      <div class="poscell"><span>Azimuth from north</span><b id="pos-az">&mdash;</b></div>
      <div class="poscell"><span>Elevation angle</span><b id="pos-el">&mdash;</b></div>
      <div class="poscell"><span>Pan delta</span><b id="pos-pan">&mdash;</b></div>
      <div class="poscell"><span>GPS fix</span><b id="pos-fix">&mdash;</b></div>
      <div class="poscell"><span>Home point</span><b id="pos-home">&mdash;</b></div>
      <div class="poscell"><span>Pilot</span><b id="pos-pilot">&mdash;</b></div>
      <div class="poscell"><span>Camera heading</span><b id="pos-camheading">&mdash;</b></div>
    </div>
    <div class="posnote" id="pos-note">No drone has been seen yet.</div></details>
  </section>

  <section class="panel view3d">
    <div class="map-head"><h2>Map</h2><div class="map-tools"><span id="map-caption">20 m per ring · north up</span>
      <div class="map-switch" role="group" aria-label="Map view"><button id="flat-btn" aria-pressed="true">2D</button><button id="orbit-btn" aria-pressed="false">3D</button></div></div></div>
    <div id="range-map" class="range-radar-pattern">
      <div class="range-radar-center" aria-hidden="true"></div>
      <svg class="range-radar-overlay" viewBox="-250 -178 500 356" role="img" aria-label="North-up drone positions relative to camera">
        <defs>
          <radialGradient id="range-ring" gradientUnits="userSpaceOnUse" cx="0" cy="0" r="50" spreadMethod="repeat">
            <stop offset="96.7%" stop-color="#8b5cf6" stop-opacity="0"/>
            <stop offset="100%" stop-color="#8b5cf6" stop-opacity=".2"/>
          </radialGradient>
        </defs>
        <rect x="-10000" y="-10000" width="20000" height="20000" fill="url(#range-ring)" pointer-events="none"/>
        <g id="range-data"></g>
      </svg>
      <div class="map-switch range-zoom" role="group" aria-label="2D map zoom">
        <button type="button" id="range-zoom-out" aria-label="Zoom out" title="Zoom out">−</button>
        <button type="button" id="range-zoom-in" aria-label="Zoom in" title="Zoom in">+</button>
      </div>
    </div>
    <div class="map-hud" id="map-hud">Waiting for position data…</div>
    <div class="map-stage" id="orbit-stage" hidden>
      <div id="map3d"></div>
      <div class="map-compass">N &#8593; &nbsp; E &#8594;</div>
      <div class="map-scale" id="map-scale">GRID 10 m &middot; EAST / NORTH / UP</div>
      <div class="map-help">Drag to orbit &middot; scroll / + &minus; to zoom &middot; arrows to rotate</div>
      <div class="map-foot">Local GPS grid, not terrain. Position is in metres; camera model enlarged for visibility.</div>
    </div>
  </section>

  <section class="panel drones">
    <h2>Detected drones</h2>
    <div class="tablewrap">
      <table id="table">
        <thead><tr>
          <th>Status</th><th>Serial</th><th>Model</th><th>RSSI</th>
          <th>Freq</th><th>Alt AGL</th><th>Speed</th><th>Last seen</th>
        </tr></thead>
        <tbody id="rows"><tr><td colspan="8" class="empty">Waiting for DroneID data&hellip;</td></tr></tbody>
      </table>
    </div>
  </section>

  <section class="panel events">
    <h2>Event log</h2>
    <ul class="events" id="events"><li><span class="k"></span><time>--:--:--</time><span>No events yet.</span></li></ul>
  </section>
  </div>

  <footer>
    DroneID frames are broadcast by DJI drones only while their motors are spinning.<br>
    Presence window: <b id="timeout">__TIMEOUT__</b> s &middot; API: <span class="mono">/api/state</span>
  </footer>
</div>

<script src="/vendor/three.min.js"></script>
<script src="/vendor/OrbitControls.js"></script>
<script>
const $ = (id) => document.getElementById(id);
const fmt = (v, d) => (v === null || v === undefined || Number.isNaN(Number(v))) ? "\u2014" : Number(v).toFixed(d);
const esc = (s) => String(s == null ? "" : s).replace(/[&<>"']/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;","\"":"&quot;","'":"&#39;"}[c]));

window.addEventListener("message", event => {
  const frame=document.querySelector(".wiredframe");
  if(event.source!==frame.contentWindow || event.origin!==new URL(frame.src).origin) return;
  if(event.data?.type==="camera-content-height" && Number.isSafeInteger(event.data.height) && event.data.height>0)
    frame.style.setProperty("--camera-height",event.data.height+"px");
  if(event.data?.type==="camera-expand") frame.classList.toggle("expanded",event.data.enabled===true);
});
function showView(){
  const view = location.pathname.slice(1) || "live";
  document.documentElement.dataset.view = view;
  for (const link of document.querySelectorAll(".topnav a")){
    if (link.pathname === location.pathname) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  }
  if (view === "live" && !$("orbit-stage").hidden) resizeMap3D();
}
document.querySelector(".topnav").addEventListener("click", event => {
  const link = event.target.closest("a");
  if (!link || event.metaKey || event.ctrlKey || event.shiftKey || event.altKey) return;
  event.preventDefault();
  if (location.pathname !== link.pathname) history.pushState(null, "", link.pathname);
  showView();
});
window.addEventListener("popstate", showView);
showView();

function freqText(f){
  if (f === null || f === undefined) return "\u2014";
  f = Number(f);
  if (!isFinite(f) || f === 0) return "\u2014";
  return f >= 100 ? f.toFixed(1) + " MHz" : f.toFixed(2) + " GHz";
}
function ageText(s){
  if (s === null || s === undefined) return "\u2014";
  return s < 1 ? "now" : s.toFixed(1) + " s";
}
function llText(lat, lon){
  if (lat === null || lat === undefined || lon === null || lon === undefined) return "\u2014";
  const a = Number(lat), b = Number(lon);
  if (!isFinite(a) || !isFinite(b) || (Math.abs(a) < 1e-7 && Math.abs(b) < 1e-7)) return "\u2014";
  return a.toFixed(6) + ", " + b.toFixed(6);
}
function setPos(id, text, cls){
  const el = $(id);
  el.textContent = text;
  el.className = cls || "";
}

let camFormInitialized = false;
let mapDroneState = null;

function fillCameraForm(cam){
  if (camFormInitialized || !cam) return;
  const set = (id, v) => {
    if (v !== null && v !== undefined && v !== "") $(id).value = v;
  };
  set("cam-lat", cam.manual_lat !== null && cam.manual_lat !== undefined
    ? cam.manual_lat : cam.lat);
  set("cam-lon", cam.manual_lon !== null && cam.manual_lon !== undefined
    ? cam.manual_lon : cam.lon);
  set("cam-alt", cam.manual_alt !== null && cam.manual_alt !== undefined
    ? cam.manual_alt : cam.alt);
  set("cam-geoid", cam.geoid);
  set("cam-heading", cam.heading);
  set("cam-tilt", cam.tilt);
  set("cam-takeoff-height", cam.takeoff_height_m);
  $("cam-datum").value = cam.manual_alt_datum || cam.alt_datum || "msl";
  $("cam-source").value = cam.source || "auto";
  camFormInitialized = true;
}

function renderGpsLine(cam, gps){
  const el = $("cam-gps");
  if (!el || !cam) return;
  gps = gps || cam.gps || {};
  if (!gps.checked_at) {
    el.className = "gpsline warn";
    el.textContent = "Checking camera GPS…";
    return;
  }
  if (!gps.available || !gps.connected || !gps.fix) {
    el.className = "gpsline error";
    let message;
    if (!gps.available) {
      message = "Camera GPS status unavailable. Check the GPS service.";
    } else if (!gps.connected || gps.age_s == null || gps.age_s > 5) {
      message = "No recent camera GPS data. Check that the GPS receiver is plugged in.";
    } else {
      message = "Camera GPS data received. Waiting for a satellite fix.";
    }
    el.textContent = [message, cam.position_warning ||
      (cam.position_source === "manual" ? "Using the saved manual camera site." : "")]
      .filter(Boolean).join(" ");
    return;
  }
  const manual = (cam.manual_lat !== null && cam.manual_lat !== undefined &&
                  cam.manual_lon !== null && cam.manual_lon !== undefined)
    ? fmt(cam.manual_lat, 6) + ", " + fmt(cam.manual_lon, 6)
    : null;

  if (cam.position_source === "gps") {
    el.className = "gpsline ok";
    el.textContent = "GPS fix \u00b7 " + (gps.sats_used || 0) + " sats \u00b7 " +
      fmt(cam.lat, 6) + ", " + fmt(cam.lon, 6) +
      (gps.age_s === null || gps.age_s === undefined ? "" :
        " \u00b7 " + Number(gps.age_s).toFixed(1) + " s ago") +
      " \u2014 camera site is live from GPS.";
    return;
  }
  if ((cam.source || "auto") === "manual") {
    el.className = "gpsline warn";
    el.textContent = "Manual camera site selected" +
      (manual ? " \u00b7 " + manual : " \u2014 enter latitude/longitude below") +
      ". GPS is ignored while this is set.";
    return;
  }
  el.className = "gpsline warn";
  el.textContent = cam.position_warning || "Waiting for a usable camera position.";
}

async function saveCameraForm(){
  const val = id => {
    const t = $(id).value.trim();
    return t === "" ? null : Number(t);
  };
  const body = {
    lat: val("cam-lat"),
    lon: val("cam-lon"),
    alt: val("cam-alt"),
    alt_datum: $("cam-datum").value,
    geoid: val("cam-geoid"),
    heading: val("cam-heading"),
    tilt: val("cam-tilt"),
    takeoff_height_m: val("cam-takeoff-height"),
    source: $("cam-source").value
  };
  const note = $("cam-note");
  try {
    const r = await fetch("/api/camera", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(body)
    });
    const j = await r.json();
    if (!j.ok) throw new Error(j.error || "save failed");
    camFormInitialized = true;
    note.className = "posnote ok";
    note.textContent = j.camera.position_source === "gps"
      ? "Camera site saved. GPS position is active."
      : (j.camera.source === "manual"
        ? "Camera site saved. Manual position is active."
        : (j.camera.ready
          ? "Camera site saved. Using manual coordinates until GPS has a fix."
          : "Saved, but latitude/longitude are incomplete."));
  } catch (e) {
    note.className = "posnote warn";
    note.textContent = "Camera site error: " + e.message;
  }
}

function pickMapDrone(s){
  const fixed = s.drones.filter(d => d.gps_fix);
  const current = fixed.find(d => d.active) || fixed[0];
  if (current) return current;
  const previous = s.drones.filter(d => d.last_valid_position)
    .sort((a,b) => b.last_valid_position.position_time - a.last_valid_position.position_time)[0];
  return previous ? {...previous, ...previous.last_valid_position} : null;
}

function niceStep(v){
  const p = Math.pow(10, Math.floor(Math.log10(Math.max(v, 1e-6))));
  const n = v / p;
  return (n <= 1 ? 1 : n <= 2 ? 2 : n <= 5 ? 5 : 10) * p;
}

/* ------------------------------------------------------------------ */
/* Three.js 3D scene: dark grid, camera model, drone marker            */
/* ------------------------------------------------------------------ */
const HAS_THREE = (typeof THREE !== "undefined" && typeof THREE.OrbitControls !== "undefined");

const mapState = {
  ready: false,
  scene: null, camera: null, renderer: null, controls: null, root: null,
  grid: null, ground: null, gridSize: 0, gridStep: 0,
  camModel: null, droneModel: null,
  los: null, drop: null, arc: null, ring: null,
  northArrow: null, eastArrow: null,
  nLabel: null, eLabel: null, camLabel: null, droneLabel: null, azLabel: null,
  hasData: false, lastGrid: 0
};

function mapMaterial(color, opts) {
  return new THREE.MeshStandardMaterial(Object.assign({
    color: color, roughness: 0.55, metalness: 0.25
  }, opts || {}));
}

function mapMesh(parent, geo, mat, x, y, z) {
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x || 0, y || 0, z || 0);
  parent.add(m);
  return m;
}

function mapLabel(text, color, worldScale) {
  const canvas = document.createElement("canvas");
  canvas.width = 512;
  canvas.height = 128;
  const ctx = canvas.getContext("2d");
  const texture = new THREE.CanvasTexture(canvas);
  texture.minFilter = THREE.LinearFilter;
  const material = new THREE.SpriteMaterial({
    map: texture, transparent: true, depthTest: false, depthWrite: false
  });
  const sprite = new THREE.Sprite(material);
  sprite.scale.set(worldScale, worldScale * 0.25, 1);
  sprite.setText = function (t, color2) {
    ctx.clearRect(0, 0, 512, 128);
    const px = t.length > 28 ? 26 : (t.length > 18 ? 32 : 40);
    ctx.font = "600 " + px + "px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.fillStyle = color2 || color;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(t, 256, 66);
    texture.needsUpdate = true;
  };
  sprite.setText(text, color);
  return sprite;
}

function buildCameraModel() {
  const g = new THREE.Group();
  const dark = mapMaterial(0x2d3e50, {roughness: 0.7});
  const white = mapMaterial(0xe9eef3, {roughness: 0.35, metalness: 0.05});
  const black = mapMaterial(0x0a0d12, {roughness: 0.28, metalness: 0.45});
  const glass = mapMaterial(0x061018, {roughness: 0.05, metalness: 0.9});
  const silver = mapMaterial(0x7f8fa0, {roughness: 0.35, metalness: 0.8});

  // four-leg tripod base
  for (let i = 0; i < 4; i++) {
    const a = Math.PI / 4 + i * Math.PI / 2;
    const leg = mapMesh(g, new THREE.BoxGeometry(0.12, 0.10, 0.95), dark,
      Math.sin(a) * 0.45, 0.06, Math.cos(a) * 0.45);
    leg.rotation.y = a;
  }
  mapMesh(g, new THREE.CylinderGeometry(0.24, 0.32, 0.20, 24), dark, 0, 0.14, 0);
  mapMesh(g, new THREE.CylinderGeometry(0.12, 0.12, 0.46, 16), silver, 0, 0.38, 0);

  // white egg-shaped lower body
  const bowl = mapMesh(g, new THREE.SphereGeometry(0.78, 32, 24), white, 0, 1.00, 0);
  bowl.scale.set(1, 1.18, 1);
  mapMesh(g, new THREE.CylinderGeometry(0.63, 0.73, 0.16, 32), white, 0, 1.62, 0);
  mapMesh(g, new THREE.CylinderGeometry(0.50, 0.62, 0.18, 32), black, 0, 1.74, 0);

  // black spherical camera head
  const head = mapMesh(g, new THREE.SphereGeometry(0.60, 32, 24), black, 0, 1.98, 0);
  head.scale.set(1, 0.96, 1);

  // lens housing, facing -Z (north at heading 0)
  const housing = mapMesh(g, new THREE.CylinderGeometry(0.30, 0.35, 0.22, 32), black, 0, 1.99, -0.56);
  housing.rotation.x = Math.PI / 2;
  const lens = mapMesh(g, new THREE.CircleGeometry(0.235, 32), glass, 0, 1.99, -0.685);
  lens.rotation.y = Math.PI;

  // small screws around the head
  for (const p of [[0.30, 2.10, -0.42], [-0.30, 2.10, -0.42],
                   [0.30, 1.84, -0.42], [-0.30, 1.84, -0.42]]) {
    mapMesh(g, new THREE.SphereGeometry(0.025, 8, 8), silver, p[0], p[1], p[2]);
  }
  return g;
}

function buildDroneModel() {
  const g = new THREE.Group();
  const body = mapMaterial(0x27313d, {roughness: 0.4, metalness: 0.5});
  const arm = mapMaterial(0x394657, {roughness: 0.5, metalness: 0.4});
  const rotor = new THREE.MeshBasicMaterial({
    color: 0x9fb6c9, transparent: true, opacity: 0.28, side: THREE.DoubleSide
  });

  mapMesh(g, new THREE.BoxGeometry(0.46, 0.13, 0.46), body, 0, 0, 0);
  for (const a of [Math.PI / 4, -Math.PI / 4]) {
    const armMesh = mapMesh(g, new THREE.BoxGeometry(1.15, 0.055, 0.075), arm, 0, 0, 0);
    armMesh.rotation.y = a;
  }
  for (const p of [[0.52, 0.52], [-0.52, 0.52], [0.52, -0.52], [-0.52, -0.52]]) {
    mapMesh(g, new THREE.CylinderGeometry(0.22, 0.22, 0.015, 24), rotor, p[0], 0.04, p[1]);
  }
  mapMesh(g, new THREE.SphereGeometry(0.045, 8, 8),
    new THREE.MeshBasicMaterial({color: 0xff3b4e}), 0.18, 0.02, -0.18);
  mapMesh(g, new THREE.SphereGeometry(0.035, 8, 8),
    new THREE.MeshBasicMaterial({color: 0x2ee6a8}), -0.18, 0.02, 0.18);
  return g;
}

function makeLine(color, count, dashed) {
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(count * 3), 3));
  const mat = dashed
    ? new THREE.LineDashedMaterial({
        color: color, dashSize: 1.4, gapSize: 0.9, transparent: true, opacity: 0.8
      })
    : new THREE.LineBasicMaterial({color: color, transparent: true, opacity: 0.9});
  const line = new THREE.Line(geo, mat);
  line.frustumCulled = false;
  return line;
}

function setLinePoints(line, pts) {
  const attr = line.geometry.attributes.position;
  for (let i = 0; i < pts.length; i++) {
    attr.setXYZ(i, pts[i][0], pts[i][1], pts[i][2]);
  }
  attr.needsUpdate = true;
  line.geometry.setDrawRange(0, pts.length);
  if (line.material.dashSize !== undefined) line.computeLineDistances();
}

function rebuildMapGrid(size, step) {
  if (mapState.grid && mapState.gridSize === size && mapState.gridStep === step) return;
  if (mapState.grid) {
    mapState.root.remove(mapState.grid);
    mapState.grid.geometry.dispose();
    mapState.grid.material.dispose();
  }
  if (mapState.ground) {
    mapState.root.remove(mapState.ground);
    mapState.ground.geometry.dispose();
    mapState.ground.material.dispose();
  }

  const divisions = Math.max(2, Math.round(size / step));
  const actual = step * divisions;
  const grid = new THREE.GridHelper(actual, divisions, 0x3b6f93, 0x16303f);
  grid.material.transparent = true;
  grid.material.opacity = 0.58;
  mapState.root.add(grid);

  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(actual, actual),
    new THREE.MeshBasicMaterial({
      color: 0x06111b, transparent: true, opacity: 0.55, depthWrite: false
    })
  );
  ground.rotation.x = -Math.PI / 2;
  ground.position.y = -0.04;
  mapState.root.add(ground);

  mapState.grid = grid;
  mapState.ground = ground;
  mapState.gridSize = actual;
  mapState.gridStep = step;

  const len = actual * 0.40;
  mapState.northArrow.position.set(0, 0.05, 0);
  mapState.northArrow.setLength(len, len * 0.10, len * 0.05);
  mapState.eastArrow.position.set(0, 0.05, 0);
  mapState.eastArrow.setLength(len, len * 0.10, len * 0.05);

  const labelScale = Math.max(6, actual * 0.045);
  mapState.nLabel.position.set(0, actual * 0.02 + 1.5, -len * 1.10);
  mapState.eLabel.position.set(len * 1.10, actual * 0.02 + 1.5, 0);
  for (const lbl of [mapState.nLabel, mapState.eLabel]) {
    lbl.scale.set(labelScale, labelScale * 0.25, 1);
  }
  mapState.camLabel.position.set(0, actual * 0.02 + 3.0, 0);

  mapState.scene.fog.density = 0.8 / Math.max(actual, 60);
  mapState.controls.minDistance = Math.max(4, actual * 0.08);
  mapState.controls.maxDistance = Math.max(100, actual * 4);
  $("map-scale").textContent = "GRID " + step + " m \u00b7 EAST / NORTH / UP";
}

function setMapView(dist, phi, theta, tx, ty, tz) {
  const target = mapState.controls.target;
  target.set(tx === undefined ? 0 : tx, ty === undefined ? 1.5 : ty, tz === undefined ? 0 : tz);
  mapState.camera.position.set(
    target.x + dist * Math.sin(phi) * Math.sin(theta),
    target.y + dist * Math.cos(phi),
    target.z + dist * Math.sin(phi) * Math.cos(theta)
  );
  mapState.camera.lookAt(target);
  mapState.controls.update();
}

function initMap3D() {
  if (mapState.ready || !HAS_THREE) return;
  const host = $("map3d");
  const w = host.clientWidth || 900;
  const h = host.clientHeight || 520;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x050b12);
  scene.fog = new THREE.FogExp2(0x050b12, 0.0014);

  const camera = new THREE.PerspectiveCamera(42, w / h, 0.1, 200000);
  const renderer = new THREE.WebGLRenderer({antialias: true, alpha: false});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(w, h);
  renderer.outputEncoding = THREE.sRGBEncoding;
  host.appendChild(renderer.domElement);

  const controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 4;
  controls.maxDistance = 100000;
  controls.maxPolarAngle = Math.PI * 0.495;
  controls.target.set(0, 1.5, 0);
  camera.position.set(45, 35, 45);
  controls.update();

  scene.add(new THREE.HemisphereLight(0x9fc3df, 0x050a10, 0.95));
  const key = new THREE.DirectionalLight(0xffffff, 0.9);
  key.position.set(30, 60, 20);
  scene.add(key);
  const rim = new THREE.DirectionalLight(0x4a90c2, 0.55);
  rim.position.set(-30, 25, -40);
  scene.add(rim);

  const root = new THREE.Group();
  scene.add(root);

  const camModel = buildCameraModel();
  root.add(camModel);
  const droneModel = buildDroneModel();
  droneModel.visible = false;
  root.add(droneModel);

  const los = makeLine(0x2ee6a8, 2, false);
  const drop = makeLine(0x9fb2c4, 2, true);
  const arc = makeLine(0xffc247, 73, false);
  los.visible = false;
  drop.visible = false;
  arc.visible = false;
  root.add(los);
  root.add(drop);
  root.add(arc);

  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.9, 1.25, 40),
    new THREE.MeshBasicMaterial({
      color: 0xffc247, transparent: true, opacity: 0.85, side: THREE.DoubleSide
    })
  );
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = 0.06;
  ring.visible = false;
  root.add(ring);

  const northArrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0.05, 0), 0.01, 0x7ab1dd, 0.005, 0.002
  );
  const eastArrow = new THREE.ArrowHelper(
    new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0.05, 0), 0.01, 0x5a93b8, 0.005, 0.002
  );
  northArrow.visible = false;
  eastArrow.visible = false;
  root.add(northArrow);
  root.add(eastArrow);

  const nLabel = mapLabel("N \u2191", "#b9d7ee", 10);
  const eLabel = mapLabel("E \u2192", "#9db9d2", 10);
  const camLabel = mapLabel("CAM", "#d8e6a6", 8);
  const droneLabel = mapLabel("", "#e8f0f8", 12);
  const azLabel = mapLabel("", "#ffc247", 8);
  for (const lbl of [nLabel, eLabel, camLabel]) root.add(lbl);
  droneLabel.visible = false;
  azLabel.visible = false;
  root.add(droneLabel);
  root.add(azLabel);

  Object.assign(mapState, {
    ready: true, scene, camera, renderer, controls, root,
    camModel, droneModel, los, drop, arc, ring,
    northArrow, eastArrow, nLabel, eLabel, camLabel, droneLabel, azLabel
  });

  window.addEventListener("resize", resizeMap3D);
  if (window.ResizeObserver) new ResizeObserver(resizeMap3D).observe(host);
  window.addEventListener("keydown", onMapKey);
  animateMap3D();
}

function resizeMap3D() {
  if (!mapState.ready) return;
  const host = $("map3d");
  const w = host.clientWidth || 900;
  const h = host.clientHeight || 520;
  mapState.renderer.setSize(w, h);
  mapState.camera.aspect = w / h;
  mapState.camera.updateProjectionMatrix();
}

function onMapKey(e) {
  if (!mapState.ready || $("orbit-stage").hidden) return;
  const tag = (document.activeElement || {}).tagName || "";
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
  const zoomIn = (e.key === "+" || e.key === "=");
  const zoomOut = (e.key === "-" || e.key === "_");
  const arrows = ["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown"];
  if (!zoomIn && !zoomOut && !arrows.includes(e.key)) return;
  e.preventDefault();
  const offset = new THREE.Vector3().subVectors(mapState.camera.position, mapState.controls.target);
  if (zoomIn || zoomOut) {
    const dist = offset.length() * (zoomIn ? 0.9 : 1.1);
    offset.setLength(Math.max(mapState.controls.minDistance,
      Math.min(mapState.controls.maxDistance, dist)));
  } else {
    const sph = new THREE.Spherical().setFromVector3(offset);
    if (e.key === "ArrowLeft") sph.theta -= 0.08;
    if (e.key === "ArrowRight") sph.theta += 0.08;
    if (e.key === "ArrowUp") sph.phi = Math.max(0.15, sph.phi - 0.06);
    if (e.key === "ArrowDown") sph.phi = Math.min(Math.PI * 0.49, sph.phi + 0.06);
    offset.setFromSpherical(sph);
  }
  mapState.camera.position.copy(mapState.controls.target).add(offset);
  mapState.camera.lookAt(mapState.controls.target);
  mapState.controls.update();
}

function animateMap3D() {
  requestAnimationFrame(animateMap3D);
  if (!mapState.ready || $("orbit-stage").hidden) return;
  mapState.controls.update();
  mapState.renderer.render(mapState.scene, mapState.camera);
}

function showMissingPosition(s, cam, d) {
    const link = s.receiver.link || {};
    let msg = "Waiting for a position relative to the camera.";
    if (!d && link.checked && link.e200_reachable == null && !link.connected) {
      msg = "E200 reachability unknown. Waiting for DroneID data.";
    } else if (!d && link.checked && !link.e200_reachable && !link.connected) {
      msg = "SDR not connected. Waiting for a verified E200 link.";
    } else if (!d && link.checked && !link.connected) {
      msg = "Receiver disconnected. Check the DroneID receiver service.";
    } else if (!d) {
      msg = s.receiver.ever_received
        ? "DroneID frames received. Waiting for drone coordinates."
        : "Waiting for the first DroneID frame.";
    }
    if (!cam.ready) msg += " Set the camera location in Camera site.";
    $("map-hud").dataset.state = "waiting";
    $("map-hud").textContent = msg;
}

let latestMapSnapshot = null;
const rangeRingRadii = [24, 35, 50, 75, 110, 160];
let rangeZoomIndex = 2;
function zoomRangeMap(step) {
  rangeZoomIndex = Math.max(0, Math.min(rangeRingRadii.length - 1, rangeZoomIndex + step));
  $("range-ring").setAttribute("r", rangeRingRadii[rangeZoomIndex]);
  $("range-zoom-out").disabled = rangeZoomIndex === 0;
  $("range-zoom-in").disabled = rangeZoomIndex === rangeRingRadii.length - 1;
  if (latestMapSnapshot) renderMap(latestMapSnapshot);
}
$("range-zoom-out").onclick = () => zoomRangeMap(-1);
$("range-zoom-in").onclick = () => zoomRangeMap(1);
function setMapMode(orbit) {
  $("orbit-stage").hidden = !orbit;
  $("range-map").toggleAttribute("hidden", orbit);
  $("orbit-btn").setAttribute("aria-pressed", String(orbit));
  $("flat-btn").setAttribute("aria-pressed", String(!orbit));
  if (latestMapSnapshot) renderMap(latestMapSnapshot);
  if (orbit) resizeMap3D();
}
$("flat-btn").onclick = () => setMapMode(false);
$("orbit-btn").onclick = () => setMapMode(true);

function renderMap(s) {
  latestMapSnapshot = s;
  if (!$("orbit-stage").hidden) {
    $("map-caption").textContent = "Camera to drone";
    drawMap3D(s);
    return;
  }
  const points = [];
  for (const drone of s.drones) {
    const rel = drone.relative || drone.last_valid_position?.relative;
    if (rel && Number.isFinite(rel.east_m) && Number.isFinite(rel.north_m))
      points.push({drone, rel});
  }
  const svg = [];
  const heading = s.camera?.heading;
  if (s.camera?.ready && Number.isFinite(heading)) {
    // Illustrate the configured site heading; live motor pose can differ.
    svg.push('<path transform="rotate('+heading+')" d="M0 0 L-74.7 -124.3 A145 145 0 0 1 74.7 -124.3 Z" fill="#233b46" fill-opacity=".65"><title>Configured camera heading</title></path>');
  }
  const metresPerRing = 20;
  const ringRadius = $("range-ring").r.baseVal.value;
  const unitsPerMetre = ringRadius / metresPerRing;
  const overlay = $("range-data").ownerSVGElement;
  const {width, height} = overlay.getBoundingClientRect();
  const view = overlay.viewBox.baseVal;
  const pixelsPerUnit = Math.min(width / view.width, height / view.height);
  if (pixelsPerUnit > 0) {
    const halfWidth = width / (2 * pixelsPerUnit);
    const halfHeight = height / (2 * pixelsPerUnit);
    const cornerRadius = Math.hypot(halfWidth, halfHeight);
    for (let ring = 1; ring * ringRadius <= cornerRadius; ring++) {
      const fraction = ring * ringRadius / cornerRadius;
      const x = halfWidth * fraction;
      const y = -halfHeight * fraction;
      svg.push('<text x="'+x+'" y="'+y+'" text-anchor="end" dominant-baseline="hanging">'+(ring * metresPerRing)+' m</text>');
    }
  }
  svg.push('<text x="0" y="-155" text-anchor="middle">N</text><text x="9" y="20">Camera</text>');
  for (const {drone,rel} of points) {
    const x = rel.east_m * unitsPerMetre, y = -rel.north_m * unitsPerMetre;
    const live = drone.active && drone.gps_fix;
    const name = esc(drone.description || drone.serial || "Drone");
    const anchor = x > 80 ? "end" : "start";
    svg.push('<g><title>'+name+(live ? '' : ' · last known')+'</title><circle cx="'+x+'" cy="'+y+'" r="6" fill="'+(live?'#42caff':'#191e24')+'" stroke="'+(live?'#42caff':'#d4dfe6')+'" stroke-width="2"/><text x="'+(x+(anchor==='end'?-10:10))+'" y="'+(y+4)+'" text-anchor="'+anchor+'">'+name+'</text></g>');
  }
  $("range-data").innerHTML = svg.join("");
  $("map-caption").textContent = "20 m per ring · north up";
  if (!points.length) showMissingPosition(s, s.camera || {}, mapDroneState);
  else {
    $("map-hud").dataset.state = points.some(p => p.drone.active && p.drone.gps_fix) ? "located" : "waiting";
    $("map-hud").textContent = "Filled markers show active fixes · hollow markers show last known positions";
  }
}

function updateMapScene(s) {
  const cam = s.camera || {};
  const d = mapDroneState;
  const rel = d && d.relative;
  const heading = (cam.heading === null || cam.heading === undefined)
    ? 0 : Number(cam.heading);

  mapState.camModel.rotation.y = -heading * Math.PI / 180;

  if (!rel) {
    rebuildMapGrid(100, 10);
    const camScale = 5;
    mapState.camModel.scale.setScalar(camScale);
    mapState.camLabel.position.set(0, 3.0 * camScale, 0);
    mapState.camLabel.scale.set(15, 3.75, 1);
    mapState.droneModel.visible = false;
    mapState.los.visible = false;
    mapState.drop.visible = false;
    mapState.arc.visible = false;
    mapState.ring.visible = false;
    mapState.droneLabel.visible = false;
    mapState.azLabel.visible = false;
    if (!mapState.hasData) setMapView(70, 0.92, Math.PI * 0.25, 0, 2, 0);
    showMissingPosition(s, cam, d);
    return;
  }

  const range = Math.max(rel.range_m, 1);
  const step = Math.max(5, niceStep(range / 8));
  const size = step * Math.max(10, Math.ceil(range * 2.5 / step));
  rebuildMapGrid(size, step);

  const camScale = Math.max(2, Math.min(20, range * 0.10));
  mapState.camModel.scale.setScalar(camScale);
  mapState.camLabel.position.set(0, 3.0 * camScale, 0);
  mapState.camLabel.scale.set(
    Math.max(8, mapState.gridSize * 0.045),
    Math.max(8, mapState.gridSize * 0.045) * 0.25, 1
  );

  const droneScale = Math.max(1.5, Math.min(18, range * 0.075));
  const lensRelative = Number.isFinite(rel.up_m);
  const droneY = lensRelative ? rel.up_m : d.height_agl;
  const heightKnown = Number.isFinite(droneY);
  const heightText = heightKnown
    ? droneY.toFixed(1) + (lensRelative ? " m relative to lens" : " m above takeoff")
    : "height unknown";
  const pos = new THREE.Vector3(rel.east_m, heightKnown ? droneY : 0, -rel.north_m);
  mapState.droneModel.visible = heightKnown;
  mapState.droneModel.position.copy(pos);
  mapState.droneModel.scale.setScalar(droneScale);

  const camHead = 1.62 * camScale;
  setLinePoints(mapState.los, [[0, camHead, 0], [pos.x, pos.y, pos.z]]);
  setLinePoints(mapState.drop, [[pos.x, pos.y, pos.z], [pos.x, 0.05, pos.z]]);
  mapState.los.visible = lensRelative;
  mapState.drop.visible = heightKnown;

  const arcR = Math.max(mapState.gridStep * 2.5, range * 0.35);
  const az = rel.azimuth_deg * Math.PI / 180;
  const arcPts = [];
  for (let i = 0; i <= 72; i++) {
    const a = az * i / 72;
    arcPts.push([arcR * Math.sin(a), 0.07, -arcR * Math.cos(a)]);
  }
  setLinePoints(mapState.arc, arcPts);
  mapState.arc.visible = rel.azimuth_deg > 1.0;

  mapState.ring.position.set(pos.x, 0.06, pos.z);
  const ringScale = Math.max(1.5, Math.min(6, range * 0.02));
  mapState.ring.scale.setScalar(ringScale);
  mapState.ring.visible = true;

  const labelScale = Math.max(8, mapState.gridSize * 0.045);
  mapState.droneLabel.visible = true;
  mapState.droneLabel.setText(
    d.serial + "   " + heightText,
    "#e8f0f8"
  );
  mapState.droneLabel.position.set(pos.x, pos.y + droneScale * 2.0, pos.z);
  mapState.droneLabel.scale.set(labelScale * 2.0, labelScale * 0.50, 1);

  if (rel.azimuth_deg > 1.0) {
    const mid = az / 2;
    mapState.azLabel.visible = true;
    mapState.azLabel.setText("AZ " + rel.azimuth_deg.toFixed(0) + "\u00b0", "#ffc247");
    mapState.azLabel.position.set(
      arcR * 1.10 * Math.sin(mid),
      mapState.gridSize * 0.02 + 1.5,
      -arcR * 1.10 * Math.cos(mid)
    );
    mapState.azLabel.scale.set(labelScale * 0.9, labelScale * 0.225, 1);
  } else {
    mapState.azLabel.visible = false;
  }

  $("map-hud").dataset.state = d.gps_fix && d.active ? "located" : "waiting";
  $("map-hud").textContent =
    (d.gps_fix && d.active ? "Drone position" : "Last known position") + " · " +
    ageText(Math.max(0, Date.now()/1000 - d.position_time)) + " ago · RNG " + rel.range_m.toFixed(0) + " m \u00b7 AZ " +
    rel.azimuth_deg.toFixed(0) + "\u00b0 \u00b7 EL " +
    (rel.elevation_deg === null || rel.elevation_deg === undefined
      ? "\u2014" : rel.elevation_deg.toFixed(1) + "\u00b0") + " · " + heightText;

  if (!mapState.hasData || mapState.lastGrid !== mapState.gridSize) {
    const dist = Math.max(range * 1.90, mapState.gridSize * 0.50, 50);
    setMapView(dist, 0.96, Math.PI * 0.25,
      pos.x * 0.50, Math.max(pos.y * 0.50, 2), pos.z * 0.50);
    mapState.lastGrid = mapState.gridSize;
  }
  mapState.hasData = true;
}

function drawMap3D(s) {
  const host = $("map3d");
  if (!host) return;
  if (!HAS_THREE) {
    host.innerHTML = '<div style="position:absolute;inset:0;display:grid;place-items:center;' +
      'color:#8ea3b8;font:12px ui-monospace,Menlo,monospace;text-align:center;padding:20px;">' +
      '3D engine not loaded.<br>Check /vendor/three.min.js and /vendor/OrbitControls.js</div>';
    $("map-hud").textContent = "WAITING FOR TELEMETRY \u00b7 model preview";
    return;
  }
  try {
    initMap3D();
    updateMapScene(s);
  } catch (e) {
    host.innerHTML = '<div style="position:absolute;inset:0;display:grid;place-items:center;' +
      'color:#ffc247;font:12px ui-monospace,Menlo,monospace;padding:20px;">' +
      '3D view error: ' + esc(e.message) + '</div>';
  }
}

let lastCamFrameSeq = -1;

function renderCameraPanel(s){
  const cl = s.camera_loop || {};
  const statusEl = $("cam-status");
  const msgEl = $("cam-message");
  statusEl.textContent = cl.status || "off";
  statusEl.className = /unavailable|error/i.test(cl.status || "") ? "warn" : "";
  msgEl.textContent = cl.message || "\u2014";

  const t = cl.target;
  if (t) {
    const bits = [];
    if (t.range_m !== null && t.range_m !== undefined) bits.push("RNG " + Number(t.range_m).toFixed(0) + " m");
    if (t.azimuth_deg !== null && t.azimuth_deg !== undefined) bits.push("AZ " + Number(t.azimuth_deg).toFixed(0) + "\u00b0");
    if (t.elevation_deg !== null && t.elevation_deg !== undefined) bits.push("EL " + Number(t.elevation_deg).toFixed(1) + "\u00b0");
    if (t.pan_error_deg !== null && t.pan_error_deg !== undefined) {
      bits.push("PAN " + (t.pan_error_deg >= 0 ? "+" : "") + Number(t.pan_error_deg).toFixed(0) + "\u00b0");
    }
    $("cam-target").textContent = bits.join(" \u00b7 ") || "\u2014";
  } else {
    $("cam-target").textContent = "\u2014";
  }

  const auto = $("cam-auto");
  if (document.activeElement !== auto) auto.checked = !!cl.enabled;
  const startBtn = $("cam-start");
  if (startBtn) {
    startBtn.textContent = cl.enabled ? "Stop detection" : "Start detection";
    startBtn.className = "camstart" + (cl.enabled ? " stop" : "");
  }

  const img = $("camfeed");
  const empty = $("camfeed-empty");
  if (cl.frame_seq && cl.frame_seq !== lastCamFrameSeq) {
    lastCamFrameSeq = cl.frame_seq;
    img.src = "/camera/frame.jpg?seq=" + cl.frame_seq + "&t=" + Date.now();
    img.style.display = "block";
    empty.style.display = "none";
  } else if (!cl.frame_seq) {
    img.style.display = "none";
    empty.style.display = "block";
    empty.textContent = cl.enabled ? "Waiting for camera frame\u2026" : "Camera loop off \u2014 no frame";
  }
}

function render(s){
  const present = s.present;
  const link = s.receiver.link || {};
  const hero = $("hero");
  let cls = "waiting", status, note;

  if (link.checked && !link.connected && !present && link.e200_reachable == null){
    status = "E200 connection unverified";
    note = "The reachability check is unavailable. Waiting for DroneID data.";
  } else if (link.checked && !link.connected && !present){
    cls = "offline";
    status = "SDR not connected";
    note = link.e200_reachable ? "E200 is reachable. Check the DroneID receiver service."
      : "No live E200 connection confirmed. Check receiver power and Ethernet.";
  } else if (present){
    cls = "detected";
    status = "DRONE DETECTED";
    note = s.active_count + " drone" + (s.active_count === 1 ? "" : "s") + " broadcasting DroneID right now.";
  } else if (s.receiver.ever_received){
    cls = "clear";
    status = "NO DRONE DETECTED";
    note = "No DroneID frames in the last " + s.timeout_s + " s.";
  } else if (link.connected){
    cls = "waiting";
    status = "WAITING FOR DRONE";
    note = "E200 connected" + (link.peer ? " from " + link.peer : "") +
           " \u2014 no DroneID frames yet. DJI drones broadcast only while motors spin.";
  } else if (link.checked && link.e200_reachable){
    cls = "waiting";
    status = "RECEIVER NOT CONNECTED";
    note = "E200 is reachable at " + link.e200_ip +
           ", but the receiver has no TCP link. Restart dji_receiver or the E200 detector.";
  } else if (link.checked){
    status = "E200 NOT CONNECTED";
    note = "No route to " + link.e200_ip +
           ". Restore the Mac's 192.168.1.100 address on the USB Ethernet adapter.";
  } else {
    status = "WAITING FOR DRONEID DATA";
    note = "Listening for the E200 feed on port " + link.port + ".";
  }

  hero.className = "hero " + cls;
  $("status").textContent = status;
  $("note").textContent = note;

  $("active").textContent = s.active_count;
  $("tracked").textContent = s.tracked_count;
  $("frames").textContent = s.receiver.messages;
  $("lastframe").textContent = s.receiver.last_msg_age_s === null ? "\u2014" : ageText(s.receiver.last_msg_age_s);
  $("timeout").textContent = s.timeout_s;
  renderCameraPanel(s);

  const dot = $("dot");
  if (link.connected){
    dot.className = "dot on";
  } else if (link.checked && link.e200_reachable){
    dot.className = "dot";
  } else if (link.checked && link.e200_reachable === false){
    dot.className = "dot off";
  } else {
    dot.className = "dot";
  }
  $("conn").textContent = link.connected
    ? "E200 connected \u00b7 " + (link.peer || "")
    : (link.e200_reachable
        ? "E200 up \u00b7 receiver disconnected"
        : (link.checked && link.e200_reachable == null ? "E200 connection unverified" : link.checked
            ? "SDR not connected"
            : "waiting for E200 on :" + link.port));

  mapDroneState = pickMapDrone(s);
  fillCameraForm(s.camera);
  renderGpsLine(s.camera, s.gps);

  const d = s.drones.find(x => x.active) || s.drones[0];
  const posIds = ["pos-lat","pos-lon","pos-alt","pos-agl","pos-range","pos-az",
                  "pos-el","pos-pan","pos-fix","pos-home","pos-pilot","pos-camheading"];
  if (!d){
    posIds.forEach(id => setPos(id, "\u2014"));
    $("pos-note").className = "posnote";
    $("pos-note").textContent = "No drone has been seen yet.";
  } else {
    const fix = !!d.gps_fix;
    const rel = d.relative || null;
    const cam = s.camera || {};
    setPos("pos-lat", fix ? fmt(d.latitude, 6) : "NO FIX", fix ? "" : "nofix");
    setPos("pos-lon", fix ? fmt(d.longitude, 6) : "NO FIX", fix ? "" : "nofix");
    setPos("pos-alt", (!fix || d.geodetic_altitude === null || d.geodetic_altitude === undefined)
      ? "\u2014" : fmt(d.geodetic_altitude, 1) + " m");
    setPos("pos-agl", d.height_agl === null || d.height_agl === undefined
      ? "\u2014" : fmt(d.height_agl, 1) + " m");
    setPos("pos-range", rel ? rel.range_m.toFixed(0) + " m" : "\u2014");
    setPos("pos-az", rel ? rel.azimuth_deg.toFixed(0) + "\u00b0" : "\u2014");
    setPos("pos-el", (rel && rel.elevation_deg !== null && rel.elevation_deg !== undefined)
      ? rel.elevation_deg.toFixed(1) + "\u00b0" : "\u2014");
    if (rel && rel.pan_delta_deg !== null && rel.pan_delta_deg !== undefined) {
      setPos("pos-pan", (rel.pan_delta_deg >= 0 ? "+" : "") +
        rel.pan_delta_deg.toFixed(0) + "\u00b0 " + rel.pan_direction);
    } else {
      setPos("pos-pan", cam.ready ? "set heading" : "set camera");
    }
    setPos("pos-home", llText(d.home_lat, d.home_lon));
    setPos("pos-pilot", llText(d.pilot_lat, d.pilot_lon));
    setPos("pos-camheading", (cam.heading === null || cam.heading === undefined)
      ? "\u2014" : Number(cam.heading).toFixed(0) + "\u00b0");
    setPos("pos-fix", fix ? "YES \u00b7 WGS84" : "NO FIX", fix ? "ok" : "nofix");

    const note = $("pos-note");
    if (fix && rel) {
      note.className = "posnote ok";
      note.textContent = "Relative to camera at " + fmt(cam.lat, 6) + ", " + fmt(cam.lon, 6) +
        " \u00b7 " + (d.active ? "live" : "last seen " + ageText(d.age_s) + " ago") +
        (rel.up_basis === "agl" ? " \u00b7 elevation uses measured lens height above takeoff" :
          rel.elevation_deg == null ? " \u00b7 elevation unknown: set lens height or absolute altitude" : "");
    } else if (fix) {
      note.className = "posnote warn";
      note.textContent = "Drone has a GPS fix. Enter the camera latitude/longitude above to compute range, azimuth, and pan delta.";
    } else {
      note.className = "posnote warn";
      note.textContent = d.last_valid_position
        ? "No current drone GPS fix. Last valid position received " +
          ageText(Math.max(0, Date.now()/1000 - d.last_valid_position.position_time)) + " ago."
        : "Waiting for a valid drone GPS position.";
    }
  }

  renderMap(s);

  const rows = $("rows");
  if (!s.drones.length){
    rows.innerHTML = '<tr><td colspan="8" class="empty">Waiting for DroneID data&hellip;</td></tr>';
  } else {
    rows.innerHTML = s.drones.map(d => {
      const coord = d.gps_fix
        ? ' <span class="mono" style="color:var(--dim)">' + fmt(d.latitude,5) + "," + fmt(d.longitude,5) + '</span>'
        : "";
      return '<tr>' +
        '<td><span class="tag ' + (d.active ? 'live' : 'lost') + '">' + (d.active ? 'LIVE' : 'LOST') + '</span></td>' +
        '<td class="mono">' + esc(d.serial) + coord + '</td>' +
        '<td>' + esc(d.description || d.transport || '\u2014') + '</td>' +
        '<td class="num">' + (d.rssi === null || d.rssi === undefined ? '\u2014' : d.rssi + ' dBm') + '</td>' +
        '<td class="num">' + freqText(d.frequency) + '</td>' +
        '<td class="num">' + fmt(d.height_agl,1) + ' m</td>' +
        '<td class="num">' + fmt(d.speed,1) + ' m/s</td>' +
        '<td class="num">' + ageText(d.age_s) + '</td>' +
      '</tr>';
    }).join("");
  }

  const ev = $("events");
  ev.innerHTML = s.events.length ? s.events.map(e =>
    '<li class="' + e.kind + '"><span class="k"></span><time>' + esc(e.wall) + '</time><span>' + esc(e.text) + '</span></li>'
  ).join("") : '<li><span class="k"></span><time>--:--:--</time><span>No events yet.</span></li>';
}

$("camform").addEventListener("submit", (e) => {
  e.preventDefault();
  saveCameraForm();
});
$("cam-source").addEventListener("change", () => {
  saveCameraForm();
});
$("cam-start").addEventListener("click", () => {
  $("cam-auto").checked = !$("cam-auto").checked;
  $("cam-auto").dispatchEvent(new Event("change"));
});
$("cam-auto").addEventListener("change", async () => {
  const enabled = $("cam-auto").checked;
  const msg = $("cam-message");
  msg.textContent = enabled ? "Starting camera loop\u2026" : "Stopping camera loop\u2026";
  try {
    const r = await fetch("/api/camera/auto", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({enabled: enabled})
    });
    const j = await r.json();
    if (!j.ok) throw new Error(j.error || "request failed");
    msg.textContent = enabled
      ? "Camera loop starting \u2014 waiting for the first frame."
      : "Camera loop stopped.";
  } catch (e) {
    msg.textContent = "Camera loop error: " + e.message;
    $("cam-auto").checked = !enabled;
  }
});
window.addEventListener("pagehide", () => {
  if ($("cam-auto") && $("cam-auto").checked) {
    const body = new Blob([JSON.stringify({enabled: false})], {type: "application/json"});
    if (navigator.sendBeacon) navigator.sendBeacon("/api/camera/auto", body);
  }
});
$("cam-lock").addEventListener("click", () => {
  const d = mapDroneState;
  if (d && d.relative) {
    $("cam-heading").value = d.relative.azimuth_deg.toFixed(1);
    saveCameraForm();
  } else {
    const note = $("cam-note");
    note.className = "posnote warn";
    note.textContent = "Need a drone GPS fix and a camera position first.";
  }
});

async function tick(){
  try{
    const r = await fetch("/api/state", {cache:"no-store"});
    render(await r.json());
  }catch(e){
    $("dot").className = "dot off";
    $("hero").className = "hero offline";
    $("status").textContent = "Dashboard server offline";
    $("note").textContent = "Reconnecting. Displaying the last received data.";
    $("conn").textContent = "dashboard server offline";
  }finally{
    setTimeout(tick, 500);
  }
}
tick();
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    state = None
    page = None
    camera_loop = None

    def log_message(self, fmt, *args):  # keep stdout quiet
        pass

    def _send(self, code, body, ctype):
        data = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def _serve_vendor(self, path):
        base = os.path.realpath(os.path.dirname(os.path.abspath(__file__)))
        full = os.path.realpath(os.path.join(base, path.lstrip("/")))
        if not full.startswith(base + os.sep) or not os.path.isfile(full):
            self._send(404, "not found\n", "text/plain")
            return
        with open(full, "rb") as f:
            data = f.read()
        self.send_response(200)
        self.send_header("Content-Type", "application/javascript; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "max-age=3600")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/setup", "/log"):
            self._send(200, self.page, "text/html; charset=utf-8")
        elif path.startswith("/vendor/"):
            self._serve_vendor(path)
        elif path == "/api/state":
            body = json.dumps(self.state.snapshot(), separators=(",", ":"))
            self._send(200, body, "application/json")
        elif path == "/camera/frame.jpg":
            with self.state.lock:
                frame = self.state.cam_loop_frame
            if not frame:
                self._send(404, "no frame\n", "text/plain")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(frame)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(frame)
        elif path == "/health":
            self._send(200, "ok\n", "text/plain")
        elif path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self._send(404, "not found\n", "text/plain")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path not in ("/api/camera", "/api/camera/auto"):
            self._send(404, "not found\n", "text/plain")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length else b"{}"
            data = json.loads(raw.decode("utf-8"))
            if path == "/api/camera":
                camera = self.state.set_camera(data)
                body = json.dumps({"ok": True, "camera": camera}, separators=(",", ":"))
            else:
                if self.camera_loop is None:
                    raise ValueError("camera loop not available")
                enabled = bool(data.get("enabled"))
                self.camera_loop.set_enabled(enabled)
                body = json.dumps({"ok": True, "enabled": enabled}, separators=(",", ":"))
            self._send(200, body, "application/json")
        except Exception as exc:
            body = json.dumps({"ok": False, "error": str(exc)}, separators=(",", ":"))
            self._send(400, body, "application/json")

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()


def main():
    ap = argparse.ArgumentParser(description="DroneID present/not-present dashboard")
    ap.add_argument("--http-port", type=int, default=8111)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--zmq", action="append", default=None,
                    help="ZMQ endpoint to subscribe to (repeatable). Default tcp://127.0.0.1:4221")
    ap.add_argument("--timeout", type=float, default=10.0,
                    help="Seconds without a frame before a drone is considered gone (default 10)")
    ap.add_argument("--receiver-port", type=int, default=52002,
                    help="Local TCP port of dji_receiver; 0 disables link detection (default 52002)")
    ap.add_argument("--e200-ip", default="192.168.1.10",
                    help="E200 address to probe for link health (default 192.168.1.10)")
    ap.add_argument("--gps-url", default="http://127.0.0.1:8120/api/gps",
                    help="GPS dashboard API (default http://127.0.0.1:8120/api/gps)")
    ap.add_argument("--gps-interval", type=float, default=1.0,
                    help="Seconds between GPS polls (default 1)")
    ap.add_argument("--viewer-url", default="http://127.0.0.1:8090",
                    help="Camera viewer base URL (default http://127.0.0.1:8090)")
    ap.add_argument("--detector-url", default="http://127.0.0.1:8100",
                    help="Camera detector base URL (default http://127.0.0.1:8100)")
    ap.add_argument("--camera-pan-rate", type=float, default=120.0,
                    help="Estimated pan degrees per second at speed 1.0 (default 120)")
    ap.add_argument("--camera-tilt-rate", type=float, default=40.0,
                    help="Estimated tilt degrees per second at speed 1.0 (default 40)")
    ap.add_argument("--camera-pan-sign", type=float, default=1.0,
                    help="Flip to -1 if SDR pointing pans the wrong way")
    ap.add_argument("--camera-tilt-sign", type=float, default=1.0,
                    help="Flip to -1 if SDR pointing tilts the wrong way")
    ap.add_argument("--camera-lat", "--observer-lat", dest="camera_lat",
                    type=float, default=None,
                    help="Camera/site latitude (WGS84)")
    ap.add_argument("--camera-lon", "--observer-lon", dest="camera_lon",
                    type=float, default=None,
                    help="Camera/site longitude (WGS84)")
    ap.add_argument("--camera-alt", "--observer-alt", dest="camera_alt",
                    type=float, default=None,
                    help="Camera altitude in metres (see --camera-alt-datum)")
    ap.add_argument("--camera-alt-datum", choices=("msl", "ellipsoid"), default="msl",
                    help="Camera altitude datum (default msl)")
    ap.add_argument("--geoid", type=float, default=None,
                    help="Geoid undulation N in metres (h = MSL + N)")
    ap.add_argument("--camera-heading", type=float, default=None,
                    help="Camera optical-axis heading in degrees from true north")
    ap.add_argument("--camera-tilt", type=float, default=None,
                    help="Camera tilt in degrees above horizon (default 0)")
    ap.add_argument("--dashboard-root", default="http://127.0.0.1:%d/" % int(os.environ.get("DASHBOARD_PORT", 55731)),
                    help="Wired Camera dashboard URL used by the camera panel and controls")
    ap.add_argument("--dashboard-embed", default=None,
                    help="Wired Camera compact/embed URL (default .../embed)")
    ap.add_argument("--camera-file", default=os.path.join(
                    os.path.dirname(os.path.abspath(__file__)), "camera_site.json"),
                    help="Where to persist the camera site (default camera_site.json)")
    ap.add_argument("--title", default="DroneID Presence Monitor")
    args = ap.parse_args()

    endpoints = args.zmq or ["tcp://127.0.0.1:4221"]
    camera = None
    if any(v is not None for v in (args.camera_lat, args.camera_lon, args.camera_alt,
                                   args.camera_heading, args.camera_tilt, args.geoid)):
        camera = {
            "lat": args.camera_lat,
            "lon": args.camera_lon,
            "alt": args.camera_alt,
            "alt_datum": args.camera_alt_datum,
            "geoid": args.geoid,
            "heading": args.camera_heading,
            "tilt": args.camera_tilt,
        }
    state = State(args.timeout, endpoints, args.title, args.receiver_port, camera,
                  args.camera_file, args.e200_ip)
    embed_url = args.dashboard_embed or args.dashboard_root.rstrip("/") + "/embed"
    embed_url += ("&" if "?" in embed_url else "?") + "v=%d" % int(time.time())
    page = (PAGE.replace("__TITLE__", args.title)
                .replace("__TIMEOUT__", str(args.timeout))
                .replace("__DASHBOARD_ROOT__", args.dashboard_root)
                .replace("__CONTROLLER_URL__", args.dashboard_root.rstrip("/") + "/controller")
                .replace("__DASHBOARD_EMBED__", embed_url))

    Handler.state = state
    Handler.page = page

    sub = Subscriber(state, endpoints)
    sub.start()

    link = None
    if args.receiver_port:
        link = LinkWatcher(state, args.receiver_port, args.e200_ip)
        link.start()

    gps_watcher = GpsWatcher(state, args.gps_url, args.gps_interval)
    gps_watcher.start()

    camera_loop = CameraLoop(state, args.dashboard_root)
    Handler.camera_loop = camera_loop
    camera_loop.start()

    server = ThreadingHTTPServer((args.bind, args.http_port), Handler)
    print("DroneID dashboard: http://%s:%d/" % (args.bind, args.http_port))
    print("ZMQ feed(s):       %s" % ", ".join(endpoints))
    print("Presence window:   %.1f s" % args.timeout)
    print("Camera pipeline:   viewer=%s  detector=%s" % (args.viewer_url, args.detector_url))
    print("GPS source:        %s" % args.gps_url)
    cam = state.camera_public()
    if cam.get("ready"):
        print("Camera site:       %.6f, %.6f  alt=%s %s  heading=%s" % (
            cam["lat"], cam["lon"], cam.get("alt"), cam.get("alt_datum"),
            cam.get("heading")))
    else:
        print("Camera site:       not set (use the web form or --camera-lat/lon)")
    print("Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        sub.stop_flag.set()
        if link:
            link.stop_flag.set()
        gps_watcher.stop_flag.set()
        camera_loop.stop_flag.set()
        camera_loop.set_enabled(False)
        server.server_close()


if __name__ == "__main__":
    main()
