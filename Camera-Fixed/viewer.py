#!/usr/bin/env python3
"""Local web viewer + CCTV-style hold-to-move PTZ for the camera at 192.168.1.2.

Video comes from ffmpeg pulling the RTSP stream (~15 fps, low latency).
Falls back to snapshot polling automatically if ffmpeg fails.

Run:   python3 viewer.py
Open:  http://127.0.0.1:8090
"""
import math
from pathlib import Path
import http.client
import hashlib, json, os, re, subprocess, threading, time, urllib.request, urllib.error
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs, quote
from camera_settings import MAX_TILT_DEG

from camera_env import camera_setting

IP = camera_setting("CAM_IP")
USER = camera_setting("CAM_USER")
PW = camera_setting("CAM_PASSWORD")
PROFILE = "protoken_ch0001"
PTZ = f"http://{IP}/onvif/ptz"
SNAP = f"http://{IP}/onvif/getsnapshot/?channel=1"
RTSP = f"rtsp://{quote(USER, safe='')}:{quote(PW, safe='')}@{IP}:554/1/1"
FFMPEG = os.path.expanduser("~/bin/ffmpeg")
PORT = int(os.environ.get("CAM_PORT", "8090"))
# 640 = lightest/snappiest (~630 KB/s @ 25fps), 800 = sharper (~1.3 MB/s), 960 = heaviest
WIDTH = int(os.environ.get("CAM_WIDTH", "640"))
HEARTBEAT_TIMEOUT = 0.7


def camera_error_message(error):
    if isinstance(error, urllib.error.HTTPError):
        if error.code in (401, 403):
            return "Camera rejected login. Use the camera admin password, not the Mac login password."
        return "Camera returned HTTP %s." % error.code
    return ("Cannot reach camera at %s. Check camera power, Ethernet cable, "
            "and the Mac Ethernet IPv4 address (192.168.1.100 / 255.255.255.0)." % IP)


# ---------------- digest auth with cached nonce ----------------
class Digest:
    def __init__(self):
        self.realm = self.nonce = None
        self.lock = threading.Lock()

    def refresh(self, uri):
        try:
            with urllib.request.urlopen(uri, timeout=5):
                pass
        except urllib.error.HTTPError as e:
            h = e.headers.get("WWW-Authenticate", "")
            m1 = re.search(r'realm="([^"]+)"', h)
            m2 = re.search(r'nonce="([^"]+)"', h)
            if m1 and m2:
                with self.lock:
                    self.realm, self.nonce = m1.group(1), m2.group(1)

    def header(self, method, uri):
        with self.lock:
            realm, nonce = self.realm, self.nonce
        if not realm:
            self.refresh(uri)
            with self.lock:
                realm, nonce = self.realm, self.nonce
        ha1 = hashlib.md5(f"{USER}:{realm}:{PW}".encode()).hexdigest()
        ha2 = hashlib.md5(f"{method}:{uri}".encode()).hexdigest()
        resp = hashlib.md5(f"{ha1}:{nonce}:{ha2}".encode()).hexdigest()
        return (f'Digest username="{USER}", realm="{realm}", nonce="{nonce}", '
                f'uri="{uri}", response="{resp}"')


DIGEST = Digest()


def http_get(uri):
    for attempt in (0, 1):
        req = urllib.request.Request(uri)
        req.add_header("Authorization", DIGEST.header("GET", uri))
        try:
            with urllib.request.urlopen(req, timeout=6) as r:
                return r.read()
        except urllib.error.HTTPError as e:
            if e.code == 401 and attempt == 0:
                DIGEST.refresh(uri)
                continue
            raise
    return None


# ---------------- video: ffmpeg RTSP -> MJPEG, snapshot fallback ----------------
class Frames:
    def __init__(self):
        self.jpeg = None
        self.seq = 0
        self.ts = 0.0
        self.last_rtsp = float("-inf")
        self.lock = threading.Lock()
        self.mode = "starting"
        self.last_error = None
        threading.Thread(target=self._ffmpeg_loop, daemon=True).start()
        threading.Thread(target=self._fallback_loop, daemon=True).start()

    def _publish(self, j, *, snapshot=False):
        with self.lock:
            now = time.monotonic()
            if snapshot and now - self.last_rtsp < 1.5:
                return
            if not snapshot:
                self.last_rtsp = now
            self.mode = "fallback" if snapshot else "ffmpeg"
            self.last_error = None
            self.jpeg = j
            self.seq += 1
            # Wall clock is shared across the viewer, detector and dashboard.
            self.ts = time.time()

    def _ffmpeg_loop(self):
        while True:
            try:
                self._run_ffmpeg()
            except Exception:
                pass
            time.sleep(1.0)

    def _run_ffmpeg(self):
        if not os.path.exists(FFMPEG):
            return
        cmd = [FFMPEG, "-hide_banner", "-loglevel", "error",
               "-rtsp_transport", "tcp", "-timeout", "3000000", "-fflags", "nobuffer",
               "-flags", "low_delay", "-probesize", "32", "-analyzeduration", "0",
               "-i", RTSP, "-an", "-vf", f"scale={WIDTH}:-2",
               "-q:v", "7", "-fps_mode", "passthrough", "-flush_packets", "1", "-f", "mjpeg", "pipe:1"]
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, bufsize=0)
        try:
            buf = b""
            while True:
                chunk = p.stdout.read(65536)
                if not chunk:
                    break
                buf += chunk
                if len(buf) > 4_000_000:
                    buf = buf[-1_000_000:]
                while True:
                    s = buf.find(b"\xff\xd8\xff")
                    if s < 0:
                        break
                    e = buf.find(b"\xff\xd9", s)
                    if e < 0:
                        break
                    self._publish(buf[s:e + 2])
                    buf = buf[e + 2:]
        finally:
            try:
                p.kill()
            except Exception:
                pass

    def _fallback_loop(self):
        retry_delay = 1.0
        while True:
            with self.lock:
                fresh = (time.monotonic() - self.last_rtsp) < 1.5
            if fresh:
                retry_delay = 1.0
                time.sleep(0.3)
                continue
            if self._poll_snapshot():
                retry_delay = 1.0
                time.sleep(0.12)
            else:
                time.sleep(retry_delay)
                retry_delay = min(15.0, retry_delay * 2)

    def _poll_snapshot(self):
        started = time.monotonic()
        try:
            image = http_get(SNAP)
            if not image or not (image.startswith(b"\xff\xd8\xff") and image.endswith(b"\xff\xd9")):
                message = "Camera snapshot endpoint returned no complete JPEG image."
            else:
                self._publish(image, snapshot=True)
                return True
        except (OSError, http.client.HTTPException) as error:
            message = camera_error_message(error)
        with self.lock:
            if self.last_rtsp <= started:
                self.last_error = message
        return False

    def snapshot(self):
        with self.lock:
            age = time.time() - self.ts if self.ts else None
            stale = age is None or age > 1.5
            mode = ("unavailable" if self.last_error else "stale") if stale and self.seq else self.mode
            if age is None and self.last_error:
                mode = "unavailable"
            return self.seq, self.jpeg, self.ts, mode, self.last_error

    def latest(self):
        with self.lock:
            return self.seq, self.jpeg


FRAMES = Frames()


# ---------------- PTZ ----------------
LAST_PTZ_ERROR = None


def soap(body, action):
    global LAST_PTZ_ERROR
    env = ('<?xml version="1.0" encoding="UTF-8"?>'
           '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope">'
           f'<s:Body>{body}</s:Body></s:Envelope>')
    for attempt in (0, 1):
        req = urllib.request.Request(PTZ, data=env.encode(), method="POST")
        req.add_header("Content-Type",
                       f'application/soap+xml; charset=utf-8; action="{action}"')
        req.add_header("Authorization", DIGEST.header("POST", PTZ))
        try:
            with urllib.request.urlopen(req, timeout=6) as r:
                LAST_PTZ_ERROR = None
                return r.status
        except urllib.error.HTTPError as e:
            if e.code == 401 and attempt == 0:
                DIGEST.refresh(PTZ)
                continue
            LAST_PTZ_ERROR = camera_error_message(e) if e.code in (401, 403) else "Camera PTZ returned HTTP %s" % e.code
            return e.code
        except Exception as error:
            LAST_PTZ_ERROR = camera_error_message(error)
            return None


def ptz_stop():
    return soap('<Stop xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
         f'<ProfileToken>{PROFILE}</ProfileToken><PanTilt>true</PanTilt>'
         '<Zoom>true</Zoom></Stop>',
         "http://www.onvif.org/ver20/ptz/wsdl/Stop")


def ptz_move(x, y, zoom=0.0, timeout=None):
    duration = "" if timeout is None else f"<Timeout>PT{timeout:.3f}S</Timeout>"
    return soap('<ContinuousMove xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
         f'<ProfileToken>{PROFILE}</ProfileToken><Velocity>'
         f'<PanTilt xmlns="http://www.onvif.org/ver10/schema" x="{x}" y="{y}"/>'
         f'<Zoom xmlns="http://www.onvif.org/ver10/schema" x="{zoom}"/>'
         f'</Velocity>{duration}</ContinuousMove>',
         "http://www.onvif.org/ver20/ptz/wsdl/ContinuousMove")


def ptz_goto(token):
    return soap('<GotoPreset xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
         f'<ProfileToken>{PROFILE}</ProfileToken>'
         f'<PresetToken>{token}</PresetToken></GotoPreset>',
         "http://www.onvif.org/ver20/ptz/wsdl/GotoPreset")


# Software ceiling for this stand. Home tilt is measured at the tracking preset.
TILT_RATE = float(os.environ.get("SDR_TILT_RATE", "40"))
HOME_PRESET = os.environ.get("TRACK_HOME_PRESET", "presetnum_0079")


def tilt_direction():
    try:
        if "SDR_TILT_SIGN" in os.environ:
            sign = float(os.environ["SDR_TILT_SIGN"])
        else:
            path = Path(__file__).parent / "detector/work/ptz_calibration.json"
            data = json.loads(path.read_text())
            if data.get("source") != "bidirectional-image-shift":
                return None
            sign = float(data["rate_v"])
        if math.isfinite(sign) and sign and 0 < TILT_RATE < 360:
            return math.copysign(1.0, sign)
    except (OSError, TypeError, KeyError, ValueError):
        pass
    return None


def home_tilt():
    try:
        project = Path(os.environ.get("RADAR_PROJECT", "~/Documents/Drone Radar V2")).expanduser()
        angle = float(json.loads((project / "camera_site.json").read_text())["tilt"])
        if -90 <= angle < MAX_TILT_DEG:
            return angle
    except (OSError, TypeError, ValueError, KeyError):
        pass
    return None


class Hold:
    def __init__(self):
        self.moving = False
        self.beat = 0.0
        self.dir = None
        self.tilt = None
        self.velocity = 0.0
        self.home_settles_at = 0.0
        self.stamp = time.monotonic()
        self.limit_message = None
        self.lock = threading.Lock()
        threading.Thread(target=self._watchdog, daemon=True).start()

    def _advance(self):
        now = time.monotonic()
        if self.tilt is not None:
            self.tilt = max(-90, min(90, self.tilt + self.velocity * (now - self.stamp)))
        self.stamp = now

    def start(self, x, y, zoom):
        with self.lock:
            self._advance()
            if not all(math.isfinite(v) and abs(v) <= 1 for v in (x, y, zoom)):
                self._stop_locked()
                return 400
            if time.monotonic() < self.home_settles_at:
                self.limit_message = "Waiting for home preset to settle"
                return 409
            sign = tilt_direction() if y else 1
            velocity = y * sign * TILT_RATE if sign is not None else 0
            if sign is None or (velocity > 0 and (self.tilt is None or self.tilt >= MAX_TILT_DEG - 1)):
                self._stop_locked()
                self.limit_message = ("Tilt direction unknown" if sign is None else
                                      "Upward tilt blocked: set the measured home tilt and recall the home preset"
                                      if self.tilt is None else "Upper tilt limit reached")
                return 409
            same = self.moving and self.dir == (x, y, zoom)
            self.moving, self.beat, self.dir = True, time.time(), (x, y, zoom)
            self.limit_message = None
            if not same:
                # Bound an upward command on the device as well as in the watchdog.
                timeout = (MAX_TILT_DEG - self.tilt) / velocity if velocity > 0 else None
                status = ptz_move(x, y, zoom, timeout)
                if status not in (200, 204):
                    self.dir = None
                    self.tilt = None
                    self._stop_locked()
                else:
                    self.velocity = velocity
                    if velocity < 0:
                        self.stamp = time.monotonic()
                return status
            return 204

    def goto(self, token):
        with self.lock:
            angle = home_tilt() if token == HOME_PRESET else None
            if angle is None:
                self.limit_message = "Preset blocked: set the measured home tilt below 85 degrees"
                return 409
            if self._stop_locked() not in (200, 204):
                return 502
            status = ptz_goto(token)
            self.tilt = angle if status in (200, 204) else None
            self.home_settles_at = time.monotonic() + max(0.0, float(os.getenv("TRACK_HOME_SETTLE", "1.6")))
            self.limit_message = None
            return status

    def heartbeat(self):
        with self.lock:
            if self.moving:
                self.beat = time.time()

    def stop(self):
        with self.lock:
            return self._stop_locked()

    def _stop_locked(self):
        self._advance()
        if time.monotonic() < self.home_settles_at:
            self.tilt = None
            self.home_settles_at = 0.0
        status = ptz_stop()
        if self.velocity > 0:
            self._advance()
        self.velocity = 0.0
        if status not in (200, 204):
            self.tilt = None
        # An unconfirmed stop stays armed for the watchdog to retry.
        self.moving = status != 200 and status != 204
        self.dir = None
        self.beat = 0.0
        return status

    def _watchdog(self):
        while True:
            time.sleep(0.05)
            with self.lock:
                self._advance()
                at_limit = self.velocity > 0 and self.tilt is not None and self.tilt >= MAX_TILT_DEG - 1
                if at_limit:
                    self.limit_message = "Upper tilt limit reached"
                if self.moving and (at_limit or time.time() - self.beat > HEARTBEAT_TIMEOUT):
                    self._stop_locked()


HOLD = Hold()


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>Camera 192.168.1.2</title>
<style>
 body{margin:0;background:#111;color:#eee;font:14px system-ui,-apple-system,sans-serif;
      display:flex;flex-wrap:wrap;gap:16px;padding:16px;justify-content:center}
 #vid{max-width:min(960px,92vw);border-radius:8px;background:#000;display:block;transform:rotate(180deg)}
 .panel{display:flex;flex-direction:column;gap:10px;width:240px}
 .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
 button{background:#242424;color:#eee;border:1px solid #3a3a3a;border-radius:8px;
        padding:14px 0;font-size:16px;cursor:pointer;user-select:none;
        -webkit-user-select:none;touch-action:none}
 button:hover{background:#333}
 button.on{background:#3f6fd8;border-color:#5b8cff}
 .row{display:flex;gap:6px} .row button{flex:1}
 h3{margin:4px 0 0;font-size:11px;letter-spacing:.08em;color:#888;text-transform:uppercase}
 select{background:#242424;color:#eee;border:1px solid #3a3a3a;border-radius:8px;padding:9px}
 .ctl{display:flex;align-items:center;gap:8px;font-size:12px;color:#aaa}
 input[type=range]{flex:1}
 .hint{font-size:11px;color:#666;line-height:1.4}
</style></head><body>
<div><img id="vid" src="/stream.mjpg">
 <div class="ctl" style="margin-top:8px">Speed
  <input id="spd" type="range" min="0.05" max="0.8" step="0.05" value="0.15">
  <span id="spdv">0.15</span></div>
 <div class="hint">Hold a button to move, release to stop. Short taps = tiny nudges.
 Arrow keys work too.</div>
</div>
<div class="panel">
 <h3>Pan / Tilt</h3>
 <div class="pad">
  <button data-x="-1" data-y="1">&#8598;</button><button data-x="0" data-y="1">&#9650;</button><button data-x="1" data-y="1">&#8599;</button>
  <button data-x="-1" data-y="0">&#9664;</button><button id="stopbtn">&#9632;</button><button data-x="1" data-y="0">&#9654;</button>
  <button data-x="-1" data-y="-1">&#8601;</button><button data-x="0" data-y="-1">&#9660;</button><button data-x="1" data-y="-1">&#8600;</button>
 </div>
 <h3>Zoom</h3>
 <div class="row"><button data-z="1">Zoom +</button><button data-z="-1">Zoom &minus;</button></div>
 <h3>Presets</h3>
 <div class="row"><button id="go">Home preset</button><button id="snap">Snapshot</button></div>
 <div id="limit" role="status">Upper tilt limit: 85°. Set the measured home tilt in Camera Site before starting.</div>
</div>
<script>
const spd=document.getElementById('spd'), spdv=document.getElementById('spdv');
spd.oninput=()=>spdv.textContent=Number(spd.value).toFixed(2);
let beat=null;
async function command(url){
  try{
    const response=await fetch(url);
    document.getElementById('limit').textContent=response.ok ? 'Upper tilt limit: 85°' : response.statusText;
  }catch{document.getElementById('limit').textContent='Camera command failed'}
}
function startMove(x,y,z){
  const s=spd.value;
  command(`/ptz?c=start&x=${x}&y=${y}&z=${z}&s=${s}`);
  clearInterval(beat);
  beat=setInterval(()=>fetch('/ptz?c=beat'),250);
}
function stopMove(){clearInterval(beat);beat=null;fetch('/ptz?c=stop');}
function bind(el,x,y,z){
  el.addEventListener('pointerdown',e=>{e.preventDefault();el.classList.add('on');startMove(x,y,z);});
  ['pointerup','pointerleave','pointercancel'].forEach(ev=>
    el.addEventListener(ev,()=>{el.classList.remove('on');stopMove();}));
}
document.querySelectorAll('[data-x]').forEach(b=>bind(b,b.dataset.x,b.dataset.y,0));
document.querySelectorAll('[data-z]').forEach(b=>bind(b,0,0,b.dataset.z));
document.getElementById('stopbtn').onclick=stopMove;
document.getElementById('go').onclick=()=>command('/goto');
document.getElementById('snap').onclick=()=>window.open('/snap','_blank');
document.addEventListener('keydown',e=>{
  const m={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,1],ArrowDown:[0,-1]};
  if(m[e.key]&&!e.repeat){e.preventDefault();startMove(m[e.key][0],m[e.key][1],0);}
});
document.addEventListener('keyup',e=>{
  if(['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(e.key))stopMove();
});
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def do_POST(self):
        if self.path != "/zoom-wide":
            return self.send_error(404)
        # ONVIF generic absolute zoom uses 0 for the widest field of view.
        # Omitting PanTilt preserves the heading and tilt set by the home preset.
        with HOLD.lock:
            status = soap(
                '<AbsoluteMove xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
                f'<ProfileToken>{PROFILE}</ProfileToken><Position>'
                '<Zoom xmlns="http://www.onvif.org/ver10/schema" x="0" '
                'space="http://www.onvif.org/ver10/tptz/ZoomSpaces/PositionGenericSpace"/>'
                '</Position></AbsoluteMove>',
                'http://www.onvif.org/ver20/ptz/wsdl/AbsoluteMove')
        if status not in (200, 204):
            return self.send_error(502, "Camera did not acknowledge maximum zoom out")
        self.send_response(200)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)

        if u.path == "/":
            b = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
            return

        if u.path == "/snap":
            seq, j, published, mode, error = FRAMES.snapshot()
            if j is None or mode in ("unavailable", "stale"):
                message = error or ("Waiting for first camera image." if j is None
                                    else "Camera stopped supplying fresh images.")
                body = message.encode("utf-8")
                self.send_response(502 if error else 503)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("X-Frame-Id", str(seq) if seq else str(published))
            self.send_header("X-Frame-Time", str(published))
            self.send_header("X-Frame-Age", "%.3f" % max(0.0, time.time() - published))
            self.send_header("Content-Length", str(len(j)))
            self.end_headers()
            self.wfile.write(j)
            return

        if u.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache, no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            last = -1
            try:
                while True:
                    seq, j = FRAMES.latest()
                    if j is None or seq == last:
                        time.sleep(0.004)
                        continue
                    last = seq
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: " + str(len(j)).encode() +
                                     b"\r\n\r\n" + j + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                return

        if u.path == "/ptz":
            c = (q.get("c", ["stop"])[0]).lower()
            status = 204
            if c == "start":
                x = float(q.get("x", ["0"])[0])
                y = float(q.get("y", ["0"])[0])
                z = float(q.get("z", ["0"])[0])
                s = float(q.get("s", ["0.15"])[0])
                status = HOLD.start(x * s, y * s, z * s)
                if status == 409:
                    return self.send_error(409, HOLD.limit_message)
            elif c == "beat":
                HOLD.heartbeat()
            else:
                status = HOLD.stop()
            if status not in (200, 204):
                return self.send_error(502, LAST_PTZ_ERROR or "Camera did not acknowledge PTZ command")
            self.send_response(204)
            self.end_headers()
            return

        if u.path == "/status":
            seq, j, published, mode, error = FRAMES.snapshot()
            info = {"mode": mode, "width": WIDTH,
                    "frames_published": seq,
                    "frame_age_s": round(time.time() - published, 3) if published else None,
                    "frame_kb": round(len(j) / 1024, 1) if j else None}
            info["error"] = error
            info["ptz_error"] = HOLD.limit_message or LAST_PTZ_ERROR
            info["tilt_limit_deg"] = MAX_TILT_DEG
            b = json.dumps(info).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
            return

        if u.path == "/goto":
            status = HOLD.goto(q.get("t", [HOME_PRESET])[0])
            if status == 409:
                return self.send_error(409, HOLD.limit_message)
            if status not in (200, 204):
                return self.send_error(502, LAST_PTZ_ERROR or "Camera did not acknowledge preset")
            self.send_response(204)
            self.end_headers()
            return

        self.send_error(404)


if __name__ == "__main__":
    print(f"Viewer -> http://127.0.0.1:{PORT}  (Ctrl+C to stop)")
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
