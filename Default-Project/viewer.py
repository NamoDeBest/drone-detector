#!/usr/bin/env python3
"""Local web viewer + CCTV-style hold-to-move PTZ for the camera at 192.168.1.2.

Video comes from ffmpeg pulling the RTSP stream (~15 fps, low latency).
Falls back to snapshot polling automatically if ffmpeg fails.

Run:   python3 viewer.py
Open:  http://127.0.0.1:8090
"""
import hashlib, json, os, re, subprocess, threading, time, urllib.request, urllib.error
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs, quote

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


# ---------------- digest auth with cached nonce ----------------
class Digest:
    def __init__(self):
        self.realm = self.nonce = None
        self.lock = threading.Lock()

    def refresh(self, uri):
        try:
            urllib.request.urlopen(uri, timeout=5)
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
        while True:
            with self.lock:
                fresh = (time.monotonic() - self.last_rtsp) < 1.5
            if fresh:
                time.sleep(0.3)
                continue
            try:
                j = http_get(SNAP)
                if j:
                    self._publish(j, snapshot=True)
            except Exception:
                pass
            time.sleep(0.12)

    def snapshot(self):
        with self.lock:
            return self.seq, self.jpeg, self.ts, self.mode

    def latest(self):
        with self.lock:
            return self.seq, self.jpeg


FRAMES = Frames()


# ---------------- PTZ ----------------
def soap(body, action):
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
                return r.status
        except urllib.error.HTTPError as e:
            if e.code == 401 and attempt == 0:
                DIGEST.refresh(PTZ)
                continue
            return e.code
        except Exception:
            return None


def ptz_stop():
    return soap('<Stop xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
         f'<ProfileToken>{PROFILE}</ProfileToken><PanTilt>true</PanTilt>'
         '<Zoom>true</Zoom></Stop>',
         "http://www.onvif.org/ver20/ptz/wsdl/Stop")


def ptz_move(x, y, zoom=0.0):
    return soap('<ContinuousMove xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
         f'<ProfileToken>{PROFILE}</ProfileToken><Velocity>'
         f'<PanTilt xmlns="http://www.onvif.org/ver10/schema" x="{x}" y="{y}"/>'
         f'<Zoom xmlns="http://www.onvif.org/ver10/schema" x="{zoom}"/>'
         '</Velocity></ContinuousMove>',
         "http://www.onvif.org/ver20/ptz/wsdl/ContinuousMove")


def ptz_goto(token):
    return soap('<GotoPreset xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
         f'<ProfileToken>{PROFILE}</ProfileToken>'
         f'<PresetToken>{token}</PresetToken></GotoPreset>',
         "http://www.onvif.org/ver20/ptz/wsdl/GotoPreset")


class Hold:
    def __init__(self):
        self.moving = False
        self.beat = 0.0
        self.dir = None
        self.lock = threading.Lock()
        threading.Thread(target=self._watchdog, daemon=True).start()

    def start(self, x, y, zoom):
        with self.lock:
            same = self.moving and self.dir == (x, y, zoom)
            self.moving, self.beat, self.dir = True, time.time(), (x, y, zoom)
            if not same:
                return ptz_move(x, y, zoom)
            return 204

    def heartbeat(self):
        with self.lock:
            if self.moving:
                self.beat = time.time()

    def stop(self):
        with self.lock:
            return self._stop_locked()

    def _stop_locked(self):
        status = ptz_stop()
        # An unconfirmed stop stays armed for the watchdog to retry.
        self.moving = status != 200 and status != 204
        self.dir = None
        self.beat = 0.0
        return status

    def _watchdog(self):
        while True:
            time.sleep(0.2)
            with self.lock:
                if self.moving and time.time() - self.beat > HEARTBEAT_TIMEOUT:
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
 <select id="preset"><option value="watching">watching</option>
  <option value="auto scan">auto scan</option><option value="auto cruise">auto cruise</option>
  <option value="turn on ir led">IR on</option><option value="turn off ir led">IR off</option>
  <option value="pattern">pattern</option></select>
 <div class="row"><button id="go">Go to</button><button id="snap">Snapshot</button></div>
</div>
<script>
const spd=document.getElementById('spd'), spdv=document.getElementById('spdv');
spd.oninput=()=>spdv.textContent=Number(spd.value).toFixed(2);
let beat=null;
function startMove(x,y,z){
  const s=spd.value;
  fetch(`/ptz?c=start&x=${x}&y=${y}&z=${z}&s=${s}`);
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
document.getElementById('go').onclick=()=>fetch('/goto?t='+encodeURIComponent(document.getElementById('preset').value));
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
            seq, j, published, _ = FRAMES.snapshot()
            if j is None:
                j = http_get(SNAP)
                published = time.time()
            if not j:
                self.send_error(502)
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
            elif c == "beat":
                HOLD.heartbeat()
            else:
                status = HOLD.stop()
            if status not in (200, 204):
                return self.send_error(502, "Camera did not acknowledge PTZ command")
            self.send_response(204)
            self.end_headers()
            return

        if u.path == "/status":
            seq, j, published, mode = FRAMES.snapshot()
            info = {"mode": mode, "width": WIDTH,
                    "frames_published": seq,
                    "frame_age_s": round(time.time() - published, 3) if published else None,
                    "frame_kb": round(len(j) / 1024, 1) if j else None}
            b = json.dumps(info).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
            return

        if u.path == "/goto":
            with HOLD.lock:
                status = ptz_goto(q.get("t", ["watching"])[0])
            if status not in (200, 204):
                return self.send_error(502, "Camera did not acknowledge preset")
            self.send_response(204)
            self.end_headers()
            return

        self.send_error(404)


if __name__ == "__main__":
    print(f"Viewer -> http://127.0.0.1:{PORT}  (Ctrl+C to stop)")
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
