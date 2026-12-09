# ONVIF Camera — 192.168.1.2

Local control + viewing for the IP camera. Everything runs on this Mac; no cloud.

---

## 1. The camera

| Item | Value |
|---|---|
| IP | `192.168.1.2` |
| Manufacturer / Model | IPC Professional / IPCamera |
| Firmware | ONVIF_V3.2.0.20200610 (gSOAP 2.8, HiSilicon `hisi`, Hikvision-derived ONVIF stack) |
| Serial | ID0602181091491600050701 |
| UUID | `21647a47-1787-49f8-8406-3cda6d95a005` |
| Login | **`admin` / `<camera-password>`** (HTTP **Digest** auth) |
| ONVIF device service | `http://192.168.1.2/onvif/device_service` |
| Ports | 80 (web/ONVIF), 443, **554 (RTSP)**, 1935 (RTMP/Flash), 3001 |
| Profiles | Profile S + G, PTZ, events, imaging, recording, replay |

**Streams (H.264):**

| Purpose | URL |
|---|---|
| Main 1080p @25 | `rtsp://admin:<encoded-camera-password>@192.168.1.2:554/1/1` |
| Sub 704×576 | `rtsp://admin:<encoded-camera-password>@192.168.1.2:554/1/2` |
| Third 352×288 | `rtsp://admin:<encoded-camera-password>@192.168.1.2:554/1/3` |
| Snapshot (JPEG) | `http://192.168.1.2/onvif/getsnapshot/?channel=1` |

Audio: PCMA/8000 mono on the same RTSP session.
ONVIF profile tokens: `protoken_ch0001` (1080p), `protoken_ch0002`, `protoken_ch0003`.

> ⚠️ The password contains `@`, so in URLs it must be written `%40`.

---

## 2. Network setup (IMPORTANT)

The camera has a **static IP `192.168.1.2`** and runs **no DHCP server**. It is plugged
into the Mac's **USB Ethernet adapter `en7`** ("USB 10/100 LAN").

That adapter must be on the same subnet, otherwise nothing reaches the camera:

```bash
sudo ifconfig en7 inet 192.168.1.100 netmask 255.255.255.0 up
```

This is **temporary** (lost on unplug/reboot). To make it permanent, set
System Settings → Network → USB 10/100 LAN → IPv4 manually (`192.168.1.100` / `255.255.255.0`).

**Revert when finished** (so the adapter works on normal DHCP networks again):

```bash
sudo ipconfig set en7 DHCP
```

Diagnostics:
```bash
ping -c 3 192.168.1.2
arp -a | grep 192.168.1        # should show a MAC, e.g. 3c:da:6d:95:a0:05
```

---

## 3. Files on this computer

```
/Users/namo/Documents/Default Project/
├── viewer.py     # local web UI: video + hold-to-move PTZ   ← main tool
├── camctl.py     # CLI for PTZ / presets / snapshots
└── README.md     # this file

~/bin/ffmpeg      # ffmpeg 9.1 (arm64), 27 MB, used by viewer.py
```

`ffmpeg` was downloaded from `https://ffmpeg.martin-riedl.de` (arm64 build).
It is **not** on `PATH`; call it as `~/bin/ffmpeg`.

---

## 4. Quick start

```bash
cd "/Users/namo/Documents/Default Project"
python3 viewer.py
```
Then open <http://127.0.0.1:8090>

Optional tuning via env vars:
```bash
CAM_WIDTH=640 python3 viewer.py     # lightest / snappiest (~630 KB/s @25fps)
CAM_WIDTH=800 python3 viewer.py     # sharper (~1.3 MB/s)
CAM_WIDTH=960 python3 viewer.py     # heaviest
CAM_PORT=8091 python3 viewer.py     # different port
```

Stop it with Ctrl+C, or `lsof -ti tcp:8090 | xargs kill`.

### viewer.py page
- Live video (ffmpeg → MJPEG, native **25 fps**)
- **Hold** an arrow to move, release to stop (CCTV joystick style); arrow keys too
- Speed slider (default 0.15) — lower = slower/precise
- Zoom +/−, preset jump (`watching`, `auto scan`, `auto cruise`, IR on/off, `pattern`)
- Snapshot button opens a full-res JPEG

### viewer.py HTTP endpoints
| Path | Purpose |
|---|---|
| `GET /` | control page |
| `GET /stream.mjpg` | MJPEG stream |
| `GET /snap` | latest full JPEG |
| `GET /status` | JSON: mode (`ffmpeg`/`fallback`), width, frames, frame age |
| `GET /ptz?c=start&x=-1&y=0&z=0&s=0.15` | begin move (x/y/z = -1..1, s = speed) |
| `GET /ptz?c=beat` | heartbeat (browser sends every 250 ms while held) |
| `GET /ptz?c=stop` | stop motor |
| `GET /goto?t=watching` | go to preset |

Safety: a watchdog stops the motor if no heartbeat for **0.7 s**, so the camera can't
keep spinning if the tab closes.

### camctl.py (CLI)
```bash
python3 camctl.py left|right|up|down [speed] [seconds]
python3 camctl.py stop
python3 camctl.py zoom in|out [speed]
python3 camctl.py goto watching
python3 camctl.py save gate          # save current position as preset
python3 camctl.py status
python3 camctl.py snapshot out.jpg
```

---

## 5. Measured performance (do not re-investigate)

Snapshot endpoint (JPEG) — this is the camera's ceiling:

| Method | Result |
|---|---|
| Plain auth round-trip per frame | ~300 ms/frame (2 HTTP requests) |
| Digest nonce cached, preemptive | **~174 ms/frame** |
| 3 parallel fetchers | **~8.3 fps** total |

RTSP via ffmpeg — much better, native **25 fps**:

| Width / q | fps | Bandwidth |
|---|---|---|
| 640 / q7 | 25.1 | ~630 KB/s |
| 800 / q6 | 23.0 | ~1.3 MB/s |
| 960 / q5 | 25.7 | ~2.6 MB/s |

Notes:
- `-r 15` on the ffmpeg output caps fps (14 fps observed) — **use `-fps_mode passthrough` instead**.
- First frame after starting ffmpeg takes ~0.7–1.5 s (RTSP handshake). Steady state is fine.
- `sips` is too slow for per-frame downscaling (~470 ms). No `cv2`, no `av`, no `PIL` on this Mac.

---

## 6. Known issues / next steps

1. **Reported lag** — user still found 14 fps "very laggy". Targeted command→visible-change
   latency measurement was **not completed** (a test script broke on nonce handling; see §7).
   Next step: finish that measurement, then decide between lower width, WebRTC, or accepting
   camera-side latency. Camera-side RTSP buffering is the prime suspect.
2. **Camera clock is wrong** (`2026/07/23` vs real date, ~4 months behind) and is burned into
   the video OSD. Fix with ONVIF `SetSystemDateAndTime` (DateTimeType=Manual).
3. **PTZ position read-back unsupported** — `GetStatus` returns empty; moves are relative only,
   so nothing can report where the camera is pointing.
4. Browser playback requires this local proxy; the camera's own web UI video needs **Flash**
   (dead). Its `Configuration` tab still works for settings.
5. Optional: add TLS/`H.264 copy` passthrough + MSE for lower latency than MJPEG.

---

## 7. Gotchas learned the hard way

- **Wrong passwords lock the camera** for ~212 s:
  `"The device is locked because of entering wrong username/password many times."`
  Do **not** brute-force. Do not retry more than 2–3 times.
- Auth is **HTTP Digest** (`realm="gSOAP Web Service"`). `GetCapabilities` and
  `GetSystemDateAndTime` work unauthenticated; `GetDeviceInformation` / `GetProfiles` need auth.
- Digest nonce must be obtained with a **GET** to the endpoint. A malformed POST body returns
  HTTP 400 with `ter:NotAuthorized` and can close the connection.
- Snapshot endpoint requires **Digest** (Basic auth returns 401).
- ONVIF namespaces in responses use `tt:`/`tds:` prefixes; parse generically (the earlier
  parser matched `tt:Manufacturer` and printed nothing for `tds:` responses).
- `curl` was not found in some non-interactive shells — use `/usr/bin/curl`.
- `nmap`, `arp-scan`, `brew`, `ffprobe`, `vlc` are **not installed**.

---

## 8. Verified-working examples

```bash
# device info
/usr/bin/curl -s --digest -u 'admin:<camera-password>' \
  -H 'Content-Type: application/soap+xml' \
  --data '<?xml version="1.0"?><s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"><s:Body><GetDeviceInformation xmlns="http://www.onvif.org/ver10/device/wsdl"/></s:Body></s:Envelope>' \
  http://192.168.1.2/onvif/device_service

# snapshot
/usr/bin/curl -s --digest -u 'admin:<camera-password>' \
  -o snap.jpg 'http://192.168.1.2/onvif/getsnapshot/?channel=1'

# RTSP -> MJPEG to a file (stop with Ctrl+C)
~/bin/ffmpeg -rtsp_transport tcp -fflags nobuffer -flags low_delay \
  -probesize 32 -analyzeduration 0 \
  -i 'rtsp://admin:<encoded-camera-password>@192.168.1.2:554/1/1' -an \
  -vf scale=720:-2 -q:v 6 -fps_mode passthrough -f mjpeg -y out.mjpeg
```

Presets available: `PRESET01`–`PRESET64`, `watching`, `digital setting`, `auto turn`,
`turn on ir led`, `turn off ir led`, `open menu`, `stop setting`, `pattern`,
`auto cruise`, `auto scan`.
