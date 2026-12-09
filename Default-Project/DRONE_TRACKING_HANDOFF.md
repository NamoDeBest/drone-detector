# Drone Tracking System — Handoff / Status

**Last updated:** 2026-12-03  
**Status:** Camera online. Direct red-box centering with independent 5% dead zones. Search is removed: the camera holds still when the drone is lost. Dashboard is pinned to **http://127.0.0.1:55729/**.
**Purpose of this document:** everything needed to resume work in a new session.

---

## 1. What this system does

A PTZ camera watches for a drone using a local OWL-ViT detector. A FilterPy Kalman tracker predicts where the drone is and controls the camera:

- **On Start:** the camera moves to the fixed `watching` preset (`presetnum_0079`) and stays still until a drone is detected.
- **While the drone is visible:** the camera centers it using the red detection box; this is the only time it moves.
- **When the drone is lost:** the camera stops and holds its current position. There is no pursuit or search.
- **Stop:** stops the camera.

The camera has **no absolute PTZ position read-back**, so camera orientation is dead-reckoned from commands and re-anchored whenever the drone is detected. The home preset is the absolute reference used at the start of each run.

---

## 2. Current running state

| Component | Address | PID (at time of writing) | Notes |
|---|---|---|---|
| Camera viewer | http://127.0.0.1:8090 | 63094 | RTSP → MJPEG, PTZ proxy; online |
| Drone detector | http://127.0.0.1:8100 | 81940 | OWL-ViT + low-confidence crop verification |
| Dashboard | **http://127.0.0.1:55729/** | 63098 | Fixed port for this run |
| Camera | 192.168.1.2 | — | Online; ONVIF profile `protoken_ch0001`; host `en7` = 192.168.1.100 |
| Tracker state | — | — | waiting/stopped; calibrated; home preset `presetnum_0079` |

PIDs change on restart. The dashboard port is fixed to 55729 for this run.

```sh
lsof -nP -iTCP:8090 -iTCP:8100 -sTCP:LISTEN
grep -m1 "dashboard:" /tmp/wired_camera_dashboard.log
```

Quick health checks:

```sh
curl -s http://127.0.0.1:8090/status
curl -s http://127.0.0.1:8100/track/status
```

---

## 3. Quick start

1. Make sure the camera’s USB Ethernet adapter is connected and `192.168.1.2` answers:
   ```sh
   ping -c 2 192.168.1.2
   ```
2. Start the viewer if it is not running:
   ```sh
   cd "/Users/namo/Documents/Default Project"
   python3 viewer.py
   ```
3. Start the detector if it is not running:
   ```sh
   cd "/Users/namo/Documents/Codex/2026-11-24/new-chat-6"
   nohup work/clip-photo-test/bin/python drone_photo.py --port 8100 \
     > /tmp/drone_detector_8100.log 2>&1 &
   ```
   Or double-click `StartDroneDetector.command`.
4. Start the dashboard:
   ```sh
   "/Users/namo/Documents/Codex/2026-11-26/do-u-have-the/WiredCamera.command"
   ```
   It prints `Wired camera dashboard: http://127.0.0.1:<random>/` and opens a browser.
5. Open the dashboard URL, leave **Auto-track camera** checked, and press **Start detection**. The camera goes to the `watching` preset and stays still until a drone is detected.

---

## 4. Architecture

```text
                    Camera 192.168.1.2
                    ├── RTSP stream ──────────────┐
                    └── ONVIF PTZ  ◄──────────┐   │
                                              │   │
viewer.py :8090  ── ffmpeg decode ── MJPEG ───┼───┘
   │  /stream.mjpg, /snap, /status, /ptz, /goto
   │
   ├──────────────► Browser dashboard
   │                   │  GET  /check (proxied)
   │                   ▼
   │             WiredCamera.command (random port)
   │                   │  POST /check: viewer /snap + headers
   │                   ▼
   └──────────────► drone_photo.py :8100
                        │  OWL-ViT inference
                        │  POST /track body = JPEG
                        ▼
                    drone_tracker.py
                        │  FilterPy prediction / state machine
                        │  PTZ commands via viewer /ptz
                        └──────────────► viewer.py ──► camera
```

### Request flow for one detection frame

1. Dashboard `POST /check` → dashboard.
2. Dashboard `GET viewer /status`, then `GET viewer /snap`.
3. Dashboard `POST detector /track` with the JPEG body, `X-Auto-Track` and `X-Frame-Age` headers.
4. Detector runs OWL-ViT, updates the tracker, and returns:
   - annotated JPEG (currently downloaded by the dashboard but not displayed),
   - tracking headers (`X-Detected`, `X-Track-*`, `X-Predicted-*`, `X-Camera-*`).
5. Dashboard draws the red box from `X-Track-Box` on a transparent canvas over the **live MJPEG**, so video stays smooth.
6. The tracker’s background controller drives the camera through viewer `/ptz` using the latest estimate.

---

## 5. User-visible behavior

### Start detection
- Shows “Moving camera to home…”.
- Sends `GotoPreset` for the home token (`presetnum_0079`).
- Waits 1.6 s, resets the tracker’s camera dead-reckoning/filter to zero, then starts detection.
- Waits 1.6 s, resets the tracker’s camera dead-reckoning/filter to zero, then starts detection.
- Stays still until a drone is detected. There is no automatic search.

### While the drone is visible
- Banner: `Drone on`; status: `Drone on - centering` / `Drone centered`.
- Camera centers the drone horizontally and vertically using the red box centre.
- Red box overlay is drawn on the live stream.
- Auto-track off: detection and box still work, but the camera does not move.

### Drone lost
- Camera stops immediately and holds still.
- Status: `Drone out of view - holding still`, then `Drone out of view - camera still`.
- No pursuit, raster, spiral, or automatic reacquisition. The drone must re-enter the camera’s view for tracking to resume.

### Controls
- **Start / Stop detection**
- **Auto-track camera** — centers the drone while visible. The home move still runs on Start when unchecked.
- **Calibrate camera** — one-time PTZ calibration; moves the camera briefly.
- **Stop** — sends `/track/stop` and stops the PTZ immediately.

---

## 6. Files and responsibilities

| Path | Responsibility |
|---|---|
| `/Users/namo/Documents/Default Project/viewer.py` | Port 8090. ffmpeg RTSP→MJPEG, `/snap`, `/status`, `/ptz`, `/goto`, 0.7 s PTZ watchdog. |
| `/Users/namo/Documents/Default Project/camctl.py` | Direct ONVIF CLI: move/stop/goto/save/stats/snapshot. |
| `/Users/namo/Documents/Default Project/start.sh` | Sets `en7` to `192.168.1.100/24` and starts viewer. Hardcodes `en7`. |
| `/Users/namo/Documents/Default Project/README.md` | Camera credentials, ONVIF notes, limitations. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/drone_photo.py` | Detector HTTP server on 8100; OWL-ViT; `/track` plus control endpoints. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/drone_tracker.py` | FilterPy tracker, red-box centering, calibration, home preset; no search. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/StartDroneDetector.command` | Launcher for detector; installs FilterPy if missing. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/clip-photo-test/bin/python` | Python venv with torch, transformers, numpy, Pillow, FilterPy. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/owlvit-photo` | Local OWL-ViT model. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/ptz_calibration.json` | Saved pan/tilt rates from image-shift calibration. |
| `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/webcam-verified.jpg` | Test image containing a drone box. |
| `/Users/namo/Documents/Codex/2026-11-26/do-u-have-the/WiredCamera.command` | Dashboard server + HTML/JS UI. |

Neither project is a git repository. Make a backup before substantial edits.

---

## 7. Tracker design

### Coordinate system

Detector frames are **640×360 and upside-down**; the dashboard/viewer rotates them 180° for display. The tracker uses “absolute view fractions”:

```text
u = 0.5 - (raw_x1 + raw_x2) / 2      # +right in the upright view
v = (raw_y1 + raw_y2) / 2 - 0.5      # +up    in the upright view
```

- `cam_u`, `cam_v` = dead-reckoned camera pointing.
- Detection absolute bearing = camera pose at capture time + local box offset.
- Camera pose history is recorded, so a frame captured ~0.4 s ago is mapped to the pose at capture, not the current pose.
- Whenever the drone is visible, the tracker re-zeroes the dead-reckoned camera frame and shifts the filter/history by the same amount. This removes accumulated drift.

### Filter

`filterpy.kalman.KalmanFilter(dim_x=4, dim_z=2)`:

- State: `u, v, du/dt, dv/dt`.
- Constant-velocity model, variable `dt`.
- Measurement noise `r_var = 0.0009`; process noise `q_var = 0.10`.
- Reinitializes when the residual is too large or the detection gap is long.

### Detection

- OWL-ViT prompts: **a drone, a quadcopter, a toy drone, a UAV**.
- Full-frame threshold: **0.08**.
- Scores **≥ 0.12** are accepted immediately.
- Scores **0.08–0.12** get a second crop-verification pass with the same drone prompts plus distractor prompts (person, desk, monitor, chair). The crop must score **≥ 0.09** on a drone prompt or the detection is rejected.
- This recovers small/distant drones without accepting one-frame desk/person false positives.
- `/track` responses include `X-Detect-Score`.

### Camera control

- **Centering (visible):** uses the **centre of the red detection box** directly. `u = display_x - 0.5`, `v = 0.5 - display_y`; pan and tilt are independent. Dead zones: `0.05` of frame width / height.
- **One pulse per fresh detection:** each correction is a bounded movement (`0.20 s`, max command `0.35`, 65% of the estimated error). The controller then sends an explicit stop.
- **Fresh-frame wait:** the next detection is accepted only if it was captured at least `0.25 s` after the pulse stopped. Until then the camera stays still. This prevents repeating a correction from the same stale image.
- **Overshoot damping:** if a new detection shows an axis crossed the centre in the opposite direction from the last pulse, the next correction on that axis is halved (minimum scale `0.15`). If it lands inside the dead zone, no further movement is made.
- **Lost:** mode `stop`; the PTZ is stopped and no pursuit or search is performed.
- No continuous P-control from a repeating stale measurement.

### Calibration

`POST /calibrate` performs low-speed pulses on pan and tilt, measures image shift, and saves signed rates:

```json
{
  "rate_u": -2.765151515151515,
  "rate_v": -1.1447811447811447,
  "source": "image-shift"
}
```

Both rates are **negative**, meaning the ONVIF axes are inverted relative to the upright image. These values are loaded at startup; `TRACK_CALIBRATED` shows yes.

### Home preset

- Direction: camera’s **`watching`** preset, an upward/ceiling view — suitable for a camera mounted low and watching drone airspace.
- ONVIF display names are **not** tokens. The actual token is **`presetnum_0079`**.
- `GotoPreset` with the token returns HTTP 200; `GotoPreset` with `watching` returns HTTP 400.
- Home settle time: 1.6 s.
- Start does not require any setup step; it always recalls this preset.

---

## 8. HTTP API reference

### viewer.py — port 8090

| Endpoint | Description |
|---|---|
| `GET /` | Manual camera page. |
| `GET /stream.mjpg` | Live MJPEG stream. |
| `GET /snap` | Latest JPEG frame. |
| `GET /status` | JSON: mode, width, frames published, frame age. |
| `GET /ptz?c=start&x=..&y=..&z=..&s=..` | Start continuous move; `s` scales x/y/z. |
| `GET /ptz?c=beat` | Keep-alive for the 0.7 s watchdog. |
| `GET /ptz?c=stop` | Stop motion. |
| `GET /goto?t=<presetToken>` | Go to an ONVIF preset token. |

### drone_photo.py — port 8100

| Endpoint | Description |
|---|---|
| `GET /` | Upload/test page. |
| `GET /track/status` | Tracker headers as JSON. |
| `POST /track` | Body = JPEG. Headers: `X-Auto-Track: 1/0`, `X-Frame-Age: seconds`. Returns annotated JPEG + tracking headers. |
| `POST /track/stop` | Stop tracking and PTZ. |
| `POST /track/home` | Goto home preset, settle, reset tracker. JSON `{ok, preset, state}`. |
| `POST /calibrate` | Run image-shift PTZ calibration. Moves camera. |
| `POST /photo`, `/webcam`, `/overlay` | Older detector endpoints; `/overlay` returns PNG. |

`/track` response headers:

```text
X-Detected: yes|no
X-Track-State: waiting|tracking|coasting|lost|idle|homing|calibrating
X-Track-Message: human-readable status
X-Track-Calibrated: yes|no
X-Detect-Score: 0.000–1.000
X-Track-Box: x1,y1,x2,y2   (normalized raw frame)
X-Camera-U, X-Camera-V: dead-reckoned camera pose
X-Predicted-U, X-Predicted-V: predicted drone offset from camera
X-Predicted-Age: seconds since last detection
```

### WiredCamera.command — random port

| Endpoint | Description |
|---|---|
| `GET /` | Dashboard page. |
| `POST /check` | Runs one viewer snapshot + detector check. Header `X-Auto-Track: 1/0`. Returns JPEG + tracking headers. |
| `POST /stop` | Calls detector `/track/stop` and viewer PTZ stop. |
| `POST /home` | Proxies detector `/track/home`. |
| `POST /calibrate` | Proxies detector `/calibrate`. |

---

## 9. Configuration

Set environment variables before starting the detector. Most useful:

| Variable | Default | Meaning |
|---|---|---|
| `TRACK_HOME_PRESET` | `presetnum_0079` | ONVIF preset token used on Start. |
| `TRACK_HOME_SETTLE` | `1.6` | Seconds to wait after GotoPreset. |
| `TRACK_CENTER_VISIBLE` | `1` | Center drone while visible. |
| `TRACK_CENTER_DEADZONE_X` | `0.05` | Horizontal stop-centering radius (fraction of frame width). |
| `TRACK_CENTER_DEADZONE_Y` | `0.05` | Vertical stop-centering radius (fraction of frame height). |
| `TRACK_CENTER_PULSE_SECONDS` | `0.20` | Length of one correction pulse. |
| `TRACK_CENTER_PULSE_MAX_CMD` | `0.35` | Maximum command during a pulse. |
| `TRACK_CENTER_PULSE_FRACTION` | `0.65` | Fraction of the measured error to correct per pulse. |
| `TRACK_CENTER_SETTLE` | `0.25` | Wait after a pulse before accepting a new frame. |
| `TRACK_CENTER_SCALE_MIN` | `0.15` | Minimum overshoot-damping scale. |
| `DETECT_THRESHOLD` | `0.08` | Full-frame OWL-ViT score threshold. |
| `DETECT_CONFIRM_THRESHOLD` | `0.12` | Scores at or above this skip verification. |
| `DETECT_VERIFY_THRESHOLD` | `0.09` | Minimum drone score in the verification crop. |
| `TRACK_LOST_AFTER` | `0.30` | Time before a missing drone is reported as lost; the camera is stopped immediately either way. |
| `PTZ_RATE_U` / `PTZ_RATE_V` | `0.55` / `0.35` | Fallback rates; calibration file overrides. |
| `TRACK_REQUEST_TIMEOUT` | `2.5` | Stop if no detection request for this long. |

Full list: `TrackerConfig` at the top of `drone_tracker.py`.

---

## 10. Hardware and network notes

- Camera: `192.168.1.2`, ONVIF profile `protoken_ch0001`, RTSP path `/1/1`.
- Credentials: see `Default Project/README.md` / `camctl.py`.
- Host side: USB Ethernet adapter should be on `192.168.1.100/24`; original setup used `en7` (see `start.sh`).
- macOS can rename USB adapters after sleep/replug (`en2`, `en3`, …). If the camera disappears, check:
  ```sh
  networksetup -listallhardwareports
  ifconfig
  ping 192.168.1.2
  ```
  Set the active adapter:
  ```sh
  sudo ifconfig <iface> inet 192.168.1.100 netmask 255.255.255.0 up
  ```
- Camera mounting: **283 mm** from floor to the tilt axis (red line in the reference photo). Not currently used in tracking math; relevant if adding altitude/range estimation later.
- Camera PTZ has no useful absolute position via ONVIF `GetStatus`; the video OSD sometimes displays P/T briefly after movement.

---

## 11. What has been tested

- OWL-ViT inference: ~0.14–0.17 s per 640×360 frame (after model load).
- Detector `/track` with `work/webcam-verified.jpg`: returns `X-Detected: yes` and a correct box.
- Tracker state transitions: tracking → coasting → lost; on loss mode becomes `stop` and no PTZ commands are sent.
- Auto-search removed: no detection for 20 simulated seconds leaves the camera still (`search.active` false).
- Pulse-control unit test:
  - box 20% right, 1.4% up → one pan pulse, no tilt;
  - box within 5% on both axes → no pulse;
  - with the real camera 2.5× faster than the model, one pulse reduced a 20% error to 1.1% and the camera stopped inside the dead zone.
- Overshoot simulation with a deliberately fast camera (>2× model rate): two bounded pulses, second pulse halved after crossing, final error inside 5%; camera then stayed still.
- Centering simulation no longer uses continuous control; each correction is a 0.20 s pulse followed by a 0.25 s settle.
- Detector recall test (2026-12-03):
  - clear drone in `work/webcam-verified.jpg`: `a drone` score **0.250**, accepted.
  - synthetic small drone: full-frame score **0.081**; crop verification score **0.102**, accepted.
  - desk/person frame without a drone: low candidates **0.081–0.083**; crop verification rejected them; live room frame returned `X-Detected: no`.
- Low-score verification adds one crop inference only when the full-frame score is 0.08–0.12.
- Dashboard overlay canvas aligns exactly with the live image (both 640×360); no console errors.
- Dashboard `/check` loop: ~0.14–0.19 s per frame.
- Dashboard UI has no forward or search controls; Start recalls `presetnum_0079`.
- **Live test (2026-12-03):**
  - Start recalled the `watching` preset; with no drone, the tracker stayed `waiting` and camera pose stayed at zero for 5.5 s.
  - Stop returned to idle.
  - Live dashboard video is upright; raw camera image is upside down, so the image and detection canvas rotate 180° together. Verified alignment (640×360).
  - Synthetic drone detection queued a single correction; live verification was obstructed by a person close in front of the camera.
  - Live observation of the active tracker: a detection produced one pulse (`Drone on - correcting`), then `Drone on - waiting for fresh frame`; after the drone was lost, camera pose stayed unchanged (`lost` / `camera still`). No repeated tilt loop.
- **2026-12-03:** reverted the forward/Set forward experiment. Dashboard runs on fixed port 55729.

---

## 12. Known issues and gotchas

1. **No absolute PTZ read-back.** All camera pose is dead-reckoned; detections re-anchor it. When the drone is lost the camera holds still, so it cannot reacquire by itself.
2. **Home is relative to the camera base.** If the whole camera is physically rotated/moved, the `watching` preset reaches the same motor position but points at a different scene.
3. **Home preset is the ceiling/upward view.** It is the camera’s `watching` preset; change `TRACK_HOME_PRESET` if a different fixed direction is wanted.
4. **Preset names are not tokens.** `watching` → `presetnum_0079`. The viewer preset dropdown sends names; GotoPreset returns 400 internally even though the viewer returns 204.
5. **Dashboard port is fixed to 55729 for this run** via `DASHBOARD_PORT`. Old tabs on other ports will not work.
6. **USB Ethernet adapter renaming.** `start.sh` hardcodes `en7`; it will fail if macOS renames the adapter.
7. **Detection box latency.** The live video is smooth, but the red box updates at inference cadence (~5–7 fps) and can trail a fast drone by ~0.15 s.
8. **Dashboard downloads an annotated JPEG it no longer displays.** Minor bandwidth/CPU waste; a future optimization is a `/track/meta` JSON-only endpoint or an `X-Want-Image: 0` flag.
9. **No automatic reacquisition.** If the drone leaves the frame, the camera stays still. It resumes only when the drone re-enters the current view.
10. **No version control.** `new-chat-6` and `Default Project` are not git repos; back up before editing.
11. **Stop during the home move** aborts the dashboard request, but the detector may finish the preset move; the next Start re-homes anyway.
12. **Tracker state after Stop can briefly read `waiting`** if an in-flight detection request arrives after `/track/stop`; harmless.
13. **Live/video rotation:** the raw camera image is upside down in the final mounting. The dashboard and viewer apply a fixed 180° rotation to the live image; the detection canvas rotates with it. No flip control.
14. **Pulse tuning:** centering is deliberately conservative. If corrections are too small, raise `TRACK_CENTER_PULSE_FRACTION` or `TRACK_CENTER_PULSE_SECONDS`; if it still overshoots, lower the fraction or raise `TRACK_CENTER_SETTLE`.
15. **“Waiting for fresh frame” is expected** while the camera settles after a pulse. The tracker ignores frames captured before `last_pulse_end + 0.25 s`.
16. **Low-confidence verification costs one extra inference** (~0.14 s) when the full-frame score is between 0.08 and 0.12. Clear detections skip it.
17. **Removing the scan reduces coverage.** The camera no longer looks around when the drone is out of view; the detector can only see what is in the current frame.

---

## 13. Troubleshooting

### Camera offline / no frames
```sh
curl -s http://127.0.0.1:8090/status
ping -c 2 192.168.1.2
networksetup -listallhardwareports
```
Check adapter link, IP `192.168.1.100/24`, camera power and Ethernet cable. The viewer retries ffmpeg every second once the network is back.

### Dashboard unavailable
```sh
grep -m1 "dashboard:" /tmp/wired_camera_dashboard.log
lsof -nP -iTCP -sTCP:LISTEN | grep Python
```
Restart `WiredCamera.command`; use the new URL.

### Detector unavailable
```sh
tail -30 /tmp/drone_detector_8100.log
lsof -nP -iTCP:8100 -sTCP:LISTEN
```
Restart with the venv command above.

### Tracking not moving the camera
- Check `Auto-track camera` is enabled.
- `curl -s http://127.0.0.1:8100/track/status` should show `X-Track-Calibrated: yes`.
- Ensure `/track` updates are arriving (`X-Predicted-Age` should be small).
- Run **Calibrate camera** if the camera was moved or rates are suspect.

### Start goes to the wrong direction
- The home direction is the camera’s `watching` preset:
  ```sh
  python3 "/Users/namo/Documents/Default Project/camctl.py" goto presetnum_0079
  ```
- If a different fixed direction is wanted, save a normal preset and set `TRACK_HOME_PRESET` to its token before starting the detector.

### Centering oscillates or keeps moving
- Confirm the pulse controller is running: status should alternate `Drone on - correcting` → `Drone on - waiting for fresh frame` → `Drone centered`.
- Reduce `TRACK_CENTER_PULSE_FRACTION` (e.g. `0.5`) or `TRACK_CENTER_PULSE_SECONDS` (e.g. `0.15`).
- Increase `TRACK_CENTER_SETTLE` (e.g. `0.35`) if the camera is still moving when the next frame arrives.
- If the box moves farther away on the first correction, the pan/tilt direction is inverted; recalibrate.

### Video stutters while centering
- Check that the detector/controller code is the current version (PTZ commands quantized/rate-limited).
- Lower `TRACK_CENTER_MAX_CMD`.
- Reduce detector CPU pressure (`torch.set_num_threads(...)` or lower detection cadence).

---

## 14. Suggested next steps

- Add manual nudge/arrow controls to the dashboard for quicker aiming.
- Add an **altitude/distance estimate** using the 283 mm camera height and tilt angle; maybe read the OSD P/T values or find another read-back source.
- Stream detection boxes from the live view without downloading annotated JPEGs (`/track` JSON-only mode).
- Improve detection cadence or move inference to GPU.
- Map viewer preset names to ONVIF tokens and fix the preset dropdown.
- Add process supervision (launchd or a start script).
- Optionally reintroduce a manual search later; it is currently removed.
- Put both projects under git.

---

## 15. Resume checklist for the next session

1. Read this document.
2. Check camera: `ping 192.168.1.2`; check viewer `/status` frame age. `en7` should be active with `192.168.1.100/24`.
3. Check detector: `curl http://127.0.0.1:8100/track/status`.
4. Dashboard is fixed at **http://127.0.0.1:55729/** (`DASHBOARD_PORT=55729`).
5. Press **Start detection**, confirm:
   - “Moving camera to home…” for ~1.6 s,
   - camera stays still until a drone is detected,
   - live video appears (upright; 180° CSS rotation),
   - red box appears when the drone is visible; camera centers it,
   - if the drone is lost, camera stops and holds still (no search).
6. If editing code, restart the affected process:
   - tracker/detector → restart `drone_photo.py`,
   - dashboard UI → restart `WiredCamera.command` with `DASHBOARD_PORT=55729`,
   - viewer/PTZ → restart `viewer.py`.
7. Remember: no PTZ absolute feedback, home preset `presetnum_0079`, camera height 283 mm, and no search/reacquisition behavior.

---

*End of handoff.*
