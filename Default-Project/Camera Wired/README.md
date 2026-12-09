# Camera Wired — project hub

**Read the full handoff document:** `Camera Wired Project Document.rtf` (TextEdit) or `Camera Wired Project Document.html` (browser).

This folder is the single entry point for another chat/session to inspect and continue the drone-camera project.

The files in `code/` are **symlinks to the live source files**. Editing them here edits the running project.

## Live paths

| Here | Live file |
|---|---|
| `code/drone_tracker.py` | `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/drone_tracker.py` |
| `code/drone_photo.py` | `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/drone_photo.py` |
| `code/viewer.py` | `/Users/namo/Documents/Default Project/viewer.py` |
| `code/WiredCamera.command` | `/Users/namo/Documents/Codex/2026-11-26/do-u-have-the/WiredCamera.command` |
| `code/camctl.py` | `/Users/namo/Documents/Default Project/camctl.py` |
| `code/start.sh` | `/Users/namo/Documents/Default Project/start.sh` |
| `code/StartDroneDetector.command` | `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/StartDroneDetector.command` |
| `config/ptz_calibration.json` | `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/ptz_calibration.json` |

The model and Python venv are intentionally not copied:

- Model: `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/owlvit-photo`
- Python: `/Users/namo/Documents/Codex/2026-11-24/new-chat-6/work/clip-photo-test/bin/python`

## Current running services

| Service | Address | Notes |
|---|---|---|
| Viewer | http://127.0.0.1:8090 | camera stream + PTZ proxy |
| Detector | http://127.0.0.1:8100 | OWL-ViT + FilterPy tracker |
| Dashboard | http://127.0.0.1:55729/ | fixed `DASHBOARD_PORT=55729` |
| Camera | 192.168.1.2 | ONVIF profile `protoken_ch0001` |

PIDs change. Check with:

```sh
lsof -nP -iTCP:8090 -iTCP:8100 -iTCP:55729 -sTCP:LISTEN
curl -s http://127.0.0.1:8090/status
curl -s http://127.0.0.1:8100/track/status
```

## Behavior

- Start detection homes the camera to the ONVIF `watching` preset (`presetnum_0079`).
- The red box is driven by OWL-ViT detections.
- Centering uses the box centre with independent 5% dead zones.
- One 0.20 s correction pulse per fresh detection, then a 0.25 s settle wait.
- If the drone is lost, the camera stops and holds still. Search/pursuit are removed.
- The detector uses drone prompts (`a drone`, `a quadcopter`, `a toy drone`, `a UAV`), threshold 0.08, and a crop-verification pass for low-confidence scores below 0.12.
- The dashboard now has one server-side detection worker. Browser tabs only read `/latest`; they do not run their own inference.
- Only one dashboard tab owns the stream and can start/stop the camera.
- Frame timestamps are **wall-clock** across processes. Do not switch them back to `time.monotonic()`; this Python/macOS setup gives different monotonic epochs per process, which previously caused every frame to be rejected as stale/future.

## How to start / restart

Use the launchers in this folder:

- `start-all.command` — starts any missing service.
- `status.command` — prints viewer, detector, dashboard, and tracker status.
- `open-dashboard.command` — opens http://127.0.0.1:55729/.

Manual restarts:

```sh
# Viewer
cd "/Users/namo/Documents/Default Project"
python3 viewer.py

# Detector
cd "/Users/namo/Documents/Codex/2026-11-24/new-chat-6"
nohup work/clip-photo-test/bin/python drone_photo.py --port 8100 \
  > /tmp/drone_detector_8100.log 2>&1 &

# Dashboard
cd "/Users/namo/Documents/Default Project"
DASHBOARD_PORT=55729 nohup \
  "/Users/namo/Documents/Codex/2026-11-26/do-u-have-the/WiredCamera.command" \
  > /tmp/wired_camera_dashboard.log 2>&1 &
```

## Important implementation notes

- `viewer.py` publishes `X-Frame-Id`, `X-Frame-Time`, and `X-Frame-Age` on `/snap`.
- `drone_photo.py` drops frames older than 0.8 s and rejects old frame IDs; it uses a non-blocking inference lock.
- `WiredCamera.command` runs one `DetectionWorker`; `/latest` returns JSON, not a JPEG.
- The dashboard draws and interpolates the box on a canvas at 60 fps; raw camera image is upside down, so both image and box rotate 180°.
- No absolute PTZ position readback: camera pose is dead-reckoned and re-anchored on detections.

## Known issue / next step

The current handoff build **removed the old overshoot-halving logic**: when the box is already within the dead zone, it resets the correction scale to 1.0 instead of keeping a halved scale for the next crossing. If centering starts oscillating, re-add that damping in `_queue_center_pulse` in `drone_tracker.py`.

## Tests / review material

- `tests/test_drone.jpg` — clear drone test image.
- `tests/test_small_drone.jpg` — synthetic small-drone test.
- `prompts/CODE_REVIEW_PROMPT.md` — review prompt; note it describes an earlier revision and is historical.
- `docs/DRONE_TRACKING_HANDOFF.md` — older long-form handoff; this README is authoritative for the current build.

## Credentials

`viewer.py` contains the camera password for local ONVIF/RTSP access. Do not upload this folder or share it outside this machine without redacting those lines.
