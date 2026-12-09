# Code review request — local drone PTZ tracker

Review this code for bugs, bottlenecks, races, and stale-data problems. Do not rewrite it; report findings with file/line references and severity.

## Main symptom

The red drone-detection box can lag **2–3 seconds** behind the drone in the live video. The camera itself uses short bounded centering pulses. Earlier logs showed `/track` requests taking 1.6–2.8 s when more than one dashboard loop was active; a single request takes ~0.14 s.

## Current architecture

- `WiredCamera.py` (normally `.command`) is the dashboard server and UI.
  - It now owns a single `DetectionWorker` thread.
  - The worker pulls `viewer.py /snap`, posts it to `drone_photo.py /track` with `X-Want-Image: 0`, and stores the latest metadata.
  - Browser tabs call `/start`, poll `/latest`, and draw/interpolate the box at 60 fps.
  - It is intended to prevent multiple tabs from triggering duplicate inference.
- `drone_photo.py` is the OWL-ViT detector.
  - Drone prompts: `a drone`, `a quadcopter`, `a toy drone`, `a UAV`.
  - Full-frame threshold 0.08; scores below 0.12 get a crop-verification pass.
  - Metadata-only mode skips image drawing/JPEG encoding when `X-Want-Image: 0`.
- `drone_tracker.py` is the FilterPy tracker and PTZ controller.
  - While visible, it uses the red box centre with 5% dead zones.
  - One 0.20 s correction pulse per fresh detection, then stop.
  - It waits 0.25 s after a pulse and rejects frames captured before that.
  - On loss it holds the camera still; search/pursuit are intentionally removed.
  - Camera pose is dead-reckoned because there is no absolute PTZ readback.
- `viewer.py` serves the camera MJPEG stream, snapshots, and PTZ proxy.
  - Raw camera image is upside down in the final mounting; the dashboard/viewer rotate it 180° with CSS.

## Review focus

1. Why the box can still be 2–3 s late.
   - Per-tab loops, queueing behind `inference_lock`, browser background throttling,
     server worker lifecycle, `/latest` polling, and box interpolation.
2. `WiredCamera.py`
   - `DetectionWorker` start/stop races, thread leaks, stale `latest`, `/home` and
     `/calibrate` interactions, `/latest` polling, JS animation/extrapolation.
3. `drone_photo.py`
   - inference and verification cost, metadata-only response, `inference_lock`,
     HTTP response handling, and whether low-confidence verification can block
     or produce stale boxes.
4. `drone_tracker.py`
   - pulse state machine, `last_pulse_end`/fresh-frame gating, per-axis overshoot
     damping, locks, dead reckoning, coordinate transforms.
5. Multiple browser tabs, Stop/Start while a worker is mid-request, and any
   deadlock or camera-command race.
6. Concrete fixes with file/line references and priority.

## Notes

- Camera credentials have been redacted to `REDACTED` in this review bundle.
- `test_drone.jpg` and `test_small_drone.jpg` are detector test images.
- The camera was offline during the final live test of the new worker, so the
  server-side worker path has not had a full end-to-end flight test.
