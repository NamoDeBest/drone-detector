# SDR camera pointing review — 9 December 2026

The most important confirmed setup error was the camera origin: the live dashboard was using saved manual coordinates **10.8094335, 20.6527736**, while you confirmed the camera had moved elsewhere. The camera GPS reported no fix. A correct drone position cannot produce a correct bearing from the wrong camera location. The saved starting tilt and absolute camera altitude were also unset.

The updated files are in this Camera-Fixed folder. The full dashboard remains on port 8111; the launcher uses the latest camera panel (55732) and detector (18101). Existing Python processes must be restarted to load these changes. Refreshing a browser alone does not reload Python.

| Finding | Correction | File |
| --- | --- | --- |
| Saved camera coordinates were silently reused after relocation. | Saved manual coordinates are unconfirmed each launch. SDR pointing waits for a fresh camera GPS fix or coordinates explicitly saved for the current setup. Visual tracking remains independent. | droneid_web.py, WiredCamera.command |
| Small bearing errors triggered a full pan pulse: nominally 10.5° even for a 3° error. | Scale the pan command to the remaining error. Keep the 2° deadband. Integrate the same rounded command sent to the camera. | WiredCamera.command |
| The SDR loop assumed positive motor tilt means up, but the verified visual calibration records negative. | Use verified visual calibration for motor direction on both axes. Explicit environment overrides retain priority. Pixel motion rates are not mistaken for degrees per second. | WiredCamera.command |
| Visual movements did not advance the SDR heading/tilt estimate. Image-relative offsets cannot substitute because the filter re-zeros them. | Export cumulative motor movement, with a generation identifier, and apply each change once to the SDR pose estimate. Homing/calibration/restarts invalidate an old generation. | detector/drone_tracker.py, WiredCamera.command |
| Heartbeats and fixed sleeps extended SDR pulses beyond the duration used in the pose estimate. The visual controller also omitted movement after its nominal deadline. | Wait to a deadline, avoid unnecessary heartbeats in a normal short SDR pulse, and account for actual elapsed time plus estimated command-response latency. Discard the SDR pose after an unconfirmed start/stop. | WiredCamera.command, detector/drone_tracker.py |
| Relative elevation assumed the lens was always 0.283 m above the drone's takeoff surface. | Add “Lens above drone takeoff surface (m).” Without that measurement or compatible absolute altitudes, report elevation unknown and do not invent a vertical angle. | droneid_web.py |
| A 0.5 m artificial horizontal-distance floor distorted near-overhead elevation. | Calculate elevation with the actual horizontal distance; preserve the existing overhead pan-hold logic. | droneid_web.py |
| Camera GPS freshness could expire after polling; invalid drone coordinates still received a position timestamp. | Check accumulated GPS age when using the site. Invalid drone locations have no valid position timestamp. Reject nonfinite site values. | droneid_web.py |
| Multiple active GPS targets could lead to an arbitrary visual heading anchor. | Require one unambiguous active GPS target for acquisition and re-anchoring. | WiredCamera.command |

Validation: **59 automated tests passed**. They include small-error convergence without repeated overshoot, wraparound direction, inverted tilt, visual motion handoff, pose-generation changes, pulse timing, stale GPS, changed manual sites, altitude datums, unknown elevation, and overhead behavior. Embedded dashboard JavaScript, Python syntax, and launcher shell syntax were checked. Tests mocked physical camera commands; this is not a measured outdoor accuracy result.

To use the update:

1. Stop the old camera stack from its Terminal with Ctrl+C, then launch Start-Camera-Fixed.command in this folder. If it reports an occupied port, stop that existing service first; do not start another copy on a new port.
2. Open http://127.0.0.1:8111/.
3. Obtain a fresh camera GPS fix, or enter the current camera latitude/longitude and save the site. Reconfirm after moving the setup.
4. Measure lens height relative to the drone's takeoff surface. Update it if that relationship changes. A negative value means the lens is below the takeoff surface.
5. Align north and set the lens tilt at the start preset. Enter 0° only if the lens actually faces the horizon. Height and lens tilt are different measurements.
6. Test acquisition with one drone and compare the actual video against the expected direction.

Remaining limits: the angular motor rates are still estimated defaults (pan 120°/s and tilt 40°/s at unit command), configurable through SDR_PAN_RATE and SDR_TILT_RATE. There is no reliable measured pan/tilt feedback here, so mechanical speed variation, backlash, manual camera movements, and network response timing can still cause drift. The new /latest response exposes estimated pose and pulse duration; it explicitly labels them as estimates. Accurate calibration or reliable angle feedback is needed to quantify the residual physical error.

The two-second coordinate check measures age since the Mac received a valid location, not the drone's original GPS measurement age. Source timing and the firmware's altitude-unit conversion were not verified by this test. Receiver decoding and flight prediction were left unchanged.

Version identifier in the updated full-dashboard /api/state and camera-panel /latest: 2026-12-09-site-pose-v1.
