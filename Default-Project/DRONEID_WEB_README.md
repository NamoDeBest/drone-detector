# DroneID Presence Monitor (ANTSDR E200)

A small local web page that answers one question:

> **Is a DJI drone broadcasting DroneID right now — yes or no?**

It subscribes to the ZMQ feed from [`alphafox02/antsdr_dji_droneid`](https://github.com/alphafox02/antsdr_dji_droneid)
(`dji_receiver.py`, port `4221`) and shows a large **DRONE DETECTED** / **NO DRONE DETECTED**
banner, a per-drone table, and an event log.

This is the proof-of-concept layer for the anti-drone system: once `present: true`
is reliable, it can trigger the PTZ camera / alarm / logging.

---

## Files

| File | Purpose |
|---|---|
| `droneid_web.py` | Presence dashboard (stdlib HTTP + pyzmq SUB). Port `8110`. |
| `fake_droneid.py` | Fake publisher on `:4222` to demo with no E200 or drone. |
| `run_droneid_demo.sh` | Starts fake publisher + dashboard, one command. |
| `run_droneid_live.sh` | Starts `dji_receiver.py` + dashboard. |
| `run_droneid_web.sh` | Starts only the dashboard (receiver already running). |
| `vendor/three.min.js` | Local Three.js build for the 3D view. |
| `vendor/OrbitControls.js` | Local orbit/zoom controls. |
| `camera_site.json` | Saved manual camera GPS/altitude/heading and position source. |
| `gps/` | GY-GPS6MV2 + Pico bridge and GPS dashboard on `:8120`. |
| `antsdr_dji_droneid/` | Upstream repo (receiver + firmware zips). |

Requirements: Python 3.7+, `pyzmq` (the run scripts install it with
`pip --user` if missing). Nothing else.

---

## 1. Demo with no hardware

```bash
cd "/Users/namo/Documents/Default Project"
./run_droneid_demo.sh
```

Open <http://127.0.0.1:8110/>. Two fake drones appear and the banner turns red.
Press **Ctrl+C** in the terminal: after the 10 s presence window the banner turns
green (`NO DRONE DETECTED`) and the event log shows `lost: …`.

This is the fastest way to show that presence detection works end to end.

---

## 2. Real E200 setup

### 2.1 Network

The E200 has a static IP and **no DHCP server**, so the Mac's USB Ethernet
adapter (`en7`) needs an address on the same subnet:

| E200 state | E200 IP | Mac `en7` IP |
|---|---|---|
| Stock firmware | `192.168.1.10` | `192.168.1.9/24` |
| WarDragon / configured | `172.31.100.2` | `172.31.100.1/24` |

```bash
sudo ifconfig en7 inet 192.168.1.9 netmask 255.255.255.0 up
# or
sudo ifconfig en7 inet 172.31.100.1 netmask 255.255.255.0 up
```

Check:

```bash
ifconfig en7
ping -c 2 192.168.1.10     # stock
ping -c 2 172.31.100.2     # WarDragon
ssh root@192.168.1.10      # stock/new firmware password: 1
```

> The camera from the other project also uses `192.168.1.2` on this adapter.
> Only one device can be plugged into `en7` at a time; if you swap them, the
> alias above can stay because both are on `192.168.1.0/24`.

### 2.2 Firmware

The upstream repo ships two SD-card images:

| Zip | Firmware |
|---|---|
| `build_sdimg_drone_o4.zip` | New firmware (`drone_dji_rid_decode`): O2/O3 decode + O4 encrypted detection |
| `build_sdimg_drone_net.zip` | Network/legacy variant |

Flash the **O4** image for new drones:

1. Unzip `build_sdimg_drone_o4.zip` contents to the **root** of a FAT32 SD card.
2. Power off the E200, set the boot switch to **SD**, insert the card, power on.
3. It comes up at `192.168.1.10` (stock default) with SSH `root`/`1`.

### 2.3 Tell the E200 where to send data (one-time)

New firmware **connects out** to the Mac. Set `tcp_serverip` to the Mac's
`en7` address. On macOS the serial console is `screen /dev/cu.usbserial-* 115200`
(find the device with `ls /dev/cu.*`); upstream's `/dev/ttyUSB0` + `tio`
instructions are Linux naming. If SSH already works, do the same over SSH:

```bash
# from the E200's serial console (QSPI mode) or SSH as root
fw_setenv ipaddr_eth 192.168.1.10
fw_setenv tcp_serverip 192.168.1.9
fw_setenv tcp_serverport 52002
fw_setenv gain_mode fast_attack
fw_setenv heart_beate_time 30
fw_setenv api_host 192.168.1.9
fw_setenv request_time 1
fw_setenv auth_secret placeholder
fw_setenv token_secret placeholder
fw_setenv device_serial antsdr_e200
fw_setenv device_mode auto
reboot

fw_printenv ipaddr_eth tcp_serverip tcp_serverport device_serial device_mode
```

Then run the receiver on the Mac.

### 2.4 Run the live stack

```bash
cd "/Users/namo/Documents/Default Project"
./run_droneid_live.sh
```

This starts:

- `dji_receiver.py -d --mode dual` → listens TCP/UDP `52002` (new) and connects
  to `172.31.100.2:41030` (legacy), publishes ZMQ on `127.0.0.1:4221`;
- `droneid_web.py` → <http://127.0.0.1:8110/>.

Receiver log: `/tmp/dji_receiver.log` (debug output, parsed frames).
Dashboard log: `/tmp/droneid_web.log`.

A drone must have its **motors spinning** to broadcast DroneID — powering it on
is not enough.

---

## 3. API (for the anti-drone system)

`GET /api/state` returns JSON, refreshed every 500 ms by the page:

```json
{
  "present": true,
  "active_count": 1,
  "tracked_count": 3,
  "timeout_s": 10.0,
  "camera": {
    "lat": 37.7749, "lon": -122.4194, "alt": 15.0,
    "alt_datum": "msl", "geoid": -25.0, "heading": 90.0,
    "ready": true, "ellipsoid_alt": -10.0
  },
  "receiver": {
    "endpoints": ["tcp://127.0.0.1:4221"],
    "ever_received": true,
    "messages": 412,
    "last_msg_age_s": 0.3,
    "link": {"checked": true, "connected": true, "peer": "192.168.1.10:50830", "port": 52002}
  },
  "drones": [
    {
      "serial": "F8PJC2519001DNZG",
      "description": "DJI Mini 4K (O2/3)",
      "rssi": -71,
      "frequency": 5760.5,
      "gps_fix": true,
      "latitude": 37.7751,
      "longitude": -122.4182,
      "geodetic_altitude": 66.0,
      "height_agl": 62.0,
      "home_lat": 37.7749,
      "home_lon": -122.4194,
      "speed": 9.2,
      "age_s": 0.3,
      "relative": {
        "east_m": 84.2, "north_m": 96.8, "up_m": 51.0,
        "range_m": 128.4, "azimuth_deg": 41.2,
        "elevation_deg": 21.7, "pan_delta_deg": -48.8,
        "pan_direction": "left", "up_basis": "geodetic"
      },
      "distance_m": 128.4,
      "bearing_deg": 41.2,
      "elevation_deg": 21.7,
      "active": true
    }
  ],
  "events": [{"kind": "detected", "text": "detected: ...", "wall": "18:05:23"}]
}
```

Integration rule: `present == true` means at least one drone frame arrived
within the last `timeout` seconds. Use `receiver.ever_received` to distinguish
"no drone" from "receiver not running", and `receiver.link.connected` to
distinguish "E200 disconnected" from "no drone". `gps_fix: false` means the
drone is broadcasting no coordinates; do not use its 0,0 position.

You can also subscribe to the raw ZMQ feed directly:

```python
import zmq
s = zmq.Context().socket(zmq.SUB)
s.setsockopt(zmq.SUBSCRIBE, b"")
s.connect("tcp://127.0.0.1:4221")
print(s.recv_string())   # JSON list of DroneID messages
```

### Suggested hook into the camera project

Poll `/api/state` every 0.5 s in the dashboard/controller:

- `present: true` → alert, point PTZ camera at `latitude`/`longitude` bearing
  (once the camera tracker also has a bearing), start recording.
- `present: false` for N seconds → clear alert, resume scan.

---

## 4. 3D position (GPS)

For O2/O3 drones (Mini 2, Mini 3, Mini 4K, Air 2S, Mavic 3) the DroneID frame
contains:

- drone latitude / longitude (WGS84),
- geodetic altitude,
- height AGL (relative to the home point),
- pilot and home coordinates when the drone broadcasts them.

The dashboard shows these in the **Last known 3D position** panel. If the drone
has no satellite lock it broadcasts `0.000000` for lat/lon; the panel shows
**NO FIX** instead of a fake coordinate. This is normal indoors — the E200 is
only relaying what the drone sends.

To get a real 3D coordinate:

1. Take the drone outdoors with a clear view of the sky.
2. Power it on and wait for GPS lock in DJI Fly (home point recorded).
3. Start the motors (propellers off is fine for a bench test). DroneID only
   transmits while the motors spin.

Altitude notes: geodetic altitude is GPS/WGS84 and can be noisy; `height_agl`
is relative to the home point, not to the camera. Do not treat the two as the
same number.

O4 encrypted drones are different: the receiver only gets a session hash,
frequency, and RSSI, not GPS, unless a licensed DragonScope feed is present.

---

## 5. 3D map and camera angles

The dashboard has a **Camera site** panel and a **3D view** canvas. Enter the
camera GPS (and heading) and it computes, for every drone with a fix:

- **range** — horizontal distance camera → drone,
- **azimuth** — degrees clockwise from **true north** (0 = N, 90 = E),
- **elevation** — line-of-sight angle above horizontal,
- **pan delta** — signed turn from the camera’s current heading
  (positive = clockwise/right), when a heading is set.

### Camera site fields

| Field | Meaning |
|---|---|
| Position source | `Auto: GPS first` uses the live GPS fix when present and falls back to the manual site; `Manual only` always uses the saved manual site. |
| Manual latitude / longitude | Fallback camera position (WGS84). Also the manual site used when the GPS is absent. |
| Altitude | Camera altitude. Optional; if blank, elevation uses the drone’s AGL minus the 0.283 m camera height. |
| Altitude datum | `MSL` or `WGS84 ellipsoid`. DroneID altitudes are ellipsoid heights. |
| Geoid N | Geoid undulation in metres. For MSL altitude, `ellipsoid = MSL + N`. In the Bangkok area N is roughly −25 to −30 m. |
| Heading | Where the camera is pointing right now, degrees from true north. 0 = N, 90 = E. |
| Tilt | Camera tilt above the horizon in degrees. Used by SDR auto-pointing; 0 = horizon. |

### Live GPS camera position

`droneid_web.py` polls the GPS dashboard at `http://127.0.0.1:8120/api/gps`
(override with `--gps-url`). Start it with `cd gps && ./start_web.sh`, or use
that directory's `start_web.command`; the dashboard reconnects by itself when
the Pico is plugged in.

- In **Auto: GPS first** the camera latitude/longitude/altitude come from the
  GPS as soon as it has a fresh fix. The 3D map, azimuth, elevation and SDR
  auto-pointing all use that position.
- If the GPS is missing, still acquiring satellites, or the GPS dashboard is
  not running, the SDR page shows a message and falls back to the saved manual
  latitude/longitude. It also asks you to connect the GPS or switch the
  Position source to **Manual only**.
- **Manual only** ignores GPS data entirely.

Click **Save camera site** to persist the values in `camera_site.json` (loaded
automatically next start). The map and angle readouts activate as soon as
latitude/longitude are present.

### Map view

The view is a Three.js scene (`vendor/three.min.js` + `vendor/OrbitControls.js`,
served locally — no internet needed):

- dark perspective ground grid with **N ↑ / E →** compass,
- schematic white-dome / black-head / tripod camera model at the origin,
- quadcopter marker at the drone’s ENU position,
- green line of sight, dashed altitude drop line, amber azimuth arc,
- HUD with range, azimuth, elevation, and pan delta.

With no camera/drone data it shows a **10 m model preview** of the camera.
With data it auto-scales the grid (10 m, 20 m, 50 m, …) and frames both ends.

Controls: **drag to orbit**, **scroll or + / − to zoom**, **arrow keys to
rotate**. The model is deliberately enlarged for visibility.

### Important PTZ caveat

The camera has **no absolute pan position read-back**. The dashboard can tell
you the target azimuth and the signed pan delta from the heading you enter, but
it cannot know where the camera is pointing unless you tell it. To use this
with the PTZ:

1. Point the camera at a known landmark/heading and enter that heading, or
2. Point it at the drone and press **“Camera is pointing at the drone”** — this
   sets heading = current target azimuth.

The sign of the ONVIF pan/tilt axes may need to be inverted for your mount; the
angles here are compass/geometry angles, not raw motor signs.

### API fields

`/api/state` adds:

- top-level `camera` — the site config plus `ready` and `ellipsoid_alt`,
- per-drone `relative` — `east_m`, `north_m`, `up_m`, `range_m`,
  `azimuth_deg`, `elevation_deg`, `pan_delta_deg`, `pan_direction`,
  `up_basis` (`geodetic` or `agl`).

The old `distance_m` / `bearing_deg` / `elevation_deg` aliases are still
present. `POST /api/camera` accepts the camera fields as JSON and saves them.

---

## 6. Camera + SDR auto-point

The SDR camera panel now embeds the **Wired Camera dashboard** at
`http://127.0.0.1:55729/embed` — the detector page that draws the red box around
the drone. Use **Start detection** inside that embedded dashboard; it owns the
camera and the visual tracker.

If the embedded iframe appears blank in your browser, use the **open ↗** link
in the panel header to open the same dashboard in a new tab.

The optional SDR auto-point loop is kept in the code but its old camera panel
is hidden while the Wired Camera dashboard is embedded. The rest of this
section documents that loop for future use.

The SDR server can also feed the camera detector and add radio-guided pointing
when vision is lost.

### Prerequisites

- camera viewer on `http://127.0.0.1:8090` (`viewer.py`),
- detector/tracker on `http://127.0.0.1:8100` (`drone_photo.py`),
- camera site latitude/longitude in the form above,
- camera **heading** (required for SDR pointing) and optional **tilt**.

Do **not** leave the old camera dashboard’s “Start detection” loop running at
the same time — the SDR page is now the frame source. Keep the detector process
running; stop the old browser loop.

### Behaviour

1. **Camera sees the drone** → the tracker centers it with one short pulse,
   stops, waits for a fresh settled frame, and repeats. The SDR loop does not
   move the camera.
2. **Camera loses the drone + SDR detects it** → the SDR loop nudges pan/tilt
   toward the SDR bearing/elevation in small pulses, stops, reads a fresh
   frame, and repeats until the camera sees the drone again.
3. **Camera sees nothing + no SDR** → keep still and show “No drone detected”.
4. **Camera sees it centered + SDR present** → the camera heading/tilt estimate
   is re-anchored to the SDR target, correcting drift.

The camera preview image is the detector’s annotated JPEG. The SDR page shows
the camera status, message, target range/azimuth/elevation, and pan error.

### Controls / API

- Toggle **SDR auto-point** in the camera panel.
- `POST /api/camera/auto` with `{"enabled": true|false}`.
- `GET /camera/frame.jpg` returns the latest annotated frame.
- `/api/state` includes a `camera_loop` object.

### Tuning

```bash
python3 droneid_web.py \
  --viewer-url http://127.0.0.1:8090 \
  --detector-url http://127.0.0.1:8100 \
  --camera-pan-rate 120 --camera-tilt-rate 40 \
  --camera-pan-sign 1 --camera-tilt-sign 1
```

If the camera turns the wrong way, restart the web server with
`--camera-pan-sign -1` or `--camera-tilt-sign -1`. The rates are conservative
estimates; the camera tracker’s visual centering corrects residual error.

> SDR pointing is open-loop: the camera has no absolute pan/tilt read-back.
> It uses the heading/tilt you enter, updates its estimate from each command,
> and re-anchors whenever the drone is visually centered.

---

## 7. If the E200 is unplugged (no detection)

macOS may drop the adapter's static address and fall back to DHCP/link-local
(`169.254.x.x`). The receiver can keep a stale TCP socket, so an old dashboard
may still say “E200 connected” even though no frames arrive.

Recovery:

```bash
# 1. put the static address back on the USB Ethernet adapter
sudo ifconfig en7 inet 192.168.1.100 netmask 255.255.255.0 up
ping -c 2 192.168.1.10

# 2. restart the receiver to clear the stale socket
lsof -ti tcp:52002 | xargs kill
cd "/Users/namo/Documents/Default Project/antsdr_dji_droneid"
ANTSDR_IDLE_TIMEOUT=0 python3 -u dji_receiver.py -d --mode new

# 3. restart the detector on the E200 (password: 1)
ssh root@192.168.1.10
kill -9 $(ps | grep -E "S55drone|droneangle|drone_dji_rid_decode" | grep -v grep | awk '{print $1}')
nohup /etc/init.d/S55drone start >/dev/null 2>&1 &
```

The dashboard now also pings the E200 (`--e200-ip`, default `192.168.1.10`)
before treating the link as healthy, so a stale socket shows as
**E200 NOT CONNECTED** instead of a false green light.

---

## 8. Notes and caveats

- **No drone data ≠ no drone.** DroneID is only broadcast with motors spinning;
  a powered-off/idle DJI drone is invisible. Absence of DroneID is not proof of
  clear airspace.
- **O4 drones** (Mini 5 etc.) are encrypted: the receiver gives a per-session
  hash (`drone-alert-…`), frequency, and RSSI, not GPS unless DragonScope is
  licensed.
- The dashboard binds `127.0.0.1` by default. Use `--bind 0.0.0.0` only on a
  trusted network.
- Presence timeout is configurable: `--timeout 10` (seconds), or
  `DRONEID_TIMEOUT=10 ./run_droneid_web.sh`.
- The upstream repo was archived Oct 2026; active development continues at
  [`alphafox02/dragonsdr_dji_droneid`](https://github.com/alphafox02/dragonsdr_dji_droneid).

---

## 9. Verified here

- `fake_droneid.py` → two drones appear, both `LIVE`, banner red.
- Stop publisher → after 10 s both `LOST`, banner green, events logged.
- `/api/state` returns the expected `present`/`active_count`/`drones` fields.
- Page renders with no browser console errors.
- Camera loop tested with a fake viewer + fake detector:
  - radio target → repeated small `start / beat / stop` PTZ pulses toward the bearing,
  - visual detection → status `drone visible · Drone centered`, no SDR pulses,
  - no SDR target → `Radio detected, drone out of view`,
  - stale frame → `frame stale`, no movement.
- Real detector `/track` accepts a frame and returns `X-Detected` / `X-Track-*`.
- Hardware pan/tilt direction and rate still need a live test; use
  `--camera-pan-sign` / `--camera-tilt-sign` if the axes are inverted.
