# GPS Check — GY-GPS6MV2 on W55RP20-EVB-Pico

A local web dashboard that proves the GPS is working:

- **Board link** — is the Pico visible on USB?
- **NMEA data** — are sentences arriving from the GPS?
- **Checksums** — is the serial data intact?
- **Position fix** — has the receiver found enough satellites?

It also shows latitude/longitude, altitude, speed, course, UTC, HDOP, a live
satellite sky plot, a map, and the raw NMEA log. The GPS data stays on this
Mac; only the optional map tiles are requested from Esri.

## Quick start

1. Wire the GPS exactly as in the next table.
2. Make sure `pico_main.py` is installed on the Pico as `main.py` (see below).
3. Plug the Pico into USB and run:

   ```sh
   cd gps
   ./start_web.sh
   ```

   You can also double-click **`start_web.command`** in Finder. The dashboard
   opens at **<http://127.0.0.1:8120/>**. Start it without opening a browser
   with `GPS_NO_OPEN=1 ./start_web.sh`.

The page reconnects by itself after a replug. Only one program can hold the
serial port; if another app has it open, the page names that app and waits for
it to be released.

## Camera-site integration

The DroneID dashboard (`droneid_web.py`, port `8110`) polls this dashboard at
`http://127.0.0.1:8120/api/gps` once per second. Set **Camera site → Position
source** to **Auto: GPS first** and the camera latitude/longitude/altitude come
from the live GPS fix. If the Pico is unplugged, has no fix, or this dashboard
is not running, the DroneID page falls back to its saved manual site and shows
an amber message asking you to connect the GPS or switch to **Manual only**.
`run_droneid_live.sh` starts this dashboard automatically if port `8120` is
free.

## Wiring (as shown in the photo)

| GY-GPS6MV2 | Colour | W55RP20-EVB-Pico | Pico header pin |
|---|---|---|---|
| VCC | red | **3V3** | pin 36 |
| GND | grey | **GND** | pin 38 (or pin 3) |
| TX | yellow | **GP5** — UART1 RX | pin 7 |
| RX | green | **GP4** — UART1 TX | pin 6 |

TX and RX must cross: the GPS's **TX** is the wire that must reach **GP5**.
The GPS talks on its own; the RX wire is optional unless you want to send
configuration commands.

The GY-GPS6MV2 accepts 3.3–5 V. The photo shows VCC on **3V3**, which is fine.
If the module seems dead, its onboard regulator can also be fed from **VBUS
(pin 40, 5 V)** as a test — but use only one power source at a time.

## Install the Pico bridge

The tiny MicroPython program reads UART1 (GP4/GP5) at 9600 baud and forwards
each NMEA sentence over USB. It also blinks the onboard LED (GP19) for every
valid sentence and prints a status line every five seconds.

### Option A — copy with mpremote (recommended)

```sh
python3 -m pip install mpremote
cd gps
./deploy.sh
```

`deploy.sh` detects the Pico, copies `pico_main.py` to `main.py`, and resets
the board. Use `./deploy.sh /dev/cu.usbmodem1101` to name the port explicitly.

**Stop the dashboard before copying firmware** (Ctrl-C in its terminal), and
close Thonny/Chrome serial sessions. They hold the port and `mpremote` will
report a busy or unresponsive device. After `deploy.sh` finishes, start the
dashboard again.

If the Pico already runs other MicroPython code that disables the serial REPL,
`deploy.sh` cannot reach it. Hold **BOOTSEL** while plugging in USB, then flash
a MicroPython UF2 for the RP2040:
[a standard Pico build](https://micropython.org/download/RPI_PICO/) is enough
for this GPS check; use the
[WIZnet W55RP20 build](https://github.com/WIZnet-ioNIC/WIZnet-EVB-Pico-micropython/releases)
if you also need the Ethernet port. This replaces the firmware currently on
the board.

### Option B — Thonny

Open `pico_main.py`, choose **File → Save as… → Raspberry Pi Pico**, and save
it as `main.py`. Press the Pico's reset button.

### Option C — Arduino

Open `gps_test.ino` with the Earle Philhower RP2040 core, select the
W55RP20-EVB-Pico (or generic Pico), and upload. The sketch forwards raw NMEA
to USB at 115200 baud.

## What the dashboard is telling you

| Result | Meaning |
|---|---|
| **GPS is working** | Valid NMEA and a fresh position fix. The module and wiring are good. |
| **GPS is alive — no fix yet** | Valid NMEA is arriving, so power and UART work. It just needs satellites: go outdoors with a clear sky view and wait 1–5 minutes. |
| **Board connected — no GPS data** | USB is open but UART1 is silent. Recheck the yellow TX → GP5 wire, grey GND, and red VCC → 3V3. If the Pico is running another program (for example WIZnet Ethernet code), install `pico_main.py` first. |
| **NMEA checksums are failing** | Data is arriving corrupted. Recheck common ground and that the GPS is at 9600 baud. |
| **No board on USB** | The Pico is not enumerated. Try another USB cable/port and `ls /dev/cu.*`. |
| **Serial port is busy** | Another tab or serial monitor (often Chrome or Thonny) holds the port. Close it; the page reconnects automatically. |

A valid NMEA stream with **no fix** is a pass for the electronics. GPS fixes
need a clear sky view; indoors is usually not enough. The first fix after a
cold start can take several minutes.

## Controls and API

```sh
./start_web.sh                      # open http://127.0.0.1:8120/
python3 web.py --port /dev/cu.usbmodem1101
python3 web.py --host 0.0.0.0       # view from another device on Wi-Fi
python3 web.py --listen 9000
python3 web.py --demo               # simulated receiver, no hardware
python3 web.py --open               # open the browser automatically
```

| Endpoint | Purpose |
|---|---|
| `GET /api/gps` | Latest parsed state as JSON |
| `GET /api/log` | Raw NMEA log download |

Dependencies: Python 3 and `pyserial` (`python3 -m pip install pyserial`). The
web server uses only the standard library. Leaflet is vendored under
`site/vendor/`; the map tiles are loaded from Esri when online. The check
dashboard itself works without internet.

## Troubleshooting

- **No `/dev/cu.usbmodem*`** — the Pico is not in MicroPython/Arduino serial
  mode. Replug it; if it is in BOOTSEL mode, a drive called `RPI-RP2` appears
  instead. Install MicroPython if necessary.
- **Chrome holds the port** — Chrome's serial pages keep the device open even
  after you stop watching them. Close the old GPS tab (or click Disconnect),
  then this page picks it up within two seconds.
- **The Pico is busy running other code** — the dashboard can only read the
  serial stream; it cannot replace firmware on the board. Stop the dashboard
  and run `./deploy.sh` to install the GPS bridge. If the board's MicroPython
  REPL has been disabled, use the BOOTSEL reflash procedure above.
- **The Pico prints but the GPS is silent** — confirm the GPS TX wire is on
  **GP5**, not GP4. Also confirm the GPS has power (its small LED should blink
  once per second after a while).
- **Fix takes forever** — the ceramic antenna needs the sky. Being next to a
  laptop, indoors, or under a metal roof will prevent a fix. A cold start can
  take 1–5 minutes outdoors.
- **Only bad checksums** — check ground first, then make sure the GPS is set to
  9600 baud. An NEO-6M is 9600 by default.

## Files

```
gps/
├── start_web.sh       # one-command dashboard launcher
├── start_web.command  # double-click launcher for Finder
├── web.py             # HTTP server + serial reader + demo mode
├── gps_state.py       # NMEA parser and thread-safe dashboard state
├── site/              # the website (HTML/CSS/JS, vendored Leaflet)
├── pico_main.py       # MicroPython bridge to copy to the Pico
├── deploy.sh          # mpremote installer for pico_main.py
├── deploy.command     # double-click installer for Finder
├── gps_test.ino       # Arduino alternative
├── host_check.py      # terminal-only NMEA check
└── tests/             # parser unit tests
```

Run the parser tests with:

```sh
cd gps
python3 -m unittest discover -s tests -v
```
