"""
GPS check for a GY-GPS6MV2 (u-blox NEO-6M) on a W55RP20-EVB-Pico.

Wiring (Pico header pin numbers):
    GPS VCC -> pin 36 (3V3)           as wired; 5V on pin 40 (VBUS) also works
    GPS GND -> pin 38 (GND)           common ground is required
    GPS TX  -> pin 7  (GP5, UART1 RX) GPS -> Pico data (yellow wire)
    GPS RX  -> pin 6  (GP4, UART1 TX) optional, module talks by itself (green)

The GPS defaults to 9600 baud, 8N1, and continuously sends NMEA sentences
even before it has a position fix. "NMEA data" proves the module is alive;
a "fix" additionally needs a clear view of the sky.

Copy this file to the Pico as main.py, then reset it. Easiest:
    python3 -m pip install mpremote
    python3 -m mpremote cp pico_main.py :main.py
    python3 -m mpremote reset

Or just open it in Thonny and "Save as main.py" on the Pico.
"""

from machine import UART, Pin
import time

# --- configuration (change if you wired it differently) ---
UART_ID = 1
TX_PIN = 4          # GP4, header pin 6
RX_PIN = 5          # GP5, header pin 7
BAUD = 9600         # GY-GPS6MV2 default
LED_PIN = 19        # onboard user LED on W55RP20-EVB-Pico

uart = UART(UART_ID, baudrate=BAUD, tx=Pin(TX_PIN), rx=Pin(RX_PIN),
            rxbuf=2048, timeout=200)
led = Pin(LED_PIN, Pin.OUT)
led.off()


def checksum_ok(raw):
    """Validate the *hh checksum at the end of an NMEA sentence."""
    if not raw.startswith(b"$") or b"*" not in raw:
        return False
    body, tail = raw[1:].rsplit(b"*", 1)
    try:
        want = int(tail[:2], 16)
    except ValueError:
        return False
    got = 0
    for byte in body:
        got ^= byte
    return got == want


def field(raw, index):
    parts = raw.split(b",")
    return parts[index] if index < len(parts) else b""


def coord(value, hemisphere):
    """NMEA ddmm.mmmm / dddmm.mmmm -> decimal degrees."""
    if not value:
        return "?"
    try:
        number = float(value)
    except ValueError:
        return "?"
    degrees = int(number // 100)
    minutes = number - degrees * 100
    result = degrees + minutes / 60.0
    if hemisphere in (b"S", b"W"):
        result = -result
    return "%.6f" % result


print("# GPS bridge: UART%d GP%d/GP%d @ %d 8N1" % (UART_ID, TX_PIN, RX_PIN, BAUD))
print("# Waiting for NMEA... (a position fix needs a clear sky view)")

buf = b""
total = 0
bad = 0
fix = False
sats = 0
lat = lon = "?"
last_rx = time.ticks_ms()
last_summary = time.ticks_ms()

while True:
    chunk = uart.read(128)
    if chunk:
        last_rx = time.ticks_ms()
        buf += chunk

        # Guard against a stuck partial line filling memory.
        if len(buf) > 1024:
            buf = buf[-256:]

        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            raw = raw.strip(b"\r\n \t")
            if not raw.startswith(b"$"):
                continue

            total += 1
            if not checksum_ok(raw):
                bad += 1
                print("# bad checksum:", raw.decode("ascii", "replace"))
                continue

            led.toggle()  # blinks with every valid sentence
            print(raw.decode("ascii", "replace"))
            sentence = raw[3:6]

            if sentence == b"RMC":
                # $GPRMC,time,status,lat,NS,lon,EW,...
                if field(raw, 2) == b"A":
                    fix = True
                    lat = coord(field(raw, 3), field(raw, 4))
                    lon = coord(field(raw, 5), field(raw, 6))

            elif sentence == b"GGA":
                # $GPGGA,time,lat,NS,lon,EW,quality,sats,hdop,alt,...
                quality = field(raw, 6)
                try:
                    sats = int(field(raw, 7) or b"0")
                except ValueError:
                    sats = 0
                if quality in (b"", b"0"):
                    fix = False
                else:
                    fix = True
                    lat = coord(field(raw, 2), field(raw, 3))
                    lon = coord(field(raw, 4), field(raw, 5))
                    print("# FIX  lat=%s  lon=%s  sats=%d  quality=%s  alt=%sm"
                          % (lat, lon, sats,
                             quality.decode(), field(raw, 9).decode()))

    now = time.ticks_ms()
    if time.ticks_diff(now, last_rx) > 10000:
        print("# no NMEA for 10 s: check VCC/GND, crossed TX/RX, baud rate")
        last_rx = now

    if time.ticks_diff(now, last_summary) > 5000:
        print("# status: sentences=%d bad=%d fix=%s sats=%d lat=%s lon=%s"
              % (total, bad, "YES" if fix else "no", sats, lat, lon))
        last_summary = now

    time.sleep_ms(10)  # keep the CPU (and the USB REPL) responsive
