#!/usr/bin/env python3
"""Publish fake DJI DroneID messages in the exact format dji_receiver.py uses.

Purpose: prove the presence dashboard works with no E200 / no drone nearby.
It binds a ZMQ PUB socket (default tcp://127.0.0.1:4222) and emits two
drones once per second. Stop it (Ctrl+C) and the dashboard should flip to
NO DRONE DETECTED after the presence timeout.

Run:
    python3 fake_droneid.py
Then point the dashboard at it:
    python3 droneid_web.py --zmq tcp://127.0.0.1:4222
"""
import argparse
import json
import math
import time

import zmq


BASE_LAT = 37.7749
BASE_LON = -122.4194


DRONES = [
    {
        "serial": "1581F5FMD24B00A1C2D3",
        "model": "DJI Mini 3 Pro",
        "protocol": 3,
        "radius": 0.0012,
        "alt": 62.0,
        "speed": 8.4,
        "rssi": -71,
        "freq": 5760.5,
    },
    {
        "serial": "0M1ZK5CJ0A0B7F",
        "model": "DJI Mavic 3",
        "protocol": 3,
        "radius": 0.0021,
        "alt": 108.0,
        "speed": 13.7,
        "rssi": -83,
        "freq": 2412.0,
    },
]


def build_message(d, t):
    phase = t * 0.10 + (0.9 if d["serial"].endswith("7F") else 0.0)
    lat = BASE_LAT + d["radius"] * math.sin(phase)
    lon = BASE_LON + d["radius"] * math.cos(phase)
    rssi = d["rssi"] + int(4 * math.sin(t * 0.7 + len(d["serial"])))
    speed = d["speed"] + 1.2 * math.sin(t * 0.4)
    return [
        {"Basic ID": {
            "id_type": "Serial Number (ANSI/CTA-2063-A)",
            "id": d["serial"],
            "description": "%s (O%d)" % (d["model"], d["protocol"]),
            "RSSI": rssi,
            "transport": "OcuSync-O%d" % d["protocol"],
        }},
        {"Location/Vector Message": {
            "latitude": lat,
            "longitude": lon,
            "geodetic_altitude": d["alt"] + 4.0,
            "height_agl": d["alt"],
            "speed": speed,
            "vert_speed": 0.4 * math.sin(t * 0.3),
        }},
        {"Self-ID Message": {"text": "%s (O%d)" % (d["model"], d["protocol"])}},
        {"System Message": {
            "latitude": BASE_LAT + 0.0004,
            "longitude": BASE_LON - 0.0006,
            "home_lat": BASE_LAT,
            "home_lon": BASE_LON,
        }},
        {"Frequency Message": {"frequency": d["freq"]}},
    ]


def main():
    ap = argparse.ArgumentParser(description="Fake DroneID ZMQ publisher")
    ap.add_argument("--zmq", default="tcp://127.0.0.1:4222",
                    help="PUB bind endpoint (default tcp://127.0.0.1:4222)")
    ap.add_argument("--interval", type=float, default=1.0, help="Seconds between bursts")
    ap.add_argument("--seconds", type=float, default=0,
                    help="Stop after N seconds (0 = run until Ctrl+C)")
    args = ap.parse_args()

    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUB)
    sock.bind(args.zmq)
    print("Fake DroneID publisher on %s" % args.zmq)
    print("Two drones, one burst every %.1f s. Ctrl+C to stop." % args.interval)
    # Let subscribers finish connecting before the first message.
    time.sleep(0.8)

    start = time.time()
    try:
        while True:
            t = time.time() - start
            if args.seconds and t > args.seconds:
                break
            for d in DRONES:
                sock.send_string(json.dumps(build_message(d, t)))
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close(0)
        ctx.term()
        print("\nStopped.")


if __name__ == "__main__":
    main()
