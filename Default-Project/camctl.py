#!/usr/bin/env python3
"""ONVIF control for the IPC at 192.168.1.2.

Usage:
  ./camctl.py left|right|up|down [speed] [seconds]
  ./camctl.py stop
  ./camctl.py goto <presetToken>
  ./camctl.py save <name> [token]
  ./camctl.py zoom in|out [speed] [seconds]
  ./camctl.py status
  ./camctl.py snapshot [out.jpg]

Default speed is 0.5 (range -1..1), default move duration 0.6s.
"""
import sys, urllib.request, re, base64, time

from camera_env import camera_setting

IP = camera_setting("CAM_IP")
USER = camera_setting("CAM_USER")
PW = camera_setting("CAM_PASSWORD")
PTZ  = f"http://{IP}/onvif/ptz"
PROFILE = "protoken_ch0001"

def call(url, body, action):
    mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
    mgr.add_password(None, url, USER, PW)
    op = urllib.request.build_opener(urllib.request.HTTPDigestAuthHandler(mgr))
    env = ('<?xml version="1.0" encoding="UTF-8"?>'
           '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope">'
           f'<s:Body>{body}</s:Body></s:Envelope>')
    req = urllib.request.Request(url, data=env.encode(), method="POST")
    req.add_header("Content-Type",
                   f'application/soap+xml; charset=utf-8; action="{action}"')
    try:
        with op.open(req, timeout=10) as r:
            return r.status, r.read().decode(errors="replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode(errors="replace")

def move(x, y, zoom=0.0, seconds=0.6):
    body = ('<ContinuousMove xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
            f'<ProfileToken>{PROFILE}</ProfileToken>'
            '<Velocity>'
            f'<PanTilt xmlns="http://www.onvif.org/ver10/schema" x="{x}" y="{y}"/>'
            f'<Zoom xmlns="http://www.onvif.org/ver10/schema" x="{zoom}"/>'
            '</Velocity></ContinuousMove>')
    st, _ = call(PTZ, body, "http://www.onvif.org/ver20/ptz/wsdl/ContinuousMove")
    print(f"moving x={x} y={y} zoom={zoom} ({st})")
    time.sleep(seconds)
    stop()

def stop():
    body = ('<Stop xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
            f'<ProfileToken>{PROFILE}</ProfileToken>'
            '<PanTilt>true</PanTilt><Zoom>true</Zoom></Stop>')
    st, _ = call(PTZ, body, "http://www.onvif.org/ver20/ptz/wsdl/Stop")
    print(f"stopped ({st})")

def goto(token):
    body = ('<GotoPreset xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
            f'<ProfileToken>{PROFILE}</ProfileToken>'
            f'<PresetToken>{token}</PresetToken></GotoPreset>')
    st, _ = call(PTZ, body, "http://www.onvif.org/ver20/ptz/wsdl/GotoPreset")
    print(f"goto {token} ({st})")

def save(name, token=None):
    token = token or re.sub(r"\W+", "", name)
    body = ('<SetPreset xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
            f'<ProfileToken>{PROFILE}</ProfileToken>'
            f'<PresetName>{name}</PresetName>'
            f'<PresetToken>{token}</PresetToken></SetPreset>')
    st, t = call(PTZ, body, "http://www.onvif.org/ver20/ptz/wsdl/SetPreset")
    m = re.search(r"<[a-zA-Z0-9]+:PresetToken>(.*?)</", t)
    print(f"saved '{name}' as {m.group(1) if m else token} ({st})")

def status():
    body = ('<GetStatus xmlns="http://www.onvif.org/ver20/ptz/wsdl">'
            f'<ProfileToken>{PROFILE}</ProfileToken></GetStatus>')
    st, t = call(PTZ, body, "http://www.onvif.org/ver20/ptz/wsdl/GetStatus")
    print(f"status ({st})")
    for tag in ("PanPosition", "TiltPosition", "ZoomPosition"):
        m = re.search(rf"<[a-zA-Z0-9]+:{tag}[^>]*>(.*?)</", t, re.S)
        print(f"  {tag}: {m.group(1).strip() if m else 'n/a'}")

def snapshot(out="snapshot.jpg"):
    url = f"http://{IP}/onvif/getsnapshot/?channel=1"
    mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
    mgr.add_password(None, url, USER, PW)
    op = urllib.request.build_opener(urllib.request.HTTPDigestAuthHandler(mgr))
    with op.open(url, timeout=10) as r, open(out, "wb") as f:
        f.write(r.read())
    print(f"snapshot -> {out}")

if __name__ == "__main__":
    a = sys.argv[1:] or ["status"]
    cmd = a[0].lower()
    spd = float(a[1]) if len(a) > 1 and cmd in ("left","right","up","down","zoom") else 0.5
    dur = float(a[2]) if len(a) > 2 and cmd in ("left","right","up","down") else 0.6
    if   cmd == "left":  move(-spd, 0, seconds=dur)
    elif cmd == "right": move( spd, 0, seconds=dur)
    elif cmd == "up":    move(0,  spd, seconds=dur)
    elif cmd == "down":  move(0, -spd, seconds=dur)
    elif cmd == "zoom":  move(0, 0, zoom=spd if a[1]=="in" else -spd, seconds=dur)
    elif cmd == "stop":  stop()
    elif cmd == "goto":  goto(a[1])
    elif cmd == "save":  save(a[1], a[2] if len(a) > 2 else None)
    elif cmd == "status": status()
    elif cmd == "snapshot": snapshot(a[1] if len(a) > 1 else "snapshot.jpg")
    else:
        print(__doc__)
