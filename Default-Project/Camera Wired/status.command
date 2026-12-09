#!/bin/zsh
# Show the state of the camera stack.
set -u
echo "== ports =="
lsof -nP -iTCP:8090 -iTCP:8100 -iTCP:55729 -sTCP:LISTEN 2>/dev/null | tail -6
echo
echo "== viewer =="
curl -s --max-time 4 http://127.0.0.1:8090/status || echo "viewer unavailable"
echo
echo "== tracker =="
curl -s --max-time 4 http://127.0.0.1:8100/track/status || echo "detector unavailable"
echo
echo "== dashboard =="
curl -s --max-time 4 http://127.0.0.1:55729/ -o /dev/null -w "page %{http_code}\n" || true
echo
echo "== camera ping =="
ping -c 1 -W 1 "$(python3 "$(dirname "$0")/../camera_env.py")" >/dev/null 2>&1 && echo "reachable" || echo "unreachable"
