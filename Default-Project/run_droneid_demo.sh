#!/bin/bash
# No-hardware demo: fake DroneID publisher (:4222) + dashboard (:8110).
# Watch it flip to NO DRONE a few seconds after you Ctrl+C.
set -e
cd "$(dirname "$0")"
python3 -c "import zmq" 2>/dev/null || python3 -m pip install --user pyzmq

cleanup() {
  [ -n "${WEB_PID:-}" ] && kill "$WEB_PID" 2>/dev/null || true
  [ -n "${FAKE_PID:-}" ] && kill "$FAKE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

python3 -u fake_droneid.py --zmq tcp://127.0.0.1:4222 > /tmp/fake_droneid.log 2>&1 &
FAKE_PID=$!
python3 -u droneid_web.py --http-port "${DRONEID_WEB_PORT:-8110}" \
  --timeout "${DRONEID_TIMEOUT:-10}" \
  --zmq tcp://127.0.0.1:4221 \
  --zmq tcp://127.0.0.1:4222 > /tmp/droneid_web.log 2>&1 &
WEB_PID=$!

echo "Demo publisher PID $FAKE_PID  |  Dashboard PID $WEB_PID"
echo "Open http://127.0.0.1:${DRONEID_WEB_PORT:-8110}/"
echo "Ctrl+C to stop the fake drones and watch the page go clear."
wait "$WEB_PID"
