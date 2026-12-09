#!/bin/bash
# Live stack: dji_receiver.py (AntSDR -> ZMQ :4221) + presence dashboard (:8110).
# The AntSDR must already be reachable and configured to connect to this Mac
# on TCP 52002 (new firmware) and/or 41030 (legacy firmware).
set -e
cd "$(dirname "$0")"
python3 -c "import zmq" 2>/dev/null || python3 -m pip install --user pyzmq

RECEIVER_DIR="$PWD/antsdr_dji_droneid"
LOG=/tmp/dji_receiver.log

cleanup() {
  [ -n "${WEB_PID:-}" ] && kill "$WEB_PID" 2>/dev/null || true
  [ -n "${RX_PID:-}" ] && kill "$RX_PID" 2>/dev/null || true
  [ -n "${GPS_PID:-}" ] && kill "$GPS_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ANTSDR_IP="${ANTSDR_IP:-192.168.1.10}"
ANTSDR_MODE="${ANTSDR_MODE:-new}"
echo "== checking camera services =="
/usr/bin/curl -s --max-time 1 http://127.0.0.1:8090/status >/dev/null 2>&1 \
  || echo "WARNING: camera viewer not running on :8090"
/usr/bin/curl -s --max-time 1 http://127.0.0.1:8100/track/status >/dev/null 2>&1 \
  || echo "WARNING: camera detector not running on :8100"

echo "== checking GPS dashboard =="
if /usr/bin/curl -s --max-time 1 http://127.0.0.1:8120/api/gps >/dev/null 2>&1; then
  echo "   GPS dashboard already running on :8120"
else
  ( cd gps && GPS_NO_OPEN=1 exec ./start_web.sh ) >/tmp/gps-web.log 2>&1 &
  GPS_PID=$!
  echo "   started GPS dashboard on :8120 (PID $GPS_PID)"
fi

echo "== starting dji_receiver.py (log: $LOG) =="
echo "   mode: $ANTSDR_MODE  |  legacy target: $ANTSDR_IP:41030  |  new firmware listens on :52002"
( cd "$RECEIVER_DIR" && ANTSDR_IDLE_TIMEOUT=0 exec python3 -u dji_receiver.py -d --mode "$ANTSDR_MODE" --antsdr-ip "$ANTSDR_IP" ) >"$LOG" 2>&1 &
RX_PID=$!
sleep 1

echo "== starting dashboard on http://127.0.0.1:${DRONEID_WEB_PORT:-8110}/ =="
python3 -u droneid_web.py \
  --http-port "${DRONEID_WEB_PORT:-8110}" \
  --timeout "${DRONEID_TIMEOUT:-10}" \
  "$@" > /tmp/droneid_web.log 2>&1 &
WEB_PID=$!

echo "Receiver PID $RX_PID  |  Dashboard PID $WEB_PID"
echo "Follow receiver:  tail -f $LOG"
echo "Ctrl+C to stop both."
wait "$WEB_PID"
