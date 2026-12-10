#!/bin/bash
set -eu
cd "$(dirname "$0")"
project="${RADAR_PROJECT:-$HOME/Documents/Drone Radar V2}"
work="${DETECTOR_WORK:-$HOME/Documents/Codex/2026-11-24/new-chat-6/work}"
detector_python="$work/clip-photo-test/bin/python"
export OWL_MODEL_DIR="${OWL_MODEL_DIR:-$work/owlvit-photo}"
export DASHBOARD_PORT="${DASHBOARD_PORT:-55732}"
web_port="${DRONEID_WEB_PORT:-3007}"
web_url="http://127.0.0.1:$web_port"
export SDR_URL="$web_url/api/state"
export DETECTOR_PORT="${DETECTOR_PORT:-18101}"
export WIRED_NO_OPEN=1
export SDR_PAN_SIGN="${SDR_PAN_SIGN:-${CAMERA_PAN_SIGN:--1}}"
viewer_status=http://127.0.0.1:8090/status
viewer_ready() {
  curl -fsS --max-time 2 "$viewer_status" 2>/dev/null | python3 -c 'import json,sys; assert "frames_published" in json.load(sys.stdin)' 2>/dev/null
}
dashboard_ready() {
  curl -fsS --max-time 2 "$SDR_URL" 2>/dev/null | python3 -c 'import json,sys; assert "receiver" in json.load(sys.stdin)' 2>/dev/null
}
pids=()
viewer_pid=""
cleanup() {
  for pid in "${pids[@]:-}"; do
    [[ -z "$pid" ]] || kill "$pid" 2>/dev/null || true
  done
  if [[ -n "$viewer_pid" ]] && kill -0 "$viewer_pid" 2>/dev/null; then
    curl -fsS --max-time 3 'http://127.0.0.1:8090/ptz?c=stop' >/dev/null || true
    kill "$viewer_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if ! viewer_ready; then
  if lsof -nP -iTCP@127.0.0.1:8090 -sTCP:LISTEN >/dev/null; then
    echo "The service on port 8090 did not return camera status."; exit 1
  fi
  python3 viewer.py &
  viewer_pid=$!
  for ((tick=0; tick<30; tick++)); do
    viewer_ready && break
    kill -0 "$viewer_pid" 2>/dev/null || { echo "Camera viewer failed to start."; exit 1; }
    sleep 1
  done
  viewer_ready || { echo "Camera viewer timed out."; exit 1; }
fi
if dashboard_ready; then
  open "$web_url/"
  if [[ -n "$viewer_pid" ]]; then wait "$viewer_pid"; fi
  exit 0
fi
for file in "$detector_python" "$OWL_MODEL_DIR/config.json" ../dji_receiver.py; do
  if [[ ! -e "$file" ]]; then echo "Missing project dependency: $file"; exit 1; fi
done
for port in "$DETECTOR_PORT" "$web_port" "$DASHBOARD_PORT"; do
  if lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null; then
    echo "Port $port is in use. See the dashboard launcher log."; exit 1
  fi
done
"$detector_python" detector/drone_photo.py --port "$DETECTOR_PORT" &
pids+=("$!")
python3 WiredCamera.command &
pids+=("$!")
if ! lsof -nP -iTCP:4221 -sTCP:LISTEN >/dev/null; then
  ANTSDR_IDLE_TIMEOUT=0 python3 ../dji_receiver.py -d --mode "${ANTSDR_MODE:-new}" --antsdr-ip "${ANTSDR_IP:-192.168.1.10}" &
  pids+=("$!")
fi
if [[ -x "$project/gps/start_web.sh" ]] && ! lsof -nP -iTCP:8120 -sTCP:LISTEN >/dev/null; then
  (cd "$project/gps" && GPS_NO_OPEN=1 exec ./start_web.sh) &
  pids+=("$!")
fi
python3 droneid_web.py --http-port "$web_port" --dashboard-root "http://127.0.0.1:$DASHBOARD_PORT/" --detector-url "http://127.0.0.1:$DETECTOR_PORT" --camera-file "$project/camera_site.json" &
pids+=("$!")
echo "Waiting for the detector and dashboards..."
for ((tick=0; tick<120; tick++)); do
  for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null || { echo "A service exited. See the message above."; exit 1; }; done
  if curl -fsS --max-time 1 "http://127.0.0.1:$DETECTOR_PORT/track/status" >/dev/null 2>&1 &&
     curl -fsS --max-time 1 "$SDR_URL" >/dev/null 2>&1 &&
     curl -fsS --max-time 1 "http://127.0.0.1:$DASHBOARD_PORT/" >/dev/null 2>&1; then
    open "$web_url/"
    echo "Press Ctrl+C here to close the fixed stack."
    wait
    exit
  fi
  sleep 1
done
echo "Timed out waiting for camera services."
exit 1
