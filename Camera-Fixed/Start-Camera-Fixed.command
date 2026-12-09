#!/bin/bash
set -eu
cd "$(dirname "$0")"
project="${RADAR_PROJECT:-$HOME/Documents/Drone Radar V2}"
work="${DETECTOR_WORK:-$HOME/Documents/Codex/2026-11-24/new-chat-6/work}"
detector_python="$work/clip-photo-test/bin/python"
export OWL_MODEL_DIR="${OWL_MODEL_DIR:-$work/owlvit-photo}"
export DASHBOARD_PORT="${DASHBOARD_PORT:-55732}"
export SDR_URL=http://127.0.0.1:8111/api/state
export DETECTOR_PORT="${DETECTOR_PORT:-18101}"
export WIRED_NO_OPEN=1
export SDR_PAN_SIGN="${SDR_PAN_SIGN:-${CAMERA_PAN_SIGN:--1}}"
for file in "$detector_python" "$OWL_MODEL_DIR/config.json" "$project/antsdr_dji_droneid/dji_receiver.py"; do
  if [[ ! -e "$file" ]]; then echo "Missing project dependency: $file"; exit 1; fi
done
for port in 8090 "$DETECTOR_PORT" 8111 "$DASHBOARD_PORT"; do
  if lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null; then
    echo "Port $port is in use. Stop the currently running camera or radar service and reopen this launcher."
    exit 1
  fi
done
pids=()
cleanup() {
  # Leave the viewer alive until the command producers exit and PTZ has stopped.
  if (( ${#pids[@]} )); then
    for pid in "${pids[@]:1}"; do kill "$pid" 2>/dev/null || true; done
    for pid in "${pids[@]:1}"; do wait "$pid" 2>/dev/null || true; done
    if kill -0 "${pids[0]}" 2>/dev/null; then
      curl -fsS --max-time 3 'http://127.0.0.1:8090/ptz?c=stop' >/dev/null ||
        echo "Camera stop unconfirmed."
      kill "${pids[0]}" 2>/dev/null || true
      wait "${pids[0]}" 2>/dev/null || true
    fi
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
python3 viewer.py &
pids+=("$!")
"$detector_python" detector/drone_photo.py --port "$DETECTOR_PORT" &
pids+=("$!")
python3 WiredCamera.command &
pids+=("$!")
if ! lsof -nP -iTCP:4221 -sTCP:LISTEN >/dev/null; then
  ANTSDR_IDLE_TIMEOUT=0 python3 "$project/antsdr_dji_droneid/dji_receiver.py" -d --mode "${ANTSDR_MODE:-new}" --antsdr-ip "${ANTSDR_IP:-192.168.1.10}" &
  pids+=("$!")
fi
if [[ -x "$project/gps/start_web.sh" ]] && ! lsof -nP -iTCP:8120 -sTCP:LISTEN >/dev/null; then
  (cd "$project/gps" && GPS_NO_OPEN=1 exec ./start_web.sh) &
  pids+=("$!")
fi
python3 droneid_web.py --http-port 8111 --detector-url "http://127.0.0.1:$DETECTOR_PORT" --camera-file "$project/camera_site.json" &
pids+=("$!")
echo "Waiting for the detector and dashboards..."
for ((tick=0; tick<120; tick++)); do
  for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null || { echo "A service exited. See the message above."; exit 1; }; done
  if curl -fsS --max-time 1 "http://127.0.0.1:$DETECTOR_PORT/track/status" >/dev/null 2>&1 &&
     curl -fsS --max-time 1 http://127.0.0.1:8111/api/state >/dev/null 2>&1 &&
     curl -fsS --max-time 1 "http://127.0.0.1:$DASHBOARD_PORT/" >/dev/null 2>&1; then
    open http://127.0.0.1:8111/
    echo "Press Ctrl+C here to close the fixed stack."
    wait
    exit
  fi
  sleep 1
done
echo "Timed out waiting for camera services."
exit 1
