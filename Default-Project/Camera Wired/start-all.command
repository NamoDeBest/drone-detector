#!/bin/zsh
# Start any missing Camera Wired services.
set -u
ROOT="/Users/namo/Documents/Default Project"
DET="/Users/namo/Documents/Codex/2026-11-24/new-chat-6"
DASH="/Users/namo/Documents/Codex/2026-11-26/do-u-have-the/WiredCamera.command"

if ! lsof -nP -iTCP:8090 -sTCP:LISTEN >/dev/null 2>&1; then
  echo "Starting viewer..."
  (cd "$ROOT" && nohup python3 viewer.py >/tmp/camera_viewer.log 2>&1 &)
  sleep 2
fi

if ! lsof -nP -iTCP:8100 -sTCP:LISTEN >/dev/null 2>&1; then
  echo "Starting detector..."
  (cd "$DET" && nohup work/clip-photo-test/bin/python drone_photo.py --port 8100 \
    >/tmp/drone_detector_8100.log 2>&1 &)
  for i in {1..40}; do
    lsof -nP -iTCP:8100 -sTCP:LISTEN >/dev/null 2>&1 && break
    sleep 1
  done
fi

if ! lsof -nP -iTCP:55729 -sTCP:LISTEN >/dev/null 2>&1; then
  echo "Starting dashboard..."
  (cd "$ROOT" && DASHBOARD_PORT=55729 nohup "$DASH" \
    >/tmp/wired_camera_dashboard.log 2>&1 &)
  sleep 2
fi

echo
echo "Viewer:    http://127.0.0.1:8090/"
echo "Detector:  http://127.0.0.1:8100/"
echo "Dashboard: http://127.0.0.1:55729/"
echo
curl -s --max-time 4 http://127.0.0.1:8090/status || true
echo
curl -s --max-time 4 http://127.0.0.1:8100/track/status || true
echo
