#!/bin/bash
# Start the DroneID presence dashboard only (expects dji_receiver.py on :4221).
set -e
cd "$(dirname "$0")"
python3 -c "import zmq" 2>/dev/null || python3 -m pip install --user pyzmq
exec python3 droneid_web.py \
  --http-port "${DRONEID_WEB_PORT:-8110}" \
  --timeout "${DRONEID_TIMEOUT:-10}" \
  "$@"
