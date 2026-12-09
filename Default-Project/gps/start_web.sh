#!/bin/zsh
# Start the live GPS dashboard and open it in the default browser.
# Extra arguments are passed to web.py, e.g.:
#   ./start_web.sh --port /dev/cu.usbmodem1101
#   ./start_web.sh --host 0.0.0.0
#   ./start_web.sh --demo
# Set GPS_NO_OPEN=1 to keep the browser closed (useful on a headless Mac).
set -e
cd "$(dirname "$0")"

args=("$@")
if [[ "${GPS_NO_OPEN:-0}" != "1" ]]; then
  args+=(--open)
fi
exec python3 web.py "${args[@]}"
