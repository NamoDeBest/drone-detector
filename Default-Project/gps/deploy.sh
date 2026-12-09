#!/bin/zsh
# Copy pico_main.py to the Pico as main.py, then reset it.
#
#   ./deploy.sh                         # auto-detect the Pico
#   ./deploy.sh /dev/cu.usbmodem1101    # explicit port
set -e
cd "$(dirname "$0")"

if ! python3 -c 'import mpremote' >/dev/null 2>&1; then
  echo "mpremote is missing. Install it with:"
  echo "  python3 -m pip install mpremote"
  exit 1
fi

args=()
if [[ -n "${1:-}" ]]; then
  args=(connect "$1")
fi

echo "Copying pico_main.py -> :main.py ..."
python3 -m mpremote "${args[@]}" cp pico_main.py :main.py
echo "Resetting the Pico ..."
python3 -m mpremote "${args[@]}" reset
echo "Done. Open the dashboard with ./start_web.sh"
