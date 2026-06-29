#!/usr/bin/env bash
# Start the Piper web console ON THIS LINUX PC. One command:  ./start.sh
# Opens at  http://<this-pc-ip>:${PORT:-8080}  from the Mac's browser.
#
# This process becomes the SOLE owner of can0 / piper_sdk while running — do NOT run the
# ~/piper_ws robot scripts (read/home/sniff) at the same time.
set -e
cd "$(dirname "$0")"
PORT="${PORT:-8080}"

echo "== Piper web console =="

# 1) can0 must be up @1Mbit (the udev rule normally does this on boot)
if ! ip -br link show can0 2>/dev/null | grep -q "UP"; then
  echo "can0 is down -> bringing it up @1Mbit"
  sudo -n ip link set can0 up type can bitrate 1000000 || {
    echo "!! could not bring up can0 — run: sudo ip link set can0 up type can bitrate 1000000"; exit 1; }
fi
ip -br link show can0

# 2) deps (user install, no root) — Flask only; everything else is stdlib + piper_sdk
if ! python3 -c "import flask" 2>/dev/null; then
  echo "installing Flask (pip3 --user) ..."
  python3 -m pip install --user flask
fi
python3 -c "import piper_sdk" 2>/dev/null || { echo "!! piper_sdk not importable"; exit 1; }

# 3) go
echo "serving on http://0.0.0.0:${PORT}  ->  open http://<this-pc-ip>:${PORT} in a browser"
echo "   (CAM_ENABLED=1 runs the Percipio camera grabber — see ../README.md)"
exec env PORT="$PORT" python3 app.py
