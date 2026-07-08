#!/usr/bin/env bash
# Start the Piper web console against a MuJoCo SIMULATION — no hardware, no can0, no camera.
# Open http://<this-pc-ip>:${PORT:-8080} in a browser; a "Simulation" panel shows the arm.
#
#   ./start_sim.sh                 # headless: arm rendered into the browser panel (default)
#   SIM_VIEWER=1 ./start_sim.sh    # also open a native MuJoCo window on this PC's display
set -e
cd "$(dirname "$0")"
PORT="${PORT:-8080}"

# Use the project venv (created with: python3 -m venv ../.venv && ../.venv/bin/pip install mujoco flask numpy pillow opencv-python-headless)
PY="../.venv/bin/python"
if [ ! -x "$PY" ]; then
  echo "!! venv not found at $PY"
  echo "   create it:  python3 -m venv ../.venv && ../.venv/bin/pip install mujoco flask numpy pillow opencv-python-headless"
  exit 1
fi
"$PY" -c "import mujoco, flask, numpy, PIL, cv2" 2>/dev/null || {
  echo "installing sim deps into venv ..."; ../.venv/bin/pip install -q mujoco flask numpy pillow opencv-python-headless; }

echo "== Piper web console (SIM / MuJoCo) =="
echo "serving on http://0.0.0.0:${PORT}  ->  open http://<this-pc-ip>:${PORT} in a browser"
[ "${SIM_VIEWER:-}" = "1" ] && echo "   native MuJoCo viewer: ON (window on this PC's display)"

# SIM=1 makes robot.py import sim_piper instead of piper_sdk. Camera stays off.
exec env SIM=1 PORT="$PORT" "$PY" app.py
