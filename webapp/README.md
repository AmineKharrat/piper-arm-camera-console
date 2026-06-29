# Piper web console (`webapp/`)

Browser UI to monitor the Percipio depth camera and tele-operate the AgileX Piper 6-DOF arm.
**Runs on the Linux PC** (it owns `can0`/`piper_sdk`); you view it from the Mac's browser.

## Run (on the Linux PC)
```bash
cd ~/piper_ws/webapp
./start.sh                 # brings can0 up if needed, installs Flask --user, serves :8080
# PORT=9000 ./start.sh     # different port
```
Then in a browser open **http://<this-pc-ip>:8080**. Stop with **Ctrl-C**.

> While this is running it is the **sole owner** of `can0` — don't run `./piper read/home/sniff`
> at the same time.

## What it does
- **Joints** J1–J6 live readout (~10 Hz) with current vs target and per-joint limits.
- **Jog**: *hold* a –/+ button to move (dead-man); release/disconnect/tab-close stops it.
- **Enable / Disable** with a clear status pill; **Home (zero)** with confirm; speed slider
  (default 15 %, hard cap 30 %); **gripper** open/close.
- **E-STOP** (big red button, always visible; `Esc` key also triggers it).
- **Camera** live color + depth panels (Percipio GM461 via the camport4 grabber; see below).

## Safety model
- No motion without **Enable**; jog/home/gripper buttons are disabled otherwise.
- Speed is capped server-side at 30 %; `start_sdk_joint_limit=True` clamps every target.
- Jog is velocity-style with the target leading the measured angle by ≤4° → bounded overshoot.
- Dead-man: each held button re-pings the server every 120 ms; the server stops an axis if it
  hears nothing for 350 ms (covers release, network drop, page close).
- The app **never auto-disables** — the arm holds its pose while energized; disabling at a
  raised pose would drop it under gravity (the Disable button warns about this).

## Camera
Live capture **works** via the Percipio **camport4** SDK (libtycam 4.x). Build the headless grabber
once (`../camera/cam_grab.cpp` → `../camera/cam_grab`) and start the app with **`CAM_ENABLED=1
./start.sh`** — see **`../README.md`** for the build + camport4 details.
- `/api/camera/color.png` and `/api/camera/depth.png` serve `/tmp/cam_color.png` /
  `/tmp/cam_depth_color.png` (no-cache); the UI `<img>`s auto-refresh every 0.5 s.
- `app.py` launches one **persistent** `cam_grab -loop` (and auto-restarts it if the camera drops);
  tune with `CAM_PERIOD` (fps), `CAM_FLAGS` (default `-ir=off`), `CAM_IP`.

## Troubleshooting
- **UI shows connected/enabled but nothing moves (and the camera is blank anyway).**
  The USB-CAN adapter (candleLight) likely **re-enumerated** (USB disconnect/reconnect — a
  cable bump or power blip), stranding the app's socket. Symptom in the log:
  `SendCanMessage(SEND_MESSAGE_FAILED (100017))`; `can0` still shows RX climbing but
  `tx_packets` stuck at 0. The app now **detects this** (CAN fps → 0 / `isOk()` False),
  shows *"CAN link down — reconnecting…"*, and **auto-reconnects** within ~2 s. If it can't
  recover, restart it; if `can0` itself is wedged: `sudo ip link set can0 down && sudo ip link
  set can0 up type can bitrate 1000000`, then restart. The footer shows live **CAN fps**.
- **Camera panels blank** — usually (a) `cam_grab` not built to `../camera/cam_grab`, (b) wrong
  libtycam version (must be **4.x**), or (c) camera IP not set after a power-cycle (`./piper cam-ip`).

## API (for reference)
`GET /api/state` · `POST /api/{enable,disable,estop,home}` ·
`POST /api/jog {axis,dir}` · `POST /api/jog_stop {axis}` ·
`POST /api/speed {pct}` · `POST /api/gripper {value 0..1}` · `GET /api/camera/<color|depth>.png`

## Files
```
app.py        Flask app: REST API + serves the static UI (bind 0.0.0.0)
robot.py      RobotController: sole piper_sdk owner, 50 Hz control loop + dead-man
camera.py     frame provider (serves /tmp pngs) + optional cam_grab (camport4) grabber
static/       index.html · style.css · app.js   (single page, no build step)
start.sh      one-command launcher
```
