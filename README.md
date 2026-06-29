# Piper arm + Percipio camera — web console

A single-page web console that runs **on a Linux PC** and lets you, from any browser on the same
network:

- **Tele-operate an AgileX Piper** 6-DOF arm — live J1–J6 readout, hold-to-jog (dead-man), home,
  gripper, speed cap, and a big **E-STOP**.
- **View a Percipio GM461 depth camera** — live **color + depth** panels.

It's a small Flask app (no build step for the UI) plus one tiny C++ grabber for the camera.

> ### ⚠️ The one thing that matters most: the camera needs **camport4** (libtycam **4.x**)
> This Percipio GM461 (firmware `R3.13.91`) **cannot** be opened by the old `camport3` / libtycam
> `3.6.75` — it reads the device description from a legacy address the firmware NAKs (`ReadMem
> 0x01500000 → status 1006`). **libtycam 4.x reads it correctly.** Everything below assumes camport4.
> See [Why camport4](#why-camport4-not-camport3) at the bottom.

---

## Hardware assumed

- A **Linux PC** (developed on Ubuntu 18.04 / kernel 5.4, x86_64) with `python3`.
- **AgileX Piper** arm on a USB-CAN adapter → `can0` @ 1 Mbit.
- **Percipio GM461-E1** GigE depth camera on a **dedicated NIC** set to `192.168.7.1/24`
  (the camera lives at `192.168.7.10`).

---

## Quick start

> Clone into **`~/piper_ws`** — `camera.py` runs the grabber at the hard-coded path
> `~/piper_ws/camera/cam_grab`, so the location matters.

```bash
git clone https://github.com/AmineKharrat/piper-arm-camera-console.git ~/piper_ws
cd ~/piper_ws
```

### 1. Dependencies
```bash
python3 -m pip install --user flask piper_sdk     # Flask + AgileX Piper SDK
sudo apt install build-essential libopencv-dev     # to build the camera grabber
```

### 2. Percipio camport4 SDK (required for the camera)
```bash
git clone https://github.com/percipioxyz/camport4.git ~/camport4
# libtycam 4.2.11+; lib at ~/camport4/lib/linux/lib_x64/libtycam.so  (lib_Aarch64 on ARM/Jetson)
echo "$HOME/camport4/lib/linux/lib_x64" | sudo tee /etc/ld.so.conf.d/tycam.conf && sudo ldconfig
```

### 3. Build the camera grabber → `camera/cam_grab`
```bash
CAMPORT4=$HOME/camport4
cd ~/piper_ws/camera
g++ -O2 -std=c++14 cam_grab.cpp -o cam_grab \
    -I"$CAMPORT4/include" \
    $(pkg-config --cflags opencv 2>/dev/null || pkg-config --cflags opencv4) \
    -L"$CAMPORT4/lib/linux/lib_x64" -ltycam \
    $(pkg-config --libs opencv 2>/dev/null || pkg-config --libs opencv4) \
    -lpthread
./cam_grab -ip 192.168.7.10 -n 10   # quick test: writes /tmp/cam_color.png, cam_depth_color.png
```
(On Ubuntu 18.04 the pkg-config module is `opencv`; newer distros use `opencv4` — the line tries both.
 If linking is fiddly, drop `cam_grab.cpp` into `~/camport4/sample/` and build it with the SDK's own
 CMake, which already has the right include/lib/OpenCV flags.)

### 4. Point the camera at `192.168.7.10`
The camera **reverts to a link-local address after every power-cycle**, so set it each time:
```bash
python3 ~/piper_ws/camera/gvcp_discover.py     # find the camera at any address
~/piper_ws/camera/cam_force_ip.sh              # edit it first: set <YOUR-CAMERA-MAC>
```

### 5. Run
```bash
cd ~/piper_ws/webapp
CAM_ENABLED=1 ./start.sh
```
`start.sh` brings `can0` up @1Mbit if needed, installs Flask `--user` if missing, and serves on
`:8080`. With `CAM_ENABLED=1`, the app launches **one persistent `cam_grab -loop`** that refreshes the
frames and **auto-restarts it** if the camera drops. Open **`http://<this-pc-ip>:8080`** in a browser.
Stop with **Ctrl-C**.

---

## Simulation (no hardware) — MuJoCo

Don't have the arm yet? Run the **exact same web console** against a MuJoCo physics sim — the
robot is replaced by [`webapp/sim_piper.py`](webapp/sim_piper.py), a drop-in stand-in for the
`piper_sdk` interface, so `app.py`, `robot.py` (50 Hz control loop + dead-man) and the browser UI
are all unchanged. The official AgileX Piper model (MuJoCo Menagerie) ships in
[`webapp/sim_model/`](webapp/sim_model/).

```bash
# one-time: a venv with the sim deps
python3 -m venv .venv && .venv/bin/pip install mujoco flask numpy pillow

cd webapp
./start_sim.sh                 # headless — the arm is rendered into a "Simulation" panel in the browser
SIM_VIEWER=1 ./start_sim.sh    # also open a native interactive MuJoCo window on this PC's display
```

Open `http://<this-pc-ip>:8080`. A **Simulation** panel shows the live MuJoCo render; **Enable →
jog / Home / Wave / Dance / gripper / speed / E-STOP** all drive the simulated arm exactly as they
will the real one. Wire units, latched-setpoint hold, and the speed cap all match the hardware.

> Equivalent to: `SIM=1 ./start.sh` (no `can0`, no camera needed). The model's bodies use
> `gravcomp=1`, so a disabled/estopped sim arm **holds** its pose instead of dropping — steadier
> for a desk test; the real arm still drops on Disable, which the UI warns about.

---

## Configuration (environment variables)

| var          | default        | meaning |
|--------------|----------------|---------|
| `CAM_ENABLED`| *(off)*        | `1` to run the camera grabber |
| `CAM_IP`     | `192.168.7.10` | camera address |
| `CAM_PERIOD` | `1.0`          | min seconds between saved frames (1 fps). Lower = smoother, more load |
| `CAM_FLAGS`  | `-ir=off`      | extra `cam_grab` flags. **Keep `-ir=off`** on a 100 Mb/s link (IR is the biggest bandwidth hog); drop it to also capture IR |
| `PORT`       | `8080`         | web port |

---

## Repository layout

```
webapp/        Flask app — the web console
  app.py         REST API + serves the static UI (binds 0.0.0.0)
  robot.py       RobotController: sole piper_sdk owner, 50 Hz control loop + dead-man
  camera.py      frame provider (serves /tmp PNGs) + supervises cam_grab
  sim_piper.py   MuJoCo stand-in for piper_sdk — runs the console with NO hardware (SIM=1)
  sim_model/     AgileX Piper MJCF (MuJoCo Menagerie) used by the sim
  start.sh       one-command launcher (real arm)
  start_sim.sh   one-command launcher (MuJoCo simulation)
  static/        index.html · style.css · app.js  (single page, no build step)
  README.md      webapp details + safety model + API reference
camera/
  cam_grab.cpp     headless Percipio grabber (camport4) — build to camera/cam_grab
  gvcp_discover.py raw GigE-Vision discovery (find the camera, no SDK needed)
  gvcp_probe.py    GVCP register probe (camera health / firmware diagnosis)
  cam_force_ip.sh  force the camera to 192.168.7.10  (set your camera's MAC first)
robot/           standalone arm scripts: read_state.py · home_zero.py · sniff.py
piper            convenience CLI: ./piper status | read | home | cam-discover | cam-ip | ...
```

> **Hardware-specific bits to adjust for your machine:** the `piper` helper assumes the camera NIC is
> `enp2s0`; `cam_force_ip.sh` and `./piper cam-ip` need **your** camera's MAC (shown as
> `<YOUR-CAMERA-MAC>`). Find it with `gvcp_discover.py`.

---

## Safety model

- **No motion without Enable.** Jog/home/gripper are disabled otherwise.
- **Speed capped server-side at 30%**; `start_sdk_joint_limit=True` clamps every target.
- **Dead-man jog:** a held button re-pings every ~120 ms; the server stops the axis if it hears
  nothing for ~350 ms (covers button release, tab close, network drop).
- **E-STOP** is always visible (and bound to `Esc`).
- The app **never auto-disables** — the arm holds its pose while energized (disabling at a raised
  pose would drop it under gravity). The Disable button warns about this.
- While running, the app is the **sole owner of `can0`** — don't run the `robot/` scripts or
  `./piper read/home/sniff` at the same time.

---

## Troubleshooting

- **Camera panels blank / `cam_grab` can't open the device** → almost always (a) wrong libtycam
  version (must be **4.x**, not 3.6.75), (b) camera IP not set after a power-cycle (step 4), or
  (c) `cam_grab` not built to `camera/cam_grab` / `libtycam.so` not on the loader path.
- **UI connected but the arm won't move** → the USB-CAN adapter re-enumerated (cable bump / power
  blip), stranding the socket (`SendCanMessage … 100017`). The app detects this and auto-reconnects
  in ~2 s; if `can0` is wedged: `sudo ip link set can0 down && sudo ip link set can0 up type can
  bitrate 1000000`, then restart.
- **Color has a magenta cast / image looks upside-down** → cosmetic; in `cam_grab.cpp` adjust
  white-balance handling, or add `cv::flip(m, m, -1)` if the camera is mounted inverted.

---

## Why camport4, not camport3

A raw GigE-Vision (GVCP) probe — no vendor SDK — shows the GM461 is healthy: it answers discovery,
serves all bootstrap registers, and serves its GenICam description at the address it advertises
(`0x01C00000`, reads fine). But **libtycam 3.6.75 reads the description from `0x01500000`**, which
this firmware (`R3.13.91`) answers with GVCP status `0x03EE` (1006) — the exact
`Failed to read device description (-1006)` that camport3 reports, after which the SDK sample aborts.
**libtycam 4.x reads the right address and opens the camera.** `cam_grab.cpp` also handles two
quirks of this unit: it does **not** abort when the depth component refuses image-mode enumeration,
and it decodes the **PFNC** pixel formats the camera emits (Mono8 / Coord3D_C16 / BGR8). You can
reproduce the diagnosis any time with `python3 camera/gvcp_probe.py`.
