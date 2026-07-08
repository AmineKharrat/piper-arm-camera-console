#!/usr/bin/env python3
"""Camera frame provider for the Percipio GM461.

LIVE CAPTURE WORKS (2026-06-26). The camera streams via the camport4 SDK
(libtycam 4.x). The old libtycam 3.6.75 could not read this camera's device
description (fw R3.13.91); camport4 can. A small headless grabber
(`~/piper_ws/camera/cam_grab`, built against camport4) opens the camera by IP
and writes the PNGs this module serves.

Start the app with CAM_ENABLED=1 to launch one persistent background grabber
that refreshes the frames; the /api/camera/<which>.png endpoint + the
auto-refreshing <img> in the UI then "just work".

Grabber output (from cam_grab): /tmp/cam_color.png, /tmp/cam_depth_color.png,
/tmp/cam_depth_raw.png, /tmp/cam_ir.png

Env knobs:
  CAM_IP      camera IP (default 192.168.7.10). Re-run `./piper cam-ip` after a
              camera power-cycle (it reverts to link-local).
  CAM_PERIOD  min seconds between saved depth/IR frames in loop mode (default 1.0).
              Color is always saved at the full camera frame rate (face tracking
              needs it); this only throttles the heavy depth PNG encodes.
  CAM_FLAGS   extra cam_grab flags, space-separated (default "-ir=off" since the
              UI only shows color+depth; IR is the biggest bandwidth consumer).
"""
import os
import subprocess
import threading
import time

FILES = {
    "color": "/tmp/cam_color.png",
    "depth": "/tmp/cam_depth_color.png",
}

# A frame older than this is considered stale.
FRESH_SECS = 5.0

_GRABBER_BIN = os.path.expanduser("~/piper_ws/camera/cam_grab")
_CAM_IP = os.environ.get("CAM_IP", "192.168.7.10")
_CAM_FLAGS = os.environ.get("CAM_FLAGS", "-ir=off").split()


def path_for(which):
    return FILES.get(which)


def _mtime(p):
    try:
        return os.path.getmtime(p)
    except OSError:
        return None


def available(which):
    """A frame is 'available' if the file exists. (Freshness is reported separately so the
    plumbing can be tested with a static placeholder png dropped into /tmp.)"""
    p = FILES.get(which)
    return bool(p and os.path.exists(p))


def info():
    now = time.time()
    out = {}
    for which, p in FILES.items():
        mt = _mtime(p)
        out[which] = {
            "available": mt is not None,
            "mtime": mt,
            "age": (round(now - mt, 1) if mt is not None else None),
            "fresh": (mt is not None and (now - mt) <= FRESH_SECS),
        }
    return out


class Grabber(object):
    """Runs one persistent `cam_grab -loop` process that continuously refreshes
    /tmp/cam_*.png, and restarts it if it dies (e.g. the camera drops off the
    network). Enabled only when the app is started with CAM_ENABLED=1."""

    def __init__(self, period=1.0):
        self.period = period          # min seconds between saved frames (loop throttle)
        self._running = False
        self._thread = None
        self._proc = None
        self.last_rc = None           # exit code of the last grabber process that died
        self.last_run = None          # time the grabber was (re)started

    def start(self):
        if not os.path.exists(_GRABBER_BIN):
            return False
        self._running = True
        self._thread = threading.Thread(target=self._supervise, name="cam-grabber", daemon=True)
        self._thread.start()
        return True

    def stop(self):
        self._running = False
        p = self._proc
        if p and p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=3)
            except Exception:  # noqa: BLE001
                p.kill()

    def _spawn(self):
        cmd = [_GRABBER_BIN, "-ip", _CAM_IP, "-loop", "-period", str(self.period)] + _CAM_FLAGS
        return subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _supervise(self):
        while self._running:
            try:
                self._proc = self._spawn()
                self.last_run = time.time()
                self._proc.wait()                 # blocks until the grabber exits
                self.last_rc = self._proc.returncode
            except Exception:  # noqa: BLE001
                self.last_rc = -1
            if self._running:
                time.sleep(2.0)                   # backoff before restart (e.g. camera offline)
