#!/usr/bin/env python3
"""Smallest check for the follow fix: the servo steps once per camera frame,
holds while the detection is stale, and steps again on the next frame."""
import os
import time

os.environ["SIM"] = "1"          # import sim stand-in, no CAN/hardware needed
import robot

r = robot.RobotController()      # __init__ only sets state; no start(), no piper


class StubTracker(object):
    def __init__(self):
        self.face = {"cx": 480.0, "cy": 240.0, "fw": 80.0, "fh": 80.0,
                     "W": 640, "H": 480, "conf": 1.0, "ts": time.time()}

    def latest(self):
        return dict(self.face)


r.tracker = StubTracker()
r.joints_deg = [0.0] * 6
r.mode = "follow"

# frame 1: face right of centre (ex=0.25) -> step J1 by -FOLLOW_LEAD_DEG (clamped)
r._follow_step(time.monotonic())
assert abs(r.targets_deg[0] - (-2.5)) < 1e-9, r.targets_deg

# same frame, arm has moved meanwhile: must HOLD, not re-chase from the new pose
first = list(r.targets_deg)
r.joints_deg = [1.0, 0, 0, 0, 0, 0]
r._follow_step(time.monotonic())
assert r.targets_deg == first, (r.targets_deg, first)

# frame 2 arrives: steps again, from the current measured pose
r.tracker.face["ts"] = time.time()
r._follow_step(time.monotonic())
assert abs(r.targets_deg[0] - (1.0 - 2.5)) < 1e-9, r.targets_deg

# face lost -> acquire: sweep J1 around the follow-start pose, not a fixed look pose
r._follow_pose = [10.0, 0, 0, 0, 0, 0]
r._follow_t0 = 100.0
r.tracker.face["ts"] = time.time() - 99          # stale
r._follow_step(r._follow_t0)                     # sweep phase 0 -> exactly the start pose
assert r.targets_deg == r._follow_pose, r.targets_deg
r._follow_step(r._follow_t0 + 0.25 / r.FOLLOW_SEARCH_HZ)   # quarter period -> +amplitude
assert abs(r.targets_deg[0] - (10.0 + r.FOLLOW_SEARCH_DEG)) < 1e-6, r.targets_deg

print("ok: follow servo steps once per frame; acquire sweeps around the start pose")
