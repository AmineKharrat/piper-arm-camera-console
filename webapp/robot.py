#!/usr/bin/env python3
"""RobotController — sole owner of the piper_sdk / can0 connection for the web app.

Concurrency model (important for safety):
  * Exactly ONE control thread performs ALL motion SDK writes (JointCtrl / MotionCtrl_2 /
    GripperCtrl) and reads telemetry into shared state.
  * HTTP request handlers only mutate *intent* (jog deadlines, mode, speed, enable/estop
    requests) under a single RLock; they never drive joints directly. enable/disable/estop
    issue their (fast) SDK calls under the same lock so all CAN access is serialized.

Motion model:
  * Position mode (MotionCtrl_2(0x01,0x01,speed,0x00) + JointCtrl). A commanded joint
    setpoint is latched by the servo, so the arm HOLDS where it was last told to go even
    when we stop sending. We exploit that: while jogging we stream targets; on release we
    send one final "freeze at the current measured pose" and then go quiet — the arm holds.

Dead-man / watchdog:
  * Each jog tick from the UI sets a per-axis deadline = now + JOG_DEADMAN. The control loop
    only drives an axis while its deadline is fresh. Button release, websocket/poll stop,
    page close or network drop all simply stop the ticks -> the axis freezes within
    JOG_DEADMAN. Overshoot is bounded because the target never leads the measured angle by
    more than JOG_LEAD_DEG.
"""
import math
import os
import threading
import time

import vision

# SIM=1 swaps the real CAN/piper_sdk arm for a MuJoCo simulation (see sim_piper.py) so the
# whole console runs with no hardware. The rest of this file is identical either way.
SIM = os.environ.get("SIM") == "1"
if SIM:
    from sim_piper import C_PiperInterface_V2
else:
    from piper_sdk import C_PiperInterface_V2


def _percipio_source():
    """REAL-robot frame source for the face tracker: the latest Percipio color frame.
    Returns RGB (matching the sim source) or None if no frame yet / OpenCV missing.
    A frame is returned ONCE (gated on file mtime): re-feeding the same stale image would
    re-stamp the detection as fresh and make the follow servo chase an old face position.
    cam_grab writes color at the full camera frame rate (tmp+rename, so no torn reads)."""
    try:
        import cv2
        path = "/tmp/cam_color.png"
        mt = os.path.getmtime(path)
        if mt == _percipio_source._mtime:
            return None
        bgr = cv2.imread(path)
        if bgr is None:
            return None                # partially written file — retry next tick
        _percipio_source._mtime = mt
        bgr = cv2.rotate(bgr, cv2.ROTATE_180)  # camera is mounted upside down on the wrist
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    except Exception:  # noqa: BLE001
        return None
_percipio_source._mtime = 0.0

# --- joint software limits (radians) — mirrors piper_sdk's own clamp table so the UI
#     slider ranges match what start_sdk_joint_limit=True will enforce on the wire. ---
_LIMITS_RAD = {
    1: (-2.6179, 2.6179),
    2: (0.0, 3.14),
    3: (-2.967, 0.0),
    4: (-1.745, 1.745),
    5: (-1.22, 1.22),
    6: (-2.09439, 2.09439),
}
LIMITS_DEG = {j: (math.degrees(lo), math.degrees(hi)) for j, (lo, hi) in _LIMITS_RAD.items()}

GRIPPER_MAX = 70000  # gripper full-open command unit (1e-6 m); range param is 0..0.07 m


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class RobotController(object):
    CONTROL_HZ = 50          # control/telemetry loop rate
    JOG_DEADMAN = 0.35       # s — no jog tick within this window => stop that axis
    JOG_LEAD_DEG = 4.0       # target leads the measured angle by at most this (bounds overshoot)
    HOME_TOL_DEG = 0.6       # "reached zero" tolerance
    HOME_TIMEOUT = 35.0      # s — give up homing (hold) after this
    SPEED_DEFAULT = 15       # % — conservative default
    SPEED_CAP = 30           # % — hard cap, never exceeded
    SPEED_MIN = 1
    ENABLE_TIMEOUT = 4.0     # s — EnablePiper retry budget
    RECONNECT_EVERY = 2.0    # s — retry cadence while the CAN link is down
    CONNECT_GRACE = 1.5      # s — ignore isOk() right after (re)connect while fps warms up
    LOOP_DEADMAN = 4.0       # s — auto-stop a looping animation if the UI stops polling /api/state

    # --- follow-the-person (eye-in-hand image-based visual servoing) -------------------
    # Acquire phase: hold the pose the arm was in when follow started and sweep J1 slightly
    # around it to find the face — never drives away from where the user left the arm.
    # The servo then keeps the face centred.
    FOLLOW_SEARCH_DEG = 12.0  # J1 sweep amplitude (deg) around the start pose while searching
    FOLLOW_SEARCH_HZ = 0.08   # slow sweep (~12 s period) so the detector gets sharp frames
    # Verified in sim (dcx/dJ1=+7.9 px/deg, dcy/dJ5=-8.5 px/deg, ~zero cross-coupling):
    FOLLOW_TILT_JOINT = 5    # J5 (wrist pitch) tilts the view vertically, cleanly decoupled
    FOLLOW_SIGN_YAW = -1.0   # +image-x error (face right) -> decrease J1 to recentre
    FOLLOW_SIGN_TILT = 1.0   # +image-y error (face low)  -> increase J5 to recentre
    FOLLOW_KP_YAW = 24.0     # deg per unit normalised x-error (error in [-0.5, 0.5])
    FOLLOW_KP_TILT = 24.0    # deg per unit normalised y-error
    FOLLOW_DEADBAND = 0.045  # normalised image error inside which we don't move (anti-jitter)
    FOLLOW_LEAD_DEG = 2.5    # max target step per control tick (bounds chase speed/overshoot)
    FOLLOW_LOSS = 2.5        # s without a fresh face -> re-acquire (tolerates several missed detections)
    # --- Animation routines: each oscillates around the pose captured at start and settles back.
    #     Each joint entry is (amp_deg, phase_rad, kind): 'sine' = bipolar swing about the base;
    #     'bump' = unipolar 0->amp->0 (sign of amp picks direction) so a joint biased toward a limit
    #     (e.g. shoulder/elbow near 0) moves only into the roomy side. Targets are always clamped to
    #     joint limits, so it stays safe regardless of the starting pose.
    #       'wave' — small, wrist + tiny base, stays very near the current pose.
    #       'dance' — larger: wide base sweep + shoulder/elbow reach + big wrist flourish (needs clearance).
    ANIM_ROUTINES = {
        "wave": {"duration": 10.0, "freq": 0.30, "joints": {
            1: (6.0, 0.0, "sine"), 4: (12.0, 1.5708, "sine"),
            5: (10.0, 3.1416, "sine"), 6: (15.0, 1.0472, "sine")}},
        "dance": {"duration": 15.0, "freq": 0.20, "joints": {
            1: (30.0, 0.0, "sine"), 2: (16.0, 0.0, "bump"), 3: (-16.0, 0.0, "bump"),
            4: (25.0, 1.5708, "sine"), 5: (20.0, 3.1416, "sine"), 6: (45.0, 1.0472, "sine")}},
    }

    def __init__(self, can_name="can0"):
        self._lock = threading.RLock()
        self._can_name = can_name
        self.piper = None

        # --- shared state (read by /api/state, written by the control loop) ---
        self.connected = False
        self.enabled = False          # ground truth from GetArmEnableStatus()
        self.estopped = False
        self.mode = "idle"            # 'idle' | 'jog' | 'home'
        self.error = ""
        self.joints_deg = [0.0] * 6   # measured
        self.targets_deg = [0.0] * 6  # commanded setpoints
        self.gripper_angle = 0        # measured (raw sdk units)
        self.speed_pct = self.SPEED_DEFAULT
        self.can_fps = 0.0            # CAN rx frame rate (0 => link dead)

        # --- intent (set by handlers, consumed by the loop) ---
        self._active_jogs = {}        # axis(1..6) -> deadline (monotonic)
        self._jog_dir = {}            # axis(1..6) -> last direction (+1 / -1)
        self._home_deadline = 0.0
        self._was_moving = False
        self._gripper_cmd = None      # pending gripper fraction 0..1, or None
        self._last_enable_check = 0.0
        self._next_reconnect = 0.0    # monotonic gate for reconnect attempts
        self._connect_time = 0.0      # monotonic time of last successful (re)connect
        self._anim_start = 0.0        # monotonic start of the current animation
        self._anim_base = [0.0] * 6   # pose the animation oscillates around
        self._anim_name = "wave"      # which routine is playing
        self._anim_loop = False       # repeat the routine until stopped
        self._last_state_poll = 0.0   # monotonic time of last /api/state (loop dead-man)

        # --- follow-the-person ---
        self.tracker = None           # vision.FaceTracker (started in start())
        self._follow_acquired = False  # True once a face is seen (servo phase); else acquire phase
        self._face_locked = False     # latest: is a fresh face currently tracked?
        self._face_ex = 0.0           # latest normalised image x-error (for UI/telemetry)
        self._face_ey = 0.0           # latest normalised image y-error
        self._follow_seen_ts = 0.0    # ts of the last detection the servo consumed
        self._follow_pose = [0.0] * 6  # pose captured at follow_start (acquire/search centre)
        self._follow_t0 = 0.0         # monotonic start of follow (search sweep phase)

        self._running = False
        self._thread = None

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._connect()
        # Face tracker: SIM pulls the MuJoCo wrist-cam render; REAL reads the Percipio frame.
        # Same detector either way (see vision.py). It runs continuously so the onboard panel
        # always shows what the camera sees; the follow mode consumes its output.
        source = ((lambda: self.piper.latest_face_frame()) if SIM else _percipio_source)
        self.tracker = vision.FaceTracker(source)
        self.tracker.start()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="piper-control", daemon=True)
        self._thread.start()

    def _connect(self):
        last = None
        for _ in range(3):
            try:
                self.piper = C_PiperInterface_V2(
                    self._can_name,
                    start_sdk_joint_limit=True,
                    start_sdk_gripper_limit=True,
                )
                # piper_init=False: skip the connect-time query burst (0x472/0x4AF). The arm
                # firmware has hung when hit with these repeatedly (esp. during its own boot),
                # and the app uses its own limits table, so the queries buy nothing.
                self.piper.ConnectPort(piper_init=False)
                time.sleep(0.4)
                with self._lock:
                    self.connected = True
                    self.error = ""
                    self._connect_time = time.monotonic()
                    self.targets_deg = self._read_joints_deg()
                return
            except Exception as e:  # noqa: BLE001
                last = e
                time.sleep(0.5)
        with self._lock:
            self.connected = False
            self.error = "connect failed: %s" % last

    def _reconnect(self):
        """Re-open the CAN port on a fresh socket. Recovers when the candleLight USB-CAN
        adapter re-enumerates (USB disconnect/reconnect) and strands the old socket — the
        symptom is isOk()==False / CAN fps 0 while the kernel can0 keeps receiving."""
        self.error = "CAN link down — reconnecting to %s…" % self._can_name
        try:
            if self.piper is not None:
                self.piper.DisconnectPort()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.piper = C_PiperInterface_V2(
                self._can_name, start_sdk_joint_limit=True, start_sdk_gripper_limit=True,
            )
            self.piper.ConnectPort(piper_init=False)   # see _connect: no query burst
            self._connect_time = time.monotonic()
        except Exception as e:  # noqa: BLE001
            self.error = "reconnect failed: %s" % e

    def stop(self):
        """Stop the control loop. Does NOT disable/estop — the arm keeps holding its pose
        (disabling at a raised pose would drop it under gravity)."""
        self._running = False
        t = self._thread
        if t is not None:
            t.join(timeout=1.0)
        if self.tracker is not None:
            self.tracker.stop()

    # ------------------------------------------------------------------ telemetry helpers
    def _read_joints_deg(self):
        js = self.piper.GetArmJointMsgs().joint_state
        return [getattr(js, "joint_%d" % i) / 1000.0 for i in range(1, 7)]

    # ------------------------------------------------------------------ control loop
    def _loop(self):
        period = 1.0 / self.CONTROL_HZ
        while self._running:
            t = time.monotonic()
            with self._lock:
                try:
                    self._tick(t)
                except Exception as e:  # noqa: BLE001 — never let the loop die
                    self.connected = False
                    self.error = "loop: %s" % e
            dt = period - (time.monotonic() - t)
            if dt > 0:
                time.sleep(dt)

    def _tick(self, t):
        # 0) link liveness — the SDK's CanMonitor flips isOk() False when no CAN frames
        #    arrive (e.g. the USB-CAN adapter re-enumerated and stranded our socket). Reading
        #    joints would otherwise return STALE cached values and hide the dead link.
        try:
            self.can_fps = float(self.piper.GetCanFps())
        except Exception:  # noqa: BLE001
            self.can_fps = 0.0
        try:
            ok = bool(self.piper.isOk())
        except Exception:  # noqa: BLE001
            ok = False
        warming = (t - self._connect_time) < self.CONNECT_GRACE
        if not ok and not warming:
            self.connected = False
            self.enabled = False
            self._active_jogs.clear()
            self._was_moving = False
            self.mode = "idle"
            self.error = "CAN link down (USB adapter re-enumerated?) — reconnecting…"
            if t >= self._next_reconnect:
                self._next_reconnect = t + self.RECONNECT_EVERY
                self._reconnect()
            return
        self.connected = True
        if self.error and ("link" in self.error or "reconnect" in self.error):
            self.error = ""

        # 1) read measured telemetry
        self.joints_deg = self._read_joints_deg()
        if t - self._last_enable_check > 0.2:
            self._last_enable_check = t
            try:
                self.enabled = all(self.piper.GetArmEnableStatus())
            except Exception:  # noqa: BLE001
                pass
            try:
                self.gripper_angle = self.piper.GetArmGripperMsgs().gripper_state.grippers_angle
            except Exception:  # noqa: BLE001
                pass

        # 2) if not safe to move, make sure we are quiet and aligned
        if self.estopped or not self.enabled:
            self._active_jogs.clear()
            self._was_moving = False
            if self.mode != "idle":
                self.mode = "idle"
            return

        # 3) decide motion for this cycle
        # expire stale jog deadlines (button release / disconnect / page close)
        for axis in [a for a, dl in self._active_jogs.items() if t > dl]:
            del self._active_jogs[axis]

        motion = False
        if self.mode == "home":
            self.targets_deg = [0.0] * 6
            motion = True
            err = max(abs(v) for v in self.joints_deg)
            if err <= self.HOME_TOL_DEG or t > self._home_deadline:
                self.mode = "idle"
        elif self.mode == "animate":
            if self._anim_loop and (t - self._last_state_poll) > self.LOOP_DEADMAN:
                # console stopped polling (tab closed / network lost) -> stop the loop safely.
                # Leaving motion unset lets the stop-edge freeze the arm at its current pose.
                self.mode = "idle"
                self._anim_loop = False
            else:
                r = self.ANIM_ROUTINES.get(self._anim_name) or self.ANIM_ROUTINES["wave"]
                dur = r["duration"]
                te = t - self._anim_start
                if te >= dur:
                    self.targets_deg = list(self._anim_base)   # settle back at the captured pose
                    if self._anim_loop:
                        self._anim_start = t                   # ...then immediately repeat
                    else:
                        self.mode = "idle"
                else:
                    env = math.sin(math.pi * te / dur)         # smooth 0->1->0 amplitude ramp
                    w = 2.0 * math.pi * r["freq"]
                    tg = list(self._anim_base)
                    for j, (amp, phase, kind) in r["joints"].items():
                        lo, hi = LIMITS_DEG[j]
                        if kind == "bump":
                            off = amp * env * (0.5 - 0.5 * math.cos(w * te + phase))
                        else:
                            off = amp * env * math.sin(w * te + phase)
                        tg[j - 1] = _clamp(self._anim_base[j - 1] + off, lo, hi)
                    self.targets_deg = tg
                motion = True
        elif self.mode == "follow":
            if (t - self._last_state_poll) > self.LOOP_DEADMAN:
                # console stopped polling (tab closed / network lost) -> stop safely.
                self.mode = "idle"
            else:
                motion = self._follow_step(t)
        elif self._active_jogs:
            self.mode = "jog"
            for axis, _dl in self._active_jogs.items():
                lo, hi = LIMITS_DEG[axis]
                direction = 1.0 if self._jog_dir.get(axis, 1) >= 0 else -1.0
                tgt = self.joints_deg[axis - 1] + direction * self.JOG_LEAD_DEG
                self.targets_deg[axis - 1] = _clamp(tgt, lo, hi)
            motion = True
        else:
            self.mode = "idle"

        # 4) emit motion command (or a single clean freeze on the stopping edge)
        if motion:
            self._send_targets()
            self._was_moving = True
        elif self._was_moving:
            # just stopped: latch a hold exactly at the current measured pose
            self.targets_deg = list(self.joints_deg)
            self._send_targets()
            self._was_moving = False

        # 5) gripper (independent one-shot command)
        if self._gripper_cmd is not None:
            frac = _clamp(self._gripper_cmd, 0.0, 1.0)
            self._gripper_cmd = None
            try:
                self.piper.GripperCtrl(int(frac * GRIPPER_MAX), 1000, 0x01, 0)
            except Exception as e:  # noqa: BLE001
                self.error = "gripper: %s" % e

    def _send_targets(self):
        self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
        self.piper.JointCtrl(*[int(round(v * 1000)) for v in self.targets_deg])

    # ------------------------------------------------------------------ commands (handlers)
    def jog(self, axis, direction):
        """Register/refresh a hold-to-move tick for one axis. Call repeatedly while held."""
        axis = int(axis)
        if axis < 1 or axis > 6:
            return False, "bad axis"
        with self._lock:
            if not self.enabled or self.estopped:
                return False, "not enabled"
            if self.mode in ("home", "animate", "follow"):
                return False, "busy (%s)" % self.mode
            self._jog_dir[axis] = 1 if direction >= 0 else -1
            self._active_jogs[axis] = time.monotonic() + self.JOG_DEADMAN
        return True, "ok"

    def jog_stop(self, axis=None):
        """Explicit release. axis=None stops all. (The dead-man also covers lost ticks.)"""
        with self._lock:
            if axis is None:
                self._active_jogs.clear()
            else:
                self._active_jogs.pop(int(axis), None)
        return True, "ok"

    def home(self):
        with self._lock:
            if not self.enabled or self.estopped:
                return False, "not enabled"
            if self.mode in ("animate", "follow"):
                return False, "busy (%s)" % self.mode
            self._active_jogs.clear()
            self.mode = "home"
            self._home_deadline = time.monotonic() + self.HOME_TIMEOUT
        return True, "ok"

    def animate(self, routine="wave", loop=False):
        """Play a named animation routine — a bounded wiggle around the pose captured now that
        auto-settles back. With loop=True it repeats until stopped (and auto-stops via the UI
        dead-man if the console stops polling). Pressing the SAME routine again (or E-STOP /
        Disable) stops it; a DIFFERENT routine switches to it. Refuses unless enabled; blocked
        while homing."""
        routine = str(routine)
        if routine not in self.ANIM_ROUTINES:
            return False, "unknown routine: %s" % routine
        with self._lock:
            if self.mode == "animate" and self._anim_name == routine:
                self.mode = "idle"          # toggle off -> _was_moving freezes it at the current pose
                self._anim_loop = False
                return True, "animation stopped"
            if not self.enabled or self.estopped:
                return False, "not enabled"
            if self.mode in ("home", "follow"):
                return False, "busy (%s)" % self.mode
            self._active_jogs.clear()
            self._anim_base = list(self.joints_deg)
            self._anim_start = time.monotonic()
            self._last_state_poll = time.monotonic()   # prime the loop dead-man
            self._anim_name = routine
            self._anim_loop = bool(loop)
            self.mode = "animate"
        return True, ("looping: %s" % routine if loop else "animating: %s" % routine)

    # ------------------------------------------------------------------ follow-the-person
    def _follow_step(self, t):
        """One IBVS control step. While no face is seen, sweep J1 slowly around the pose
        captured at follow_start to acquire it; once a face is tracked, keep it centred with
        a proportional servo on the normalised image error (J1 = horizontal pan,
        FOLLOW_TILT_JOINT = vertical tilt).
        Always returns True (follow continuously emits a setpoint; on loss it re-acquires)."""
        face = self.tracker.latest() if self.tracker else None
        fresh = bool(face and (time.time() - face["ts"]) <= self.FOLLOW_LOSS)
        self._face_locked = fresh
        if not fresh:
            # lost / not yet acquired -> small J1 sweep around the follow-start pose
            self._follow_acquired = False
            self._face_ex = self._face_ey = 0.0
            tg = list(self._follow_pose)
            lo1, hi1 = LIMITS_DEG[1]
            sweep = self.FOLLOW_SEARCH_DEG * math.sin(
                2.0 * math.pi * self.FOLLOW_SEARCH_HZ * (t - self._follow_t0))
            tg[0] = _clamp(tg[0] + sweep, lo1, hi1)
            self.targets_deg = tg
            return True

        # One servo step per camera frame, not per 50 Hz tick: between frames the error is
        # stale (the arm already moved), so re-applying it would multiply the effective gain
        # by CONTROL_HZ/frame_rate (50x at the real cam's 1 Hz) and overshoot past the face.
        if face["ts"] == self._follow_seen_ts:
            return True                          # no new measurement — hold the last target
        self._follow_seen_ts = face["ts"]

        W, H = face["W"], face["H"]
        ex = (face["cx"] - W / 2.0) / W          # normalised x-error in [-0.5, 0.5]
        ey = (face["cy"] - H / 2.0) / H          # normalised y-error
        self._face_ex, self._face_ey = ex, ey
        self._follow_acquired = True

        # proportional law with a centre deadband, bounded step per tick (caps chase speed)
        d_yaw = 0.0 if abs(ex) < self.FOLLOW_DEADBAND else self.FOLLOW_SIGN_YAW * self.FOLLOW_KP_YAW * ex
        d_tilt = 0.0 if abs(ey) < self.FOLLOW_DEADBAND else self.FOLLOW_SIGN_TILT * self.FOLLOW_KP_TILT * ey
        d_yaw = _clamp(d_yaw, -self.FOLLOW_LEAD_DEG, self.FOLLOW_LEAD_DEG)
        d_tilt = _clamp(d_tilt, -self.FOLLOW_LEAD_DEG, self.FOLLOW_LEAD_DEG)

        base = list(self.joints_deg)             # hold all joints at measured...
        lo1, hi1 = LIMITS_DEG[1]
        ti = self.FOLLOW_TILT_JOINT - 1
        lot, hit = LIMITS_DEG[self.FOLLOW_TILT_JOINT]
        base[0] = _clamp(base[0] + d_yaw, lo1, hi1)        # ...then pan + tilt toward the face
        base[ti] = _clamp(base[ti] + d_tilt, lot, hit)
        self.targets_deg = base
        return True

    def follow_start(self):
        """Toggle 'follow the person'. Acquires the face with the eye-in-hand camera by
        sweeping slightly around the CURRENT pose, then keeps it centred. Pressing again
        (or E-STOP / Disable) stops it (freezing at the current pose). Refuses unless
        enabled and vision is available; blocked while homing/animating."""
        with self._lock:
            if self.mode == "follow":
                self.mode = "idle"               # toggle off -> stop edge freezes the pose
                return True, "follow stopped"
            if not self.enabled or self.estopped:
                return False, "not enabled"
            if self.mode in ("home", "animate"):
                return False, "busy (%s)" % self.mode
            if not (self.tracker and self.tracker.available):
                return False, "vision unavailable (OpenCV/cascade missing)"
            self._active_jogs.clear()
            self._follow_pose = list(self.joints_deg)   # search around where the arm is NOW
            self._follow_t0 = time.monotonic()
            self._follow_acquired = False
            self._face_locked = False
            self._face_ex = self._face_ey = 0.0
            self._follow_seen_ts = 0.0
            self._last_state_poll = time.monotonic()   # prime the loop dead-man
            self.mode = "follow"
        return True, "following person"

    def follow_stop(self):
        with self._lock:
            if self.mode == "follow":
                self.mode = "idle"
        return True, "ok"

    def set_speed(self, pct):
        try:
            pct = int(pct)
        except (TypeError, ValueError):
            return False, "bad speed"
        pct = int(_clamp(pct, self.SPEED_MIN, self.SPEED_CAP))
        with self._lock:
            self.speed_pct = pct
        return True, pct

    def set_gripper(self, frac):
        try:
            frac = float(frac)
        except (TypeError, ValueError):
            return False, "bad gripper value"
        with self._lock:
            if not self.enabled or self.estopped:
                return False, "not enabled"
            self._gripper_cmd = _clamp(frac, 0.0, 1.0)
        return True, "ok"

    def enable(self):
        """Enable (or recover from E-STOP). Always sends a resume FIRST: the arm firmware can
        latch into E-STOP (0x2A1 arm_status=0x01) from a previous run — it survives an app
        restart, pins ctrl_mode in STANDBY, and silently drops every JointCtrl while telemetry
        keeps streaming (looks 'enabled & healthy' but won't move — bitten 3x). Resume is a
        harmless no-op when not estopped. Then retries EnablePiper for ENABLE_TIMEOUT and snaps
        targets to the measured pose so nothing jumps on the next command."""
        with self._lock:
            try:
                self.piper.EmergencyStop(0x02)  # resume — clears any firmware E-STOP latch
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.05)
        ok = False
        deadline = time.monotonic() + self.ENABLE_TIMEOUT
        while time.monotonic() < deadline:
            with self._lock:
                try:
                    ok = bool(self.piper.EnablePiper())
                except Exception as e:  # noqa: BLE001
                    self.error = "enable: %s" % e
            if ok:
                break
            time.sleep(0.02)
        with self._lock:
            if ok:
                self.estopped = False
                self.enabled = True
                self.mode = "idle"
                self._was_moving = False
                self._active_jogs.clear()
                try:
                    self.targets_deg = self._read_joints_deg()
                except Exception:  # noqa: BLE001
                    pass
        return ok, ("enabled" if ok else "enable timeout")

    def disable(self):
        """Power down the motors. WARNING: arm goes limp and will drop under gravity if
        raised — the UI confirms first. Move to a low/folded pose before using this."""
        with self._lock:
            self._active_jogs.clear()
            self.mode = "idle"
            self._was_moving = False
            try:
                self.piper.DisablePiper()
                self.enabled = False
            except Exception as e:  # noqa: BLE001
                return False, "disable: %s" % e
        return True, "disabled"

    def estop(self):
        """Big red button: quick-stop all motion immediately."""
        with self._lock:
            self._active_jogs.clear()
            self.mode = "idle"
            self._was_moving = False
            self.estopped = True
            try:
                self.piper.EmergencyStop(0x01)
            except Exception as e:  # noqa: BLE001
                return False, "estop: %s" % e
        return True, "estopped"

    # ------------------------------------------------------------------ state snapshot
    def state(self):
        with self._lock:
            self._last_state_poll = time.monotonic()   # heartbeat for the looping-animation dead-man
            return {
                "sim": SIM,
                "connected": self.connected,
                "enabled": self.enabled,
                "estopped": self.estopped,
                "mode": self.mode,
                "anim": (self._anim_name if self.mode == "animate" else None),
                "anim_loop": (self._anim_loop if self.mode == "animate" else False),
                "vision": bool(self.tracker and self.tracker.available),
                "follow": {
                    "active": self.mode == "follow",
                    "locked": self._face_locked if self.mode == "follow" else False,
                    "acquired": self._follow_acquired if self.mode == "follow" else False,
                    "ex": round(self._face_ex, 3),
                    "ey": round(self._face_ey, 3),
                },
                "error": self.error,
                "can_fps": round(self.can_fps, 1),
                "joints": [round(v, 2) for v in self.joints_deg],
                "targets": [round(v, 2) for v in self.targets_deg],
                "gripper_angle": self.gripper_angle,
                "speed_pct": self.speed_pct,
                "speed_cap": self.SPEED_CAP,
                "speed_min": self.SPEED_MIN,
                "limits": [list(LIMITS_DEG[j]) for j in range(1, 7)],
                "ts": time.time(),
            }
