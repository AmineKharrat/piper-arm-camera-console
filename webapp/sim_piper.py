#!/usr/bin/env python3
"""MuJoCo-backed stand-in for piper_sdk.C_PiperInterface_V2.

Lets the whole web console (app.py + robot.py + the browser UI) run with NO hardware:
a MuJoCo physics thread plays the role of the arm + servos, and this class exposes the
exact subset of the piper_sdk API that RobotController calls. Enable SIM mode with SIM=1
(see start_sim.sh); robot.py imports this instead of the real SDK.

Fidelity choices (enough to exercise the console, not a digital twin):
  * Wire units match the real SDK: GetArmJointMsgs().joint_state.joint_N is milli-degrees,
    JointCtrl() takes milli-degrees, GripperCtrl() takes micrometres (0..70000 = 0..0.07 m).
  * The MuJoCo position actuators latch their setpoint and HOLD it — same behaviour
    RobotController relies on (stream targets while jogging, go quiet to freeze).
  * speed % (from MotionCtrl_2) is honoured: the commanded setpoint is slew-rate limited so
    the arm visibly moves faster/slower with the speed slider, like the real controller.
  * The menagerie model has gravcomp=1 on every body, so a disabled/estopped arm simply
    HOLDS its pose rather than dropping — safer and steadier for a desk test. (On real
    hardware Disable drops the arm under gravity; the UI still warns about that.)

Visualisation:
  * Default: an offscreen EGL render is served as JPEG at /api/sim.png so any browser on the
    network sees the arm move (matches the project's remote-browser design). No window needed.
  * SIM_VIEWER=1: open a native interactive MuJoCo window on this PC's display instead
    (disables the offscreen render to avoid two GL contexts in one process).
"""
import math
import os
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.environ.get("SIM_MODEL", os.path.join(HERE, "sim_model", "scene.xml"))

# Native window? Then use GLFW for the viewer and skip the offscreen renderer.
_USE_VIEWER = os.environ.get("SIM_VIEWER") == "1"
if not _USE_VIEWER:
    os.environ.setdefault("MUJOCO_GL", "egl")   # headless offscreen render for the browser

import mujoco  # noqa: E402  (after MUJOCO_GL is set)

_RAD2MDEG = 180.0 / math.pi * 1000.0
_MDEG2RAD = math.pi / 180.0 / 1000.0

# Max joint speed (rad/s) at 100% — the speed slider scales this. The console caps speed at
# 30% so the fastest the sim arm slews is ~0.3 * this.
_MAX_RAD_S_AT_100 = 3.14
GRIPPER_CMD_FULL = 70000.0      # micrometres command for a fully open gripper (== 0.07 m span)
_GRIPPER_JOINT_MAX = 0.035      # joint7 travel (m) at full open; span is twice this

# "follow the person" — the mocap person strolls so the arm has something non-trivial to track.
# Lateral (X) motion exercises the base/yaw servo; the gentle bob (Z) exercises the tilt servo.
PERSON_AX, PERSON_WX = 0.22, 2.0 * math.pi * 0.05     # lateral stroll: ±0.22 m @ 0.05 Hz
PERSON_AZ, PERSON_WZ = 0.10, 2.0 * math.pi * 0.037    # height bob:     ±0.10 m @ 0.037 Hz


class _Box(object):
    """Tiny attribute bag so callers can do msg.joint_state.joint_1 etc."""
    def __init__(self, **kw):
        self.__dict__.update(kw)


class C_PiperInterface_V2(object):
    # physics: wake at PHYS_HZ and run enough MuJoCo substeps to stay real-time
    PHYS_HZ = 100
    RENDER_FPS = 20
    RENDER_W = 640
    RENDER_H = 480

    def __init__(self, can_name="can0", start_sdk_joint_limit=True,
                 start_sdk_gripper_limit=True, **_ignored):
        self._can_name = can_name
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

        self.model = mujoco.MjModel.from_xml_path(MODEL_PATH)
        self.data = mujoco.MjData(self.model)
        self._dt = float(self.model.opt.timestep)
        self._substeps = max(1, int(round((1.0 / self.PHYS_HZ) / self._dt)))

        # start folded at the model's "home" keyframe (a natural, visible pose)
        if self.model.nkey > 0:
            mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        mujoco.mj_forward(self.model, self.data)

        # commanded (slew-limited) setpoints, one per actuator (joint1..6 then gripper)
        self._cmd = np.array(self.data.ctrl, dtype=float)
        self._cmd[:6] = self.data.qpos[:6]
        self._target = self._cmd.copy()          # what JointCtrl/GripperCtrl ask for
        self._speed_pct = 15

        self.enabled = False
        self.estopped = False

        # rendering / viewer
        self._renderer = None
        self._cam = None
        self._viewer = None
        self._frame_jpeg = None                  # latest 3rd-person frame (bytes)
        self._last_render = 0.0

        # follow-the-person: eye-in-hand wrist camera + the moving target
        self._t0 = time.monotonic()
        self._face_rgb = None                    # latest wrist-cam RGB (numpy) for the detector
        self._onboard_jpeg = None                # latest wrist-cam JPEG for the UI
        self._wrist_cam = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, "wrist")
        _pid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "person")
        self._person_mocap = int(self.model.body_mocapid[_pid]) if _pid >= 0 else -1
        self._person_home = (np.array(self.data.mocap_pos[self._person_mocap], dtype=float)
                             if self._person_mocap >= 0 else None)

    # ----------------------------------------------------------------- lifecycle
    def ConnectPort(self, *a, **k):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._physics_loop, name="sim-physics", daemon=True)
        self._thread.start()

    def DisconnectPort(self, *a, **k):
        self._running = False
        t = self._thread
        if t is not None:
            t.join(timeout=2.0)
        if self._renderer is not None:
            try:
                self._renderer.close()
            except Exception:  # noqa: BLE001
                pass
            self._renderer = None
        if self._viewer is not None:
            try:
                self._viewer.close()
            except Exception:  # noqa: BLE001
                pass
            self._viewer = None

    # ----------------------------------------------------------------- physics thread
    def _physics_loop(self):
        # GL contexts (offscreen renderer or native window) must be created and used on a
        # single thread — this one. Flask request threads only read self._frame_jpeg.
        if _USE_VIEWER:
            try:
                from mujoco import viewer as mj_viewer   # note: avoid `import mujoco.viewer`
                self._viewer = mj_viewer.launch_passive(self.model, self.data)
            except Exception as e:  # noqa: BLE001
                print("sim: native viewer unavailable (%s) — running headless" % e)
                self._viewer = None
        else:
            try:
                self._renderer = mujoco.Renderer(self.model, height=self.RENDER_H, width=self.RENDER_W)
                self._cam = mujoco.MjvCamera()
                self._cam.azimuth, self._cam.elevation = 120.0, -20.0
                self._cam.distance, self._cam.lookat[:] = 1.1, (0.0, 0.0, 0.25)
            except Exception as e:  # noqa: BLE001
                print("sim: offscreen renderer unavailable (%s) — no /api/sim.png" % e)
                self._renderer = None

        period = 1.0 / self.PHYS_HZ
        next_t = time.monotonic()
        while self._running:
            with self._lock:
                self._apply_and_step()
            now = time.monotonic()
            if (self._viewer is not None) or (self._renderer is not None
                                              and now - self._last_render >= 1.0 / self.RENDER_FPS):
                self._render(now)
            next_t += period
            sleep = next_t - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_t = time.monotonic()       # fell behind — don't spiral

    def _move_person(self):
        """Kinematically stroll the mocap 'person' so the follower has a moving target."""
        if self._person_mocap < 0:
            return
        t = time.monotonic() - self._t0
        x = self._person_home[0] + PERSON_AX * math.sin(PERSON_WX * t)
        z = self._person_home[2] + PERSON_AZ * math.sin(PERSON_WZ * t)
        self.data.mocap_pos[self._person_mocap] = (x, self._person_home[1], z)

    def _apply_and_step(self):
        self._move_person()
        # slew the commanded setpoint toward the target at the speed-limited rate
        max_step = _MAX_RAD_S_AT_100 * (self._speed_pct / 100.0) * self._dt
        if self.estopped:
            self._target[:6] = self.data.qpos[:6]    # quick-stop: freeze where we are
        for _ in range(self._substeps):
            delta = np.clip(self._target - self._cmd, -max_step, max_step)
            delta[6] = self._target[6] - self._cmd[6]   # gripper: no slew limit
            self._cmd += delta
            self.data.ctrl[:] = self._cmd
            mujoco.mj_step(self.model, self.data)

    def _render(self, now):
        self._last_render = now
        if self._viewer is not None:
            try:
                self._viewer.sync()
            except Exception:  # noqa: BLE001
                pass
            return
        from PIL import Image
        import io
        try:
            # 3rd-person view (the existing "Simulation" panel)
            self._renderer.update_scene(self.data, camera=self._cam)
            rgb = self._renderer.render()
            buf = io.BytesIO()
            Image.fromarray(rgb).save(buf, format="JPEG", quality=70)
            self._frame_jpeg = buf.getvalue()
        except Exception:  # noqa: BLE001
            pass
        try:
            # eye-in-hand wrist view — RGB for the face detector, JPEG for the onboard panel
            if self._wrist_cam >= 0:
                self._renderer.update_scene(self.data, camera=self._wrist_cam)
                wrgb = self._renderer.render()
                self._face_rgb = wrgb.copy()
                buf2 = io.BytesIO()
                Image.fromarray(wrgb).save(buf2, format="JPEG", quality=70)
                self._onboard_jpeg = buf2.getvalue()
        except Exception:  # noqa: BLE001
            pass

    def latest_frame(self):
        return self._frame_jpeg

    def latest_face_frame(self):
        """Latest wrist-cam RGB (HxWx3 numpy) for the vision detector, or None."""
        return self._face_rgb

    def latest_onboard_jpeg(self):
        """Latest wrist-cam frame as JPEG bytes for the UI onboard panel, or None."""
        return self._onboard_jpeg

    # ----------------------------------------------------------------- telemetry reads
    def _qpos_mdeg(self, i):
        return int(round(self.data.qpos[i] * _RAD2MDEG))

    def GetArmJointMsgs(self):
        with self._lock:
            js = _Box(**{"joint_%d" % i: self._qpos_mdeg(i - 1) for i in range(1, 7)})
        return _Box(joint_state=js)

    def GetArmGripperMsgs(self):
        with self._lock:
            # report ~commanded micrometres back (joint7 travel * 2 == span)
            angle = int(round(self.data.qpos[6] / _GRIPPER_JOINT_MAX * GRIPPER_CMD_FULL))
        return _Box(gripper_state=_Box(grippers_angle=angle))

    def GetArmEnableStatus(self):
        return [self.enabled] * 6

    def GetCanFps(self):
        return 200.0 if self._running else 0.0

    def isOk(self):
        return bool(self._running)

    # ----------------------------------------------------------------- motion writes
    def MotionCtrl_2(self, ctrl_mode, move_mode, speed, *a, **k):
        try:
            self._speed_pct = max(1, min(100, int(speed)))
        except (TypeError, ValueError):
            pass

    def JointCtrl(self, j1, j2, j3, j4, j5, j6, *a, **k):
        mdeg = (j1, j2, j3, j4, j5, j6)
        with self._lock:
            for i in range(6):
                lo, hi = self.model.actuator_ctrlrange[i]
                self._target[i] = float(np.clip(mdeg[i] * _MDEG2RAD, lo, hi))

    def GripperCtrl(self, angle_um, effort=1000, mode=0x01, set_zero=0, *a, **k):
        # micrometres of span -> joint7 target (half the span); clamp to joint travel
        tgt = (float(angle_um) * 1e-6) / 2.0
        with self._lock:
            self._target[6] = float(np.clip(tgt, 0.0, _GRIPPER_JOINT_MAX))

    # ----------------------------------------------------------------- enable / estop
    def EnablePiper(self):
        with self._lock:
            self.enabled = True
            self.estopped = False
        return True

    def DisablePiper(self):
        with self._lock:
            self.enabled = False
        return True

    def EmergencyStop(self, code):
        with self._lock:
            if code == 0x02:                 # resume
                self.estopped = False
            else:                            # 0x01 quick-stop
                self.estopped = True
                self._target[:6] = self.data.qpos[:6]
        return True
