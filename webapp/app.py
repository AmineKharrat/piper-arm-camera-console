#!/usr/bin/env python3
"""Flask backend for the Piper arm + Percipio camera web console.

Runs ON THE LINUX PC — it is the sole owner of the can0 / piper_sdk
connection while running, so don't run the ~/piper_ws robot scripts at the same time.
Serves the single-page UI and a small REST API; bind to 0.0.0.0 so the Mac's browser can
reach it at http://<this-pc-ip>:<port>.

  PORT=8080 python3 app.py        # or just ./start.sh
"""
import atexit
import os

from flask import Flask, jsonify, request, send_file, send_from_directory

import camera
from robot import RobotController

HERE = os.path.dirname(os.path.abspath(__file__))
app = Flask(__name__, static_folder=os.path.join(HERE, "static"), static_url_path="/static")

robot = RobotController(can_name=os.environ.get("CAN", "can0"))
robot.start()

grabber = None
if os.environ.get("CAM_ENABLED") == "1":
    grabber = camera.Grabber(period=float(os.environ.get("CAM_PERIOD", "1.0")))
    grabber.start()


@atexit.register
def _shutdown():
    # Stop the control loop but leave the arm energized & holding its pose — disabling at a
    # raised pose would drop it under gravity. (Use the UI's Disable at a safe pose instead.)
    try:
        robot.stop()
    except Exception:  # noqa: BLE001
        pass
    if grabber is not None:
        grabber.stop()


def _arg(*names, **kw):
    """Pull a parameter from JSON body, form, or query — robust to sendBeacon/text bodies."""
    default = kw.get("default")
    data = request.get_json(silent=True) or {}
    for n in names:
        if n in data:
            return data[n]
        v = request.values.get(n)
        if v is not None:
            return v
    return default


def _result(ok, msg):
    return jsonify(ok=bool(ok), msg=msg, state=robot.state())


# ----------------------------------------------------------------------------- pages
@app.route("/")
def index():
    return send_from_directory(app.static_folder, "index.html")


# ----------------------------------------------------------------------------- robot API
@app.route("/api/state")
def api_state():
    st = robot.state()
    st["camera"] = camera.info()
    if grabber is not None:
        st["camera_grabber"] = {"last_rc": grabber.last_rc, "last_run": grabber.last_run}
    return jsonify(st)


@app.route("/api/enable", methods=["POST"])
def api_enable():
    return _result(*robot.enable())


@app.route("/api/disable", methods=["POST"])
def api_disable():
    return _result(*robot.disable())


@app.route("/api/estop", methods=["POST"])
def api_estop():
    return _result(*robot.estop())


@app.route("/api/home", methods=["POST"])
def api_home():
    return _result(*robot.home())


@app.route("/api/animate", methods=["POST"])
def api_animate():
    loop = _arg("loop", default=False)
    loop = loop in (True, "true", "True", "1", 1)
    return _result(*robot.animate(_arg("routine", default="wave"), loop=loop))


@app.route("/api/follow", methods=["POST"])
def api_follow():
    """Toggle 'follow the person' (eye-in-hand visual servoing). Body may set {on:true|false}
    to force a state; otherwise it toggles."""
    on = _arg("on", default=None)
    if on in (True, "true", "True", "1", 1):
        return _result(*robot.follow_start()) if robot.state()["mode"] != "follow" else _result(True, "already following")
    if on in (False, "false", "False", "0", 0):
        return _result(*robot.follow_stop())
    return _result(*robot.follow_start())   # toggle


@app.route("/api/jog", methods=["POST"])
def api_jog():
    axis = _arg("axis")
    direction = _arg("dir", "direction", default=1)
    try:
        axis = int(axis)
        direction = int(direction)
    except (TypeError, ValueError):
        return _result(False, "bad jog params")
    return _result(*robot.jog(axis, direction))


@app.route("/api/jog_stop", methods=["POST"])
def api_jog_stop():
    axis = _arg("axis")
    if axis in (None, "", "all"):
        return _result(*robot.jog_stop(None))
    try:
        axis = int(axis)
    except (TypeError, ValueError):
        return _result(False, "bad axis")
    return _result(*robot.jog_stop(axis))


@app.route("/api/speed", methods=["POST"])
def api_speed():
    return _result(*robot.set_speed(_arg("pct", "speed")))


@app.route("/api/gripper", methods=["POST"])
def api_gripper():
    return _result(*robot.set_gripper(_arg("value", "frac", "pos")))


# ----------------------------------------------------------------------------- camera API
# ----------------------------------------------------------------------------- sim API
@app.route("/api/sim.jpg")
def api_sim():
    """Latest offscreen MuJoCo render (SIM mode only). Served as JPEG, like the camera."""
    frame = getattr(robot.piper, "latest_frame", lambda: None)()
    if not frame:
        return ("no frame", 404)
    resp = app.response_class(frame, mimetype="image/jpeg")
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    return resp


@app.route("/api/onboard.jpg")
def api_onboard():
    """Eye-in-hand view the follower servos on: the camera frame with the detected-face box +
    centre crosshair drawn (from the vision tracker). Falls back to the raw sim wrist render."""
    frame = None
    if robot.tracker is not None:
        frame = robot.tracker.annotated_jpeg()
    if not frame:
        frame = getattr(robot.piper, "latest_onboard_jpeg", lambda: None)()
    if not frame:
        return ("no frame", 404)
    resp = app.response_class(frame, mimetype="image/jpeg")
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    return resp


# ----------------------------------------------------------------------------- camera API
@app.route("/api/camera/<which>.png")
def api_camera(which):
    path = camera.path_for(which)
    if not path or not os.path.exists(path):
        return ("no frame", 404)
    resp = send_file(path, mimetype="image/png")
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    return resp


if __name__ == "__main__":
    port = int(os.environ.get("PORT", "8080"))
    print("Piper web console on http://0.0.0.0:%d  (open http://<this-pc-ip>:%d in a browser)" % (port, port))
    # threaded=True: handle concurrent polls + commands; reloader OFF so we don't open can0 twice.
    app.run(host="0.0.0.0", port=port, threaded=True, use_reloader=False, debug=False)
