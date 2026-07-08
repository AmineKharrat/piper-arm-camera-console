#!/usr/bin/env python3
"""Face detector for the 'follow the person' task.

The whole point of this module is that the SAME detector runs in simulation and on the
real robot — only the *frame source* differs:

  * SIM  : frames come from the MuJoCo eye-in-hand wrist camera (sim_piper.latest_face_frame)
  * REAL : frames come from the Percipio color stream (/tmp/cam_color.png written by cam_grab)

A background thread pulls the latest RGB frame from a caller-supplied `source()` callable,
finds the largest face with an OpenCV Haar cascade, and publishes the result for the
controller's image-based visual-servoing (IBVS) loop:

    {cx, cy, fw, fh, W, H, conf, ts}    # face centre + size in pixels, frame size, time

Pixel-space (not 3D) is deliberate: the controller servos on the normalised image error
(cx-W/2, cy-H/2), which is identical sim vs. real and needs no camera calibration.

If OpenCV isn't importable the tracker degrades gracefully (latest() stays None) so the
rest of the console keeps working.
"""
import threading
import time

try:
    import cv2
    import numpy as np
    _HAVE_CV2 = True
except Exception:  # noqa: BLE001
    _HAVE_CV2 = False


def _load_cascade():
    if not _HAVE_CV2:
        return None
    path = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
    c = cv2.CascadeClassifier(path)
    return None if c.empty() else c


def detect_face(rgb, cascade, scale=1.1, neighbors=5, min_frac=0.06):
    """Return (cx, cy, fw, fh) of the largest detected face, or None.

    min_frac sets the smallest detectable face as a fraction of the frame height, which
    keeps far-away false positives out and scales with resolution (sim 480p, Percipio 480p).
    """
    if cascade is None or rgb is None:
        return None
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    h = gray.shape[0]
    ms = max(24, int(h * min_frac))
    faces = cascade.detectMultiScale(gray, scale, neighbors, minSize=(ms, ms))
    if len(faces) == 0:
        return None
    x, y, w, hh = max(faces, key=lambda f: f[2] * f[3])  # largest by area
    return (x + w / 2.0, y + hh / 2.0, float(w), float(hh))


class FaceTracker(object):
    """Runs one detector thread over a frame source and publishes the latest face.

    source : callable -> RGB ndarray (HxWx3) or None
    hz     : detection rate (Haar on 640x480 is a few ms; 15 Hz is plenty for servoing)
    smooth : EMA factor on the face centre (0..1, higher = snappier) to tame jitter
    """

    def __init__(self, source, hz=15.0, smooth=0.5):
        self._source = source
        self._period = 1.0 / hz
        self._smooth = smooth
        self._cascade = _load_cascade()
        self._lock = threading.Lock()
        self._face = None            # latest published detection dict, or None
        self._annot_jpeg = None      # latest frame with overlay, JPEG bytes (for the UI)
        self._scx = self._scy = None  # EMA-smoothed centre
        self._running = False
        self._thread = None

    @property
    def available(self):
        """True if OpenCV + the cascade loaded — i.e. detection can actually run."""
        return self._cascade is not None

    def start(self):
        if self._running or not _HAVE_CV2:
            return False
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="face-tracker", daemon=True)
        self._thread.start()
        return True

    def stop(self):
        self._running = False
        t = self._thread
        if t is not None:
            t.join(timeout=1.0)

    def latest(self):
        """Most recent detection dict (with ts), or None if nothing detected yet.
        Callers decide staleness via (time.time() - ts)."""
        with self._lock:
            return dict(self._face) if self._face else None

    def annotated_jpeg(self):
        with self._lock:
            return self._annot_jpeg

    # ------------------------------------------------------------------ internals
    def _loop(self):
        while self._running:
            t0 = time.monotonic()
            try:
                self._tick()
            except Exception:  # noqa: BLE001 — never let the detector thread die
                pass
            dt = self._period - (time.monotonic() - t0)
            if dt > 0:
                time.sleep(dt)

    def _tick(self):
        rgb = self._source()
        if rgb is None:
            return
        H, W = rgb.shape[:2]
        det = detect_face(rgb, self._cascade)
        now = time.time()
        if det is not None:
            cx, cy, fw, fh = det
            # EMA-smooth the centre
            if self._scx is None:
                self._scx, self._scy = cx, cy
            else:
                a = self._smooth
                self._scx = a * cx + (1 - a) * self._scx
                self._scy = a * cy + (1 - a) * self._scy
            face = {"cx": self._scx, "cy": self._scy, "fw": fw, "fh": fh,
                    "W": W, "H": H, "conf": 1.0, "ts": now}
            with self._lock:
                self._face = face
        else:
            self._scx = self._scy = None  # reset smoothing so we don't drift on re-acquire
        self._annotate(rgb, det, W, H)

    def _annotate(self, rgb, det, W, H):
        """Draw the frame + crosshair + detected face box as a JPEG for the onboard panel."""
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.drawMarker(img, (W // 2, H // 2), (60, 60, 60), cv2.MARKER_CROSS, 22, 1)
        if det is not None:
            cx, cy, fw, fh = det
            x0, y0 = int(cx - fw / 2), int(cy - fh / 2)
            cv2.rectangle(img, (x0, y0), (x0 + int(fw), y0 + int(fh)), (0, 220, 0), 2)
            cv2.circle(img, (int(cx), int(cy)), 4, (0, 220, 0), -1)
            cv2.putText(img, "FACE", (x0, max(14, y0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1, cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self._lock:
                self._annot_jpeg = buf.tobytes()
