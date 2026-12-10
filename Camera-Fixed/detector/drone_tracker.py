"""FilterPy drone tracker with PTZ prediction, pursuit and search.

The camera has no position read-back, so this module keeps a dead-reckoned
estimate of where the camera is pointing. Detections are converted into that
same absolute "view fraction" coordinate system:

    u = 0.5 - (raw_x1 + raw_x2) / 2      # +right in the upright view
    v = (raw_y1 + raw_y2) / 2 - 0.5      # +up    in the upright view

The detector sees the raw (upside-down) camera frame, hence the 180 degree
conversion. A constant-velocity Kalman filter from FilterPy predicts the
drone's absolute bearing. While the drone is visible the camera is driven so
the drone stays in the middle of the video. When it disappears the camera
chases the predicted bearing. If the prediction becomes stale or too
uncertain the tracker falls back to a step-and-stare raster scan and then an
expanding helical/spiral sweep, looping until the caller stops it.

Only the standard library, numpy, Pillow and FilterPy are required.
"""
from __future__ import annotations

import collections
import io
import json
import math
import os
import threading
import time
import uuid
import urllib.parse
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from filterpy.kalman import KalmanFilter

try:
    from PIL import Image
except Exception:  # pragma: no cover - Pillow is present in the detector venv
    Image = None


# ---------------------------------------------------------------------------
# configuration
# ---------------------------------------------------------------------------
def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return float(default)


def _env_int(name, default):
    try:
        return int(os.environ.get(name, default))
    except (TypeError, ValueError):
        return int(default)


def _env_bool(name, default):
    return str(os.environ.get(name, "1" if default else "0")).lower() not in (
        "0", "false", "no", "off", "")


@dataclass
class TrackerConfig:
    viewer: str = "http://127.0.0.1:8090"

    # Camera dead-reckoning: signed view-fractions per second at command 1.0.
    # A negative value means the ONVIF axis is inverted relative to the view.
    rate_u: float = _env_float("PTZ_RATE_U", 0.55)
    rate_v: float = _env_float("PTZ_RATE_V", 0.35)
    max_cmd: float = _env_float("PTZ_MAX_CMD", 0.55)

    # Timing.
    lost_after: float = _env_float("TRACK_LOST_AFTER", 0.30)
    pursue_after: float = _env_float("TRACK_PURSUE_AFTER", 0.40)
    prediction_horizon: float = _env_float("TRACK_PREDICTION_HORIZON", 5.0)
    pursue_timeout: float = _env_float("TRACK_PURSUE_TIMEOUT", 6.0)
    request_timeout: float = _env_float("TRACK_REQUEST_TIMEOUT", 2.5)
    reinit_gap: float = _env_float("TRACK_REINIT_GAP", 1.5)

    # Start-of-run home position. The camera's "watching" preset is stored at
    # this ONVIF token; the display name alone is not a valid PresetToken.
    home_preset: str = os.environ.get("TRACK_HOME_PRESET", "presetnum_0079")
    home_settle: float = _env_float("TRACK_HOME_SETTLE", 1.6)

    # Filter tuning.
    q_var: float = _env_float("TRACK_Q_VAR", 0.10)
    r_var: float = _env_float("TRACK_R_VAR", 0.0009)
    init_pos_std: float = _env_float("TRACK_INIT_POS_STD", 0.06)
    init_vel_std: float = _env_float("TRACK_INIT_VEL_STD", 0.55)
    gate: float = _env_float("TRACK_GATE", 0.40)
    max_pos_std: float = _env_float("TRACK_MAX_POS_STD", 2.50)
    max_reach: float = _env_float("TRACK_MAX_REACH", 2.50)

    # Control.
    kp_pursue: float = _env_float("TRACK_KP_PURSUE", 1.8)
    kp_goto: float = _env_float("TRACK_KP_GOTO", 2.2)
    command_deadzone: float = _env_float("TRACK_CMD_DEADZONE", 0.025)
    # Re-center the drone while it is visible.
    center_visible: bool = _env_bool("TRACK_CENTER_VISIBLE", True)
    center_deadzone_u: float = _env_float("TRACK_CENTER_DEADZONE_X", 0.025)
    center_deadzone_v: float = _env_float("TRACK_CENTER_DEADZONE_Y", 0.025)
    # One bounded correction per fresh detection, then stop and wait for a
    # frame captured after the camera has settled.
    center_pulse_time: float = _env_float("TRACK_CENTER_PULSE_SECONDS", 0.20)
    center_pulse_max_cmd: float = _env_float("TRACK_CENTER_PULSE_MAX_CMD", 0.22)
    center_pulse_fraction: float = _env_float("TRACK_CENTER_PULSE_FRACTION", 0.70)
    center_far_max_cmd: float = _env_float("TRACK_CENTER_FAR_MAX_CMD",
                                          _env_float("TRACK_CENTER_PULSE_MAX_CMD", 0.30))
    center_settle: float = _env_float("TRACK_CENTER_SETTLE", 0.25)
    center_scale_min: float = _env_float("TRACK_CENTER_SCALE_MIN", 0.15)

    # Search pattern.
    stare: float = _env_float("TRACK_STARE_SECONDS", 1.0)
    step_timeout: float = _env_float("TRACK_STEP_TIMEOUT", 3.0)
    step_tolerance: float = _env_float("TRACK_STEP_TOLERANCE", 0.05)
    raster_step_u: float = _env_float("TRACK_RASTER_STEP_U", 0.55)
    raster_step_v: float = _env_float("TRACK_RASTER_STEP_V", 0.38)
    raster_cols: int = _env_int("TRACK_RASTER_COLS", 5)
    raster_rows: int = _env_int("TRACK_RASTER_ROWS", 3)
    spiral_rings: int = _env_int("TRACK_SPIRAL_RINGS", 4)
    spiral_points: int = _env_int("TRACK_SPIRAL_POINTS", 8)
    spiral_step: float = _env_float("TRACK_SPIRAL_STEP", 0.28)

    # Display-only angular scale (control uses view fractions).
    hfov_deg: float = _env_float("TRACK_HFOV_DEG", 62.0)
    vfov_deg: float = _env_float("TRACK_VFOV_DEG", 36.0)

    calibration_file: str = ""


def _sanitize(value):
    text = str(value or "")
    text = text.replace("\r", " ").replace("\n", " ")
    return "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in text)[:180]


# ---------------------------------------------------------------------------
# PTZ client (talks to viewer.py on port 8090)
# ---------------------------------------------------------------------------
class PtzClient:
    def __init__(self, base):
        self.base = base.rstrip("/")
        self.lock = threading.Lock()

    def _get(self, path, timeout=2.0):
        req = urllib.request.Request(self.base + path,
                                     headers={"User-Agent": "drone-tracker"})
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return response.read()

    def _ptz(self, query, timeout=2.0):
        try:
            self._get("/ptz?" + urllib.parse.urlencode(query), timeout=timeout)
            return True
        except Exception:
            return False

    def start(self, x, y, speed=1.0, zoom=0.0):
        return self._ptz({"c": "start", "x": f"{x:.4f}", "y": f"{y:.4f}",
                          "z": f"{zoom:.4f}", "s": f"{speed:.4f}"})

    def beat(self):
        return self._ptz({"c": "beat"}, timeout=1.0)

    def stop(self):
        return self._ptz({"c": "stop"}, timeout=1.0)

    def snap(self, timeout=3.0):
        return self._get("/snap", timeout=timeout)

    def goto(self, preset):
        try:
            self._get("/goto?" + urllib.parse.urlencode({"t": preset}),
                      timeout=8.0)
            return True
        except Exception:
            return False

    def status(self, timeout=1.5):
        try:
            return json.loads(self._get("/status", timeout=timeout))
        except Exception:
            return {}

    def fresh_snap(self, timeout=2.5):
        """Require a JPEG published after the start of this measurement."""
        earliest = time.time()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with urllib.request.urlopen(self.base + "/snap", timeout=timeout) as response:
                stamp = float(response.headers.get("X-Frame-Time", 0))
                jpeg = response.read()
            if earliest <= stamp <= time.time() and jpeg:
                return jpeg
            time.sleep(0.06)
        raise RuntimeError("No fresh calibration frame")
# ---------------------------------------------------------------------------
# image-shift measurement (used by the one-time PTZ calibration)
# ---------------------------------------------------------------------------
def _upright_gray(jpeg, size=(320, 180)):
    if Image is None or not jpeg:
        return None
    try:
        image = Image.open(io.BytesIO(jpeg)).convert("L").rotate(180)
        image = image.resize(size, Image.BILINEAR)
        return np.asarray(image, dtype=np.float32)
    except Exception:
        return None


def _axis_shift(before, after, axis):
    """Return (shift_pixels, confidence) with the sign of content motion.

    Positive means the scene moved right (axis=0) or down (axis=1), which is
    how a camera pan/tilt appears in the upright image.
    """
    a = before.mean(axis=0 if axis == 0 else 1)
    b = after.mean(axis=0 if axis == 0 else 1)
    a = a - a.mean()
    b = b - b.mean()
    n = len(a)
    if n < 8:
        return 0.0, 0.0
    limit = n // 3
    best_s, best_score = 0, -1.0
    for shift in range(-limit, limit + 1):
        if shift >= 0:
            left, right = a[:n - shift], b[shift:]
        else:
            left, right = a[-shift:], b[:n + shift]
        denom = float(np.linalg.norm(left) * np.linalg.norm(right))
        if denom <= 1e-9:
            continue
        score = float(np.dot(left, right) / denom)
        if score > best_score:
            best_s, best_score = shift, score
    return float(best_s), best_score


# ---------------------------------------------------------------------------
# search pattern: step-and-stare raster, then an expanding helical spiral
# ---------------------------------------------------------------------------
class SearchPlan:
    PHASES = ("raster", "spiral")

    def __init__(self, cfg):
        self.cfg = cfg
        self.active = False
        self.phase = None
        self.goals = []
        self.index = 0
        self.mode = "move"
        self.entered = 0.0
        self.stared = 0.0
        self.center = (0.0, 0.0)
        self.goal = None

    def reset(self):
        self.active = False
        self.phase = None
        self.goals = []
        self.index = 0
        self.mode = "move"
        self.goal = None

    def start(self, center_u, center_v, now):
        self.active = True
        self.center = (float(center_u), float(center_v))
        self.phase = "raster"
        self._build()
        self.index = 0
        self.mode = "move"
        self.entered = now
        self.goal = self.goals[0] if self.goals else None

    def _build(self):
        cfg = self.cfg
        cu, cv = self.center
        if self.phase == "raster":
            goals = []
            row_mid = (cfg.raster_rows - 1) / 2.0
            col_mid = (cfg.raster_cols - 1) / 2.0
            rows = sorted(range(cfg.raster_rows),
                          key=lambda row: (abs(row - row_mid), -row))
            cols = sorted(range(cfg.raster_cols),
                          key=lambda col: (abs(col - col_mid), -col))
            for row in rows:
                y = cv + (row - row_mid) * cfg.raster_step_v
                for col in cols:
                    x = (col - col_mid) * cfg.raster_step_u
                    goals.append((cu + x, y))
            self.goals = goals
        else:
            goals = []
            for ring in range(1, cfg.spiral_rings + 1):
                radius = ring * cfg.spiral_step
                for point in range(cfg.spiral_points):
                    angle = 2.0 * math.pi * point / cfg.spiral_points
                    goals.append((cu + radius * math.cos(angle),
                                  cv + radius * 0.75 * math.sin(angle)))
            self.goals = goals

    def _advance(self, now):
        self.index += 1
        if self.index < len(self.goals):
            self.mode = "move"
            self.entered = now
            self.goal = self.goals[self.index]
            return
        nxt = "spiral" if self.phase == "raster" else "raster"
        self.phase = nxt
        self._build()
        self.index = 0
        self.mode = "move"
        self.entered = now
        self.goal = self.goals[0] if self.goals else None

    def tick(self, now, cam_u, cam_v):
        if not self.active:
            self.goal = None
            return None
        if self.mode == "stare":
            self.goal = None
            if now - self.stared >= self.cfg.stare:
                self._advance(now)
            return None
        if not self.goals:
            self._advance(now)
            return None
        goal = self.goals[self.index]
        self.goal = goal
        error = math.hypot(goal[0] - cam_u, goal[1] - cam_v)
        if error <= self.cfg.step_tolerance or now - self.entered > self.cfg.step_timeout:
            self.mode = "stare"
            self.stared = now
            self.goal = None
        return self.goal

    def message(self):
        if not self.active:
            return "Waiting for drone"
        label = "step-and-stare raster" if self.phase == "raster" else "expanding spiral"
        total = max(1, len(self.goals))
        return f"Searching: {label} ({min(self.index + 1, total)}/{total})"
# ---------------------------------------------------------------------------
# tracker state machine
# ---------------------------------------------------------------------------
class DroneTracker:
    def __init__(self, cfg=None, ptz=None, start_controller=True):
        self.cfg = cfg or TrackerConfig()
        if not self.cfg.calibration_file:
            self.cfg.calibration_file = str(
                Path(__file__).resolve().parent / "work" / "ptz_calibration.json")
        self.ptz = ptz or PtzClient(self.cfg.viewer)
        self.lock = threading.RLock()
        self.frame_cutoff = time.monotonic()
        self.last_stop_wall = 0.0
        self.cancel_calibration = threading.Event()
        self.cal_lock = threading.Lock()
        self.kf = self._new_kf()
        self.last_predict = time.monotonic()
        self.cam_u = 0.0
        self.cam_v = 0.0
        # Cumulative physical-direction motor time for SDR handoff. Unlike
        # cam_u/v, these are not re-zeroed by the image filter each frame.
        self.motion_epoch = uuid.uuid4().hex
        self.motion_pan_seconds = 0.0
        self.motion_tilt_seconds = 0.0
        self.seen_ever = False
        self.last_seen = None
        self.lost_since = None
        self.last_box = None
        self.last_score = 0.0
        self.last_had_box = False
        self.last_local = None
        self.last_req = 0.0
        self.pending_pulse = None
        self.pulse_active = False
        self.last_pulse_end = 0.0
        self.last_servo_capture = 0.0
        self.center_hold = False
        self.release_since = [None, None]
        self.confirm_error = None
        self.active_direction = (0, 0)
        self.cancel_pulse = False
        self.servo_scale_u = 1.0
        self.servo_dir_u = 0
        self.auto = False
        self.calibrating = False
        self.homing = False
        self.tilt_verified = False
        self.calibrated = False
        self.state = "waiting"
        self.mode = "stop"
        self.message = "Waiting for drone"
        self.search = SearchPlan(self.cfg)
        # Camera pose at recent times, so a frame captured a moment ago can be
        # mapped into the frame the camera is looking at now.
        self._poses = collections.deque(maxlen=600)
        self._poses.append((self.last_predict, 0.0, 0.0))
        self._load_calibration()
        self.controller = Controller(self) if start_controller else None
        if self.controller:
            self.controller.start()

    # -- FilterPy -----------------------------------------------------------
    def _new_kf(self):
        kf = KalmanFilter(dim_x=4, dim_z=2)
        kf.H = np.array([[1.0, 0.0, 0.0, 0.0],
                         [0.0, 1.0, 0.0, 0.0]])
        kf.R = np.eye(2) * self.cfg.r_var
        kf.P = np.diag([self.cfg.init_pos_std ** 2,
                        self.cfg.init_pos_std ** 2,
                        self.cfg.init_vel_std ** 2,
                        self.cfg.init_vel_std ** 2])
        kf.x = np.zeros((4, 1))
        kf.F = np.eye(4)
        kf.Q = np.eye(4) * 1e-5
        return kf

    def _init_filter(self, z, now, velocity=(0.0, 0.0), gap=0.0):
        self.kf = self._new_kf()
        self.kf.x = np.array([[float(z[0])], [float(z[1])],
                              [float(velocity[0])], [float(velocity[1])]])
        self.last_predict = now
        if gap > 0.0:
            # After a long gap, keep a little velocity but distrust it.
            self.kf.P[2, 2] = self.kf.P[3, 3] = 1.2 ** 2

    def _predict_to(self, now):
        dt = now - self.last_predict
        if dt <= 0:
            return
        dt = min(dt, 10.0)
        self.kf.F = np.array([[1.0, 0.0, dt, 0.0],
                              [0.0, 1.0, 0.0, dt],
                              [0.0, 0.0, 1.0, 0.0],
                              [0.0, 0.0, 0.0, 1.0]])
        q = self.cfg.q_var * np.array([[dt ** 4 / 4.0, dt ** 3 / 2.0],
                                       [dt ** 3 / 2.0, dt ** 2]])
        q_mat = np.zeros((4, 4))
        q_mat[:2, :2] = q
        q_mat[2:, 2:] = q
        self.kf.Q = q_mat
        self.kf.predict()
        self.last_predict = now

    def position(self):
        return float(self.kf.x[0, 0]), float(self.kf.x[1, 0])

    def velocity(self):
        return float(self.kf.x[2, 0]), float(self.kf.x[3, 0])

    def _pose_at(self, when):
        """Interpolated camera pose at a past instant."""
        poses = self._poses
        if not poses:
            return self.cam_u, self.cam_v
        if when <= poses[0][0]:
            return poses[0][1], poses[0][2]
        if when >= poses[-1][0]:
            return poses[-1][1], poses[-1][2]
        previous = poses[0]
        for entry in poses:
            if entry[0] >= when:
                t0, u0, v0 = previous
                t1, u1, v1 = entry
                span = t1 - t0
                if span <= 1e-9:
                    return u1, v1
                a = (when - t0) / span
                return u0 + a * (u1 - u0), v0 + a * (v1 - v0)
            previous = entry
        return self.cam_u, self.cam_v

    # -- detection input ----------------------------------------------------
    def update(self, box, score, captured_at, auto):
        """box is a normalised raw (x1, y1, x2, y2) tuple, or None."""
        now = time.monotonic()
        with self.lock:
            self.auto = bool(auto)
            self.last_req = now
            if self.calibrating or self.homing:
                return
            self.last_had_box = bool(box)
            if box:
                u = 0.5 - (float(box[0]) + float(box[2])) / 2.0
                v = (float(box[1]) + float(box[3])) / 2.0 - 0.5
                # The frame was captured a little before it reached us, while
                # the camera may still have been moving.
                base_u, base_v = self._pose_at(captured_at)
                # The drone being visible gives us a fresh local reference:
                # drop accumulated dead-reckoning error by re-zeroing the
                # camera frame and translating the filter and pose history by
                # the same amount.
                shift_u, shift_v = self.cam_u, self.cam_v
                if abs(shift_u) > 1e-9 or abs(shift_v) > 1e-9:
                    self.cam_u = self.cam_v = 0.0
                    self.kf.x[0, 0] -= shift_u
                    self.kf.x[1, 0] -= shift_v
                    self._poses = collections.deque(
                        ((t, pu - shift_u, pv - shift_v)
                         for t, pu, pv in self._poses),
                        maxlen=600)
                    base_u -= shift_u
                    base_v -= shift_v
                z = (base_u + u, base_v + v)
                gap = 0.0 if self.last_seen is None else max(0.0, captured_at - self.last_seen)
                self._predict_to(captured_at)
                residual = math.hypot(z[0] - self.kf.x[0, 0], z[1] - self.kf.x[1, 0])
                if (self.last_seen is None or gap > self.cfg.reinit_gap
                        or residual > self.cfg.gate):
                    self._init_filter(z, captured_at, gap=gap)
                else:
                    self.kf.R = np.eye(2) * self.cfg.r_var
                    self.kf.update(np.array([[z[0]], [z[1]]]))
                self.seen_ever = True
                self.last_seen = captured_at
                self.lost_since = None
                self.last_box = tuple(float(v) for v in box)
                self.last_local = (u, v)
                self.last_score = float(score or 0.0)
                self._queue_center_pulse(u, v, captured_at)
                self.search.reset()
                self.state = "tracking"
                self.mode = "center" if self.cfg.center_visible else "stop"
                if self.cfg.center_visible:
                    if (abs(u) <= self.cfg.center_deadzone_u
                            and abs(v) <= self.cfg.center_deadzone_v):
                        self.message = "Drone centered"
                    else:
                        self.message = "Drone on - centering"
                else:
                    self.message = "Drone on"
                return
            self._on_miss(now)

    def _queue_center_pulse(self, u, v, captured_at):
        """Queue at most one short correction for this fresh detection."""
        if not self.auto or not self.cfg.center_visible:
            return
        # A newer measurement supersedes any movement that has not started yet.
        self.pending_pulse = None
        if abs(u) <= self.cfg.center_deadzone_u and abs(v) <= self.cfg.center_deadzone_v:
            self.center_hold = True
            self.confirm_error = None
            self.cancel_pulse = self.pulse_active
            return
        if self.pulse_active:
            for error, direction, zone in zip((u, v), self.active_direction,
                                             (self.cfg.center_deadzone_u, self.cfg.center_deadzone_v)):
                if direction and error * direction <= zone:
                    self.cancel_pulse = True
            return
        # The frame must have been captured after the last pulse stopped and
        # the camera had time to settle. This prevents correcting from the
        # same stale image over and over.
        if captured_at < self.last_pulse_end + self.cfg.center_settle:
            return
        if captured_at <= self.last_servo_capture:
            return
        previous = self.confirm_error
        gap = captured_at - self.last_servo_capture
        self.last_servo_capture = captured_at
        self.confirm_error = (u, v)
        if self.center_hold:
            # Near centre, a detector box can drift to one side for a few frames.
            # Time each axis separately so unrelated shifts cannot add up.
            released = []
            for axis, (error, zone) in enumerate(((u, self.cfg.center_deadzone_u),
                                                  (v, self.cfg.center_deadzone_v))):
                prior = previous[axis] if previous is not None else 0.0
                continuous = gap <= 0.8 and error * prior > 0 and abs(prior) > 1.2 * zone
                if abs(error) <= 1.2 * zone:
                    self.release_since[axis] = None
                elif not continuous or self.release_since[axis] is None:
                    self.release_since[axis] = captured_at
                since = self.release_since[axis]
                released.append(continuous and since is not None and
                                (abs(error) > 2.4 * zone or captured_at - since >= 0.7))
            if not any(released):
                return
            u = u if released[0] else 0.0
            v = v if released[1] else 0.0
            self.center_hold = False
        if previous is None or gap > 0.8:
            return
        # Two settled measurements must agree on the side of centre for each axis.
        if u * previous[0] <= 0 or abs(previous[0]) <= self.cfg.center_deadzone_u:
            u = 0.0
        if v * previous[1] <= 0 or abs(previous[1]) <= self.cfg.center_deadzone_v:
            v = 0.0
        t = max(0.05, self.cfg.center_pulse_time)
        cmd_u = 0.0
        if abs(u) > self.cfg.center_deadzone_u:
            direction = 1 if u > 0 else -1
            if self.servo_dir_u and direction != self.servo_dir_u:
                self.servo_scale_u = max(self.cfg.center_scale_min,
                                         self.servo_scale_u * 0.5)
            self.servo_dir_u = direction
            cmd_u = self._center_command(u, previous[0], self.cfg.rate_u, t, self.servo_scale_u, gap)
        else:
            self.servo_scale_u = 1.0
            self.servo_dir_u = 0

        cmd_v = 0.0
        # Only stationary-scene calibration measures motor polarity. A drone
        # can move independently of the lens during any correction pulse.
        if self.tilt_verified and abs(v) > self.cfg.center_deadzone_v:
            cmd_v = self._center_command(v, previous[1], self.cfg.rate_v, t, 1.0, gap,
                                         far_threshold=0.15)
            if v > 0:
                # Up-positive image error. Limit actual output after saturation too.
                # Leave headroom for motor braking and image latency.
                cmd_v *= 0.6

        if abs(cmd_u) < 1e-4 and abs(cmd_v) < 1e-4:
            return
        self.pending_pulse = (cmd_u, cmd_v, t, captured_at)

    def _center_command(self, error, previous, rate, duration, scale, gap, far_threshold=0.25):
        if abs(rate) <= 1e-6:
            return 0.0
        fraction = self.cfg.center_pulse_fraction
        limit = self.cfg.center_pulse_max_cmd
        if min(abs(error), abs(previous)) > far_threshold:
            fraction = min(0.90, fraction * 1.375)
            limit = self.cfg.center_far_max_cmd
        # Estimate apparent speed only across two settled, same-side detections.
        # Ignore small box shifts and limit the lead to half the measured error.
        displacement = abs(error) - abs(previous)
        jitter = 0.012
        motion = math.copysign(max(0.0, abs(displacement) - jitter), displacement)
        lead = motion * duration / gap
        adjustment = max(-0.5, min(0.5, lead / abs(error)))
        if adjustment > 0:
            headroom = max(0.0, self.cfg.center_far_max_cmd - limit)
            limit += headroom * 2 * adjustment
        command = error * (1 + adjustment) * fraction * scale / (rate * duration)
        return max(-limit, min(limit, command))

    def pulse_finished(self, now):
        with self.lock:
            self.last_pulse_end = now
            self.confirm_error = None
            self.pulse_active = False

    def _reset_servo(self, now):
        self.pending_pulse = None
        self.pulse_active = False
        self.frame_cutoff = max(self.frame_cutoff, now)
        self.last_pulse_end = now
        self.last_servo_capture = 0.0
        self.center_hold = False
        self.confirm_error = None
        self.active_direction = (0, 0)
        self.cancel_pulse = False
        self.servo_scale_u = 1.0
        self.servo_dir_u = 0

    def _on_miss(self, now):
        self.confirm_error = None
        self.cancel_pulse = True
        self.pending_pulse = None
        if not self.seen_ever:
            self.state = "waiting"
            self.mode = "stop"
            self.message = "Waiting for drone"
            return
        if self.lost_since is None:
            self.lost_since = now
        self._predict_to(now)
        gap = now - (self.last_seen or now)
        self.mode = "stop"
        if gap < self.cfg.lost_after:
            self.state = "coasting"
            self.message = "Drone out of view - holding still"
        elif not self.auto:
            self.state = "lost"
            self.message = "Drone out of view - auto-track off"
        else:
            self.state = "lost"
            self.message = "Drone out of view - camera still"

    def _prediction_good(self, now, gap):
        if gap > self.cfg.prediction_horizon:
            return False
        if (self.kf.P[0, 0] > self.cfg.max_pos_std ** 2
                or self.kf.P[1, 1] > self.cfg.max_pos_std ** 2):
            return False
        if self.lost_since is not None and now - self.lost_since > self.cfg.pursue_timeout:
            return False
        px, py = self.position()
        if math.hypot(px - self.cam_u, py - self.cam_v) > self.cfg.max_reach:
            return False
        return True

    def _begin_search(self, now, force=False):
        if not self.search.active:
            if self.seen_ever and self.last_seen is not None:
                center_u, center_v = self.position()
            else:
                center_u, center_v = self.cam_u, self.cam_v
            center_u = max(self.cam_u - self.cfg.max_reach,
                           min(self.cam_u + self.cfg.max_reach, center_u))
            center_v = max(self.cam_v - self.cfg.max_reach,
                           min(self.cam_v + self.cfg.max_reach, center_v))
            self.search.start(center_u, center_v, now)
        self.state = "searching"
        self.mode = "search"
        self.message = self.search.message()

    def start_search(self):
        with self.lock:
            self.last_req = time.monotonic()
            self._begin_search(self.last_req, force=True)

    def home(self, preset=None, requested_at=None):
        """Drive the camera to the fixed start position and re-anchor."""
        preset = preset or self.cfg.home_preset
        with self.cal_lock:
            with self.lock:
                if requested_at is not None and requested_at <= self.last_stop_wall:
                    return {"ok": False, "error": "Home cancelled"}
                if self.calibrating:
                    return {"ok": False, "error": "Calibration is running"}
                self.homing = True
                self.auto = False
                self.search.reset()
                self.mode = "stop"
                self.state = "homing"
                self.message = "Moving to home position"
                self.last_req = 0.0
                self.ptz.stop()
                ok = self.ptz.goto(preset)
            if ok:
                time.sleep(max(0.0, self.cfg.home_settle))
            with self.lock:
                if not self.homing:
                    return {"ok": bool(ok), "preset": preset, "stopped": True}
                self.cam_u = self.cam_v = 0.0
                self.kf = self._new_kf()
                self.motion_epoch = uuid.uuid4().hex
                self.motion_pan_seconds = self.motion_tilt_seconds = 0.0
                self.last_predict = time.monotonic()
                self._poses.clear()
                self._poses.append((self.last_predict, 0.0, 0.0))
                self.seen_ever = False
                self.last_seen = None
                self.last_had_box = False
                self.last_local = None
                self.lost_since = None
                self.last_box = None
                self.last_score = 0.0
                self.search.reset()
                self.homing = False
                self._reset_servo(self.last_predict)
                self.state = "waiting"
                self.mode = "stop"
                self.message = ("Camera at home" if ok
                                else "Home preset failed")
            return {"ok": bool(ok), "preset": preset, "state": self.state}

    def stop(self):
        with self.lock:
            self.last_stop_wall = time.time()
            self.cancel_calibration.set()
            self.auto = False
            self.homing = False
            self.search.reset()
            self.seen_ever = False
            self.last_seen = None
            self.lost_since = None
            self.last_box = None
            self.last_had_box = False
            self.last_local = None
            self.kf = self._new_kf()
            self.last_predict = time.monotonic()
            self.cam_u = self.cam_v = 0.0
            self._poses.clear()
            self._poses.append((self.last_predict, 0.0, 0.0))
            self._reset_servo(self.last_predict)
            self.state = "idle"
            self.mode = "stop"
            self.message = "Stopped"
            return self.ptz.stop()

    # -- controller input ---------------------------------------------------
    def tick(self, now):
        with self.lock:
            if self.calibrating:
                self.mode = "stop"
                return
            if not self.auto:
                self.search.reset()
                if self.last_had_box:
                    self.state = "tracking"
                    self.message = "Drone on - auto-track off"
                elif self.last_seen is None:
                    self.state = "waiting"
                    self.message = "Waiting for drone"
                else:
                    gap = now - self.last_seen
                    self.state = "lost" if gap >= self.cfg.lost_after else "coasting"
                    self.message = ("Drone out of view - auto-track off"
                                    if gap >= self.cfg.lost_after
                                    else "Drone out of view - predicting")
                self.mode = "stop"
                return
            if self.last_seen is None:
                if self.state != "idle":
                    self.state = "waiting"
                    self.message = "Waiting for drone"
                self.mode = "stop"
                return
            self._predict_to(now)
            if self.last_had_box:
                if self.cfg.center_visible:
                    self.state = "tracking"
                    self.mode = "center"
                    local_u, local_v = self.last_local or (0.0, 0.0)
                    if self.center_hold:
                        self.message = "Drone centered - holding still"
                    elif not self.tilt_verified and abs(local_v) > self.cfg.center_deadzone_v:
                        self.message = "Tilt paused - stop detection and calibrate camera"
                    elif self.pending_pulse is not None or self.pulse_active:
                        self.message = "Drone on - correcting"
                    elif (abs(local_u) <= self.cfg.center_deadzone_u
                            and abs(local_v) <= self.cfg.center_deadzone_v):
                        self.message = "Drone centered"
                    else:
                        self.message = "Drone on - waiting for fresh frame"
                else:
                    self.state = "tracking"
                    self.mode = "stop"
                    self.message = "Drone on"
                return
            gap = now - self.last_seen
            self.mode = "stop"
            if gap < self.cfg.lost_after:
                self.state = "coasting"
                self.message = "Drone out of view - holding still"
            elif not self.auto:
                self.state = "lost"
                self.message = "Drone out of view - auto-track off"
            else:
                self.state = "lost"
                self.message = "Drone out of view - camera still"

    def control_target(self, now):
        with self.lock:
            if (self.calibrating or not self.auto
                    or now - self.last_req > self.cfg.request_timeout):
                self.pending_pulse = None
                self.mode = "stop"
                return "stop", None, None
            self.tick(now)
            if self.mode != "center":
                self.pending_pulse = None
                return "stop", None, None
            if self.pending_pulse is not None:
                cmd_u, cmd_v, duration, captured = self.pending_pulse
                self.pending_pulse = None
                if now - captured > 0.8:
                    self.confirm_error = None
                    return "stop", None, None
                self.active_direction = tuple((1 if c * rate > 0 else -1) if c else 0
                                              for c, rate in ((cmd_u, self.cfg.rate_u), (cmd_v, self.cfg.rate_v)))
                self.cancel_pulse = False
                self.pulse_active = True
                return "pulse", (cmd_u, cmd_v, duration), None
            return "stop", None, None

    def integrate_camera(self, cmd_u, cmd_v, dt):
        with self.lock:
            self.motion_pan_seconds += math.copysign(1.0, self.cfg.rate_u) * cmd_u * dt
            self.motion_tilt_seconds += math.copysign(1.0, self.cfg.rate_v) * cmd_v * dt
            self.cam_u += self.cfg.rate_u * cmd_u * dt
            self.cam_v += self.cfg.rate_v * cmd_v * dt
            self.cam_u = max(-4.0, min(4.0, self.cam_u))
            self.cam_v = max(-2.0, min(2.0, self.cam_v))
            self._poses.append((time.monotonic(), self.cam_u, self.cam_v))

    def headers(self):
        now = time.monotonic()
        with self.lock:
            p_u, p_v = self.position()
            data = {
                "X-Track-State": self.state,
                "X-Track-Message": _sanitize(self.message),
                "X-Track-Phase": self.search.phase or "",
                "X-Track-Calibrated": "yes" if self.calibrated else "no",
                "X-Track-Box": ("%.4f,%.4f,%.4f,%.4f" % self.last_box) if self.last_box else "",
                "X-Camera-U": "%.4f" % self.cam_u,
                "X-Camera-V": "%.4f" % self.cam_v,
                "X-Visual-Busy": "1" if self.pending_pulse or self.pulse_active else "0",
                "X-Motion-Epoch": self.motion_epoch,
                "X-Motion-Pan-Seconds": "%.6f" % self.motion_pan_seconds,
                "X-Motion-Tilt-Seconds": "%.6f" % self.motion_tilt_seconds,
                "X-Predicted-U": "%.4f" % (p_u - self.cam_u),
                "X-Predicted-V": "%.4f" % (p_v - self.cam_v),
                "X-Predicted-Age": "%.3f" % ((now - self.last_seen) if self.last_seen else 0.0),
            }
            return data
    # -- calibration --------------------------------------------------------
    def _pulse(self, x, y, speed, duration, settle):
        with self.lock:
            if self.cancel_calibration.is_set() or not self.ptz.start(x, y, speed=speed):
                raise RuntimeError("Calibration interrupted or move unconfirmed")
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.ptz.beat()
            if self.cancel_calibration.wait(0.10):
                raise RuntimeError("Calibration interrupted")
        if not self.ptz.stop():
            raise RuntimeError("Calibration stop unconfirmed")
        time.sleep(settle)

    def _measure_axis(self, axis, speed, duration, settle):
        before = _upright_gray(self.ptz.fresh_snap())
        x, y = (1.0, 0.0) if axis == 0 else (0.0, 1.0)
        self._pulse(x, y, speed, duration, settle)
        try:
            middle = _upright_gray(self.ptz.fresh_snap())
        finally:
            if not self.cancel_calibration.is_set():
                self._pulse(-x, -y, speed, duration, settle)
        after = _upright_gray(self.ptz.fresh_snap())
        if any(frame is None for frame in (before, middle, after)):
            raise ValueError("Unreadable calibration image")
        outward, score1 = _axis_shift(before, middle, axis)
        back, score2 = _axis_shift(middle, after, axis)
        small, large = sorted((abs(outward), abs(back)))
        if (min(score1, score2) < 0.60 or small < 2 or small < large * 0.5
                or outward * back >= 0):
            raise ValueError("Inconsistent camera motion. Aim at a stationary, textured scene and recalibrate.")
        dimension = before.shape[1 - axis]
        # Horizontal image error is right-positive; vertical image error is up-positive.
        direction = -1 if axis == 0 else 1
        return direction * (outward - back) / (2 * dimension * duration * speed)

    def calibrate(self, speed=0.15, duration=0.55, settle=0.35):
        """Measure pan/tilt direction and speed from image motion.

        The camera has no position read-back, so this is the only way to learn
        the sign of the ONVIF axes. Each axis gets a short low-speed pulse and
        an equal opposite pulse to put the camera back roughly where it began.
        """
        with self.cal_lock:
            with self.lock:
                if self.calibrating:
                    return {"ok": False, "error": "Calibration already running"}
                self.cancel_calibration.clear()
                self.calibrating = True
                self.search.reset()
                self.mode = "stop"
                self.state = "calibrating"
                self.message = "Calibrating camera..."
            self.ptz.stop()
            time.sleep(0.25)
            result = {"ok": False, "rate_u": 0.0, "rate_v": 0.0}
            try:
                result["rate_u"] = self._measure_axis(0, speed, duration, settle)
                result["rate_v"] = self._measure_axis(1, speed, duration, settle)
                rate_u = float(result["rate_u"])
                rate_v = float(result["rate_v"])
                if 0.02 <= abs(rate_u) <= 3.0 and 0.02 <= abs(rate_v) <= 3.0:
                    self.cfg.rate_u = rate_u
                    self.cfg.rate_v = rate_v
                    self.tilt_verified = True
                    self.calibrated = True
                    result["ok"] = True
                    self._save_calibration()
                else:
                    result["error"] = "Could not measure enough image motion"
            except Exception as exc:
                result["error"] = str(exc)
            finally:
                self.ptz.stop()
                with self.lock:
                    self.motion_epoch = uuid.uuid4().hex
                    self.motion_pan_seconds = self.motion_tilt_seconds = 0.0
                    self.cam_u = self.cam_v = 0.0
                    self.kf = self._new_kf()
                    self.last_predict = time.monotonic()
                    self._poses.clear()
                    self._poses.append((self.last_predict, 0.0, 0.0))
                    self.last_seen = None
                    self.last_had_box = False
                    self.last_local = None
                    self.seen_ever = False
                    self.lost_since = None
                    self.last_box = None
                    self.search.reset()
                    self._reset_servo(self.last_predict)
                    self.calibrating = False
                    self.state = "waiting"
                    self.mode = "stop"
                    self.message = ("Camera calibrated" if result.get("ok")
                                    else "Calibration failed - using defaults")
            return result

    def _load_calibration(self):
        path = Path(self.cfg.calibration_file)
        try:
            data = json.loads(path.read_text())
            rate_u = float(data["rate_u"])
            rate_v = float(data["rate_v"])
            if 0.02 <= abs(rate_u) <= 3.0 and 0.02 <= abs(rate_v) <= 3.0:
                self.cfg.rate_u = rate_u
                self.cfg.rate_v = rate_v
                self.tilt_verified = data.get("source") == "bidirectional-image-shift"
                self.calibrated = self.tilt_verified
        except Exception:
            pass

    def _save_calibration(self):
        path = Path(self.cfg.calibration_file)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({
                "rate_u": self.cfg.rate_u,
                "rate_v": self.cfg.rate_v,
                "source": "bidirectional-image-shift" if self.tilt_verified else "tilt-unverified",
                "saved_at": time.time(),
            }, indent=2))
        except Exception:
            pass


# ---------------------------------------------------------------------------
# background PTZ controller
# ---------------------------------------------------------------------------
class Controller(threading.Thread):
    """Executes one bounded centering pulse per fresh detection."""

    def __init__(self, tracker):
        super().__init__(daemon=True, name="drone-ptz-controller")
        self.tracker = tracker
        self.cfg = tracker.cfg
        self.moving = False
        self.pulse = None  # (cmd_u, cmd_v, end_time)
        self.last_integrate = time.monotonic()
        self.last_heartbeat = 0.0

    def _stop_pulse(self, now):
        if self.pulse is not None:
            sent = time.monotonic()
            stopped = self.tracker.ptz.stop()
            acknowledged = time.monotonic()
            cmd_u, cmd_v, _ = self.pulse
            ended = (sent + acknowledged) / 2 if stopped else acknowledged
            self.tracker.integrate_camera(cmd_u, cmd_v, max(0.0, ended - self.last_integrate))
            self.last_integrate = acknowledged
            if not stopped:
                return
            self.pulse = None
            self.moving = False
            self.tracker.pulse_finished(time.monotonic())
        self.last_integrate = now

    def run(self):
        while True:
            now = time.monotonic()

            if self.pulse is not None:
                with self.tracker.lock:
                    mode = self.tracker.mode
                    auto = self.tracker.auto and not self.tracker.cancel_pulse
                cmd_u, cmd_v, end = self.pulse
                if (not auto or mode != "center" or now >= end):
                    self._stop_pulse(now)
                    time.sleep(0.05)
                    continue
                dt = max(0.0, min(0.25, now - self.last_integrate))
                self.last_integrate = now
                self.tracker.integrate_camera(cmd_u, cmd_v, dt)
                if now - self.last_heartbeat >= 0.30:
                    self.tracker.ptz.beat()
                    self.last_heartbeat = now
                time.sleep(0.05)
                continue

            with self.tracker.lock:
                mode, target, _ = self.tracker.control_target(now)
                if mode == "pulse":
                    cmd_u, cmd_v, duration = target
                    sent = time.monotonic()
                    acknowledged = self.tracker.ptz.start(cmd_u, cmd_v, speed=1.0)
                    began = (sent + time.monotonic()) / 2
                    if not acknowledged:
                        duration = 0.0
                        cmd_u = cmd_v = 0.0
            if mode == "pulse" and target is not None:
                self.moving = True
                self.pulse = (cmd_u, cmd_v, began + duration)
                self.last_integrate = began
                self.last_heartbeat = now
                time.sleep(0.05)
                continue

            if self.moving:
                self.tracker.ptz.stop()
                self.moving = False
            self.last_integrate = now
            time.sleep(0.05)
