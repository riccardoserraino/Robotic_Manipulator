"""
hand_depth.py - Z of the robot from the APPARENT SIZE of the hand (one camera, no extra hardware).

The closer the hand is to the camera, the bigger it looks. The hand size in pixels is the mean
of four palm segments (wrist-index knuckle, wrist-middle knuckle, wrist-pinky knuckle,
index knuckle-pinky knuckle): palm bones do not bend, so pinching or moving the fingers does
not change it. Distance from the camera is proportional to 1 / size, so the mapping to Z is
linear in 1 / size between two calibrated sizes:

    SIZE_NEAR  size (px) with the hand NEAR the camera  -> Z_MIN_MM (robot low)
    SIZE_FAR   size (px) with the hand FAR from it      -> Z_MAX_MM (robot high)

Calibration in teleop_position3.py: hold the hand near the camera and press N, far and press F.
The two values are saved in z_calib.json (next to this file) and loaded at the next start.

Used by teleop_position3.py together with hand_position.py (which is only imported, not changed).
"""

import json
import math
import threading
import time
from pathlib import Path

import cv2

import hand_position as hp

# ==== SETTINGS ===========================================================================
# Z range of the robot TCP (mm, base frame). SAME numbers as R_BX_ZMIN / R_BX_ZMAX in
# Teleop_Pos3. Home z is 230.7. Z_MIN is the floor: keep it well above the table.
# Above home the far corners of the XY box get close to the reach limit of the ER4-550.
Z_MIN_MM = 110.0
Z_MAX_MM = 240.0
# Which way: True = hand NEAR the camera -> robot LOW (Z_MIN), far -> high.
NEAR_IS_LOW = True
# Default calibration (px, image 640x480), replaced by z_calib.json after N / F
SIZE_NEAR = 110.0
SIZE_FAR = 55.0
# Filter of the hand size (One Euro, units px). Size is noisier than position: filter more.
MIN_CUTOFF_Z = 0.7
BETA_Z = 0.05
Z_DEAD_MM = 3.0             # changes of Z smaller than this are ignored (no robot jitter)
CALIB_FILE = Path(__file__).parent / "z_calib.json"
# =========================================================================================

PALM_SEGMENTS = ((0, 5), (0, 9), (0, 17), (5, 17))


def palm_size(landmarks, width, height):
    """Mean length in pixels of the four palm segments."""
    total = 0.0
    for a, b in PALM_SEGMENTS:
        total += math.hypot((landmarks[a].x - landmarks[b].x) * width,
                            (landmarks[a].y - landmarks[b].y) * height)
    return total / len(PALM_SEGMENTS)


class DepthZ:
    """Hand size -> filtered size -> Z in mm, with calibration and dead band."""

    def __init__(self):
        self.near, self.far = SIZE_NEAR, SIZE_FAR
        self.load()
        self.filter = hp.OneEuro(MIN_CUTOFF_Z, BETA_Z)
        self.size = None            # filtered size, px
        self.z = None               # published z, mm (with dead band)
        self.z_cont = None          # z without dead band (for the speed estimate)
        self.locked = False         # Z frozen (key Z)

    # ---- calibration ----
    def load(self):
        try:
            d = json.loads(CALIB_FILE.read_text())
            self.near, self.far = float(d["near"]), float(d["far"])
        except (OSError, ValueError, KeyError):
            pass

    def save(self):
        try:
            CALIB_FILE.write_text(json.dumps({"near": self.near, "far": self.far}))
        except OSError:
            pass

    def set_near(self):
        if self.size:
            self.near = self.size
            self.save()

    def set_far(self):
        if self.size:
            self.far = self.size
            self.save()

    # ---- mapping ----
    def size_to_z(self, size):
        """Linear in 1/size: near -> 0, far -> 1, clamped, then to mm."""
        inv, inv_n, inv_f = 1.0 / size, 1.0 / self.near, 1.0 / self.far
        if abs(inv_f - inv_n) < 1e-9:
            return (Z_MIN_MM + Z_MAX_MM) / 2
        u = min(max((inv - inv_n) / (inv_f - inv_n), 0.0), 1.0)
        if not NEAR_IS_LOW:
            u = 1.0 - u
        return Z_MIN_MM + u * (Z_MAX_MM - Z_MIN_MM)

    def update(self, landmarks, width, height, t):
        """New frame with a hand: returns the published z in mm."""
        self.size = self.filter(palm_size(landmarks, width, height), t)
        z_new = self.size_to_z(self.size)
        self.z_cont = z_new
        if self.z is None:
            self.z = z_new
        elif not self.locked and abs(z_new - self.z) >= Z_DEAD_MM:
            self.z = z_new
        return self.z

    def reset_filter(self):
        self.filter.reset()


class TargetState3:
    """Latest 3D target, written by the camera loop, read by the server thread."""

    def __init__(self, x, y, z):
        self._lock = threading.Lock()
        self._v = (x, y, z, 0.0, False, False)
        self._time = time.monotonic()

    def write(self, x, y, z, v, closed, tracking):
        with self._lock:
            self._v = (x, y, z, v, closed, tracking)
            self._time = time.monotonic()

    def read(self):
        """(x, y, z, speed, gripper_closed, hand_tracked, time_of_last_write)."""
        with self._lock:
            return (*self._v, self._time)


class HandSpeed3:
    """Like hand_position.HandSpeed, in 3D (x, y, z in mm)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.prev, self.raw, self.v = None, 0.0, 0.0

    def update(self, x, y, z, t):
        if self.prev is not None:
            px, py, pz, pt = self.prev
            dt = max(t - pt, 1e-3)
            self.raw = math.dist((x, y, z), (px, py, pz)) / dt
            self.v = hp.VEL_SMOOTH * self.raw + (1.0 - hp.VEL_SMOOTH) * self.v
        self.prev = (x, y, z, t)
        return self.v

    def stop(self):
        self.reset()


def draw_z_gauge(frame, rect, z_hand, z_robot, depth):
    """Vertical gauge right of the work rectangle: white = hand z, blue = robot z."""
    x1, y0, y1 = rect[2], rect[1], rect[3]
    gx = min(x1 + 18, frame.shape[1] - 30)
    cv2.rectangle(frame, (gx, y0), (gx + 12, y1), hp.GREY, 1)

    def zy(z):
        return int(y1 - (z - Z_MIN_MM) / (Z_MAX_MM - Z_MIN_MM) * (y1 - y0))

    f = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(frame, f"z{Z_MAX_MM:.0f}", (gx - 8, y0 - 6), f, 0.4, hp.GREY, 1)
    cv2.putText(frame, f"z{Z_MIN_MM:.0f}", (gx - 8, y1 + 14), f, 0.4, hp.GREY, 1)
    if z_robot is not None:
        cv2.rectangle(frame, (gx + 1, zy(z_robot) - 2), (gx + 11, zy(z_robot) + 2), (255, 140, 0), -1)
    if z_hand is not None:
        col = hp.YELLOW if depth.locked else hp.WHITE
        cv2.line(frame, (gx - 6, zy(z_hand)), (gx + 18, zy(z_hand)), col, 2)
    if depth.size:
        cv2.putText(frame, f"size {depth.size:.0f}px  near {depth.near:.0f} far {depth.far:.0f}"
                    + ("  Z LOCKED" if depth.locked else ""),
                    (rect[0], y1 + 30), f, 0.45, hp.YELLOW if depth.locked else hp.GREY, 1)
