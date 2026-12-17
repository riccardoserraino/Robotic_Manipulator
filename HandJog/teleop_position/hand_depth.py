"""
hand_depth.py - Z of the robot from the APPARENT SIZE of the hand (one camera, no extra hardware).

The closer the hand is to the camera, the bigger it looks. The palm is measured with two
segments whose bones do not bend (pinching or moving the fingers does not change them):
    length L = wrist (0) - middle knuckle (9)
    width  W = index knuckle (5) - pinky knuckle (17)
Distance from the camera is proportional to 1 / size, so the mapping to Z is linear in
1 / size between two calibrated sizes:

    SIZE_NEAR  size (px) with the hand NEAR the camera  -> Z_MIN_MM (robot low)
    SIZE_FAR   size (px) with the hand FAR from it      -> Z_MAX_MM (robot high)

Calibration in teleop_position3.py: hold the hand near the camera and press N, far and press F.
The two values are saved in z_calib.json (next to this file) and loaded at the next start.

HAND TURNED / TILTED. Turning or tilting the palm also makes it look smaller, which would read as
"farther" and move the robot up. A rotation squeezes ONE direction only (foreshortening):
    aspect = W / L,  aspect_front = aspect with the palm facing the camera (set by N / F)
    turned left / right by a -> W x cos(a), L unchanged -> aspect x cos(a)
    tilted up / down by b    -> L x cos(b), W unchanged -> aspect / cos(b)
1) COMPENSATION: the direction that is NOT squeezed still has its true length, so
       size = max(L, W / aspect_front)
   (W / aspect_front is the width expressed "as a length"). Facing the camera both are equal;
   tilted, L shrinks and W / aspect_front takes over; turned, the opposite. Z no longer moves.
2) HOLD beyond the limits: z is held at its last value when the aspect leaves the band
       lo < aspect < hi
   lo = aspect_front x MIN_FACING (turned left / right too much)
   hi = aspect_front / MIN_FACING (tilted up / down too much)
Until N or F is pressed aspect_front is unknown: size = L and the check is OFF.
After changing to this version press N and F again (the size scale is not the old one).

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
# R_BX_ZMAX in Teleop_Pos3. Home z is 230.7. Z_MIN is the floor: keep it well above the table
# and the objects. High and far, the reach check (pos_server3.limit_target) pulls x y in.
Z_MIN_MM = 40.0            # = R_BX_ZMIN in Teleop_Pos3. With x min 200: J5 >= ~19 deg (wrist singularity
#                            J5 = 0 is near x 200 z 40). Lower it only together with a larger x min
Z_MAX_MM = 410.0
# Which way: True = hand NEAR the camera -> robot LOW (Z_MIN), far -> high.
NEAR_IS_LOW = True
# Default calibration (px, image 640x480), replaced by z_calib.json after N / F
SIZE_NEAR = 110.0
SIZE_FAR = 55.0
# Filter of the hand size (One Euro, units px). Size is noisier than position: filter more.
MIN_CUTOFF_Z = 0.7
BETA_Z = 0.05
Z_DEAD_MM = 3.0             # changes of Z smaller than this are ignored (no robot jitter)
# Hand turned (see the top of this file): z is computed only if facing >= MIN_FACING.
MIN_FACING = 0.70           # hold z when turned / tilted beyond ~45 deg (cos 45 = 0.7)
CALIB_FILE = Path(__file__).parent / "z_calib.json"
# =========================================================================================


def palm_dims(landmarks, width, height):
    """(L, W) in pixels: L = wrist 0 - middle knuckle 9, W = index knuckle 5 - pinky knuckle 17."""
    def seg(a, b):
        return math.hypot((landmarks[a].x - landmarks[b].x) * width,
                          (landmarks[a].y - landmarks[b].y) * height)
    return seg(0, 9), seg(5, 17)


class DepthZ:
    """Hand size -> filtered size -> Z in mm, with calibration and dead band."""

    def __init__(self):
        self.near, self.far = SIZE_NEAR, SIZE_FAR
        self.aspect_front = None    # W / L facing the camera, set by N / F (None = check off)
        self.load()
        self.filter_l = hp.OneEuro(MIN_CUTOFF_Z, BETA_Z)
        self.filter_w = hp.OneEuro(MIN_CUTOFF_Z, BETA_Z)
        self.length = None          # filtered L, px
        self.width = None           # filtered W, px
        self.size = None            # compensated size, px
        self.z = None               # published z, mm (with dead band)
        self.z_cont = None          # z without dead band (for the speed estimate)
        self.locked = False         # Z frozen (key Z)
        self.aspect = None          # aspect of the filtered L, W (what N / F save)
        self.aspect_raw = None      # aspect of this frame (what the hold check uses)
        self.turned = False         # True = hand outside the band, z held
        self.turn_reason = ""       # "turned" / "tilted"

    # ---- calibration ----
    def load(self):
        try:
            d = json.loads(CALIB_FILE.read_text())
            self.near, self.far = float(d["near"]), float(d["far"])
            if d.get("aspect_front") is not None:
                self.aspect_front = float(d["aspect_front"])
        except (OSError, ValueError, KeyError):
            pass

    def save(self):
        try:
            CALIB_FILE.write_text(json.dumps({
                "near": self.near, "far": self.far, "aspect_front": self.aspect_front}))
        except OSError:
            pass

    def _set_front(self):
        """Palm facing the camera: aspect_front from the filtered L, W; size = L (W / af = L)."""
        if self.length is None or self.aspect is None:
            return None
        self.aspect_front = self.aspect
        self.size = self.length
        return self.size

    def set_near(self):
        """N: hand at the nearest distance, palm FACING the camera (also sets aspect_front)."""
        if self._set_front():
            self.near = self.size
            self.save()

    def set_far(self):
        """F: hand at the farthest distance, palm FACING the camera (also sets aspect_front)."""
        if self._set_front():
            self.far = self.size
            self.save()

    def band(self):
        """(lo, hi): z is computed only if lo < aspect < hi."""
        return self.aspect_front * MIN_FACING, self.aspect_front / MIN_FACING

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
        l_raw, w_raw = palm_dims(landmarks, width, height)
        a = w_raw / max(l_raw, 1e-6)
        self.aspect_raw = a
        # 1) Outside the band? Hold z and do not feed the filters. Decided on THIS frame (not
        #    the filtered one): a late decision would let a few wrong sizes through
        self.turned = False
        if self.aspect_front:
            lo, hi = self.band()
            if a <= lo:
                self.turned, self.turn_reason = True, "turned"
            elif a >= hi:
                self.turned, self.turn_reason = True, "tilted"
        if self.turned and self.z is not None:
            return self.z
        # 2) Inside the band: compensated size -> z
        self.length = self.filter_l(l_raw, t)
        self.width = self.filter_w(w_raw, t)
        self.aspect = self.width / max(self.length, 1e-6)
        if self.aspect_front:
            self.size = max(self.length, self.width / self.aspect_front)
        else:
            self.size = self.length
        z_new = self.size_to_z(self.size)
        self.z_cont = z_new
        if self.z is None:
            self.z = z_new
        elif not self.locked and abs(z_new - self.z) >= Z_DEAD_MM:
            self.z = z_new
        return self.z

    def reset_filter(self):
        self.filter_l.reset()
        self.filter_w.reset()
        self.aspect = None


class TargetState:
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


class HandSpeed:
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
        if depth.aspect_front and depth.aspect_raw:
            lo, hi = depth.band()
            check = f"  aspect {depth.aspect_raw:.2f} [{lo:.2f}..{hi:.2f}]"
        else:
            check = "  turn check OFF: press N / F"
        cv2.putText(frame, f"size {depth.size:.0f}px  near {depth.near:.0f} far {depth.far:.0f}"
                    + check + ("  Z LOCKED" if depth.locked else ""),
                    (rect[0], y1 + 30), f, 0.45, hp.YELLOW if depth.locked else hp.GREY, 1)
    if depth.turned:
        cv2.putText(frame, f"HAND {depth.turn_reason.upper()}: z held, face the palm to the camera",
                    (rect[0], y1 + 50), f, 0.5, hp.YELLOW, 2)
