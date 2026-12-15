"""
safety_region.py - The working region of the robot, checked on the PC.

The robot sends its real tool position; before a Cartesian command is answered, the point
LOOKAHEAD_MM ahead in that direction must be allowed, otherwise the PC answers "stop".
Everything you need to adapt the region to a new task is in SETTINGS (see README.md).

Allowed point = inside ALL of these:
    ellipsoid + box        the volume you WANT to work in (task)
    table, base, reach     what the robot CAN do (hard limits, elbow singularity)
The wrist singularity (J5 near 0) is checked on the robot, in Teleop_Cart.

Use it from any script:  from safety_region import why_not, check_path   (see README.md)
Test:  python safety_region.py      Plot:  python plot_region.py
"""

# ==== SETTINGS ===========================================================================
# Task volume (mm, robot base frame)
ELL_CENTRE = (300.0, 0.0, 310.0)       # ellipsoid centre x y z
ELL_SEMI = (375.0, 420.0, 350.0)       # ellipsoid semi-axes x y z
BOX_MIN = (150.0, -270.0, 30.0)        # box min x y z  (= guard box in Teleop_Settings)
BOX_MAX = (550.0, 270.0, 650.0)        # box max x y z

# Hard limits of the robot (ER4-550, tool 90 mm pointing down). Arm numbers NOT verified.
Z_FLOOR = 30.0                         # lowest TCP z (work table)
BASE_R = 150.0                         # min horizontal distance TCP - J1 axis
REACH_MIN = 212.0                      # min wrist centre - J2 distance (arm folded)
REACH_MAX = 550.0                      # max wrist centre - J2 distance (arm stretched = elbow singularity)
J2_Z = 350.0                           # J2 (shoulder) height above the base
FLANGE = 80.3                          # wrist centre -> flange
TOOL_LEN = 90.0                        # flange -> TCP
WRIST_UP = FLANGE + TOOL_LEN           # wrist centre above the TCP = 170.3

# How close to the border the robot may go
STEP_MM = 20.0                         # = R_STEP in Teleop_Settings
MARGIN_MM = 10.0                       # extra safety distance
LOOKAHEAD_MM = 3 * STEP_MM + MARGIN_MM # look 3 steps ahead: after "stop" the robot still does
#                                        up to ~2.7 steps (current + queued + one more)
MAX_STOP_MM = 100.0                    # the robot must stop closer than this to the border
WARN_MM = 100.0                        # video: limits closer than this are shown in orange

HOME = (274.31, 14.38, 230.69)         # = G:pose_home
# =========================================================================================

# Command word -> TCP direction (same table as Teleop_Cart: 1 +Y, 2 -Y, 3 +X ...)
DIRECTIONS = {
    "left": (0, 1, 0), "right": (0, -1, 0),
    "forward": (1, 0, 0), "backward": (-1, 0, 0),
    "up": (0, 0, 1), "down": (0, 0, -1),
}

assert LOOKAHEAD_MM <= MAX_STOP_MM, "LOOKAHEAD_MM too big: the robot would stop too far from the border"


def why_not(x, y, z):
    """ if the point is allowed, otherwise the first rule it breaks.

    Every `if` is one set; a point reaching the end passed all of them, so the allowed
    region is their INTERSECTION. The order only decides which reason is shown.
    """
    # hard limits of the robot
    if z < Z_FLOOR:
        return "TABLE"
    r2 = x * x + y * y                             # horizontal distance from J1, squared
    if r2 < BASE_R ** 2:
        return "NEAR BASE"
    d2 = r2 + (z + WRIST_UP - J2_Z) ** 2           # wrist centre - J2 distance, squared
    if d2 > REACH_MAX ** 2:
        return "TOO FAR"
    if d2 < REACH_MIN ** 2:
        return "WRIST CLOSE"
    # task volume: box AND ellipsoid
    if not all(BOX_MIN[i] <= p <= BOX_MAX[i] for i, p in enumerate((x, y, z))):
        return "OUT OF BOX"
    s = sum(((p - c) / a) ** 2 for p, c, a in zip((x, y, z), ELL_CENTRE, ELL_SEMI))
    if s > 1.0:                                    # (dx/ax)^2 + (dy/ay)^2 + (dz/az)^2 <= 1
        return "OUT OF ELLIPSOID"
    return ""


def check_move(word, pos):
    """Can the robot keep moving in direction `word` from position `pos`?

    Returns (True, '') or (False, reason). Non-Cartesian words (stop, wrist, gripper)
    and an unknown position are always allowed.
    """
    d = DIRECTIONS.get(word)
    if d is None or pos is None:
        return True, ""
    if why_not(*pos):
        # already outside (e.g. after a wrist jog): only directions back towards home
        back = sum(di * (h - p) for di, h, p in zip(d, HOME, pos))
        return (True, "") if back > 0 else (False, "OUTSIDE REGION: move back towards home")
    ahead = [p + LOOKAHEAD_MM * di for p, di in zip(pos, d)]
    reason = why_not(*ahead)
    return (False, reason) if reason else (True, "")


def check_path(points, res_mm=2.0):
    """Check a whole trajectory (list of (x, y, z) points, mm), segments included.

    Every segment is sampled every res_mm, so a straight move that cuts a corner of the
    region is caught even if both ends are allowed. For new scripts (e.g. a drawn path):
        ok, i, reason = check_path(path)
    Returns (True, None, '') or (False, index of the first bad point/segment, reason).
    """
    for i, p in enumerate(points):
        reason = why_not(*p)
        if reason:
            return False, i, reason
        if i:
            a = points[i - 1]
            length = sum((q - r) ** 2 for q, r in zip(p, a)) ** 0.5
            n = int(length // res_mm)
            for k in range(1, n):
                t = k / n
                reason = why_not(*[r + t * (q - r) for q, r in zip(p, a)])
                if reason:
                    return False, i, f"{reason} (between point {i - 1} and {i})"
    return True, None, ""


def free_distance(pos, word, max_mm=300.0, res_mm=2.0):
    """mm the TCP can still go from `pos` in direction `word`, and the limit met there.
    (max_mm, '') if there is no limit within max_mm."""
    d = DIRECTIONS[word]
    s = res_mm
    while s <= max_mm:
        reason = why_not(*[p + s * di for p, di in zip(pos, d)])
        if reason:
            return s - res_mm, reason
        s += res_mm
    return max_mm, ""


def describe(pos):
    """Free distance in the 6 directions and the nearest one (for the video window)."""
    free = {w: free_distance(pos, w) for w in DIRECTIONS}
    nearest = min(free, key=lambda w: free[w][0])
    return free, nearest


if __name__ == "__main__":
    print("home:", why_not(*HOME) or "allowed")
    free, nearest = describe(HOME)
    for word in DIRECTIONS:
        ok, reason = check_move(word, HOME)
        print(f"{word:9s} {'allowed' if ok else 'STOP ' + reason:28s} "
              f"free {free[word][0]:.0f} mm {free[word][1]}")
    print("nearest limit:", nearest)
    path = [HOME, (400.0, 0.0, 150.0), (480.0, 100.0, 60.0), (520.0, 0.0, 400.0)]
    print("example path:", check_path(path))
