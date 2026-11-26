"""
plot_box.py - Tune the SAFETY BOX of Teleop_Region.erp BEFORE using it on the robot.

The working space is ONE box (parallelepiped). During the jog Teleop_Cart keeps the tool tip
(TCP) between the 6 walls. At start Teleop_Region checks that the whole box is reachable.
This script does exactly the same checks, plus tells you HOW FAR each wall can be moved.

THE CHECKS (same as Teleop_Region.erp)
    1 TABLE       ZMIN >= Z_FLOOR
    2 NEAR BASE   XMIN >= BASE_R      every box point has x >= XMIN and a distance is never
      WRIST CLOSE XMIN >= REACH_MIN   smaller than its x part, so both distances are >= XMIN
    3 TOO FAR     farthest corner: wrist centre to J2 distance <= REACH_MAX
                  d^2 = x^2 + y^2 + h^2 with h = z + WRIST_UP - J2_Z (wrist height above J2).
                  Each term depends on ONE coordinate, so the biggest d is at the corner with
                  the biggest |x|, the biggest |y| and the biggest |h|.

HOW TO TUNE
    1 change BOX_MIN / BOX_MAX below
    2 run:  python plot_box.py
    3 the printout says OK / NOT OK and, for every wall, the farthest value it may take
      (keeping the other walls as they are). Every POINT must be "inside".
    4 copy the 6 numbers into the SETTINGS of Teleop_Region.erp (R_BX_XMIN ... R_BX_ZMAX)

Usage (walter venv):   python plot_box.py
"""

import math

import matplotlib.pyplot as plt
import numpy as np

# ==== SETTINGS (same values as Teleop_Region.erp) ========================================
BOX_MIN = (212.0, -180.0, 40.0)        # R_BX_XMIN, R_BX_YMIN, R_BX_ZMIN
BOX_MAX = (525.0, 180.0, 420.0)        # R_BX_XMAX, R_BX_YMAX, R_BX_ZMAX
Z_FLOOR = 30.0                         # R_Z_FLOOR   lowest TCP z (table)
BASE_R = 150.0                         # R_BASE_R    min horizontal distance TCP - J1 axis
REACH_MIN = 212.0                      # R_REACH_MIN min wrist centre - J2 (robot limit 147)
REACH_MAX = 555.0                      # R_REACH_MAX max wrist centre - J2 (robot limit 555)
J2_Z = 350.0                           # R_J2_Z      shoulder height
FLANGE = 80.3                          # wrist centre -> J6 flange
TOOL_LEN = 90.0                        # our tool, along the tool z axis
WRIST_UP = FLANGE + TOOL_LEN           # R_WRIST_UP  = 170.3

HOME = (274.31, 14.38, 230.69, -177.99, -0.68, 177.34)   # t_g.pose_home: x y z A B C
POINTS = {                             # points you need to reach (x, y, z)
    "home": HOME[:3],
    "PRESA_1": (443.2, 48.1, 47.5), "PRESA_3": (443.1, 129.1, 51.8),
    "PRESA_4": (482.7, 129.1, 48.6), "PRESA_6": (482.7, 47.9, 50.4),
    "FORO_1": (440.2, -31.5, 48.8), "FORO_3": (443.5, -113.8, 49.4),
    "FORO_4": (483.7, -113.6, 48.8), "FORO_6": (483.0, -32.2, 47.8),
}
TABLE_CENTRE = (235.0, 0.0, 0.0)       # cage floor centre, robot base frame (as plot_region.py)
CAGE_SIZE = (730.0, 620.0, 900.0)      # cage length (x), width (y), height (z)
STEP = 20.0                            # R_STEP of Teleop_Gesti: the jog stops up to one step
#                                        before a wall (a step that would cross it is refused)
# =========================================================================================

CAGE_MIN = (TABLE_CENTRE[0] - CAGE_SIZE[0] / 2, TABLE_CENTRE[1] - CAGE_SIZE[1] / 2, TABLE_CENTRE[2])
CAGE_MAX = (TABLE_CENTRE[0] + CAGE_SIZE[0] / 2, TABLE_CENTRE[1] + CAGE_SIZE[1] / 2,
            TABLE_CENTRE[2] + CAGE_SIZE[2])
XLIM = (CAGE_MIN[0] - 100, CAGE_MAX[0] + 100)
YLIM = (CAGE_MIN[1] - 100, CAGE_MAX[1] + 100)
ZLIM = (CAGE_MIN[2] - 100, CAGE_MAX[2] + 100)


# ---- the robot limits for ONE point (used for the coloured slices) ----------------------
def hard_limit(x, y, z):
    """Name of the broken robot limit at this TCP point, or '' if the robot can reach it."""
    r2 = x * x + y * y                              # horizontal distance from J1, squared
    d2 = r2 + (z + WRIST_UP - J2_Z) ** 2            # wrist centre to J2, squared
    if z < Z_FLOOR:
        return "TABLE"
    if r2 < BASE_R ** 2:
        return "NEAR BASE"
    if d2 > REACH_MAX ** 2:
        return "TOO FAR"
    if d2 < REACH_MIN ** 2:
        return "WRIST CLOSE"
    return ""


def in_box(x, y, z):
    return (BOX_MIN[0] <= x <= BOX_MAX[0] and BOX_MIN[1] <= y <= BOX_MAX[1]
            and BOX_MIN[2] <= z <= BOX_MAX[2])


# ---- the SAME check as Teleop_Region.erp ------------------------------------------------
def check_box():
    """List of problems of the box (empty list = box OK) and the farthest wrist distance."""
    problems = []
    if BOX_MIN[2] < Z_FLOOR:                                        # 1 table
        problems.append("BOX MAY BE BELOW TABLE")
    if BOX_MIN[0] < BASE_R:                                         # 2 near base
        problems.append("BOX MAY BE NEAR BASE")
    if BOX_MIN[0] < REACH_MIN:                                      #   wrist close
        problems.append("BOX WRIST MAY BE CLOSE")
    x2 = max(BOX_MIN[0] ** 2, BOX_MAX[0] ** 2)                      # 3 too far
    y2 = max(BOX_MIN[1] ** 2, BOX_MAX[1] ** 2)
    h2 = max((BOX_MIN[2] + WRIST_UP - J2_Z) ** 2, (BOX_MAX[2] + WRIST_UP - J2_Z) ** 2)
    far = math.sqrt(x2 + y2 + h2)
    if far > REACH_MAX:
        problems.append("BOX MAY BE TOO FAR")
    return problems, far


def wall_limits():
    """For every wall, the farthest value it can take with the OTHER walls unchanged.
    From  x^2 + y^2 + h^2 <= REACH_MAX^2  solve for the one coordinate that moves."""
    R2 = REACH_MAX ** 2
    x2 = max(BOX_MIN[0] ** 2, BOX_MAX[0] ** 2)
    y2 = max(BOX_MIN[1] ** 2, BOX_MAX[1] ** 2)
    h2 = max((BOX_MIN[2] + WRIST_UP - J2_Z) ** 2, (BOX_MAX[2] + WRIST_UP - J2_Z) ** 2)
    root = lambda v: math.sqrt(v) if v > 0 else float("nan")
    h_free = root(R2 - x2 - y2)                     # biggest |h| allowed
    return {
        "XMIN (min)": max(BASE_R, REACH_MIN),
        "XMAX (max)": root(R2 - y2 - h2),
        "YMIN (min)": -root(R2 - x2 - h2),
        "YMAX (max)": root(R2 - x2 - h2),
        "ZMIN (min)": max(Z_FLOOR, J2_Z - WRIST_UP - h_free),
        "ZMAX (max)": J2_Z - WRIST_UP + h_free,
    }


# ---- drawing ----------------------------------------------------------------------------
CMAP = plt.matplotlib.colors.ListedColormap(["#e8a0a0", "#f2f2f2", "#3a9d3a"])


def colour(x, y, z):
    """0 red = robot cannot go there, 1 grey = reachable but outside the box, 2 green = box."""
    if hard_limit(x, y, z):
        return 0
    return 2 if in_box(x, y, z) else 1


def draw_cut(ax, xs, ys, point_of, title):
    img = [[colour(*point_of(a, b)) for a in xs] for b in ys]
    ax.imshow(img, origin="lower", cmap=CMAP, vmin=0, vmax=2,
              extent=(xs[0], xs[-1], ys[0], ys[-1]))
    ax.set_title(title, fontsize=10)


def rot_zyx(a, b, c):
    """Estun A, B, C in degrees: A about z, then B about y', then C about x''."""
    a, b, c = np.radians([a, b, c])
    rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    rx = np.array([[1, 0, 0], [0, math.cos(c), -math.sin(c)], [0, math.sin(c), math.cos(c)]])
    return rz @ ry @ rx


def arm_at_home(rot):
    """Stick model base - J2 - J3 - wrist centre - flange - TCP (elbow up)."""
    tcp = np.array(HOME[:3])
    flange = tcp - rot[:, 2] * TOOL_LEN
    p = flange - rot[:, 2] * FLANGE
    j2 = np.array([0.0, 0.0, J2_Z])
    phi = math.atan2(p[1], p[0])
    r, h = math.hypot(p[0], p[1]), p[2] - J2_Z
    l1, l2 = 260.0, math.hypot(294.0, 25.0)
    d = math.hypot(r, h)
    ang = math.atan2(h, r) + math.acos((l1 ** 2 + d ** 2 - l2 ** 2) / (2 * l1 * d))
    j3 = j2 + l1 * np.array([math.cos(ang) * math.cos(phi), math.cos(ang) * math.sin(phi),
                             math.sin(ang)])
    return np.array([[0, 0, 0], j2, j3, p, flange, tcp])


def box_3d(ax, bmin, bmax, color, label):
    """The 12 edges of a box: pairs of corners that differ in exactly one coordinate."""
    corners = [(x, y, z) for x in (bmin[0], bmax[0]) for y in (bmin[1], bmax[1])
               for z in (bmin[2], bmax[2])]
    first = True
    for a in corners:
        for b in corners:
            if a < b and sum(p != q for p, q in zip(a, b)) == 1:
                ax.plot(*zip(a, b), color=color, lw=2, label=label if first else None)
                first = False


def box_section(ax, bmin, bmax, k, cut, i, j, color, style="--"):
    """Outline of a box cut by the plane (coordinate k = cut), drawn on axes i, j."""
    if bmin[k] <= cut <= bmax[k]:
        x0, x1, y0, y1 = bmin[i], bmax[i], bmin[j], bmax[j]
        ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], style, color=color, lw=1.5)


def main():
    # 1 the same check as Teleop_Region.erp
    problems, far = check_box()
    print(f"BOX  x {BOX_MIN[0]:.0f}..{BOX_MAX[0]:.0f}  y {BOX_MIN[1]:.0f}..{BOX_MAX[1]:.0f}"
          f"  z {BOX_MIN[2]:.0f}..{BOX_MAX[2]:.0f}")
    print(f"farthest corner: wrist centre {far:.1f} mm from J2 (limit {REACH_MAX:.0f}, "
          f"margin {REACH_MAX - far:.1f})")
    print("Teleop_Region result:", "SAFETY BOX OK" if not problems else ", ".join(problems))

    # 2 how far every wall can go (others unchanged)
    print("\nwall          now     limit   (move each wall up to the limit, one at a time)")
    now = {"XMIN (min)": BOX_MIN[0], "XMAX (max)": BOX_MAX[0], "YMIN (min)": BOX_MIN[1],
           "YMAX (max)": BOX_MAX[1], "ZMIN (min)": BOX_MIN[2], "ZMAX (max)": BOX_MAX[2]}
    for name, lim in wall_limits().items():
        print(f"{name:12s} {now[name]:7.1f} {lim:8.1f}")

    # 3 the points you need
    print(f"\n{'point':10s} {'x':>7s} {'y':>7s} {'z':>7s}   box")
    for name, (x, y, z) in POINTS.items():
        where = "inside" if in_box(x, y, z) else "OUTSIDE"
        if where == "inside":
            gap = min(x - BOX_MIN[0], BOX_MAX[0] - x, y - BOX_MIN[1], BOX_MAX[1] - y,
                      z - BOX_MIN[2], BOX_MAX[2] - z)
            if gap < STEP:
                where += f" (only {gap:.0f} mm from a wall: the jog may stop before it)"
        print(f"{name:10s} {x:7.1f} {y:7.1f} {z:7.1f}   {where}")

    # 4 drawing: 3D + three slices through the middle of the box
    rot = rot_zyx(*HOME[3:])
    arm = arm_at_home(rot)
    mid = [(a + b) / 2 for a, b in zip(BOX_MIN, BOX_MAX)]
    fig = plt.figure(figsize=(13, 7))
    fig.suptitle("green = safety box | grey = reachable, outside the box | red = robot limit\n"
                 + ("SAFETY BOX OK" if not problems else "NOT OK: " + ", ".join(problems)))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    box_3d(ax, BOX_MIN, BOX_MAX, "g", "safety box")
    box_3d(ax, CAGE_MIN, CAGE_MAX, "black", "cage")
    ax.plot(*arm.T, "-o", color="black", lw=3, label="arm at home")
    for x, y, z in POINTS.values():
        ax.scatter(x, y, z, color="black", s=15)
    ax.set_xlabel("x"), ax.set_ylabel("y"), ax.set_zlabel("z")
    ax.set_xlim(XLIM), ax.set_ylim(YLIM), ax.set_zlim(ZLIM)
    ax.legend(loc="upper left")

    xs, ys, zs = np.linspace(*XLIM, 181), np.linspace(*YLIM, 141), np.linspace(*ZLIM, 151)
    cuts = (("TOP", 2, BOX_MIN[2] + 10, 0, 1, xs, ys, lambda a, b, c: (a, b, c)),
            ("SIDE", 1, mid[1], 0, 2, xs, zs, lambda a, b, c: (a, c, b)),
            ("FRONT", 0, BOX_MAX[0] - 10, 1, 2, ys, zs, lambda a, b, c: (c, a, b)))
    for n, (name, k, cut, i, j, ha, va, pt) in enumerate(cuts):
        axc = fig.add_subplot(2, 4, (3, 4, 7)[n])
        label = "xyz"[k]
        draw_cut(axc, ha, va, lambda a, b: pt(a, b, cut), f"{name} view, {label} = {cut:.0f}")
        box_section(axc, BOX_MIN, BOX_MAX, k, cut, i, j, "g", "-")
        box_section(axc, CAGE_MIN, CAGE_MAX, k, cut, i, j, "black", "-")
        for p in POINTS.values():
            if abs(p[k] - cut) < 60:
                axc.plot(p[i], p[j], "k.")
        axc.set_xlabel("xyz"[i]), axc.set_ylabel("xyz"[j])
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
