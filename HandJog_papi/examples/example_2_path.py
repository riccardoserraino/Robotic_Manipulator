"""
example_2_path.py - Check a whole trajectory (e.g. drawn with a finger) before executing it.

    python examples/example_2_path.py
"""
import _path  # noqa: F401
from safety_region import check_path

# ---- YOUR LOGIC: build a trajectory (here a square on a plane at z = 80 mm) --------------
def square(centre, side, z):
    cx, cy = centre
    h = side / 2
    return [(cx - h, cy - h, z), (cx + h, cy - h, z), (cx + h, cy + h, z),
            (cx - h, cy + h, z), (cx - h, cy - h, z)]


for name, path in {"small square": square((400, 0), 100, 80),
                   "big square": square((400, 0), 300, 80)}.items():
    # ---- + SAFETY: check every point AND the segments between them --------------------------
    ok, i, reason = check_path(path)
    if ok:
        print(f"{name:13s} OK -> execute it")
    else:
        print(f"{name:13s} REFUSED at point/segment {i}: {reason}")
        # what to do is your choice: do not execute, shrink the path, or move it
