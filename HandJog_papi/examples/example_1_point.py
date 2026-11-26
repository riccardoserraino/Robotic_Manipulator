"""
example_1_point.py - Check single points before using them.

    python examples/example_1_point.py
"""
import _path  # noqa: F401  (makes "src" importable)
from safety_region import why_not

# ---- YOUR LOGIC: points you want the robot to reach (mm, robot base frame) --------------
targets = {
    "pick": (443.2, 48.1, 60.0),
    "too far": (540.0, 0.0, 400.0),
    "on the table": (400.0, 0.0, 10.0),
    "next to the base": (100.0, 0.0, 200.0),
}

# ---- + SAFETY: ask why_not() before sending a point ---------------------------------------
for name, (x, y, z) in targets.items():
    reason = why_not(x, y, z)          # "" = allowed, otherwise the broken rule
    if reason:
        print(f"{name:18s} REFUSED  ({reason}) -> do not send it")
    else:
        print(f"{name:18s} allowed  -> send it to the robot")
