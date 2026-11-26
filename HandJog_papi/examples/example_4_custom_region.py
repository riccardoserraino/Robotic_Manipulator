"""
example_4_custom_region.py - Use a different region for another task, without editing the file.

    python examples/example_4_custom_region.py
"""
import _path  # noqa: F401
import safety_region as sr

point = (450.0, 200.0, 100.0)
print("default region :", sr.why_not(*point) or "allowed")

# ---- a smaller box for this task (the functions read the values at every call) -----------
sr.BOX_MIN = (250.0, -150.0, 60.0)
sr.BOX_MAX = (480.0, 150.0, 300.0)
print("task region    :", sr.why_not(*point) or "allowed")

# If you change STEP_MM this way, recompute the look-ahead too:
sr.STEP_MM = 10.0
sr.LOOKAHEAD_MM = 3 * sr.STEP_MM + sr.MARGIN_MM
print("look-ahead now :", sr.LOOKAHEAD_MM, "mm")
