"""
example_3_jog.py - A loop that moves step by step (like the teleoperation), with the check.

    python examples/example_3_jog.py

The robot is simulated: the position simply moves by STEP_MM per accepted step.
On the real robot, `pos` is the real position sent by the robot (GetCurCPos).
"""
import _path  # noqa: F401
from safety_region import HOME, STEP_MM, DIRECTIONS, check_move, free_distance

pos = list(HOME)
commands = ["forward"] * 20 + ["up"] * 5 + ["backward"] * 3

for word in commands:
    # ---- + SAFETY: before each step ask if this direction is still allowed ----------------
    ok, reason = check_move(word, pos)
    if not ok:
        print(f"{word:9s} STOP ({reason}) at x {pos[0]:.0f} y {pos[1]:.0f} z {pos[2]:.0f}")
        continue                                     # = send "stop": the robot stands still
    # ---- YOUR LOGIC: make the step -------------------------------------------------------
    d = DIRECTIONS[word]
    pos = [p + STEP_MM * di for p, di in zip(pos, d)]
    free, limit = free_distance(pos, word)
    print(f"{word:9s} step  -> x {pos[0]:.0f} y {pos[1]:.0f} z {pos[2]:.0f}   "
          f"{free:.0f} mm left before {limit or 'nothing'}")
