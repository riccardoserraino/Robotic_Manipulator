# Report - How the gestures teleoperation was built

Estun ER4-550, webcam + Google MediaPipe. Code: `HandJog/teleop_gestures/` (PC) and
`HandJog/workspaces/handjog/` (robot). How to run it: [`../teleop_gestures/README.md`](../teleop_gestures/README.md).

## 1. Goal

Move the robot in Cartesian space (X, Y, Z), turn the wrist (J5, J6) and open / close the gripper
with hand gestures only, in real time, **without ever stopping the controller with an alarm**.
That last requirement drove most of the design: an alarm stops the program and needs a reset, so
every limit must be seen and respected *before* the robot reaches it.

## 2. Architecture: who does what

The work is split between the PC and the robot along what each one does best.

| Side | Job | Why there |
|---|---|---|
| PC | camera, MediaPipe, gesture rules, working region | heavy computation, easy to change and plot in Python |
| Robot | motion, joint checks, last safety guard | it knows the true kinematics and the real joint angles |

**Communication: the robot asks, the PC answers.** `Teleop_Comm` (Estun) is the TCP client and asks
every ~200 ms with `REQ x y z;` (its real TCP position); `robot_server.py` answers with one number,
the command code. This polling scheme was chosen because:
- the robot always gets exactly one answer per question, so its program never blocks on a socket;
- a lost PC or a frozen camera is detected on both sides (robot: read timeout -> command 0 = still;
  PC: a command not refreshed for 0.5 s is answered *stop*);
- the robot sends its position with every request, so the PC always reasons on where the robot
  really is, not on where it thinks it is.

`Teleop_Comm` runs in parallel (`RUN`) and only handles the socket; programs started with `RUN`
cannot move the robot, so all motion is in `Teleop_Gesti` / `Teleop_Cart`. The shared command is
copied once per cycle (`I_CMD` -> `I_MOVE`) so it cannot change in the middle of a step.

## 3. From the image to one command word (PC)

1. **`hand_tracker.py`** reads the webcam, mirrors the image (so it behaves like a mirror) and runs the
   MediaPipe Hand Landmarker: 21 landmarks per hand and a Right / Left label.
2. **`gestures.classify()`** turns one hand into a gesture name using only **ratios and angles**:
   - the palm size (wrist -> middle knuckle) is the unit, so gestures work at any distance from the camera;
   - a finger is *extended* if its tip is 15 % farther from the wrist than its middle joint, *folded* if not more than 5 %;
   - a pointing direction is accepted only within ±35° of horizontal / vertical, and only if the finger
     looks long enough (a finger pointing at the camera is ignored).
3. **`command_from_hands()`** maps the gesture to a word with two tables, `RIGHT_HAND` (X Y Z) and
   `LEFT_HAND` (J5, J6, gripper). The right hand has priority; anything unknown is *stop*.
4. **`Stabilizer`** filters over time: a word becomes active after 3 identical frames (8 for the
   gripper, so it never opens by accident) and drops back to *stop* 0.15 s after it disappears.
   A single misclassified frame can neither start nor stop the robot.

## 4. From one command to smooth motion (robot)

The robot does not receive a trajectory but a stream of **small steps**: each command moves the
target by `R_STEP` = 20 mm along one axis (`MovL`) or J5 / J6 by 2° (`MovJ`).

- **Absolute targets:** `TARGET` is kept by the program and the step is added to it, so errors never
  accumulate. When switching between Cartesian and wrist jog the real pose is read again
  (`GetCurCPos` / `GetCurAPos`).
- **Blending:** `RELATIVE C50` lets the robot join the next step at 50 % of the current one, and
  `WaitFinish 30` sends the next step at 30 %, before that point. While the gesture is held the queue
  never empties, so the motion is continuous instead of 20 mm jerks.
- **Stopping:** when the gesture ends nothing more is sent: the robot finishes what is queued (at
  most ~2.7 steps) and stands still. No stop instruction, no alarm.
- **Gripper:** changed only when the state really changes, because `SetDO` + `Wait` stop the motion.

## 5. Safety: two layers

**Layer 1 - working region on the PC (`safety_region.py`).** A point is allowed if it is inside an
ellipsoid AND a box (the task volume), above the table, away from the base and with the wrist
centre between two distances from the shoulder J2 (arm neither stretched nor folded). Before
answering a Cartesian command, `check_move` tests the point **70 mm ahead** = 3 steps + 10 mm, the
distance the robot can still travel after a *stop*. The same function feeds the video (free mm in
the 6 directions, nearest limit) and `plot_region.py`, so plot and live check can never disagree.

**Layer 2 - joint checks on the robot (`Teleop_Cart`).** Before every Cartesian step the robot
computes the joint angles at the candidate point with `CPosToAPos` (inverse kinematics, no motion)
and refuses the step if:
- the candidate leaves the guard box (copy of the PC box, for a PC or network failure);
- J5 would pass its soft limits or come within ±5° of 0 (**wrist singularity**, J4 and J6 aligned);
- J3 would go below `R_J3_MIN` (**elbow singularity**, upper arm and forearm aligned).
The refusal reason is kept in `I_WHY` (1 box, 3 J5, 4 J3) and printed once on the pendant.

## 6. Problems met during the tests and how they were solved

| Problem seen | Cause | Solution |
|---|---|---|
| Jogging up stopped with the elbow still bent | the PC looks 70 mm ahead, so it stops ~7 cm before its limits | expected behaviour; a smaller step stops closer (`STEP_MM` = `R_STEP`) |
| Alarm "J5 exceeds positive soft limit" during a Cartesian step | J5 was checked only for wrist steps; with the tool down J5 ≈ 90° - J2 - J3 grows while the arm stretches up | J5 limits also checked for Cartesian steps, at the candidate point, with `CPosToAPos` |
| J5 check refused every step, even at home | `CPosToAPos` missing: `JTARGET` kept J5 = 0, inside the singular band | `CPosToAPos` added before the joint checks |
| Arm reached a stretched pose with the wrist turned backwards | the PC reach rule assumes the tool pointing down; tilted by ~25° the wrist centre was ~70 mm farther out than estimated | J3 (elbow) check on the robot, exact for any orientation |
| Compile error `'P:JTARGET.a3' attribute must be value` | `format()` accepts only `.value` | joint angles copied first into REAL variables (`R_J3N`, `R_J5N`) |

## 7. Limits and next steps

- `REACH_MIN/MAX`, `J2_Z` and the 80.3 mm flange come from the manual figure; `R_J3_MIN` (-65°) must be
  measured on the robot (joint jog J3 until the arm is straight, keep ~10° of margin).
- The wrist jog is checked only by joint limits, not by the PC region.
- Gestures are recognised in 2D: a hand turned too much towards the camera can be misread (the
  filter makes it stop, never move wrongly).
- The jog gives a direction and a fixed step, not a position: for following the hand continuously
  see the position mode in `HandJog/teleop_position/`.
