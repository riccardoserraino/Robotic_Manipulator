# HandJog_papi — hand-gesture teleoperation of the Estun ER4-550

Move the robot with your hands in front of a webcam. MediaPipe recognises the gestures, the PC sends the commands, and the robot executes them in small steps. A **safety region** stops the robot before it reaches a pose that would raise an alarm and stop the program.

## How it works
```
webcam → hand_tracker → gestures → robot_server ⇄ Teleop_Comm → Teleop_Gesti → Teleop_Cart → MovL / MovJ
                                        ↑ safety_region
```
- **PC (`src/`):**
  - `teleop_hands.py` turns the gestures into the current command;
  - `robot_server.py` answers every robot request with that command, or with *stop* if the safety region does not allow it.
- **Robot (`handjog_papi/`):**
  - `Teleop_Comm` sends the real position (`REQ x y z;`) and stores the answer in `I_CMD`;
  - `Teleop_Gesti` loops and calls `Teleop_Cart`, which makes **one step**: `R_STEP` mm with `MovL`, a few degrees of J5/J6 with `MovJ`, or the gripper.
- **Motion and stopping:** steps blend into each other (`WaitFinish 30`, `RELATIVE C50`), so the motion is smooth. The robot stops when no new step is sent: no alarm.

## Run
The environment (`walterai`) is set up as described in the main README.
1. **PC:** `python HandJog_papi\src\teleop_hands.py`
2. **Robot:** open the workspace `handjog_papi` in the Estun Editor (compile and download after a change), load `Teleop_Gesti`, press **Start**.
3. **Video window:** shows the command, the real position, the free space in the 6 directions and the safety status. Keys: **Q** quit (robot goes home), **O / C** open / close the gripper.

Practise without the robot: `python HandJog_papi\src\gestures.py`. Use the keyboard instead of the webcam: `python HandJog_papi\src\keyboard_teleop.py`.

## Gestures
| Right hand | | Left hand | |
|---|---|---|---|
| index left / right | +Y / −Y | index up / down | J5 |
| index up / down | +Z / −Z | thumb up / down | J6 cw / ccw |
| thumb up / down (fist) | +X / −X | horns / open palm | close / open gripper |

- **Nothing recognised = stop. Both hands = the right hand wins.**
- **Filtering:** a gesture becomes the command after 3 identical frames (8 for the gripper).
- **Mirrored image:** to swap a direction, edit `RIGHT_HAND` / `LEFT_HAND` in `gestures.py`.

## Files
| PC — `src/` | | Robot — `handjog_papi/` | |
|---|---|---|---|
| `teleop_hands.py` | run this: webcam, gestures, video | `Teleop_Gesti` | main loop |
| `robot_server.py` | answers the robot, applies the safety check | `Teleop_Settings` | all robot numbers |
| `safety_region.py` | safety region: settings and checks | `Teleop_Comm` | socket, position → PC, answer → `I_CMD` |
| `plot_region.py` | draws the region | `Teleop_Cart` | one step: Cartesian, wrist, gripper |
| `gestures.py`, `hand_tracker.py` | gestures, MediaPipe | | |

**`Teleop_Settings`:**
- `S_PC_IP` / `I_PC_PORT`: PC address, 127.0.0.1 / 9500 for the virtual controller;
- `R_STEP`: Cartesian step, 20 mm;
- `R_J5_STEP`, `R_J6_STEP`: wrist steps, 2°;
- joint limits: J5 ±110°, J6 ±350°;
- `R_J5_SING`: wrist singularity band, 0 (off);
- `R_BX_…`: the guard box.

Command codes: 1 +Y, 2 −Y, 3 +X, 4 −X, 5 +Z, 6 −Z, 7 stop, 8 quit, 9 open, 10 close, 11 J5+, 12 J5−, 13 J6+, 14 J6−.

---

## The safety region

### Why
The controller **stops the program with an alarm** in two cases:
- it receives a target the arm cannot reach;
- a straight-line move passes through a **singularity**, a pose where some joint would have to turn infinitely fast.

You then have to reset and restart everything. The safety region stops the robot *before* that, with no alarm, and you can keep moving in other directions.

### Rules (a point must pass all of them)
| Rule | Where | Meaning |
|---|---|---|
| Ellipsoid | PC | rounded working volume, following the arm's reach |
| Box | PC | flat walls: table edges, cage, objects |
| Table (`Z_FLOOR`) | PC | the tool stays above the table |
| Near base (`BASE_R`) | PC | away from the robot's base and the J1 axis |
| Too far / wrist close (`REACH_MAX/MIN`) | PC | arm not fully stretched (**elbow singularity**) and not folded |
| Guard box | robot | the same box again, in case the PC or network fails |
| J5 band (`R_J5_SING`) | robot | J5 away from 0 (**wrist singularity**) |
| Joint limits | robot | J5 / J6 within their ranges |

**Reach** is the distance from J2 (350 mm above the base) to the wrist centre. With the tool pointing down, the wrist centre is `WRIST_UP` = 80.3 + 90 mm above the TCP.

**The wrist singularity has to be tuned on the real robot.** Before each Cartesian step the robot computes J5 with `CPosToAPos` and refuses the step if J5 is within ±`R_J5_SING`.
- **Now it is 0 (off).** J5 turns freely; at home J5 is about +24°.
- **If a step near J5 = 0 raises an alarm,** set it to 5–15°.

### How the check works
1. **The robot sends its real position** (`GetCurCPos`) with every request.
2. **The PC looks 70 mm ahead** in the commanded direction (`check_move`). That is 3 steps + 10 mm, because after a *stop* the robot still makes up to about 2.7 steps.
3. **Allowed → the command, otherwise *stop*.** The robot stops about 5–6 cm before the border, never past it, always within 10 cm. Smaller steps stop closer.
4. **If the robot is already outside** (for example after a wrist jog), only directions back towards home are allowed.

**Video:**
- **green:** no limit within 10 cm;
- **orange:** near a limit (reason, direction, mm);
- **red:** `STOPPED`, move away from the limit.

### Adapting it (`src/safety_region.py`, `SETTINGS` block)
1. **Box** (`BOX_MIN/MAX`) around the work.
2. **Ellipsoid** (`ELL_CENTRE/SEMI`) to round off the corners. Make it very large for a box-only region.
3. **Robot limits:**
   - `Z_FLOOR` = table height + clearance;
   - `TOOL_LEN` = your tool length;
   - lower `REACH_MAX` if the robot alarms near full reach.
4. **Check** with `python src/plot_region.py`: your points must be green. Red = robot limit, orange = outside box / ellipsoid.
5. **Keep equal on PC and robot:**
   - `STEP_MM` = `R_STEP`;
   - `BOX_MIN/MAX` = `R_BX_…`;
   - `HOME` = `G:pose_home`;
   - `PORT` = `I_PC_PORT`.

### Using it in other scripts
```python
from safety_region import why_not, check_path, check_move, free_distance
```
- `why_not(x, y, z)` checks one point. It returns `""` if allowed, or the reason.
- `check_path(points)` checks a trajectory, including the segments between its points. It returns `(ok, index, reason)`.
- `check_move(word, pos)` checks one jog step. It returns `(ok, reason)`.
- `free_distance(pos, word)` gives the free space in one direction, as `(mm, reason)`.

**Call them before sending anything to the robot:** the region only protects what you check. In this project the call is in `robot_server._choose_word()`.
- **From another folder:** add `HandJog_papi\src` to `sys.path` first.
- **For a different region:** copy the file, or change the values after the import (`sr.BOX_MAX = ...`). If you change `STEP_MM`, recompute `LOOKAHEAD_MM`.

### Known limits
- **The arm dimensions** (`REACH_MIN/MAX`, `J2_Z`, flange 80.3 mm) come from the manual's figure and are not verified on the robot.
- **With `nullTool`, positions refer to the flange, not the gripper tip.** Either define a tool with the gripper length, or set `TOOL_LEN = 0` and raise `Z_FLOOR` by the gripper length.
- **The reach rule assumes the tool points down.**
- **The wrist jog is not checked by the PC,** only by the joint limits.
