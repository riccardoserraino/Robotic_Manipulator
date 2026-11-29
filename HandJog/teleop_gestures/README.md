# HandJog - Gestures mode

Move the Estun ER4-550 with your hands in front of a webcam. MediaPipe finds the hands, `gestures.py`
turns each frame into one command word, the PC answers every robot request with that command, and
the robot makes **one small step** per command. Two safety layers stop the robot **before** a pose
that would raise an alarm: the working region on the PC, and joint checks on the robot.

Estun workspace: [`../workspaces/handjog/`](../workspaces/handjog/) (file `handjog.ers`).
How the code was designed and why: [`../docs/Report_Teleop_Gestures.md`](../docs/Report_Teleop_Gestures.md).

## How it works

```
PC (Python, this folder)                                    Robot (Estun, workspace handjog)
webcam -> hand_tracker -> gestures -> teleop_hands          Teleop_Gesti  main loop: load this + Start
                                          |                      | CALL every cycle
                       robot_server (port 9500)  <-- "REQ x y z;" --- Teleop_Comm  socket, RUN in parallel
                         + safety_region           --- "5" ------->      | I_CMD
                                                                Teleop_Cart   ONE step + joint checks
                                                                Teleop_Settings  all the numbers (CALL once)
```

1. **Robot asks.** Every ~200 ms `Teleop_Comm` reads the real TCP position (`GetCurCPos`) and sends `REQ x y z;`.
2. **PC answers** with one number, the command code. Before a Cartesian command it checks the working
   region 70 mm ahead (`safety_region.check_move`): if the robot would leave it, the answer is *stop*.
3. **Robot moves.** `Teleop_Gesti` copies the code and calls `Teleop_Cart`, which makes one step:
   `R_STEP` = 20 mm with `MovL`, 2° of J5 or J6 with `MovJ`, or opens / closes the gripper.
   Before a Cartesian step it computes the joint angles at the new point (`CPosToAPos`) and refuses
   the step if J5 or J3 would be at a limit or near a singularity.
4. **Smooth motion, clean stop.** Steps blend (`RELATIVE C50`, next step sent at `WaitFinish 30`).
   A refused or missing command sends no step: the robot simply stands still, **no alarm**.

## Run

The Python environment is the one of the main README (`requirements.txt`).

**A. Virtual controller (no real robot)**
1. Estun Editor -> Import Workspace -> `HandJog/workspaces/handjog/handjog.ers` ->
   Connect -> Virtual controller -> ER4-550. Compile and **Download**.
2. `Teleop_Settings`: `S_PC_IP = "127.0.0.1"`.
3. PC, **first**: `cd HandJog\teleop_gestures` then `python teleop_hands.py`.
4. Robot: load `Teleop.er / Teleop_Gesti` -> Enable -> **Start**. The pendant shows *TELEOP CONNECTED TO PC*.

**B. Real robot**
1. PC wired to the robot network with a static IP on the same subnet as the controller.
2. `Teleop_Settings`: `S_PC_IP = "<PC IP>"` (from `ipconfig`), compile and Download.
3. `python teleop_hands.py` first, then load and Start `Teleop_Gesti`.
4. First runs: manual mode, low speed override, E-stop at hand.

**Without the robot:**
- `python gestures.py`: practice, shows which command each gesture would send;
- `python keyboard_teleop.py`: drive the robot from the keyboard instead of the webcam (Windows);
- `python safety_region.py`: free space from home in the 6 directions;
- `python plot_region.py`: 3D plot of the working region and of your target points.

**Video window:** the active command (green = moving, red = stop), the gesture of each hand, the
real robot position, the free mm in the 6 directions and the safety status
(green = far from limits, orange = closer than 10 cm, red = `STOPPED`, move away).
Keys: **Q / ESC** quit (the robot goes home), **O / C** open / close the gripper once.

## Gestures

Move as in front of a mirror. Nothing recognised = **stop**. Both hands active = the **right** hand wins.

| Right hand | Robot | Left hand | Robot |
|---|---|---|---|
| index pointing left / right | +Y / -Y | index up / down | J5: lift / lower the gripper |
| index pointing up / down | +Z / -Z | fist, thumb up / down | J6: turn cw / ccw |
| fist, thumb up / down | +X / -X | horns (index + pinky) | close gripper |
| | | open palm (five fingers) | open gripper |

- **Filtering:** a gesture becomes the command after 3 identical frames (8 for the gripper, ~0.3 s),
  and is dropped 0.15 s after it disappears. A single wrong frame never moves the robot.
- **Swap a direction:** edit `RIGHT_HAND` / `LEFT_HAND` at the top of `gestures.py`.
- **Right / left check (once):** `python ../common/hand_tracker.py`, raise only the RIGHT hand: the
  label must say `Right`, otherwise change `SWAP_HANDEDNESS` in `hand_tracker.py`.

Command codes (same table in `robot_server.COMMANDS` and in `Teleop_Gesti`):
1 +Y, 2 -Y, 3 +X, 4 -X, 5 +Z, 6 -Z, 7 stop, 8 quit, 9 open, 10 close, 11 J5+, 12 J5-, 13 J6+, 14 J6-.

## Files

| PC - this folder | | Robot - `../workspaces/handjog/Project/Teleop.er/` | |
|---|---|---|---|
| `teleop_hands.py` | **run this**: webcam, gestures, video, server thread | `Teleop_Gesti` | **load + Start**: home, starts `Teleop_Comm`, main loop |
| `gestures.py` | gesture rules for both hands + `Stabilizer` | `Teleop_Comm` | socket: position -> PC, answer -> `I_CMD` |
| `robot_server.py` | TCP server, command table, calls the safety check | `Teleop_Cart` | one step: box, J5, J3 checks, then `MovL` / `MovJ` / gripper |
| `safety_region.py` | working region: settings and checks | `Teleop_Settings` | every robot number |
| `plot_region.py` | draws the region and checks your points | | |
| `keyboard_teleop.py` | keyboard instead of webcam | | |
| `../common/hand_tracker.py` | webcam + MediaPipe (shared) | | |

Every file has a **SETTINGS block at the top**. Files ending in `.mk`, `.var`, the `VarC` / `VarE`
folders and the empty `.erd` files are written by the Estun Editor: leave them alone.

## Safety

The controller stops the program with an alarm if a target cannot be reached, if a joint passes its
soft limit, or if a straight-line move goes through a **singularity** (a pose where a joint would need
infinite speed). Then everything must be reset. Both layers below stop the robot *before* that.

| Check | Where | Stops the robot when |
|---|---|---|
| Ellipsoid + box | PC | the TCP would leave the volume you want to work in |
| Table `Z_FLOOR` | PC | the TCP would go below the table + clearance |
| Near base `BASE_R` | PC | the TCP would come close to the J1 axis |
| Reach `REACH_MAX` / `REACH_MIN` | PC | the arm would be stretched or folded (wrist centre - J2 distance) |
| Guard box `R_BX_...` | robot | same box again, in case the PC or the network fails |
| J5 limits `R_J5_MIN/MAX` | robot | J5 would pass its soft limit (Cartesian and wrist steps) |
| Wrist singularity `R_J5_SING` | robot | J5 would be within ±5° of 0 (J4 and J6 aligned) |
| Elbow singularity `R_J3_MIN` | robot | J3 would go below -65° (upper arm and forearm aligned) |
| J6 limits `R_J6_MIN/MAX` | robot | J6 would pass ±350° |

**Why both.** The PC only knows the TCP position. Its reach rule assumes the tool pointing down
(wrist centre = TCP + 170.3 mm straight up); after a wrist jog the tool is tilted and the estimate
can be off by several cm. The robot checks the joints with `CPosToAPos` (inverse kinematics, no
motion), which is exact for any orientation. The PC check works earlier (it looks 70 mm ahead) and
shows the reason on the video; the robot check is the exact last word.

**Pendant messages when a step is refused** (shown once): `OUT OF BOX x.. y.. z..`,
`J5 LIMIT OR SINGULAR J5 ..`, `ELBOW STRETCHED J3 ..`, `J LIMIT J5 .. J6 ..` (wrist step).

## Changing the numbers

**Keep equal on PC and robot:** `STEP_MM` = `R_STEP` · `BOX_MIN/MAX` = `R_BX_...` ·
`PORT` = `I_PC_PORT` · `HOME` = `G:pose_home`.

- **Working region:** `safety_region.py` SETTINGS. Check with `python plot_region.py` (your points
  must be green), then copy the box into `Teleop_Settings`, compile and Download.
- **Stop closer to the limits:** smaller `STEP_MM` / `R_STEP`. The PC looks 3 steps + 10 mm ahead,
  because after a *stop* the robot still finishes up to ~2.7 queued steps.
- **`R_J3_MIN`:** measure it once on the virtual controller: joint jog J3 negative until the upper arm
  and forearm are in line, read J3, set `R_J3_MIN` about 10° before it.
- **`R_J5_MAX` / `R_J5_MIN`:** a few degrees inside the J5 soft limits of the pendant, because blended
  steps can pass slightly beyond the checked points.

## Known limits

- The arm dimensions in `safety_region.py` (`REACH_MIN/MAX`, `J2_Z`, flange 80.3 mm) come from the
  manual figure and are not measured on the robot.
- Positions refer to the tool `TOOL0`. With no tool defined they refer to the flange: either define
  a tool with the gripper length or set `TOOL_LEN = 0` and raise `Z_FLOOR` by that length.
- The wrist jog (J5 / J6) is checked only by the joint limits, not by the PC region. After a wrist
  jog the PC only allows Cartesian directions back towards home if the TCP is outside the region.
