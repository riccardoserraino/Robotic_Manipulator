# HandJog - Gestures mode

Each hand gesture becomes one command. The robot asks the PC every ~200 ms and makes **one small
step** (20 mm, or 2° of J5 / J6). No gesture = stop. Safety checks run on the PC (working region)
and on the robot (joint limits, singularities). A refused step means the robot stands still, with no alarm.

Estun workspace: `../workspaces/handjog_gestures/handjog_gestures.ers` (project `Teleop`).
Design notes: [../docs/Report_Teleop_Gestures.md](../docs/Report_Teleop_Gestures.md).

## Run

1. Import `handjog_gestures.ers`, Compile, Download.
2. Check the PC IP in `Teleop_Settings.erp`: line `t_p.S_PC_IP.value = ...`. The value in the code
   may be wrong for your setup. Fix it, or **delete the line** and set the `S_PC_IP` variable on the
   pendant. See [IP settings](../README.md#ip-settings).
3. `cd HandJog\teleop_gestures` and `python teleop_hands.py` **first**.
4. Pendant: load `Teleop_Gesti` -> Enable -> Start. The pendant shows *TELEOP CONNECTED TO PC*.
5. Keys: **Q / ESC** quit (the robot goes home), **O / C** open / close the gripper.

Without the robot: `python gestures.py` (practice), `python keyboard_teleop.py` (keyboard instead of
webcam), `python plot_region.py` (3D plot of the working region).

## Gestures

Move as in front of a mirror. If both hands are active, the **right** hand wins.

| Right hand | Robot | Left hand | Robot |
|---|---|---|---|
| index pointing left / right | +Y / -Y | index up / down | J5: lift / lower the gripper |
| index pointing up / down | +Z / -Z | fist, thumb up / down | J6: turn cw / ccw |
| fist, thumb up / down | +X / -X | horns (index + pinky) | close gripper |
| | | open palm | open gripper |

A gesture becomes a command after 3 identical frames (8 for the gripper).

## Safety and settings

| Check | Where | Setting |
|---|---|---|
| Working region (ellipsoid + box, table, near base, reach) | PC, 70 mm ahead | `safety_region.py` |
| Guard box (same box again) | robot | `R_BX_...` in `Teleop_Settings` |
| J5 limits and wrist singularity, J3 elbow singularity, J6 limits | robot | `R_J5_...`, `R_J3_MIN`, `R_J6_...` in `Teleop_Settings` |

**Keep equal on PC and robot:** `STEP_MM` = `R_STEP`, `BOX_MIN/MAX` = `R_BX_...`, `PORT` = `I_PC_PORT` (9500).
To change the region: edit `safety_region.py`, then check with `python plot_region.py` (your points
must be green). Copy the box into `Teleop_Settings`, Compile, Download.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Pendant never shows *CONNECTED* | `S_PC_IP` wrong (see step 2). Start Python first. Check the firewall and port 9500 on both sides. |
| Robot does not move with a gesture | Check that the video shows the command in green. If it shows `STOPPED`, the region is blocking: move back towards home. |
| Pendant prints `OUT OF BOX`, `J5 LIMIT`, `ELBOW STRETCHED` | The step was refused on purpose. Jog in the other direction. |
| Wrong direction or hand | Edit `RIGHT_HAND` / `LEFT_HAND` in `gestures.py`. For swapped hands, set `SWAP_HANDEDNESS` in `../common/hand_tracker.py`. |
| Robot keeps moving a bit after stop | Normal: up to ~2.7 queued steps. Lower `STEP_MM` / `R_STEP` to stop sooner. |
