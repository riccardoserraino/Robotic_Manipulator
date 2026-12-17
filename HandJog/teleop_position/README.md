# HandJog - Position mode (X Y Z)

The wrist position on the image sets the TCP **x y**. The apparent size of the palm sets **z**
(near camera = robot low). A thumb-index **pinch** closes the gripper.
Full explanation with figures: [../docs/Guida_Teleop_XYZ.pdf](../docs/Guida_Teleop_XYZ.pdf).

Estun workspace: `../workspaces/handjog_position/handjog_position.ers` (project `TeleopPos3`).

## Run

Virtual controller or real robot:
1. Import `handjog_position.ers`, Compile, Download.
2. Check the PC IP in `Teleop_Pos3.erp`: line `t_p.S_PC_IP.value = ...`. The value in the code may be
   wrong for your setup. Fix it, or **delete the line** and set the `S_PC_IP` variable on the pendant.
   See [IP settings](../README.md#ip-settings).
3. `cd HandJog\teleop_position` and `python teleop_position.py` **first**.
4. Pendant: load `Teleop_Pos3` -> Enable -> Start (it starts `Teleop_CommPos3` by itself).
5. Calibrate Z (below). **Q** = quit, the robot goes home.

## Keys

| Key | What |
|---|---|
| **N** / **F** | calibrate: palm facing the camera at the NEAREST / FARTHEST distance you will use |
| **Z** | lock / unlock z (move only in x y) |
| **R** / **S** / **Q** | reset filters / skeleton on-off / quit |

## Z calibration

The terminal prints these steps at startup. Click the video window first, so it receives the keys.

1. Palm **flat to the camera**, hand near (about 25 cm): press **N** (robot low).
2. Palm **flat to the camera**, hand far (about 60 cm): press **F** (robot high).
3. Check: moving the hand near / far moves the white line on the Z gauge over the full range, and
   tilting the hand does not move it.

The values are saved in `z_calib.json` and loaded at the next start. Until N / F are pressed, the
terminal prints *Z calibration MISSING* and the tilt check is off.
**After an update of `hand_depth.py`, press N and F again.**

How it works: the palm length L (wrist - middle knuckle) and width W (index - pinky knuckle) are
measured. `size = max(L, W / aspect_front)`, where `aspect_front` is W/L with the palm flat to the
camera (saved by N / F). A tilt (up / down) shortens only L, a turn (left / right) only W, so the
size and z do not change. Beyond about 45° (`MIN_FACING = 0.70` in `hand_depth.py`) z is held and
the video shows *HAND TILTED* / *HAND TURNED*. The line under the work rectangle shows the current
aspect and the allowed band, e.g. `aspect 1.02 [0.71..1.46]`.

## Working region (check the Z range!)

The same box is set on both sides. Keep the numbers **equal**:

| Axis | Python | Robot (`Teleop_Pos3.erp`) | Now (Python / robot) |
|---|---|---|---|
| x | `WORK_X_MM` in `hand_position.py` | `R_BX_XMIN` / `R_BX_XMAX` | 200..500 / 230..500 |
| y | `WORK_Y_MM` in `hand_position.py` | `R_BX_YMIN` / `R_BX_YMAX` | -180..180 / -180..180 |
| z | `Z_MIN_MM` / `Z_MAX_MM` in `hand_depth.py` | `R_BX_ZMIN` / `R_BX_ZMAX` | 40..410 / 60..400 |

**The region may be too strict for your task, especially on z.** The robot clamps every target to
its box, so the robot stops at `R_BX_ZMIN` / `R_BX_ZMAX` even if your hand keeps moving. This
happens even if the Z gauge in Python goes further. To change the z range:
1. Choose the new floor. Put the hand at the NEAR distance and check that the robot is **safely
   above the table and the objects**.
2. Set the same values in `hand_depth.py` (`Z_MIN_MM`, `Z_MAX_MM`) **and** in `Teleop_Pos3.erp`
   (`R_BX_ZMIN`, `R_BX_ZMAX`). Compile, Download.
3. Recalibrate **N / F**.

Note: with a low z and a small x, J5 gets close to 0 (wrist singularity). If you lower `Z_MIN_MM`,
raise x min too. High and far targets are also pulled towards the base by
`pos_server.limit_target` (elbow J3 stretched, `REACH_MAX_MM` = 520). The video then shows `LIMIT: ...`.

## Files

| File | What |
|---|---|
| `teleop_position.py` | **run this**: video, keys, gauge, speed plot |
| `hand_position.py` | x y mapping, One Euro filter, pinch, `CAMERA_INDEX`, `WORK_X_MM` / `WORK_Y_MM` |
| `hand_depth.py` | z from the palm size, tilt check, calibration (`z_calib.json`) |
| `pos_server.py` | TCP server, port 9503, reach limit, `LOG_FILE` (CSV log of every exchange) |
Protocol (port 9503): robot -> `REQ;cx;cy;cz;nmov;pid#`, PC -> `x;y;z;v;g;id` (g = 9 means quit).

## Troubleshooting

| Symptom | Fix |
|---|---|
| *robot NOT connected* | `S_PC_IP` in `Teleop_Pos3.erp` wrong or still `127.0.0.1` on the real robot. Start Python first, check the firewall and that `PORT` = `I_PC_PORT` = 9503. |
| Robot does not go as low / high as the hand | z box too strict: see [Working region](#working-region-check-the-z-range). Robot and Python ranges must be equal. |
| Robot does not reach the sides / far end | Python and robot x y boxes differ, or `LIMIT: ...` on the video (reach limit). |
| z moves when tilting the hand | Press N / F again with the palm **flat to the camera**. Hold the hand farther from the camera. |
| *HAND TILTED* / *TURNED* appears too early | Lower `MIN_FACING` in `hand_depth.py` (e.g. 0.6). |
| z trembles with the hand still | Raise `Z_DEAD_MM` (5) or lower `MIN_CUTOFF_Z` (0.5) in `hand_depth.py`. |
| z gauge saturates too early | Recalibrate N / F at the distances you really use. |
| Alarm on the robot near the box edges | Wrist / elbow singularity: shrink the box (bigger x min, lower z max) and keep the numbers equal on both sides. |
