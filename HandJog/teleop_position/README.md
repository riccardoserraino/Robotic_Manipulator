# HandJog - POSITION teleoperation (X Y Z)

All the Python files of this mode are in this folder; `hand_tracker.py` (MediaPipe) is shared and
lives in `../common/`. Estun workspace: `../workspaces/handjog_pos3/`.

Position teleoperation: the wrist position on the image sets the TCP x y, the apparent size of the
hand sets z, a thumb-index pinch closes the gripper. Segments planned with a fixed duration
(R_TSEG 0.2 s), WaitFinish 5, OnParameter gripper, RELATIVE blending, robot feedback to the PC.
(Versions v1 and v2, XY only, are superseded: the Z key of v3 locks z and gives the same XY mode.)
Full explanation, with figures and simulation: [../docs/Guida_Teleop_XYZ.pdf](../docs/Guida_Teleop_XYZ.pdf).

## How Z is measured (one camera)

The closer the hand is to the camera, the bigger it looks. `hand_depth.py` measures the palm size in
pixels: the mean of wrist-index knuckle, wrist-middle knuckle, wrist-pinky knuckle and
index knuckle-pinky knuckle. These are bones that do not bend, so pinching does not change it.
Distance is proportional to 1/size, so Z is linear in 1/size between two calibrated sizes:

| Hand | Size | Robot z |
|---|---|---|
| NEAR the camera (key **N**) | big | `Z_MIN_MM` = 110 (floor) |
| FAR from the camera (key **F**) | small | `Z_MAX_MM` = 240 |

`NEAR_IS_LOW = False` in `hand_depth.py` swaps the direction. The size is filtered with a One Euro
filter (stronger than for x y, because size is noisier), and `Z_DEAD_MM` = 3 is the dead band.
**Limits of the method:** tilting or rotating the palm changes its apparent size, which reads as a
Z change. Keep the palm facing the camera. Use **Z** to lock Z and move only in XY.

## Protocol v3 (port 9503)

```
robot -> "REQ;cx;cy;cz;nmov;pid#"     real TCP x y z, MovL queued so far, id of the point used
PC    -> "x;y;z;v;g;id"               target x y z, hand speed (3D), gripper 0/1, 9 = quit, id
```

## Files

| File | What |
|---|---|
| `teleop_position3.py` | RUN THIS. Hand -> x y z g, robot overlay (blue dot = real TCP), Z gauge (white = z sent, blue = real z), speed plot |
| `hand_position.py` | x y mapping (work rectangle), One Euro filter, pinch with hysteresis |
| `hand_depth.py` | palm size -> z: filter, calibration (saved in `z_calib.json` next to it, not versioned), dead band, Z gauge |
| `pos_server3.py` | TCP server, port 9503. `LOG_FILE = "pos3_log.csv"` logs every exchange |
| `fake_robot_pos3.py` | simulated robot with the Teleop_Pos3 rules (200 ms polling as measured) |
| `../workspaces/handjog_pos3/` | Estun workspace **HandJogPos3** (compiled): `Teleop_Pos3` (motion) and `Teleop_CommPos3` (socket, started with RUN), global `Pos3_Array` |

## Full test, step by step

**0. Without Estun (2 minutes).** from `HandJog/teleop_position/`: `python teleop_position3.py` in terminal 1, `python fake_robot_pos3.py` in terminal 2.
Check: Z gauge moving, robot z following, Q sends the robot home.

**1. Calibrate Z** (with or without robot): hand at the nearest distance you want to use, press **N**;
at the farthest, press **F**. Comfortable range: about 25 cm -> 60 cm from the camera.
Check that the white line on the gauge covers the whole range without saturating too early.

**2. Install the workspace.** Estun Editor -> Import Workspace -> `HandJog/workspaces/handjog_pos3/HandJogPos3.ers`
(ER - V1.33 - Basic). Check `pose_home` and the pendant **speed override** (all speeds are scaled by it).

**3. Virtual controller.** Download, `python teleop_position3.py`, load and Start `Teleop_Pos3`.
Tests, in this order:
1. hand still -> robot still (no z jitter: if the gauge line trembles, raise `Z_DEAD_MM` to 5 or lower `MIN_CUTOFF_Z` to 0.5);
2. only up/down (move the hand towards/away from the camera) -> pure z motion;
3. XY circle at a fixed distance;
4. diagonal: XY + Z together;
5. pinch while moving -> gripper without stopping;
6. **Z** to lock -> only XY; **Z** again -> the robot goes back to the hand z (at up to R_VMAX);
7. Q -> home.

Set `LOG_FILE = "pos3_log.csv"` in `pos_server3.py` if you want me to analyse a run.

**4. Real robot (lab).** Low override, `R_VMAX` 150, `S_PC_IP` = PC address. First check the
floor: put the hand at the NEAR distance and verify that z = `R_BX_ZMIN` is safe above the table
and objects. Then raise it or lower it in BOTH `Teleop_Pos3` (`R_BX_ZMIN/ZMAX`) and
`hand_depth.py` (`Z_MIN_MM/Z_MAX_MM`).

## Safety notes

- The z box is clamped in the robot program too, so a wrong value from the PC cannot go below `R_BX_ZMIN`.
- Above home (z 230) the far corners of the XY box (x 460, y ±180) come close to the reach limit of
  the ER4-550: this is why `Z_MAX` is 240 and not more. Before raising it, check those corners on the
  virtual controller.
- Hand lost: x y z stay at the last value and the robot stops.
