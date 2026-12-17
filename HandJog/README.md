# HandJog - Hand teleoperation of the Estun ER4-550

Move the robot with your hand in front of a normal webcam (Google MediaPipe, no extra hardware).

| Mode | What the hand does | Python (run this) | Estun workspace | Details |
|---|---|---|---|---|
| **Gestures** (jog) | gestures = small steps (+X, -Y, J5, gripper...) | `teleop_gestures/teleop_hands.py` | `workspaces/handjog_gestures/` | [teleop_gestures/README.md](teleop_gestures/README.md) |
| **Position XYZ** | wrist = TCP x y, hand size = z, pinch = gripper | `teleop_position/teleop_position.py` | `workspaces/handjog_position/` | [teleop_position/README.md](teleop_position/README.md) |

In both modes **the PC is the server** and **the robot connects to it**. The robot program must
therefore know the IP of the PC (see [IP settings](#ip-settings)).

```
PC (Python)                                   Robot (Estun)
webcam -> MediaPipe -> command / target
       -> TCP server (9500 gestures,  <---- "REQ ..." ----  socket program (connects to S_PC_IP)
                      9503 position)  ----- answer ---->   motion program (moves the robot)
```

## Quick start

1. **Python** (once): `pip install -r ../requirements.txt`.
2. **Estun Editor**: Import Workspace -> the `.ers` file of the mode -> Connect
   (Virtual controller ER4-550, or the real robot) -> Compile -> **Download**.
3. **Check the PC IP** in the robot program (next section).
4. Start the **Python side first**, from its folder:
   `cd HandJog\teleop_gestures` + `python teleop_hands.py`, or
   `cd HandJog\teleop_position` + `python teleop_position.py`.
5. On the pendant: load the motion program (`Teleop_Gesti` or `Teleop_Pos3`) -> Enable -> **Start**.
6. **Q** in the video window = quit, and the robot goes home.

Real robot, first runs: manual mode, low speed override, E-stop in your hand.

## IP settings

The robot opens the connection towards `S_PC_IP:I_PC_PORT`. If the IP is wrong, the robot never
connects. The Python video then keeps showing *robot NOT connected*.

**The IP written in the code may be wrong for your setup.** It is set at the top of the robot program:

| Mode | File | Line |
|---|---|---|
| Gestures | `workspaces/handjog_gestures/Project/Teleop.er/Teleop_Settings.erp` | `t_p.S_PC_IP.value = "127.0.0.1"` |
| Position | `workspaces/handjog_position/Project/TeleopPos3.er/Teleop_Pos3.erp` | `t_p.S_PC_IP.value = "127.0.0.1"` |

That line overwrites the variable every time the program starts. You have two options:

- **Edit it**: `"127.0.0.1"` for the virtual controller on the same PC, or the PC IP on the robot
  network for the real robot. Then Compile and Download again.
- **Delete it**: then the program uses the value of the project variable `S_PC_IP`
  (`prjglobal.erd`, also editable from the pendant variable table). This is handy if you change
  PC often and do not want to recompile.

The Python side listens on all network cards (`0.0.0.0`), so there is **no IP to set in Python**.
Only the port must match: `PORT` in `robot_server.py` / `pos_server.py` = `I_PC_PORT` in the robot program.

**Find the right IP (real robot).**
1. Connect the PC to the robot network with a cable and give that adapter a **static IP** on the
   controller subnet (e.g. controller `192.168.6.x` -> PC `192.168.6.104`, mask `255.255.255.0`).
2. Run `ipconfig` and use the IPv4 address **of that adapter** (not Wi-Fi, not VPN).
3. Run `ping <controller IP>` from the PC: it must answer.
4. Allow Python in the **Windows firewall** (private network), or open TCP 9500 / 9503 inbound.

## Folder

```
HandJog/
├── common/hand_tracker.py      webcam + MediaPipe (shared); python hand_tracker.py = demo
├── common/models/              MediaPipe hand model (do not delete)
├── teleop_gestures/            gestures mode (Python)
├── teleop_position/            position mode (Python)
├── workspaces/                 Estun workspaces (import the .ers file)
│   ├── handjog_gestures/       Teleop_Gesti (load + Start), Teleop_Comm, Teleop_Cart, Teleop_Settings
│   └── handjog_position/       Teleop_Pos3 (load + Start), Teleop_CommPos3
└── docs/                       Guida_Teleop_XYZ.pdf, Report_Teleop_Gestures.md
```

Every file has a **SETTINGS block at the top**. `.mk`, `.var`, the `VarC` / `VarE` folders and empty
`.erd` files are written by Estun Editor: leave them alone.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Video shows *robot NOT connected*, pendant never shows *CONNECTED* | Wrong `S_PC_IP` (see [IP settings](#ip-settings)), Python not started first, firewall, or a different port on the two sides. |
| Works in simulation, not on the real robot | `S_PC_IP` is still `127.0.0.1`: set the PC address on the robot network (or delete the line and set the variable on the pendant). |
| `ping` to the controller fails | Cable / adapter / subnet problem, not a code problem. Check the static IP and the mask. |
| Address already in use when starting Python | Another script is still running on the same port: close it (or the old terminal). |
| No webcam image | Change `CAMERA_INDEX` (0, 1, ...) in `hand_position.py` / `hand_tracker.py`. Close other apps using the camera. |
| Left and right hands swapped | `python common/hand_tracker.py`, raise the RIGHT hand: if it says `Left`, set `SWAP_HANDEDNESS = True`. |
| Robot stops with an alarm | Reset it on the pendant. Then check the region / joint limits in the README of that mode. |
| Changed a robot setting but nothing changed | Compile **and Download** again, then reload the program. |
