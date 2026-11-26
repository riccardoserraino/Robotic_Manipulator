# Robotic Manipulator Control

## Authors

- Riccardo Serraino — [GitHub](https://github.com/riccardoserraino) | [LinkedIn](https://www.linkedin.com/in/riccardoserraino/)
- Giuliano Livi — [GitHub](https://github.com/Giuliano-Livi) | [LinkedIn](https://www.linkedin.com/in/giuliano-livi-524a81335/)
- Enrico Castelli — [GitHub](https://github.com/chettante) | [LinkedIn](https://www.linkedin.com/in/enrico-castelli-4a3b16323/)
- Matteo Giovanelli — [GitHub](https://github.com/mattigiova22) | [LinkedIn](https://www.linkedin.com/in/matteo-giovanelli-4a0029230/)
---
## Introduction
This repository contains the material and resources for a two-phase robotics laboratory based on the **ER4-550-MI** industrial robot, from **Estun**, and a **HIKrobot industrial camera**.
The robot is programmed and operated through the available software environment, while the vision system is used to acquire and process camera data for the robotic application.

---

## Setup (once per PC)
All the Python code of the project (fake camera of Phase 1, MediaPipe teleoperation of Phase 2)
runs in one small virtual environment called **`walterai`**, created by `setup.bat`.

1. **Python 3.12 or 3.13** installed from [python.org](https://www.python.org/downloads/), with
   *"Add python.exe to PATH"* ticked. Check in a terminal: `python --version`.
2. **Run `setup.bat`** (in the repository root): double-click it in File Explorer, or from a terminal
   ```bat
   cd <your_path/to/ws>
   .\setup.bat
   ```
   A `.bat` file is already executable on Windows, nothing to enable. The first time it creates
   the `walterai` folder (the venv) and installs everything listed in `requirements.txt`
   (MediaPipe, OpenCV, NumPy); running it again only updates the packages.
3. **Use it**
   ```bat
   .\walterai\Scripts\activate
   python HandJog\common\hand_tracker.py
   ```
   The prompt starts with `(walterai)` when it is active; `deactivate` to leave it.
   In VS Code, open the `ws` folder: `.vscode/settings.json` already selects
   `walterai\Scripts\python.exe`, and new terminals activate it by themselves.

Note: If Windows blocks the activation in PowerShell (*"running scripts is disabled"*), run once
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, or use a Command Prompt terminal.


---
## Repository map

```
ws/
├── README.md
├── setup.bat                  creates the walterai venv and installs requirements.txt
├── requirements.txt           Python packages for the whole project
├── PickAndPlace/              PHASE 1
│   ├── README.md
│   ├── CheckPresence.scsln    vision solution (SCMVS)
│   ├── fake_cam.py            simulated camera
│   └── pickandplace/          Estun workspace
└── HandJog/                   PHASE 2
    ├── README.md              both teleoperation modes
    ├── docs/                  guides (PDF)
    ├── common/                hand_tracker.py + MediaPipe model (shared)
    ├── teleop_gestures/       Python, gestures mode
    ├── teleop_position/       Python, position mode XYZ
    └── workspaces/            Estun workspaces (handjog, handjog_pos3)
```

Each phase folder is self-contained: everything you need for it is inside, and its README
explains how to run it and its general info.

## Phase 1 - Pick And Place
The camera finds up to 6 cylinders and the groove angle of each one; the robot picks them
one by one, rotates them and inserts them into the matching holes.
See [PickAndPlace](PickAndPlace/README.md).

## Phase 2 - Teleoperation with the hands
Step 1, gestures: the right hand jogs the tool in X/Y/Z, the left hand moves the wrist
(J5, J6) and opens/closes the gripper, all through a normal webcam and MediaPipe.
Step 2, position XYZ: the wrist position on the image sets the TCP x y, the apparent hand size
sets z and a thumb-index pinch closes the gripper; robot speed follows the hand speed.
See [HandJog](HandJog/README.md).


