"""
teleop_hands.py - Hand-gesture teleoperation of the Estun ER4-550.  RUN THIS ONE.

    webcam -> hand_tracker -> gestures -> robot_server (+ safety_region) -> robot

Main thread: webcam, gestures and video. Server thread: answers the robot.
The video shows the command, the real robot position, the free space in the 6 directions
and the nearest limit (green far, orange < WARN_MM, red = stopped, move away).

Start this first, then Teleop_Gesti on the robot (workspace HandJog/workspaces/handjog_v1).
Keys: Q / ESC quit (robot goes home)   O / C open / close the gripper once
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))   # shared hand_tracker.py

import threading
import time

import cv2

from gestures import Stabilizer, command_from_hands, draw_status
from hand_tracker import HandTracker, draw_hands
from robot_server import RobotServer
from safety_region import WARN_MM, describe

# ==== SETTINGS ===========================================================================
CAMERA_INDEX = 0     # webcam index
PORT = 9500          # = I_PC_PORT in Teleop_Settings
# =========================================================================================


class SharedCommand:
    """Current command, written by the camera loop and read by the server thread (with a lock).

    It also stores WHEN it was written: the server answers stop if it gets too old.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._word, self._time = "stop", time.monotonic()
        self._once = None                       # "open" / "close" from the keyboard, sent once

    def write(self, word):
        with self._lock:
            self._word, self._time = word, time.monotonic()

    def write_once(self, word):
        with self._lock:
            self._once = word

    def read(self):
        with self._lock:
            if self._once:
                word, self._once = self._once, None
                return word, time.monotonic()
            return self._word, self._time


# Short names of the 6 directions for the video, in the order of the gesture table
SHORT = {"forward": "+X", "backward": "-X", "left": "+Y", "right": "-Y", "up": "+Z", "down": "-Z"}


def draw_safety(frame, position, blocked):
    """Real robot position and where it is with respect to the safety region.

    Line 1: real TCP position sent by the robot (GetCurCPos).
    Line 2: free space in the 6 directions (mm until a limit, 300+ = no limit close).
    Line 3: the nearest limit. Green = far, orange = closer than WARN_MM, red = command refused.
    """
    h = frame.shape[0]
    if position is None:
        cv2.putText(frame, "robot position: unknown (waiting for the robot)", (10, h - 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 2)
        return
    x, y, z = position
    cv2.putText(frame, f"robot position x {x:.0f}  y {y:.0f}  z {z:.0f}  (real, GetCurCPos)",
                (10, h - 75), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    free, nearest = describe(position)
    text = "  ".join(f"{SHORT[w]} {free[w][0]:.0f}" + ("+" if not free[w][1] else "")
                     for w in SHORT)
    cv2.putText(frame, f"free mm: {text}", (10, h - 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1)
    dist, reason = free[nearest]
    if blocked:
        color, msg = (0, 0, 255), f"STOPPED: {blocked} - move away from the limit"
    elif dist < WARN_MM:
        color, msg = (0, 165, 255), f"near limit: {reason} in {SHORT[nearest]}, {dist:.0f} mm"
    else:
        color, msg = (0, 200, 0), "inside the safety region, no limit closer than " \
                                  f"{WARN_MM:.0f} mm"
    cv2.putText(frame, msg, (10, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)


def main():
    command = SharedCommand()
    tracker = HandTracker(CAMERA_INDEX)          # open the camera first: if it fails, no robot
    server = RobotServer(command.read, PORT)
    server.start()
    stab = Stabilizer()
    last, closing, t_prev = None, False, time.monotonic()
    try:
        while True:
            frame, hands = tracker.read()
            if frame is None:
                print("Webcam: no frame, closing.")
                break
            now = time.monotonic()

            # hands -> raw word of this frame -> stable word -> shared with the server
            raw, info = command_from_hands(hands)
            word = "stop" if closing else stab.update(raw, now)
            command.write(word)
            if word != last:
                print(f"Command: {word}")
                last = word

            # display
            draw_hands(frame, hands, {s: g or "" for s, g in info.items()})
            draw_status(frame, word, info, 1.0 / max(now - t_prev, 1e-6))
            t_prev = now
            ok = server.connected
            cv2.putText(frame, "robot connected" if ok else "robot NOT connected",
                        (10, frame.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 200, 0) if ok else (0, 0, 255), 2)
            draw_safety(frame, server.position, server.blocked)
            cv2.imshow("Teleop hands (Q = quit robot)", frame)

            # keys
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                if not server.connected:
                    break                                   # no robot: just close
                if not closing:
                    print("Quit: sending 'quit', closing when the robot disconnects.")
                    server.request_quit()
                    closing = True
            elif key == ord("o"):
                command.write_once("open")
            elif key == ord("c"):
                command.write_once("close")
            if closing and not server.is_alive():
                break                                       # robot got quit and left
    except KeyboardInterrupt:
        print("Interrupted (Ctrl+C).")
    finally:
        command.write("stop")
        server.stop()
        tracker.close()


if __name__ == "__main__":
    main()
