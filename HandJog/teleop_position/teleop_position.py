"""
teleop_position3.py - POSITION teleoperation v3: X Y from the hand position, Z from the hand SIZE.
RUN THIS ONE (position mode v3).

Same as teleop_position2.py (hand_position.py and pos_server2.py are only used / copied, never
changed) plus Z:
    hand near the camera = big hand = robot LOW, hand far = small hand = robot HIGH
    (hand_depth.py, NEAR_IS_LOW to swap). Palm turned away from the camera -> z held.
    every target passes pos_server3.limit_target: high and far, x y are pulled towards the base
    so the arm never gets stretched (J3 elbow singularity). Shown as "LIMIT" on the video.
    gauge right of the rectangle: white line = z sent, blue = real robot z
    the hand speed (and the robot speed in the plot) are 3D

CALIBRATION (do it once, it is saved in z_calib.json):
    N   hand at the NEAREST distance you want to use   -> that size = Z_MIN (floor)
    F   hand at the FARTHEST distance you want to use  -> that size = Z_MAX
    Keep the palm facing the camera, as when you teleoperate.

Robot side: workspace HandJog/workspaces/handjog_pos3, project TeleopPos3, load Teleop_Pos3 and
press Start (AFTER this script). See HandJog/teleop_position/README.md.

Keys:  Q / ESC quit (robot goes home)   R reset filters   S skeleton on/off
       N / F calibrate near / far       Z lock / unlock Z (move only in XY)"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))   # shared hand_tracker.py

import math
import time
from collections import deque

import cv2

import hand_depth as hd
import hand_position as hp
from pos_server import PORT, PosServer, limit_target

BLUE = (255, 140, 0)        # BGR


def draw_plot(frame, history):
    """Speed plot: grey raw hand, white smoothed hand, red sent, blue real robot (all 3D)."""
    h, w = frame.shape[:2]
    pw, ph = 220, 70
    x0, y0 = w - pw - 10, 10
    cv2.rectangle(frame, (x0, y0), (x0 + pw, y0 + ph), (40, 40, 40), -1)
    cv2.rectangle(frame, (x0, y0), (x0 + pw, y0 + ph), hp.GREY, 1)
    if len(history) >= 2:
        t_end = history[-1][0]
        for idx, col in ((1, hp.GREY), (2, hp.WHITE), (3, hp.RED), (4, BLUE)):
            pts = [(int(x0 + pw - (t_end - r[0]) / hp.PLOT_SECONDS * pw),
                    int(y0 + ph - min(r[idx], hp.V_MAX) / hp.V_MAX * ph)) for r in history]
            for a, b in zip(pts, pts[1:]):
                cv2.line(frame, a, b, col, 1)
    f = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(frame, "hand", (x0 + 30, y0 + 12), f, 0.35, hp.WHITE, 1)
    cv2.putText(frame, "sent", (x0 + 70, y0 + 12), f, 0.35, hp.RED, 1)
    cv2.putText(frame, "robot", (x0 + 105, y0 + 12), f, 0.35, BLUE, 1)
    cv2.putText(frame, f"{hp.V_MAX:.0f}", (x0 + 3, y0 + 12), f, 0.35, hp.GREY, 1)


def main():
    from hand_tracker import HandTracker, draw_hands

    show_skeleton = hp.SHOW_SKELETON
    tracker = HandTracker(hp.CAMERA_INDEX, max_hands=1)
    fx, fy = hp.OneEuro(), hp.OneEuro()
    depth = hd.DepthZ()
    gripper = hp.Gripper()
    speed = hd.HandSpeed()
    home_x = (hp.WORK_X_MM[0] + hp.WORK_X_MM[1]) / 2
    home_y = (hp.WORK_Y_MM[0] + hp.WORK_Y_MM[1]) / 2
    home_z = min(max(230.7, hd.Z_MIN_MM), hd.Z_MAX_MM)      # pose_home z, inside the Z range
    target = hd.TargetState(home_x, home_y, home_z)
    server = PosServer(target.read, PORT)
    server.start()
    print(f"Z calibration: near {depth.near:.0f} px -> z{hd.Z_MIN_MM:.0f}, "
          f"far {depth.far:.0f} px -> z{hd.Z_MAX_MM:.0f}  (keys N / F to change)")
    print("""
==== HOW TO CALIBRATE Z (click the video window first, then press the keys) ====
 1. Palm FLAT to the camera, hand NEAR (~25 cm)  -> press N   (robot low)
 2. Palm FLAT to the camera, hand FAR  (~60 cm)  -> press F   (robot high)
 Check: moving the hand near / far moves the white line on the Z gauge,
        tilting the hand does NOT move it. Saved in z_calib.json.
 Other keys: Z lock z, R reset filters, S skeleton, Q quit (robot home)
================================================================================""")
    if not depth.aspect_front:
        print("Z calibration MISSING: press N and F (tilt check is OFF until then).")

    pub_x, pub_y, pub_z, pub_closed = home_x, home_y, home_z, False
    z_started = False                 # first z of the hand not yet taken
    history = deque()
    closing = False
    t_seen, t_prev, t_moved = 0.0, time.monotonic(), 0.0
    try:
        while True:
            frame, hands = tracker.read()
            if frame is None:
                print("Webcam: no frame, closing.")
                break
            now = time.monotonic()
            h, w = frame.shape[:2]
            rect = hp.work_rect_px(w, h)
            hp.draw_work_rect(frame, rect)

            tracking, inside, ratio = False, True, None
            if hands and not closing:
                lm = hands[0].landmarks
                if now - t_seen > hp.LOST_RESET_S:
                    fx.reset()
                    fy.reset()
                    depth.reset_filter()
                    speed.reset()
                t_seen, tracking = now, True
                raw_px, raw_py = lm[hp.WRIST].x * w, lm[hp.WRIST].y * h
                px, py = fx(raw_px, now), fy(raw_py, now)
                x, y, inside = hp.px_to_robot(px, py, rect)
                z = depth.update(lm, w, h, now)
                speed.update(x, y, depth.z_cont, now)
                moved = False
                if math.hypot(x - pub_x, y - pub_y) >= hp.MIN_CHANGE_MM:
                    pub_x, pub_y, moved = x, y, True
                if not depth.locked and (not z_started or z != pub_z):
                    pub_z, z_started, moved = z, True, True       # dead band already in DepthZ
                if moved:
                    t_moved = now
                ratio = hp.pinch_ratio(lm, w, h)
                if show_skeleton:
                    draw_hands(frame, hands)
                cv2.circle(frame, (int(raw_px), int(raw_py)), 4, hp.GREY, -1)
                cv2.circle(frame, (int(px), int(py)), 7, hp.WHITE, 2)
                tip_t = (int(lm[hp.THUMB_TIP].x * w), int(lm[hp.THUMB_TIP].y * h))
                tip_i = (int(lm[hp.INDEX_TIP].x * w), int(lm[hp.INDEX_TIP].y * h))
                cv2.line(frame, tip_t, tip_i, hp.RED if gripper.closed else hp.YELLOW, 2)

            if not tracking:
                speed.stop()
            v_sent = hp.speed_to_send(speed.v, now - t_moved > 0.2)
            closed = gripper.update(ratio)
            if closed != pub_closed:
                print(f"Gripper: {'CLOSE' if closed else 'OPEN'}")
                pub_closed = closed
            # Arm limit (elbow stretched / folded): this is the target really sent to the robot
            sx, sy, sz, limit = limit_target(pub_x, pub_y, pub_z)
            target.write(sx, sy, sz, v_sent, pub_closed, tracking)

            # target point (where the robot should go); its size grows when the robot goes down
            tx, ty = hp.robot_to_px(sx, sy, rect)
            u = (pub_z - hd.Z_MIN_MM) / max(hd.Z_MAX_MM - hd.Z_MIN_MM, 1e-6)
            cv2.circle(frame, (tx, ty), int(13 - 7 * u), hp.RED if pub_closed else hp.GREEN, -1)

            # robot feedback (protocol v3)
            fb = server.feedback() if server.connected else None
            robot_v, robot_z = 0.0, None
            f = cv2.FONT_HERSHEY_SIMPLEX
            if fb is not None and now - fb.t < 1.0:
                rx, ry = hp.robot_to_px(fb.x, fb.y, rect)
                cv2.line(frame, (rx, ry), (tx, ty), BLUE, 1)
                cv2.circle(frame, (rx, ry), 7, BLUE, -1)
                err = math.dist((sx, sy, sz), (fb.x, fb.y, fb.z))
                robot_v, robot_z = fb.speed_mm_s, fb.z
                lat = f"{fb.latency_ms:.0f} ms" if fb.latency_ms is not None else "-"
                lines = [f"robot x{fb.x:.0f} y{fb.y:.0f} z{fb.z:.0f}  error {err:.0f} mm",
                         f"latency PC->MovL {lat}",
                         f"MovL/s {fb.movl_per_s:.1f}  robot {fb.speed_mm_s:.0f} mm/s"]
                for i, txt in enumerate(lines):           # under the status lines, top-left
                    cv2.putText(frame, txt, (rect[0] + 6, rect[1] + 20 + 18 * i), f, 0.45, BLUE, 1)
            hd.draw_z_gauge(frame, rect, pub_z, robot_z, depth)

            history.append((now, speed.raw, speed.v, v_sent, robot_v))
            while history and now - history[0][0] > hp.PLOT_SECONDS:
                history.popleft()
            draw_plot(frame, history)
            hp.draw_status(frame, pub_x, pub_y, speed.v, v_sent, pub_closed, ratio, tracking,
                           inside, 1.0 / max(now - t_prev, 1e-6))
            cv2.putText(frame, f"z {pub_z:6.1f} mm", (200, 48), f, 0.6,
                        hp.YELLOW if depth.locked else hp.WHITE, 2)
            if limit:
                cv2.putText(frame, f"LIMIT: {limit}", (200, 72), f, 0.6, (0, 165, 255), 2)
            t_prev = now

            if closing:
                txt, col = "quit sent, waiting for the robot...", hp.YELLOW
            elif server.connected:
                txt, col = "robot connected (v3 xyz)", hp.GREEN
            else:
                txt, col = f"robot NOT connected (port {PORT})", hp.RED
            cv2.putText(frame, txt, (w - 300, h - 15), f, 0.5, col, 2)
            cv2.imshow("Teleop position v3 XYZ (Q = quit robot)", frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                if not server.connected:
                    break
                if not closing:
                    print("Quit: sending g=9, closing when the robot disconnects.")
                    server.request_quit()
                    closing = True
            elif key == ord("r"):
                fx.reset()
                fy.reset()
                depth.reset_filter()
            elif key == ord("s"):
                show_skeleton = not show_skeleton
            elif key == ord("n"):
                depth.set_near()
                print(f"Z calibration: NEAR = {depth.near:.0f} px (saved). "
                      "Next: hand FAR, palm flat, press F")
            elif key == ord("f"):
                depth.set_far()
                print(f"Z calibration: FAR = {depth.far:.0f} px (saved). Calibration done.")
                if depth.far >= depth.near:
                    print("  WARNING: FAR size >= NEAR size. Press N with the hand nearer to the camera.")
            elif key == ord("z"):
                depth.locked = not depth.locked
                print(f"Z {'LOCKED at %.1f' % pub_z if depth.locked else 'free'}")
            if closing and not server.is_alive():
                break
    except KeyboardInterrupt:
        print("Interrupted (Ctrl+C).")
    finally:
        server.stop()
        tracker.close()


if __name__ == "__main__":
    main()
