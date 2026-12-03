"""
fake_robot_pos3.py - Pretends to be the Estun robot of the POSITION mode v3 XYZ
(Teleop_CommPos3 + Teleop_Pos3). Test the Python side without Estun.

    terminal 1:  python teleop_position3.py
    terminal 2:  python fake_robot_pos3.py

Same rules as Teleop_Pos3 (= Teleop_Pos2 of HandJogPos2 with z):
    - every cycle the robot heads for the LATEST point (no need for a new answer)
    - box clamp in x y z, dead band R_DEAD in 3D
    - step length L (3D) limited to R_LMAX = R_VMAX * R_TSEG (longer steps cut along the line)
    - speed = L / R_TSEG between R_VMIN and R_VMAX (I_VMODE 0) or hand v * R_VGAIN (I_VMODE 1)
    - first move at R_VSTART
    - a new MovL is queued when the current one has done WF_PERCENT % (WaitFinish)
    - communication cycle ~ COMM_PERIOD (the virtual controller measured ~200 ms)
It sends back "REQ;cx;cy;cz;nmov;pid#" like Teleop_CommPos3.
"""

import math
import socket
import time

# ==== SETTINGS (same names and values as Teleop_Pos3) ====================================
HOST, PORT = "127.0.0.1", 9503
R_TSEG = 0.2
R_VMIN, R_VMAX, R_VGAIN, R_VSTART = 20.0, 250.0, 1.0, 50.0
I_VMODE = 0
R_DEAD = 2.0
WF_PERCENT = 5
BOX_X, BOX_Y, BOX_Z = (200.0, 500.0), (-180.0, 180.0), (140.0, 410.0)   # = R_BX_... in Teleop_Pos3
START = (274.3, 14.4, 230.7)   # pose_home x, y, z
COMM_PERIOD = 0.2              # one REQ every 200 ms, as measured on the virtual controller
SIM_DT = 0.002
# =========================================================================================


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


class Robot:
    """Queue of linear 3D segments executed one after the other (no blending, enough here)."""

    def __init__(self):
        self.p = START
        self.queue = []                 # [p0, p1, speed, done_length]
        self.target = START
        self.first = True
        self.nmov = 0
        self.pid_used = 0

    def progress(self):
        if not self.queue:
            return 100.0
        p0, p1, _v, done = self.queue[0]
        L = math.dist(p0, p1)
        return 100.0 if L < 1e-9 else 100.0 * done / L

    def step(self, dt):
        while self.queue and dt > 0:
            seg = self.queue[0]
            p0, p1, v, done = seg
            L = math.dist(p0, p1)
            d = min(v * dt, L - done)
            seg[3] = done + d
            k = seg[3] / max(L, 1e-9)
            self.p = tuple(a + (b - a) * k for a, b in zip(p0, p1))
            dt -= d / max(v, 1e-9)
            if seg[3] >= L - 1e-9:
                self.queue.pop(0)

    def program_cycle(self, x, y, z, v, pid):
        """One loop of Teleop_Pos3. Returns True if a MovL was queued."""
        p = (clamp(x, *BOX_X), clamp(y, *BOX_Y), clamp(z, *BOX_Z))
        d = tuple(a - b for a, b in zip(p, self.target))
        L = math.sqrt(sum(c * c for c in d))
        if L < R_DEAD:
            return False
        if self.first:
            speed = R_VSTART
            self.first = False
        else:
            lmax = R_VMAX * R_TSEG
            if L > lmax:
                k = lmax / L
                p, L = tuple(t + c * k for t, c in zip(self.target, d)), lmax
            speed = L / R_TSEG if I_VMODE == 0 else v * R_VGAIN
            speed = clamp(speed, R_VMIN, R_VMAX)
        self.queue.append([self.target, p, speed, 0.0])
        self.target = p
        self.nmov += 1
        self.pid_used = pid
        return True


def main():
    sock = socket.create_connection((HOST, PORT), timeout=1.0)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print(f"Connected to {HOST}:{PORT}")
    rob = Robot()
    last = None                      # latest answer (x, y, z, v, g, id)
    waiting_wf = False               # program blocked in WaitFinish
    t_sim = time.monotonic()
    t_comm, t_print = 0.0, 0.0
    grip = 0
    try:
        while True:
            now = time.monotonic()
            while t_sim < now:                       # move the simulated robot
                rob.step(SIM_DT)
                t_sim += SIM_DT
            if now - t_comm >= COMM_PERIOD:          # Teleop_CommPos3
                t_comm = now
                x, y, z = rob.p
                msg = f"REQ;{x:.1f};{y:.1f};{z:.1f};{rob.nmov:d};{rob.pid_used:d}#"
                sock.sendall(msg.encode())
                ans = sock.recv(256).decode(errors="ignore").split(";")
                if len(ans) == 6:
                    last = tuple(float(s) for s in ans)
                    if last[4] > 8.0:
                        print("QUIT received: going home, closing socket")
                        break
                    want = 1 if last[4] > 0.5 else 0
                    if want != grip:
                        grip = want
                        print(f"GRIPPER {'CLOSE' if grip else 'OPEN'} (OnParameter, no stop)")
                else:
                    print(f"INVALID ANSWER ({len(ans)} values): {ans}")
            # Teleop_Pos3: blocked until the last queued MovL has done WF_PERCENT %
            if waiting_wf:
                current_is_last = len(rob.queue) <= 1
                if not rob.queue or (current_is_last and rob.progress() >= WF_PERCENT):
                    waiting_wf = False
            if not waiting_wf and last is not None:
                if rob.program_cycle(last[0], last[1], last[2], last[3], int(last[5])):
                    waiting_wf = True
            if now - t_print > 0.25:
                t_print = now
                tgt = last[:3] if last else START
                lag = math.dist(tgt, rob.p)
                print(f"point x{tgt[0]:6.1f} y{tgt[1]:6.1f} z{tgt[2]:6.1f} | "
                      f"TCP x{rob.p[0]:6.1f} y{rob.p[1]:6.1f} z{rob.p[2]:6.1f} | "
                      f"lag {lag:5.1f} mm | MovL {rob.nmov}")
            time.sleep(0.001)
    except (ConnectionError, OSError) as e:
        print(f"Connection lost: {e}")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
