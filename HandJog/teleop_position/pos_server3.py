"""
pos_server3.py - TCP server for the POSITION teleoperation v3 XYZ (Estun Teleop_CommPos3).

Copy of pos_server2.py (untouched) with z added to the answer and to the feedback.

Protocol v3 (PC = server, robot = client), one exchange per robot cycle:
    robot -> "REQ;cx;cy;cz;nmov;pid#"
             cx cy cz REAL position of the TCP in mm (GetCurCPos on the robot)
             nmov    number of MovL the robot has queued so far
             pid     id of the PC point used by the last MovL
             #       end of message
    PC    -> "x;y;z;v;g;id"
             x, y, z target of the TCP in mm (x y inside the safe rectangle, z from the hand size)
             v       hand speed in mm/s (used by the robot only in I_VMODE = 1)
             g       gripper: 0 open, 1 closed, 9 = QUIT
             id      number of this answer (1, 2, 3, ...), echoed back by the robot as pid
The robot splits the answer with TranStrToReal(answer, ";", G:Pos3_Array): 6 values.

From the robot messages the server computes, for the video window:
    robot position, robot speed, MovL per second and the LATENCY = time between the PC sending
    point id and the robot reporting that it used it in a MovL.

    server = PosServer3(target.read)      # target.read -> (x, y, z, v, closed, tracking, t)
    server.start()
    fb = server.feedback()       # RobotFeedback or None
    server.request_quit()
    server.stop()
"""

import math
import socket
import threading
import time
from collections import namedtuple
from datetime import datetime

# ==== SETTINGS ===========================================================================
PORT = 9503          # must match I_PC_PORT in Teleop_Pos3
STALE_S = 0.5        # target older than this -> v = 0 and same point (robot stays still)
G_QUIT = 9           # value of g that tells the robot to quit
LOG_FILE = "pos3_log.csv"      # e.g. "pos3_log.csv": one row per REQ with feedback and latency
FB_SMOOTH = 0.3      # smoothing of the displayed latency / speed (1 = none)

# Arm limits, checked on every target before it is sent (limit_target). In this mode the tool
# orientation never changes (always the one of pose_home, tool pointing DOWN), so the wrist
# centre is exactly WRIST_UP mm above the TCP and the check below is exact geometry.
J2_Z = 350.0         # height of the shoulder axis J2 above the base, mm
WRIST_UP = 170.3     # wrist centre above the TCP = flange 80.3 + tool 90 mm
REACH_MAX_MM = 520.0  # max wrist centre - J2 distance. Arm fully stretched = ~550 mm = J3 ELBOW
#                      SINGULARITY (upper arm and forearm aligned): 30 mm of margin
REACH_MIN_MM = 180.0  # min wrist centre - J2 distance (arm folded against itself)
# =========================================================================================

RobotFeedback = namedtuple(
    "RobotFeedback", "x y z nmov pid t latency_ms movl_per_s speed_mm_s")


def now_str():
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def limit_target(x, y, z):
    """Keep the arm away from the elbow singularity (stretched) and from folding.

    Wrist centre W = TCP + (0, 0, WRIST_UP). Its distance from the shoulder J2 = (0, 0, J2_Z) is
        d = sqrt(r^2 + dz^2),  r = horizontal distance from the J1 axis,  dz = W_z - J2_Z.
    d = upper arm + forearm (~550 mm) means the arm is straight: J3 is singular (a straight-line
    move there needs infinite joint speed and the controller alarms). We keep
        REACH_MIN_MM <= d <= REACH_MAX_MM.
    The HEIGHT the hand asks for is kept; only the horizontal distance r is reduced (or increased),
    along the line to the J1 axis, so the robot never goes higher or lower than the hand says.
    Returns (x, y, z, reason): reason "" = not changed, else the limit applied.
    """
    dz = z + WRIST_UP - J2_Z
    r = math.hypot(x, y)
    r_max = math.sqrt(max(REACH_MAX_MM ** 2 - dz * dz, 0.0))   # largest r allowed at this height
    r_min = math.sqrt(max(REACH_MIN_MM ** 2 - dz * dz, 0.0))   # smallest r allowed at this height
    if r > r_max:
        k = r_max / r
        return x * k, y * k, z, "ELBOW STRETCHED (J3)"
    if 1e-6 < r < r_min:
        k = r_min / r
        return x * k, y * k, z, "ARM FOLDED"
    return x, y, z, ""


def format_answer(x, y, z, v, g, ident):
    return f"{x:.1f};{y:.1f};{z:.1f};{v:.0f};{g:d};{ident:d}"


def parse_request(msg):
    """'REQ;330.1;-20.0;180.5;57;812' -> (330.1, -20.0, 180.5, 57, 812) or None."""
    i = msg.find("REQ")
    if i < 0:
        return None
    parts = msg[i:].split(";")[1:]
    if len(parts) < 5:
        return None
    try:
        return (float(parts[0]), float(parts[1]), float(parts[2]),
                int(float(parts[3])), int(float(parts[4])))
    except ValueError:
        return None


class PosServer3(threading.Thread):
    """Answers every robot request with 'x;y;z;v;g;id' and keeps the robot feedback."""

    def __init__(self, get_target, port=PORT):
        super().__init__(daemon=True)
        self.get_target = get_target
        self.port = port
        self.connected = False
        self.quit_sent = False
        self._quit = False
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._sent_time = {}          # answer id -> time it was sent
        self._next_id = 1
        self._fb = None
        self._last_pid = None
        self._latency = None
        self._prev = None             # (t, x, y, z, nmov) of the previous feedback
        self._rate, self._speed = 0.0, 0.0
        self._last_g = None
        self._log = open(LOG_FILE, "w") if LOG_FILE else None
        if self._log:
            self._log.write("time,answer_id,x,y,z,v,g,robot_x,robot_y,robot_z,nmov,pid,latency_ms\n")

    # ---- control from the main program ----
    def request_quit(self):
        self._quit = True

    def stop(self):
        self._stop_event.set()
        self.join(2.0)
        if self._log:
            self._log.close()

    def feedback(self):
        with self._lock:
            return self._fb

    # ---- thread ----
    def run(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", self.port))
        srv.listen(1)
        srv.settimeout(0.2)
        print(f"[{now_str()}] Waiting for the robot on port {self.port}")
        try:
            while not self._stop_event.is_set() and not self.quit_sent:
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                print(f"[{now_str()}] Robot connected from {addr[0]}")
                self.connected = True
                self._serve(conn)
                self.connected = False
                print(f"[{now_str()}] Robot disconnected")
        finally:
            srv.close()

    def _serve(self, conn):
        conn.settimeout(0.2)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        buffer = ""
        with conn:
            while not self._stop_event.is_set():
                try:
                    data = conn.recv(1024)
                except socket.timeout:
                    continue
                except OSError:
                    data = b""
                if not data:
                    return
                buffer += data.decode(errors="ignore")
                while "#" in buffer:                 # one complete request per '#'
                    msg, buffer = buffer.split("#", 1)
                    if "REQ" not in msg:
                        continue
                    t = time.monotonic()
                    self._use_feedback(parse_request(msg), t)
                    answer = self._answer(t)
                    try:
                        conn.sendall(answer.encode())
                    except OSError:
                        return
                buffer = buffer[-200:]               # never grow without limit

    def _answer(self, t):
        x, y, z, v, closed, _tracking, updated = self.get_target()
        x, y, z, _ = limit_target(x, y, z)            # last check before the robot (no-op if done)
        g = 1 if closed else 0
        if self._quit:
            self.quit_sent, g, v = True, G_QUIT, 0.0
        elif t - updated > STALE_S:
            v = 0.0
        ident = self._next_id
        self._next_id += 1
        self._sent_time[ident] = t
        self._sent_time.pop(ident - 2000, None)      # keep the last 2000 only
        answer = format_answer(x, y, z, v, g, ident)
        if g != self._last_g:
            print(f"[{now_str()}] answer #{ident} -> {answer}")
            self._last_g = g
        if self._log:
            fb = self._fb
            rx, ry, rz, nm, pid, lat = ((fb.x, fb.y, fb.z, fb.nmov, fb.pid, fb.latency_ms)
                                        if fb else ("",) * 6)
            self._log.write(f"{now_str()},{ident},{x:.1f},{y:.1f},{z:.1f},{v:.0f},{g},"
                            f"{rx},{ry},{rz},{nm},{pid},{lat}\n")
        return answer

    def _use_feedback(self, parsed, t):
        if parsed is None:
            return
        x, y, z, nmov, pid = parsed
        a = FB_SMOOTH
        # latency: first time the robot reports a new point id as used by a MovL
        if pid != self._last_pid and pid in self._sent_time:
            lat = (t - self._sent_time[pid]) * 1000.0
            self._latency = lat if self._latency is None else a * lat + (1 - a) * self._latency
        self._last_pid = pid
        if self._prev is not None:
            pt, px, py, pz, pn = self._prev
            dt = max(t - pt, 1e-3)
            self._rate = a * ((nmov - pn) / dt) + (1 - a) * self._rate
            self._speed = a * (math.dist((x, y, z), (px, py, pz)) / dt) + (1 - a) * self._speed
        self._prev = (t, x, y, z, nmov)
        with self._lock:
            self._fb = RobotFeedback(x, y, z, nmov, pid, t, self._latency, self._rate, self._speed)
