"""
robot_server.py - TCP server that answers the robot (Teleop_Comm.erp) with the current command.

    robot -> "REQ x y z;"   real TCP position (GetCurCPos), mm, base frame
    PC    -> one number     command code (table COMMANDS, same as Teleop_Gesti)

Every REQ is answered (also without ";" or without numbers, so the robot never waits).
Before a Cartesian command the region is checked (safety_region.check_move): if the robot
would leave it, the answer is "stop" and the reason is kept in .blocked for the video.
The command is "stop" also if the caller did not update it for STALE_S seconds.

    server = RobotServer(get_command)   # get_command() -> (word, time_of_last_update)
    server.start(); ...; server.request_quit(); server.stop()
"""

import re
import socket
import threading
import time
from datetime import datetime

from safety_region import check_move

# ==== SETTINGS ===========================================================================
PORT = 9500          # = I_PC_PORT in Teleop_Settings (9000 is used by the Estun Editor)
STALE_S = 0.5        # command older than this -> answer stop (camera frozen, program stuck)
LOG_FILE = None      # e.g. "teleop_log.csv": one row per REQ. None = no file
SHOW_RAW = 5         # print the first robot messages exactly as received (debug)
# =========================================================================================

# Command word -> number sent to the robot (same table as the comment in Teleop_Gesti.erp)
COMMANDS = {
    "left": 1, "right": 2, "forward": 3, "backward": 4, "up": 5, "down": 6,
    "stop": 7, "quit": 8, "open": 9, "close": 10,
    "j5_up": 11, "j5_down": 12, "j6_cw": 13, "j6_ccw": 14,
}


def now_str():
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


class RobotServer(threading.Thread):
    """Background thread: answers every REQ of the robot with the current command code."""

    def __init__(self, get_command, port=PORT):
        super().__init__(daemon=True)
        self.get_command = get_command
        self.port = port
        self.connected = False      # robot connected (shown in the video)
        self.position = None        # last real TCP position (x, y, z), None = not received yet
        self.blocked = ""           # why the last Cartesian command was refused, "" = not refused
        self.quit_sent = False
        self._quit = False
        self._stop_event = threading.Event()
        self.n_req = 0
        self._last_word = None
        self.n_raw = 0              # raw messages printed so far (SHOW_RAW)
        self._warned_no_pos = False
        self._log = open(LOG_FILE, "w") if LOG_FILE else None
        if self._log:
            self._log.write("time,n_req,word\n")

    # ---- control from the main program ----
    def request_quit(self):
        self._quit = True

    def stop(self):
        self._stop_event.set()
        self.join(2.0)
        if self._log:
            self._log.close()

    # ---- thread ----
    def run(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # restart without "address in use"
        srv.bind(("0.0.0.0", self.port))                            # listen on every network card
        srv.listen(1)
        srv.settimeout(0.2)              # short timeouts so the thread notices stop() quickly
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
        """Answer the requests of one connection until the robot closes it."""
        conn.settimeout(0.2)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)   # send short answers at once
        buffer = ""
        with conn:
            while not self._stop_event.is_set():
                try:
                    data = conn.recv(1024)
                except socket.timeout:
                    continue
                except OSError:
                    data = b""
                if not data:                       # empty read = robot closed the socket
                    return
                text = data.decode(errors="ignore")
                if self.n_raw < SHOW_RAW:          # show what the robot really sends (first few)
                    self.n_raw += 1
                    print(f"[{now_str()}] robot sent: {text!r}")
                # The robot sends one request and waits, so a request arrives in one piece.
                # Answer every "REQ" found; read the numbers after it if there are any.
                buffer += text
                if "REQ" not in buffer:
                    buffer = buffer[-200:]         # a piece without REQ (e.g. "RE"): keep it
                    continue
                pieces = buffer.split("REQ")[1:]   # text after each REQ
                buffer = ""
                for piece in pieces:
                    self._read_position(piece)
                    word = self._choose_word()
                    try:
                        conn.sendall(str(COMMANDS[word]).encode())
                    except OSError:
                        return
                    self._report(word)

    def _read_position(self, piece):
        """' 274.3 14.4 230.7;' -> self.position = (274.3, 14.4, 230.7). < 3 numbers: unchanged."""
        numbers = re.findall(r"-?\d+(?:\.\d+)?", piece)
        if len(numbers) >= 3:
            self.position = tuple(float(n) for n in numbers[:3])
        elif self.n_raw <= SHOW_RAW and not self._warned_no_pos:
            self._warned_no_pos = True
            print(f"[{now_str()}] request without position: {piece!r} (check S_Tx in Teleop_Comm)")

    def _choose_word(self):
        """The command to send now: quit, stale -> stop, region refused -> stop, else the word."""
        if self._quit:
            self.quit_sent = True
            return "quit"
        word, updated = self.get_command()
        if time.monotonic() - updated > STALE_S:
            return "stop"                          # nobody is updating the command: stop
        if word not in COMMANDS:
            return "stop"
        ok, reason = check_move(word, self.position)   # safety region
        self.blocked = "" if ok else reason
        return word if ok else "stop"              # refused: the robot sends no step

    def _report(self, word):
        """Print only when the answer changes (keeps the console readable)."""
        self.n_req += 1
        if word != self._last_word:
            print(f"[{now_str()}] REQ #{self.n_req} -> {word} ({COMMANDS[word]})")
            self._last_word = word
        if self._log:
            self._log.write(f"{now_str()},{self.n_req},{word}\n")
