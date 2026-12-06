"""
Fake camera to test the Estun pick&place program v4..v7 (6 slots, TWO recipes).

Same as fake_cam.py, only the answers change: the robot now uses two recipes and
the camera answer depends on the one loaded.

Robot program flow (one single connection for the whole run):
  1. SocketCreate towards the camera (port 8192)
  2. WHILE CONTINUA == 1:
       "scheme CheckPresence1" -> answer "OK"            (recipe 1 loaded)
       "runonce"               -> PRESENCE string, 6 values
       the robot picks the first present slot and puts it on the camera station
       "scheme CheckPresence2" -> answer "OK"            (recipe 2 loaded)
       "runonce"               -> ANGLE string, 1 value
       the robot turns the cylinder by that angle and inserts it
       if no slot is present -> CONTINUA = 0
  3. SocketClose

Answers to "runonce" (every value followed by ";", like the real camera):
  recipe 1:  presence1;presence2;...;presence6;   1 = present, 0 = absent
             e.g. "0;0;1;0;0;1;" = cylinders in slots 3 and 6
  recipe 2:  angle;   groove angle in degrees of the cylinder in the camera station
             e.g. "13.75;"
The angle sent with recipe 2 is the one of the cylinder the robot has just
picked (the first present slot of the last recipe 1 photo).

Like the real camera, every answer to "runonce" is preceded by "OK"
(ReturnExecuteOK of SCMVS): e.g. "OK0;0;1;0;0;1;" and "OK13.75;".
The robot program (LeggiVisione) drops "OK" and the last ";".
The prefix is switched on/off with OK_PREFIX below or with the command "k".

Commands at the prompt, recipe 1 photo (manual mode):
  1..6        -> cylinder only in that slot (random angle)
  1,3,5       -> cylinders in several slots (the robot picks the first one)
  0           -> no cylinder (the robot leaves the WHILE)
  r           -> one random slot
  t           -> TRAY: fills random slots; at every photo it removes the cylinder
                 the robot has just picked (the first present one), until the
                 tray is empty -> the robot receives all 0 and leaves the loop
  t1,3,5      -> tray with cylinders in the given slots
  a           -> automatic: slots 1..6 in rotation (the cycle never ends)
  n           -> answer "NG" (non-numeric string)
  x           -> no answer (tests the 10 s timeout)
  k           -> toggle the "OK" prefix (then asks again)
  text with ; -> sent as it is (e.g. "1;0;0;0;0;0;")

Commands at the prompt, recipe 2 photo (manual mode only; tray and automatic
mode answer by themselves):
  Enter       -> angle of the picked cylinder
  a number    -> that angle (e.g. 45 or -30.5)
  n | x | k   -> same as above
"""

import random
import socket

PORT = 8192           # must match SocketCreate(...,8192,...) / I_Porta_Camera
N_SLOTS = 6           # slots checked by CercaCilindro
ANGLE_MIN = -180.0
ANGLE_MAX = 180.0
DECIMALS = 2          # decimal digits of the angle (separator ".")
TERMINATOR = ""       # if SocketReadStr reads nothing, try "\r" or "\r\n"
OK_PREFIX = True      # True = put "OK" before every answer to runonce (like the real camera)

mode = "manual"       # "manual" | "auto" | "tray"
recipe = 1            # recipe loaded by the last "scheme" command
auto_slot = 0         # last slot used in automatic mode
tray = {}             # slot -> angle of the cylinders still in the tray
picked_angle = 0.0    # angle of the cylinder the robot picked (sent with recipe 2)


def random_angle():
    """Random groove angle, rounded to DECIMALS digits."""
    return round(random.uniform(ANGLE_MIN, ANGLE_MAX), DECIMALS)


def string_from_dict(present):
    """present: dict slot -> angle. Returns 'p1;p2;...;p6;' (recipe 1 answer).

    It also remembers the angle of the first present slot, the one the robot
    will pick: it is sent later with the recipe 2 photo.
    """
    global picked_angle
    if present:
        picked_angle = present[min(present)]
    values = ["1" if i in present else "0" for i in range(1, N_SLOTS + 1)]
    return "".join(v + ";" for v in values)


def angle_string(angle):
    """Recipe 2 answer: 'angle;'"""
    return f"{angle:.{DECIMALS}f};"


def presence_string(present_slots):
    """Answer string with a random angle for each slot in present_slots."""
    return string_from_dict({s: random_angle() for s in present_slots})


def parse_slots(text):
    """'1,3,5' -> {1,3,5}; None if not valid."""
    try:
        slots = {int(s) for s in text.split(",") if s.strip()}
    except ValueError:
        return None
    if slots and all(1 <= s <= N_SLOTS for s in slots):
        return slots
    return None


def start_tray(argument):
    """Fill the tray (given slots, or random ones) and return the first 'photo'."""
    global mode, tray
    slots = parse_slots(argument) if argument else None
    if slots is None:
        n = random.randint(1, N_SLOTS)
        slots = set(random.sample(range(1, N_SLOTS + 1), n))
    tray = {s: random_angle() for s in sorted(slots)}
    mode = "tray"
    print("Tray loaded: " + ", ".join(f"slot {s} ({a} deg)" for s, a in tray.items()))
    return next_tray()


def next_tray():
    """Photo of the current tray; then removes the cylinder the robot will pick.

    The robot always picks the FIRST present slot, so we remove min(tray).
    """
    global mode
    answer = string_from_dict(tray)
    if tray:
        picked = min(tray)
        del tray[picked]
    else:
        print("Tray empty: the robot should leave the loop. Back to manual.")
        mode = "manual"
    return answer


def next_auto():
    """Automatic mode: one cylinder, slot 1,2,...,6,1,2,... at every photo."""
    global auto_slot
    auto_slot = auto_slot % N_SLOTS + 1
    return presence_string({auto_slot})


def build_answer(choice):
    """Recipe 1: translate the typed command into the string to send (None = do not answer)."""
    global mode
    if choice == "x":
        return None
    if choice == "n":
        return "NG"
    if choice == "0":
        return presence_string(set())
    if choice == "r":
        return presence_string({random.randint(1, N_SLOTS)})
    if choice.startswith("t"):
        return start_tray(choice[1:].strip())
    if choice == "a":
        mode = "auto"
        return next_auto()
    if ";" in choice:
        return choice
    slots = parse_slots(choice)
    if slots is not None:
        return presence_string(slots)
    return choice  # anything else is sent as it is


def build_angle_answer(choice):
    """Recipe 2: translate the typed command into the string to send (None = do not answer)."""
    if choice == "x":
        return None
    if choice == "n":
        return "NG"
    if choice == "":
        return angle_string(picked_angle)
    try:
        return angle_string(float(choice))
    except ValueError:
        return choice  # anything else is sent as it is


def ask(question):
    """Prompt; 'k' toggles the OK prefix and asks again."""
    global OK_PREFIX
    while True:
        prefix_state = "on" if OK_PREFIX else "off"
        choice = input(f"{question} | k (OK: {prefix_state})]: ").strip()
        if choice != "k":
            return choice
        OK_PREFIX = not OK_PREFIX
        print(f"OK prefix {'on' if OK_PREFIX else 'off'}")


def describe(text):
    """Readable print of the answer."""
    if text.startswith("OK"):
        text = text[2:]
    if not text:
        return ""
    parts = text.rstrip(";").split(";")
    if len(parts) == 1:
        return f"  (angle {parts[0]} deg)"
    if len(parts) != N_SLOTS:
        return ""
    present = [str(i + 1) for i in range(N_SLOTS) if parts[i] == "1"]
    if not present:
        return "  (no cylinder)"
    return f"  (slots {', '.join(present)} -> the robot picks slot {present[0]})"


def send(conn, text):
    """Send one answer to the robot and print it."""
    conn.sendall((text + TERMINATOR).encode())
    print(f"Answered: {text!r}{describe(text)}")


# --- Server: wait for the robot, then answer its commands ------------------------------
# On Windows a blocking accept()/recv() cannot be interrupted by Ctrl+C: the call
# waits inside the OS and Python sees Ctrl+C only when it returns. With a short
# timeout the call returns every 0.5 s, so Ctrl+C stops the script at once.
WAIT = 0.5


def handle(conn):
    """Answer the commands of one robot connection until it closes."""
    global recipe
    photos = 0
    while True:
        try:
            data = conn.recv(1024)
        except socket.timeout:
            continue                   # robot silent: keep waiting
        except ConnectionResetError:
            data = b""
        if not data:                   # empty read = the robot closed the socket
            print(f"<<< Robot disconnected (photos taken: {photos})")
            return
        cmd = data.decode(errors="ignore").strip()
        print(f"\nReceived: {cmd!r}")

        if cmd.startswith("scheme"):   # recipe change -> remember it and confirm
            recipe = 2 if cmd.endswith("2") else 1
            print(f"Recipe {recipe} loaded ({'angle' if recipe == 2 else 'presence'})")
            send(conn, "OK")
            continue

        if cmd.startswith("runonce"):  # "take a photo"
            photos += 1
            print(f"--- Photo {photos}, recipe {recipe}")
            if recipe == 2:            # angle of the cylinder in the camera station
                if mode == "manual":
                    choice = ask(f"Angle [Enter = {picked_angle} | number | n | x")
                    answer = build_angle_answer(choice)
                else:
                    answer = angle_string(picked_angle)
            elif mode == "auto":
                answer = next_auto()
            elif mode == "tray":
                answer = next_tray()
            else:
                choice = ask(f"Present slots [1-{N_SLOTS} | 1,3 | 0 | r | t | t1,3 | a | n | x")
                answer = build_answer(choice)
            if answer is None:
                print("No answer (the robot will time out after 10 s)")
                continue
            if OK_PREFIX:
                answer = "OK" + answer
            send(conn, answer)
            continue

        print("Unexpected command, no answer")


def main():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", PORT))
    srv.listen(1)
    srv.settimeout(WAIT)
    print(f"Fake camera listening on port {PORT} ({N_SLOTS} slots, 2 recipes)... Ctrl+C to stop")
    session = 0
    with srv:
        while True:
            try:
                conn, addr = srv.accept()  # waits until the robot runs SocketCreate
            except socket.timeout:
                continue                   # nobody yet: loop again (lets Ctrl+C through)
            conn.settimeout(WAIT)
            session += 1
            print(f"\n=== Session {session}: robot connected from {addr}")
            with conn:
                handle(conn)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped (Ctrl+C).")
