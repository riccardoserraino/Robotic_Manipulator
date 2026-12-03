"""
Fake camera for pickandplace_v4 (two recipes, one socket on port 8192).

  "scheme CheckPresence1" -> recipe 1 loaded, answers "OK"
  "scheme CheckPresence2" -> recipe 2 loaded, answers "OK"
  "runonce" with recipe 1 -> presence of the 6 start slots, e.g. "OK1;0;1;0;0;1"
  "runonce" with recipe 2 -> groove angle of the cylinder in the camera station, e.g. "OK-73.42"

The robot always picks the FIRST present slot, so after every recipe 1 photo that
slot is removed from the simulated start station. When it is empty the robot gets
"OK0;0;0;0;0;0" and leaves the loop.

At every new connection you type which slots are full (e.g. 1,3,6) or just Enter
for random ones.
"""

import random
import socket

PORT = 8192          # must match I_Porta_Camera
N_SLOTS = 6
OK_PREFIX = True     # like the real camera (LeggiVisione removes it)


def ask_slots():
    """Slots filled at the start of a session (typed or random)."""
    text = input(f"Full slots [1-{N_SLOTS}, e.g. 1,3,6 | Enter = random]: ").strip()
    try:
        slots = {int(s) for s in text.split(",") if s.strip()}
        if slots and all(1 <= s <= N_SLOTS for s in slots):
            return slots
    except ValueError:
        pass
    return set(random.sample(range(1, N_SLOTS + 1), random.randint(1, N_SLOTS)))


def send(conn, text):
    if OK_PREFIX:
        text = "OK" + text
    conn.sendall(text.encode())
    print(f"Answered: {text!r}")


srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", PORT))
srv.listen(1)
print(f"Fake camera v4 listening on port {PORT}...")

while True:
    conn, addr = srv.accept()            # robot runs SocketCreate
    print(f"\n=== Robot connected from {addr}")
    station = ask_slots()                # cylinders in the start station
    recipe = 0
    print(f"Start station: slots {sorted(station)}")
    with conn:
        while True:
            try:
                data = conn.recv(1024)
            except ConnectionResetError:
                data = b""
            if not data:
                print("<<< Robot disconnected")
                break
            cmd = data.decode(errors="ignore").strip()
            print(f"\nReceived: {cmd!r}")

            if cmd.startswith("scheme"):
                recipe = 2 if cmd.endswith("2") else 1
                print(f"Recipe {recipe} loaded")
                conn.sendall(b"OK")      # recipe change: plain OK
                continue

            if cmd.startswith("runonce"):
                if recipe == 1:
                    send(conn, ";".join("1" if i in station else "0"
                                        for i in range(1, N_SLOTS + 1)))
                    if station:          # the robot will pick the first one
                        picked = min(station)
                        station.discard(picked)
                        print(f"Robot will pick slot {picked}")
                elif recipe == 2:
                    send(conn, f"{random.uniform(-180, 180):.2f}")
                else:
                    print("No recipe loaded, no answer")
                continue

            print("Unexpected command, no answer")
