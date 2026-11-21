"""Stand-in for the CV script. Sends targets to Robotics_node.py and follows its stream.

  python test_cv.py                  demo: +/- small moves on x, y, z from the arm's current tip pose
  python test_cv.py X Y Z [YAW]      one target (mm, deg), world frame

Open the dashboard at http://127.0.0.1:8765/ first to watch the views move.
Leave "Stream to ESP" OFF for a dry run: nothing is sent to the hardware.
"""
import json
import socket
import sys
import threading
import time
import urllib.request

CV_ADDR = ("127.0.0.1", 5005)           # node's CV port
NODE = "http://127.0.0.1:8765"          # node's GUI stream
STEPS = (30.0, 10.0, 3.0)               # mm, demo move sizes to try, largest first
TIMEOUT = 60.0                          # s, give up waiting for one move

state = {}                              # latest message from the node


def follow_stream():
    with urllib.request.urlopen(NODE + "/events") as r:
        for raw in r:
            if raw.startswith(b"data:"):
                state.update(json.loads(raw[5:]))


def wait_for(cond, what, timeout=5.0):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > timeout:
            sys.exit(f"timed out waiting for {what}. Is Robotics_node.py running?")
        time.sleep(0.02)


def send(sock, f, x, y, z, psi):
    seq0, goal = state.get("seq"), {"x": x, "y": y, "z": z, "psi": psi}
    sock.sendall((json.dumps({"x": x, "y": y, "z": z, "psi": psi}) + "\n").encode())
    reply = json.loads(f.readline())
    if not reply["ok"]:
        print(f"  rejected: {reply['error']}")
        return False
    wait_for(lambda: state["seq"] > seq0 if seq0 is not None else state.get("target") == goal, "the node to start the move", 2.0)   # skip stale frames
    t0, last = time.time(), 0.0
    while True:                                   # follow the move until the node is idle
        if state["status"] != "moving":
            break
        if time.time() - t0 > TIMEOUT:
            print("  timed out")
            return False
        if time.time() - last > 0.2:
            t = state["tip"]
            print(f"  tip ({t['x']:7.1f} {t['y']:7.1f} {t['z']:7.1f}) yaw {t['psi']:6.1f}  v {state['speed']:5.1f} mm/s")
            last = time.time()
        time.sleep(0.02)
    t = state["tip"]
    print(f"  done: {state['status']}  tip ({t['x']:.1f} {t['y']:.1f} {t['z']:.1f}) yaw {t['psi']:.1f}")
    return state["status"] == "idle"


def main():
    threading.Thread(target=follow_stream, daemon=True).start()
    wait_for(lambda: "tip" in state, "the node's stream")
    tip = state["tip"]

    with socket.create_connection(CV_ADDR) as sock, sock.makefile("r") as f:
        if len(sys.argv) >= 4:                                    # single target
            x, y, z = (float(a) for a in sys.argv[1:4])
            send(sock, f, x, y, z, float(sys.argv[4]) if len(sys.argv) > 4 else tip["psi"])
            return

        x, y, z, psi = tip["x"], tip["y"], tip["z"], tip["psi"]
        print(f"[start] current pose {x:.1f} {y:.1f} {z:.1f} yaw {psi:.1f}: is it a valid target?")
        if not send(sock, f, x, y, z, psi):
            sys.exit("The node's start pose is not a valid IK target (see the reason above).\n"
                     "Set START in Robotics_node.py to a pose inside your joint limits.")
        for axis, name in enumerate("xyz"):                      # largest step that works, either direction, then back
            moved = False
            for step in STEPS:
                for sign in (+1, -1):
                    p = [x, y, z]
                    p[axis] += sign * step
                    print(f"[{name}{sign * step:+.0f}] target {p[0]:.1f} {p[1]:.1f} {p[2]:.1f} yaw {psi:.1f}")
                    if send(sock, f, p[0], p[1], p[2], psi):
                        time.sleep(0.5)
                        print("[back] to start")
                        send(sock, f, x, y, z, psi)
                        time.sleep(0.5)
                        moved = True
                        break
                if moved:
                    break
            if not moved:
                print(f"  no {name} move was possible from here")


if __name__ == "__main__":
    main()