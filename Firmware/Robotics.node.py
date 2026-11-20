import json
import socket

import numpy as np

from fwd import fk, pose          # forward kinematics
from ik import ik, IKError        # inverse kinematics

HOST, PORT = "127.0.0.1", 5005    # CV script connects here (use "0.0.0.0" for another PC)
POS_TOL = 1.0                     # mm, max allowed FK(IK) position error
YAW_TOL = 1.0                     # deg

# last commanded pitch pair; used to choose between two valid elbows
last = {"th3": 60.0, "th4": 20.0}


def send_to_robot(sol):
    """Placeholder: later send d1, th2, th3, th4, th6 to the ESP/STM32 (Bluetooth/UART)."""
    print("  -> robot:", {k: round(float(v), 2) for k, v in sol.items()})


def solve(msg):
    """msg: {"x":..., "y":..., "z":..., "psi":...} in the world frame (mm, deg)."""
    try:
        x, y, z = float(msg["x"]), float(msg["y"]), float(msg["z"])
        psi = float(msg.get("psi", 0.0))
    except (KeyError, TypeError, ValueError):
        return {"ok": False, "error": "need numeric x, y, z (psi optional)"}

    try:
        sol = ik(x, y, z, psi, prefer=(last["th3"], last["th4"]))
    except IKError as e:
        return {"ok": False, "error": str(e)}

    # sanity check: run the solution back through FK
    p, psi_fk = pose(fk(sol["d1"], sol["th2"], sol["th3"], sol["th4"], sol["th6"]))
    err_p = float(np.linalg.norm(p - np.array([x, y, z])))
    err_psi = abs((psi - psi_fk + 180.0) % 360.0 - 180.0)
    if err_p > POS_TOL or err_psi > YAW_TOL:
        return {"ok": False,
                "error": f"FK check failed (pos err {err_p:.2f}, yaw err {err_psi:.2f})"}

    last["th3"], last["th4"] = sol["th3"], sol["th4"]
    send_to_robot(sol)            # trajectory planning will go between solve and send later
    return {"ok": True, **{k: float(v) for k, v in sol.items()}}


def handle_client(conn, addr):
    print("CV connected:", addr)
    buf = b""
    with conn:
        while True:
            data = conn.recv(4096)
            if not data:
                break
            buf += data
            while b"\n" in buf:                       # one JSON message per line
                line, buf = buf.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    msg = json.loads(line)
                    print("target:", msg)
                    reply = solve(msg)
                except json.JSONDecodeError:
                    reply = {"ok": False, "error": "bad JSON"}
                if not reply["ok"]:
                    print("  rejected:", reply["error"])
                conn.sendall((json.dumps(reply) + "\n").encode())
    print("CV disconnected")


def main():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((HOST, PORT))
        srv.listen(1)
        print(f"Waiting for target positions on {HOST}:{PORT} ...")
        try:
            while True:
                conn, addr = srv.accept()
                handle_client(conn, addr)
        except KeyboardInterrupt:
            print("\nstopped")


if __name__ == "__main__":
    main()