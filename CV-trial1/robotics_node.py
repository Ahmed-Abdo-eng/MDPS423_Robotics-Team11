"""
Team 25 — Upgraded Central Robotics Node (Drop-in replacement for Firmware/Robotics.node.py)
  - Keeps full compatibility with fwd.py, ik.py, safety.py, workspace.py
  - Upgrades VelocityProfile to Minimum-Jerk Quintic S-Curve (zero start/stop jerk)
  - Adds Mode switching (manual / sort / chess), plain-English vision status,
    live camera JPEG feed (/frame.jpg), jaw control, and optional USB Serial to ESP32.
"""
import argparse
import json
import math
import queue
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from fwd import fk, pose
from ik import ik, IKError
import workspace

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

HOST, PORT = "127.0.0.1", 5005            # CV script connects here
GUI_HOST, GUI_PORT = "127.0.0.1", 8765    # Browser GUI: http://127.0.0.1:8765/
GUI_HTML = Path(__file__).with_name("Arm_Dashboard.html")
STREAM_HZ = 50

POS_TOL = 1.0
YAW_TOL = 1.0
V_MAX = 100.0     # mm/s base tip speed
A_MAX = 200.0     # mm/s^2
YAW_MM_PER_DEG = 1.0

JOINTS = ("d1", "th2", "th3", "th4", "th6")
START = {"d1": 120.0, "th2": 0.0, "th3": 60.0, "th4": 20.0, "th6": 0.0}

GUI_MAP = {
    "RAIL":  ("d1",  0.1, 0.0),
    "BASE":  ("th2", 1.0, 0.0),
    "ARM1":  ("th3", 1.0, 0.0),
    "ARM2":  ("th4", 1.0, 0.0),
    "G_ROT": ("th6", 1.0, 90.0),
}


class QuinticSCurveProfile:
    """Minimum-jerk quintic S-curve tip-speed profile along the path."""

    def __init__(self, length, vmax=V_MAX, speed_scale=1.0):
        self.L = float(length)
        eff_v = max(10.0, float(vmax) * float(speed_scale))
        # Peak velocity of quintic s(tau) = 10t^3 - 15t^4 + 6t^5 is 1.875 * L / T
        self.T = max(0.25, (1.875 * self.L) / eff_v) if self.L > 1e-6 else 0.05

    def at(self, t):
        if t >= self.T or self.L < 1e-9:
            return self.L, 0.0
        tau = max(0.0, min(1.0, t / self.T))
        s_norm = (tau ** 3) * (10.0 - 15.0 * tau + 6.0 * (tau ** 2))
        v_norm = (30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4))
        return self.L * s_norm, (self.L / self.T) * v_norm


def plan_path(p0, psi0, p1, psi1):
    dpsi = (psi1 - psi0 + 180.0) % 360.0 - 180.0
    L = max(float(np.linalg.norm(p1 - p0)), YAW_MM_PER_DEG * abs(dpsi))

    def f(s):
        u = 0.0 if L < 1e-9 else min(max(s / L, 0.0), 1.0)
        return p0 + u * (p1 - p0), psi0 + u * dpsi

    return L, f


def fk_pose(j):
    p, psi = pose(fk(*(j[k] for k in JOINTS)))
    return np.asarray(p, float), float(psi)


class Motion:
    def __init__(self, serial_port=None, baud=115200):
        self.lock = threading.Lock()
        self.joints = dict(START)
        self.tip, self.psi = fk_pose(self.joints)
        self.jaw = 35.0
        self.job = None
        self.target = None
        self.status = "idle"
        self.halted = False
        self.speed = 0.0
        self.speed_scale = 1.0
        self.seq = 0

        # Smart Vision & Mode Telemetry
        self.mode = "manual"   # "manual", "sort", "chess"
        self.vision_state = "IDLE — Ready in Startup Posture"
        self.vision_sees = "Waiting for OpenCV vision feed..."
        self.latest_frame_jpg = b""

        self.ser = None
        if serial_port and HAS_SERIAL:
            try:
                self.ser = serial.Serial(serial_port, baud, timeout=0.05)
                print(f"[ESP32 SERIAL] Connected on {serial_port} @ {baud}")
            except Exception as e:
                print(f"[ESP32 SERIAL] Failed ({e}); using browser BLE stream instead.")

    def _send_serial_sync(self, snap):
        if not self.ser or not self.ser.is_open:
            return
        g = snap["gui"]
        # Convert kinematic ARM1/ARM2 to servo degrees matching Arm_Dashboard.html
        base_s = clampf(90.0 + g["BASE"], 0.0, 180.0)
        arm1_s = clampf(180.0 - g["ARM1"], 0.0, 180.0)
        arm2_s = clampf(90.0 - g["ARM2"], 0.0, 180.0)
        grot_s = clampf(g["G_ROT"], 0.0, 180.0)
        gjaw_s = clampf(g["G_JAW"] if g["G_JAW"] is not None else 35.0, 0.0, 180.0)
        line = f"SYNC:{g['RAIL']:.1f},{base_s:.1f},{arm1_s:.1f},{arm2_s:.1f},{grot_s:.1f},{gjaw_s:.1f},{self.speed_scale*100:.0f}\n"
        try:
            self.ser.write(line.encode("utf-8"))
        except Exception:
            pass

    def command(self, msg):
        # Optional metadata updates from vision_master.py
        if "vision_state" in msg or "vision_sees" in msg:
            with self.lock:
                if "vision_state" in msg:
                    self.vision_state = str(msg["vision_state"])
                if "vision_sees" in msg:
                    self.vision_sees = str(msg["vision_sees"])
                if "jaw" in msg and msg["jaw"] is not None:
                    self.jaw = float(msg["jaw"])
                if "x" not in msg:
                    return {"ok": True}

        try:
            x, y, z = float(msg["x"]), float(msg["y"]), float(msg["z"])
            psi = float(msg.get("psi", 0.0))
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "error": "need numeric x, y, z (psi optional)"}

        with self.lock:
            if self.halted:
                return {"ok": False, "error": "halted by E-stop"}
            if "jaw" in msg and msg["jaw"] is not None:
                self.jaw = float(msg["jaw"])
            j0, p0, psi0 = dict(self.joints), self.tip.copy(), self.psi

        try:
            sol = ik(x, y, z, psi, prefer=(j0["th3"], j0["th4"]))
        except IKError as e:
            return {"ok": False, "error": str(e)}

        p, psi_fk = pose(fk(sol["d1"], sol["th2"], sol["th3"], sol["th4"], sol["th6"]))
        err_p = float(np.linalg.norm(p - np.array([x, y, z])))
        err_psi = abs((psi - psi_fk + 180.0) % 360.0 - 180.0)
        if err_p > POS_TOL or err_psi > YAW_TOL:
            return {"ok": False, "error": f"FK check failed (pos err {err_p:.2f}, yaw err {err_psi:.2f})"}

        L, path = plan_path(p0, psi0, np.array([x, y, z]), psi)
        with self.lock:
            prof = QuinticSCurveProfile(L, vmax=V_MAX, speed_scale=self.speed_scale)
            self.job = {"path": path, "prof": prof, "sol": sol, "t0": time.monotonic()}
            self.target = {"x": x, "y": y, "z": z, "psi": psi}
            self.status = "moving"
            self.seq += 1
        return {"ok": True, **{k: float(v) for k, v in sol.items()}}

    def tick(self):
        with self.lock:
            job = self.job
            if job and not self.halted:
                t = time.monotonic() - job["t0"]
                s, v = job["prof"].at(t)
                done = t >= job["prof"].T
                try:
                    if done:
                        new = job["sol"]
                    else:
                        xyz, psi = job["path"](s)
                        new = ik(*xyz, psi, prefer=(self.joints["th3"], self.joints["th4"]))
                    self.joints = {k: float(new[k]) for k in JOINTS}
                    self.tip, self.psi = fk_pose(self.joints)
                    self.speed = 0.0 if done else v
                    if done:
                        self.job, self.status = None, "idle"
                except IKError as e:
                    self.job, self.speed = None, 0.0
                    self.status = f"aborted: {e}"
            snap = self.snapshot()
        return snap

    def estop(self):
        with self.lock:
            self.job, self.halted, self.speed, self.status = None, True, 0.0, "E-STOP"
            self.vision_state = "E-STOP — Motion Halted by Operator"
            if self.ser and self.ser.is_open:
                self.ser.write(b"STOP:0\n")

    def resume(self):
        with self.lock:
            if self.halted:
                self.halted, self.status = False, "idle"
                self.vision_state = "IDLE — Resumed and Ready"

    def snapshot(self):
        gui = {g: round(sc * self.joints[n] + off, 3) for g, (n, sc, off) in GUI_MAP.items()}
        gui["G_JAW"] = self.jaw
        return {
            "t": round(time.time(), 3),
            "status": self.status,
            "halted": self.halted,
            "seq": self.seq,
            "speed": round(self.speed, 2),
            "speed_scale": round(self.speed_scale, 2),
            "mode": self.mode,
            "vision_state": self.vision_state,
            "vision_sees": self.vision_sees,
            "joints": {k: round(v, 3) for k, v in self.joints.items()},
            "gui": gui,
            "tip": {
                "x": round(float(self.tip[0]), 2),
                "y": round(float(self.tip[1]), 2),
                "z": round(float(self.tip[2]), 2),
                "psi": round(self.psi, 2),
            },
            "target": self.target,
        }


def clampf(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class Hub:
    def __init__(self):
        self.lock, self.clients = threading.Lock(), set()

    def add(self):
        q = queue.Queue(maxsize=2)
        with self.lock:
            self.clients.add(q)
        return q

    def remove(self, q):
        with self.lock:
            self.clients.discard(q)

    def publish(self, data):
        with self.lock:
            qs = list(self.clients)
        for q in qs:
            try:
                q.put_nowait(data)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(data)
                except (queue.Empty, queue.Full):
                    pass


motion = Motion()
hub = Hub()
WS = {"ready": False}


def build_workspace():
    global WS
    t0 = time.time()
    WS = workspace.compute()
    print(f"workspace ready ({time.time() - t0:.1f} s)")


def stream_loop():
    dt, nxt = 1.0 / STREAM_HZ, time.monotonic()
    last_ser = 0.0
    while True:
        snap = motion.tick()
        hub.publish(json.dumps(snap))
        now = time.monotonic()
        if motion.ser and now - last_ser >= 0.05:
            last_ser = now
            motion._send_serial_sync(snap)
        nxt += dt
        time.sleep(max(0.0, nxt - time.monotonic()))


class GuiHandler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _head(self, code, ctype="application/json", extra=()):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        for k, v in extra:
            self.send_header(k, v)
        self.end_headers()

    def do_OPTIONS(self):
        self._head(204)

    def do_GET(self):
        if self.path.startswith("/events"):
            self._head(200, "text/event-stream", [("Cache-Control", "no-cache")])
            q = hub.add()
            try:
                while True:
                    try:
                        self.wfile.write(b"data: " + q.get(timeout=5).encode() + b"\n\n")
                    except queue.Empty:
                        self.wfile.write(b": keep-alive\n\n")
                    self.wfile.flush()
            except OSError:
                pass
            finally:
                hub.remove(q)
        elif self.path.startswith("/state"):
            with motion.lock:
                body = json.dumps(motion.snapshot()).encode()
            self._head(200, "application/json", [("Content-Length", str(len(body)))])
            self.wfile.write(body)
        elif self.path.startswith("/frame.jpg"):
            with motion.lock:
                jpg = motion.latest_frame_jpg
            if not jpg:
                self._head(204)
                return
            self._head(200, "image/jpeg", [("Content-Length", str(len(jpg))), ("Cache-Control", "no-store")])
            self.wfile.write(jpg)
        elif self.path.startswith("/workspace"):
            body = json.dumps(WS).encode()
            self._head(200, "application/json", [("Content-Length", str(len(body)))])
            self.wfile.write(body)
        elif self.path in ("/", "/index.html") and GUI_HTML.exists():
            body = GUI_HTML.read_bytes()
            self._head(200, "text/html; charset=utf-8", [("Content-Length", str(len(body)))])
            self.wfile.write(body)
        else:
            self._head(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0) or 0)
        raw = self.rfile.read(length) if length > 0 else b""
        if self.path == "/estop":
            motion.estop()
        elif self.path == "/resume":
            motion.resume()
        elif self.path == "/mode":
            data = json.loads(raw or b"{}")
            with motion.lock:
                motion.mode = str(data.get("mode", "manual"))
                motion.vision_state = f"MODE: {motion.mode.upper()} — Active"
        elif self.path == "/speed":
            data = json.loads(raw or b"{}")
            with motion.lock:
                motion.speed_scale = clampf(float(data.get("scale", 1.0)), 0.1, 2.0)
        elif self.path == "/frame":
            with motion.lock:
                motion.latest_frame_jpg = raw
        elif self.path == "/vision_status":
            data = json.loads(raw or b"{}")
            with motion.lock:
                if "vision_state" in data:
                    motion.vision_state = str(data["vision_state"])
                if "vision_sees" in data:
                    motion.vision_sees = str(data["vision_sees"])
        else:
            return self._head(404)
        self._head(200)
        self.wfile.write(b'{"ok":true}')


def handle_client(conn, addr):
    print("CV connected:", addr)
    buf = b""
    with conn:
        while True:
            data = conn.recv(4096)
            if not data:
                break
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    msg = json.loads(line)
                    reply = motion.command(msg)
                except json.JSONDecodeError:
                    reply = {"ok": False, "error": "bad JSON"}
                conn.sendall((json.dumps(reply) + "\n").encode())
    print("CV disconnected")


def main():
    global motion
    ap = argparse.ArgumentParser(description="Team 25 Robotics Node")
    ap.add_argument("--port", type=str, default=None, help="Optional ESP32 USB Serial port (e.g. COM5)")
    args = ap.parse_args()
    if args.port:
        motion = Motion(serial_port=args.port)

    threading.Thread(target=stream_loop, daemon=True).start()
    threading.Thread(target=build_workspace, daemon=True).start()
    gui = ThreadingHTTPServer((GUI_HOST, GUI_PORT), GuiHandler)
    gui.daemon_threads = True
    threading.Thread(target=gui.serve_forever, daemon=True).start()
    print(f"GUI stream on http://{GUI_HOST}:{GUI_PORT}/  (serves {GUI_HTML.name})")

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((HOST, PORT))
        srv.listen(1)
        print(f"Waiting for CV targets on {HOST}:{PORT} ...")
        try:
            while True:
                conn, addr = srv.accept()
                handle_client(conn, addr)
        except KeyboardInterrupt:
            print("\nstopped")


if __name__ == "__main__":
    main()