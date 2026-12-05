import json
import math
import queue
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from fwd import fk, pose          # forward kinematics
from ik import ik, IKError        # inverse kinematics
import workspace                  # tip workspace for the dashboard
from Path_plan import plan_pick_place, PlanError   # pick-and-place planner

HOST, PORT = "127.0.0.1", 5005            # CV script connects here (use "0.0.0.0" for another PC)
GUI_HOST, GUI_PORT = "127.0.0.1", 8765    # browser GUI: open http://127.0.0.1:8765/
GUI_HTML = Path(__file__).with_name("Arm_Dashboard.html")
STREAM_HZ = 50                            # orientation updates pushed to the GUI

POS_TOL = 1.0                     # mm, max allowed FK(IK) position error
YAW_TOL = 1.0                     # deg
V_MAX = 100.0                     # mm/s    tip speed limit
A_MAX = 200.0                     # mm/s^2  tip acceleration limit
YAW_MM_PER_DEG = 1.0              # yaw-only moves: 1 deg counts as this much path length

JOINTS = ("d1", "th2", "th3", "th4", "th6")

# Pose the arm is assumed to start in (node joint frame; this is Case 1 from ik.py's self-test, with th6 = 0).
# It must be a valid IK target, so keep it away from the th3/th4 limit corners.
# SET THIS to the arm's real resting pose: switching "Stream to ESP" on commands the arm to exactly this pose.
START = {"d1": 120.0, "th2": 0.0, "th3": 60.0, "th4": 20.0, "th6": 0.0}

# node joint -> GUI joint:  gui_value = scale * node_value + offset
# GUI units: RAIL in cm; BASE (th2: 0 = +Y, 90 = +X); G_ROT in servo degrees: th6 = 0 is assumed to be servo centre (90).
GUI_MAP = {
    "RAIL":  ("d1",  0.1, 0.0),
    "BASE":  ("th2", 1.0, 0.0),
    "G_ROT": ("th6", 1.0, 90.0),
}

# ARM1 / ARM2 are servo degrees (what the ESP receives):
#   shoulder servo = SH_OFF - th3     90 = upper arm vertical, increasing = clockwise (side view, +R to the right)
#   elbow servo    = EL_OFF - th4     90 = forearm horizontal (th4 = 0), increasing = forearm turns anticlockwise (up);
#                                     th4 > 0 (forearm pointing down) therefore gives servo values below 90
# Set ELBOW_RELATIVE = True if the elbow servo is mounted on the elbow joint and is measured from the upper arm instead of
# from horizontal: then servo = EL_OFF - (th3 + th4) and EL_OFF must be re-measured (180 = straight, 0 = folded back).
SH_OFF = 180.0
EL_OFF = 90.0
ELBOW_RELATIVE = False


def elbow_servo(j):
    return EL_OFF - (j["th3"] + j["th4"] if ELBOW_RELATIVE else j["th4"])


def to_gui(j):
    g = {k: round(sc * j[n] + off, 3) for k, (n, sc, off) in GUI_MAP.items()}
    g["ARM1"] = round(SH_OFF - j["th3"], 3)
    g["ARM2"] = round(elbow_servo(j), 3)
    return g


# DH table (see report): rows are (theta, d, a, alpha); L2..L6 are the link lengths in mm.
# Used only to give the dashboard the joint positions to draw; the tip itself still comes from fwd.fk.
L2, L3, L4, L5, L6 = 142.0, 148.0, 160.0, 35.45, 148.23


def _dh(th, d, a, al):
    ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def link_points(j):
    """Side-view points [(r, z) ...] for shoulder, elbow, wrist bolt, gripper axis, tip.
    r is the distance along the base heading from the rail carriage, z the height (mm)."""
    d1, t2, t3, t4, t6 = j["d1"], *(math.radians(j[k]) for k in ("th2", "th3", "th4", "th6"))
    rows = [(math.pi / 2, 0.0, 0.0, math.pi / 2), (0.0, d1, 0.0, -math.pi / 2), (-t2, L2, 0.0, math.pi / 2),
            (t3, 0.0, L3, 0.0), (-t4 - t3, 0.0, L4, 0.0), (t4, 0.0, L5, math.pi / 2), (t6, L6, 0.0, 0.0)]
    T, pts = np.eye(4), []
    for row in rows:
        T = T @ _dh(*row)
        pts.append(T[:3, 3].copy())
    out = []
    for p in pts[2:]:                      # frame 2 = shoulder ... frame 6 = tip
        r = (p[0] - d1) * math.sin(t2) + p[1] * math.cos(t2)
        out.append([round(float(r), 2), round(float(p[2]), 2)])
    return out


class VelocityProfile:
    """Trapezoidal tip-speed profile along the path (triangular if the move is short)."""

    def __init__(self, length, vmax=V_MAX, amax=A_MAX):
        self.L, self.a = length, amax
        self.v = min(vmax, math.sqrt(amax * length))
        self.ta = self.v / amax
        self.tc = max(0.0, (length - self.v * self.ta) / self.v) if self.v > 0 else 0.0
        self.T = 2 * self.ta + self.tc

    def at(self, t):
        """-> (distance travelled along the path, tip speed)"""
        if t >= self.T:
            return self.L, 0.0
        if t < self.ta:
            return 0.5 * self.a * t * t, self.a * t
        if t < self.ta + self.tc:
            return 0.5 * self.v * self.ta + self.v * (t - self.ta), self.v
        td = self.T - t
        return self.L - 0.5 * self.a * td * td, self.a * td


def plan_path(p0, psi0, p1, psi1):
    """PLACEHOLDER trajectory planner (straight line, yaw the short way round).
    Swap in the real planner here. Returns (length_mm, f), f(s) -> (xyz, yaw)."""
    dpsi = (psi1 - psi0 + 180.0) % 360.0 - 180.0
    L = max(float(np.linalg.norm(p1 - p0)), YAW_MM_PER_DEG * abs(dpsi))

    def f(s):
        u = 0.0 if L < 1e-9 else min(max(s / L, 0.0), 1.0)
        return p0 + u * (p1 - p0), psi0 + u * dpsi

    return L, f


def fk_pose(j):
    p, psi = pose(fk(*(j[k] for k in JOINTS)))
    return np.asarray(p, float), float(psi)


def check_dh():
    """The drawn geometry must end at the same tip as fwd.fk, otherwise the DH constants above are wrong."""
    for j in (START, {"d1": 300.0, "th2": 30.0, "th3": 100.0, "th4": 60.0, "th6": 0.0}):
        p, _ = fk_pose(j)
        r, z = link_points(j)[-1]
        b = math.radians(j["th2"])
        q = np.array([j["d1"] + r * math.sin(b), r * math.cos(b), z])
        if np.linalg.norm(p - q) > 0.5:
            print(f"WARNING: DH constants in Robotics_node.py disagree with fwd.fk by {np.linalg.norm(p - q):.1f} mm "
                  f"(drawing {np.round(q, 1)} vs fk {np.round(p, 1)}) - fix L2..L6")
            return
    print("DH link geometry matches fwd.fk")


class Motion:
    """Holds the commanded joint state and walks it along the active path."""

    def __init__(self):
        self.lock = threading.Lock()
        self.joints = dict(START)
        self.tip, self.psi = fk_pose(self.joints)
        self.jaw = None            # None = GUI does not touch the gripper jaw
        self.job = None
        self.target = None
        self.status = "idle"
        self.halted = False
        self.speed = 0.0
        self.seq = 0               # +1 per accepted target (lets clients tell a new move from a stale frame)
        self.last_tick = None      # (monotonic time, tip) of the previous tick, for the speed estimate
        # ---- vision integration (vision_master.py) ----
        self.mode = "manual"       # "manual" | "sort"; vision_master only auto-sorts while this is "sort"
        self.vision_state = "IDLE - Align 6 planes in Manual, then click Pick & Sort"
        self.vision_sees = "Waiting for vision_master.py..."
        self.planes = {}           # sorting planes reported by vision_master (drawn in the dashboard top view)
        self.latest_frame_jpg = b""

    def command(self, msg):
        """msg: {"x":..., "y":..., "z":..., "psi":...} world frame (mm, deg). Validates, then queues the move."""
        try:
            x, y, z = float(msg["x"]), float(msg["y"]), float(msg["z"])
            psi = float(msg.get("psi", 0.0))
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "error": "need numeric x, y, z (psi optional)"}

        with self.lock:
            if self.halted:
                return {"ok": False, "error": "halted by E-stop (switch Stream on in the GUI to resume)"}
            j0, p0, psi0 = dict(self.joints), self.tip.copy(), self.psi

        try:
            sol = ik(x, y, z, psi, prefer=(j0["th3"], j0["th4"]))
        except IKError as e:
            return {"ok": False, "error": str(e)}

        # sanity check: run the solution back through FK
        p, psi_fk = pose(fk(sol["d1"], sol["th2"], sol["th3"], sol["th4"], sol["th6"]))
        err_p = float(np.linalg.norm(p - np.array([x, y, z])))
        err_psi = abs((psi - psi_fk + 180.0) % 360.0 - 180.0)
        if err_p > POS_TOL or err_psi > YAW_TOL:
            return {"ok": False,
                    "error": f"FK check failed (pos err {err_p:.2f}, yaw err {err_psi:.2f})"}

        L, path = plan_path(p0, psi0, np.array([x, y, z]), psi)    # <- trajectory planner
        prof = VelocityProfile(L)                                  # <- tip velocity profile
        with self.lock:
            self.job = {"path": path, "prof": prof, "sol": sol, "t0": time.monotonic()}
            self.target = {"x": x, "y": y, "z": z, "psi": psi}
            self.status = "moving"
            self.seq += 1
        return {"ok": True, **{k: float(v) for k, v in sol.items()}}

    def set_joint(self, msg):
        """msg: {"key": "RAIL"|"BASE"|"ARM1"|"ARM2"|"G_ROT"|"G_JAW", "value": GUI units}. Manual override of one joint."""
        try:
            key, val = str(msg["key"]), float(msg["value"])
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "error": "need key and numeric value"}
        with self.lock:
            if self.halted:
                return {"ok": False, "error": "halted by E-stop (switch Stream on in the GUI to resume)"}
            if self.job is not None:
                return {"ok": False, "error": "busy: a move is already running"}
            if key == "G_JAW":
                self.jaw = val
            elif key == "ARM1":
                e = elbow_servo(self.joints)                                # elbow servo stays where it is
                self.joints["th3"] = SH_OFF - val
                self.joints["th4"] = EL_OFF - e - (self.joints["th3"] if ELBOW_RELATIVE else 0.0)
                self.tip, self.psi = fk_pose(self.joints)
            elif key == "ARM2":
                self.joints["th4"] = EL_OFF - val - (self.joints["th3"] if ELBOW_RELATIVE else 0.0)
                self.tip, self.psi = fk_pose(self.joints)
            elif key in GUI_MAP:
                node, sc, off = GUI_MAP[key]
                self.joints[node] = (val - off) / sc
                self.tip, self.psi = fk_pose(self.joints)
            else:
                return {"ok": False, "error": f"unknown joint {key}"}
            self.status, self.speed, self.last_tick = "manual", 0.0, None
        return {"ok": True}

    def command_pick_place(self, msg):
        """msg: {"pick": {x, y, z}, "place": {x, y[, z]}} world frame, mm. Plans from the current state."""
        try:
            pick, place = msg["pick"], msg["place"]
            for k in ("x", "y", "z"):
                float(pick[k])
            for k in ("x", "y"):
                float(place[k])
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "error": "need pick {x, y, z} and place {x, y[, z]}"}

        with self.lock:
            if self.halted:
                return {"ok": False, "error": "halted by E-stop (switch Stream on in the GUI to resume)"}
            if self.job is not None:
                return {"ok": False, "error": "busy: a move is already running"}
            start = dict(self.joints, jaw=self.jaw)
        try:
            plan = plan_pick_place(start, pick, place)
        except PlanError as e:
            return {"ok": False, "error": str(e)}

        with self.lock:
            self.job = {"plan": plan, "t0": time.monotonic()}
            self.status = "pick & place"
            self.seq += 1
            if "vision_state" in msg:
                self.vision_state = str(msg["vision_state"])
            if "vision_sees" in msg:
                self.vision_sees = str(msg["vision_sees"])
        return {"ok": True, "duration": round(plan.T, 2), "segments": [[n, round(t, 2)] for n, t in plan.summary()]}

    def _tick_plan(self, job, now):
        plan, t = job["plan"], now - job["t0"]
        state, seg = plan.at(min(max(t, 0.0), plan.T))
        self.joints = {k: float(state[k]) for k in JOINTS}
        if state["jaw"] is not None:
            self.jaw = float(state["jaw"])
        self.tip, self.psi = fk_pose(self.joints)
        self.status = seg.name
        self.target = {**(plan.pick if seg.goal == "pick" else plan.place), "psi": 0.0}
        if self.last_tick is None or now <= self.last_tick[0]:
            self.speed = 0.0
        else:
            self.speed = float(np.linalg.norm(self.tip - self.last_tick[1]) / (now - self.last_tick[0]))
        self.last_tick = (now, self.tip.copy())
        if t >= plan.T:
            self.job, self.status, self.speed = None, "idle", 0.0
            self.vision_state = "IDLE - Ready for next item"
        else:
            self.vision_state = f"EXECUTING - {seg.name}"

    def tick(self, now=None):
        with self.lock:
            job = self.job
            now = time.monotonic() if now is None else now
            if job and "plan" in job and not self.halted:
                self._tick_plan(job, now)
            elif job and not self.halted:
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
            return self.snapshot()

    def estop(self):
        with self.lock:
            self.job, self.halted, self.speed, self.status = None, True, 0.0, "E-STOP"
            self.vision_state = "E-STOP - Motion Halted"

    def resume(self):
        with self.lock:
            if self.halted:
                self.halted, self.status = False, "idle"
                self.vision_state = "IDLE - Resumed"

    def snapshot(self):
        gui = to_gui(self.joints)
        gui["G_JAW"] = self.jaw
        return {
            "t": round(time.time(), 3),
            "status": self.status,
            "halted": self.halted,
            "moving": self.job is not None and not self.halted,   # true for the whole of a move or pick & place
            "seq": self.seq,
            "mode": self.mode,
            "vision_state": self.vision_state,
            "vision_sees": self.vision_sees,
            "planes": self.planes,
            "speed": round(self.speed, 2),
            "joints": {k: round(v, 3) for k, v in self.joints.items()},
            "gui": gui,
            "tip": {"x": round(float(self.tip[0]), 2), "y": round(float(self.tip[1]), 2),
                    "z": round(float(self.tip[2]), 2), "psi": round(self.psi, 2)},
            "target": self.target,
            "pts": link_points(self.joints),
            "R": link_points(self.joints)[-1][0],
        }


class Hub:
    """Fan-out of the latest state to every connected GUI (slow clients just skip frames)."""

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


motion, hub = Motion(), Hub()
WS = {"ready": False}             # filled in by a background thread at startup, served at /workspace


def build_workspace():
    global WS
    t0 = time.time()
    WS = workspace.compute()
    print(f"workspace ready ({time.time() - t0:.1f} s)")


def stream_loop():
    dt, nxt = 1.0 / STREAM_HZ, time.monotonic()
    while True:
        hub.publish(json.dumps(motion.tick()))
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
        if self.path.startswith("/events"):                      # Server-Sent Events stream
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
        elif self.path.startswith("/state"):                     # one-shot snapshot (vision_master polls this)
            with motion.lock:
                body = json.dumps(motion.snapshot()).encode()
            self._head(200, "application/json", [("Content-Length", str(len(body)))])
            self.wfile.write(body)
        elif self.path.startswith("/frame.jpg"):                 # latest annotated camera frame for the dashboard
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
        n = int(self.headers.get("Content-Length", 0) or 0)
        raw = self.rfile.read(n) if n > 0 else b""
        if self.path == "/estop":
            motion.estop()
            print("E-STOP from GUI: motion halted")
        elif self.path == "/resume":
            motion.resume()
        elif self.path == "/mode":
            try:
                data = json.loads(raw or b"{}")
            except json.JSONDecodeError:
                data = {}
            with motion.lock:
                motion.mode = str(data.get("mode", "manual"))
                motion.vision_state = f"MODE: {motion.mode.upper()} - Active"
        elif self.path == "/frame":
            with motion.lock:
                motion.latest_frame_jpg = raw
        elif self.path == "/vision_status":
            try:
                data = json.loads(raw or b"{}")
            except json.JSONDecodeError:
                data = {}
            with motion.lock:
                if "vision_state" in data and motion.job is None:    # don't overwrite "EXECUTING ..." mid-move
                    motion.vision_state = str(data["vision_state"])
                if "vision_sees" in data:
                    motion.vision_sees = str(data["vision_sees"])
                if "planes" in data and isinstance(data["planes"], dict):
                    motion.planes = data["planes"]
        elif self.path == "/joint":
            try:
                reply = motion.set_joint(json.loads(raw or b"{}"))
            except (ValueError, json.JSONDecodeError):
                reply = {"ok": False, "error": "bad JSON"}
            body = json.dumps(reply).encode()
            self._head(200, "application/json", [("Content-Length", str(len(body)))])
            self.wfile.write(body)
            return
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
            while b"\n" in buf:                       # one JSON message per line
                line, buf = buf.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    msg = json.loads(line)
                    print("target:", msg)
                    reply = motion.command_pick_place(msg) if "pick" in msg else motion.command(msg)
                except json.JSONDecodeError:
                    reply = {"ok": False, "error": "bad JSON"}
                except Exception as e:                    # report instead of dropping the connection
                    import traceback
                    traceback.print_exc()
                    reply = {"ok": False, "error": f"{type(e).__name__}: {e}"}
                if not reply["ok"]:
                    print("  rejected:", reply["error"])
                conn.sendall((json.dumps(reply) + "\n").encode())
    print("CV disconnected")


def main():
    check_dh()
    threading.Thread(target=stream_loop, daemon=True).start()
    threading.Thread(target=build_workspace, daemon=True).start()
    gui = ThreadingHTTPServer((GUI_HOST, GUI_PORT), GuiHandler)
    gui.daemon_threads = True
    threading.Thread(target=gui.serve_forever, daemon=True).start()
    print(f"GUI stream on http://{GUI_HOST}:{GUI_PORT}/  (serves {GUI_HTML.name} if present)")

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((HOST, PORT))
        srv.listen(4)
        print(f"Waiting for target positions on {HOST}:{PORT} ...")
        try:
            while True:
                conn, addr = srv.accept()
                threading.Thread(target=handle_client, args=(conn, addr), daemon=True).start()
        except KeyboardInterrupt:
            print("\nstopped")


if __name__ == "__main__":
    main()