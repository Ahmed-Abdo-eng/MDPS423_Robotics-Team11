import json
import math
import queue
import socket
import threading
import time
import traceback

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

try:
    from fwd import dh, fk, pose, logical_to_servo, L2, L3, L4, L5, L6   
    from ik import ik, IKError, within_limits, RAIL_D
    from safety import intrudes
    import workspace
    from Path_plan import plan_pick_place, PlanError

except Exception as import_err:
    print(f"ERROR importing kinematics modules: {import_err}")
    traceback.print_exc()
    raise


# ============================================================
# NETWORK CONFIGURATION
# ============================================================

HOST, PORT = "127.0.0.1", 5005

GUI_HOST, GUI_PORT = "127.0.0.1", 8765

GUI_DIR = Path(__file__).resolve().parent
GUI_HTML = GUI_DIR / "Arm_Dashboard2.html"

STREAM_HZ = 50


# ============================================================
# TRAJECTORY CONFIGURATION
# ============================================================

POS_TOL = 1.0
YAW_TOL = 1.0

V_MAX = 100.0
A_MAX = 200.0

YAW_MM_PER_DEG = 1.0


# ============================================================
# JOINT CONFIGURATION
# ============================================================

JOINTS = ("d1", "th2", "th3", "th4")

HOME = {
    "d1": 0.0,
    "th2": 0.0,
    "th3": 110.0,
    "th4": -20.0,
}

START = dict(HOME)

HOME_DURATION = 3.0

# GUI values are logical DH joint values.
# They are NOT servo angles.
#
# RAIL: mm -> cm
# BASE: th2
# ARM1: th3
# ARM2: th4

GUI_MAP = {
    "RAIL": ("d1", 0.1, 0.0),
    "BASE": ("th2", 1.0, 0.0),
    "ARM1": ("th3", 1.0, 0.0),
    "ARM2": ("th4", 1.0, 0.0),
}


# ============================================================
# GENERAL HELPERS
# ============================================================

def to_gui(j):
    """Convert internal joint state to GUI logical values."""

    return {
        key: round(scale * j[joint] + offset, 3)
        for key, (joint, scale, offset) in GUI_MAP.items()
    }


def _rpy_deg(T):
    """Extract roll, pitch and yaw from a transformation matrix."""

    r11, r21, r31 = T[0, 0], T[1, 0], T[2, 0]
    r32, r33 = T[2, 1], T[2, 2]
    r12, r22 = T[0, 1], T[1, 1]

    sy = math.hypot(r11, r21)

    if sy > 1e-6:
        roll = math.atan2(r32, r33)
        pitch = math.atan2(-r31, sy)
        yaw = math.atan2(r21, r11)

    else:
        roll = math.atan2(-r22, r12)
        pitch = math.atan2(-r31, sy)
        yaw = 0.0

    return {
        "roll": round(math.degrees(roll), 2),
        "pitch": round(math.degrees(pitch), 2),
        "yaw": round(math.degrees(yaw), 2),
    }


def fk_pose(j):
    """Evaluate forward kinematics using the four logical joints."""

    p, psi = pose(
        fk(
            j["d1"],
            j["th2"],
            j["th3"],
            j["th4"],
        )
    )

    return np.asarray(p, dtype=float), float(psi)


def validate_configuration(j):
    """
    Validate a complete joint configuration.

    Joint limits are owned by ik.py.
    Rail collision checking is owned by safety.py.
    """

    if not 0.0 <= float(j["d1"]) <= float(RAIL_D):
        return False, f"d1 must be between 0 and {RAIL_D} mm"

    if not within_limits(
        float(j["th2"]),
        float(j["th3"]),
        float(j["th4"]),
    ):
        return False, "Joint configuration exceeds mechanical limits"

    if intrudes(
        float(j["d1"]),
        float(j["th2"]),
        float(j["th3"]),
        float(j["th4"]),
        float(RAIL_D),
    ):
        return False, "Configuration violates rail collision safety"

    return True, None


# ============================================================
# DH VISUALIZATION DATA
# ============================================================

def compute_dh_payload(j, links=None):
    """
    Computes the seven DH rows and their transformations.

    The DH table uses the same equations as fwd.py.
    """

    l2, l3, l4, l5, l6 = (
        float(x) for x in (L2, L3, L4, L5, L6)
    )

    d1_mm = float(j["d1"])

    th2_deg = float(j["th2"])
    th3_deg = float(j["th3"])
    th4_deg = float(j["th4"])

    ths2 = 90.0 - th2_deg
    ths3 = 125.0 - th3_deg
    ths4 = th4_deg + 55.0

    rows_spec = [
        (
            "Base",
            "90°", 90.0,
            "0", 0.0,
            "0", 0.0,
            "90°", 90.0
        ),
        (
            "A1",
            "0°", 0.0,
            "d₁", d1_mm,
            "0", 0.0,
            "90°", 90.0
        ),
        (
            "A2",
            "θs₂", ths2,
            "-L₂", -l2,
            "0", 0.0,
            "90°", 90.0
        ),
        (
            "A3",
            "θs₃ - 125°", ths3 - 125.0,
            "0", 0.0,
            "L₃", l3,
            "180°", 180.0
        ),
        (
            "A4",
            "θs₄ + θs₃ - 180°",
            ths4 + ths3 - 180.0,
            "0", 0.0,
            "L₄", l4,
            "0°", 0.0
        ),
        (
            "A5",
            "-θs₄ + 55°", -ths4 + 55.0,
            "0", 0.0,
            "L₅", l5,
            "90°", 90.0
        ),
        (
            "A6",
            "0°", 0.0,
            "L₆", l6,
            "0", 0.0,
            "180°", 180.0
        ),
    ]

    cur = np.eye(4)

    points_mm = [[0.0, 0.0, 0.0]]

    individual_t = []
    cumulative_t = []
    dh_rows = []

    for (
        name,
        th_sym, th_val,
        d_sym, d_val,
        a_sym, a_val,
        al_sym, al_val
    ) in rows_spec:

        Ti = dh(
            math.radians(th_val),
            d_val,
            a_val,
            math.radians(al_val),
        )

        cur = cur @ Ti

        individual_t.append([
            [round(float(x), 5) for x in row]
            for row in Ti
        ])

        cumulative_t.append([
            [round(float(x), 5) for x in row]
            for row in cur
        ])

        points_mm.append([
            round(float(cur[0, 3]), 2),
            round(float(cur[1, 3]), 2),
            round(float(cur[2, 3]), 2),
        ])

        dh_rows.append({
            "row": name,
            "thSym": th_sym,
            "thVal": round(float(th_val), 2),

            "dSym": d_sym,
            "dVal": round(float(d_val), 2),

            "aSym": a_sym,
            "aVal": round(float(a_val), 2),

            "alSym": al_sym,
            "alVal": round(float(al_val), 2),
        })

    tcp_mat = np.asarray(cumulative_t[-1])

    return {
        "fwd": {
            "d1_mm": round(d1_mm, 2),
            "th2": round(th2_deg, 2),
            "th3": round(th3_deg, 2),
            "th4": round(th4_deg, 2),
        },

        "dh_angles": {
            "ths2": round(ths2, 2),
            "ths3": round(ths3, 2),
            "ths4": round(ths4, 2),
        },

        "links_mm": {
            "L2": round(l2, 2),
            "L3": round(l3, 2),
            "L4": round(l4, 2),
            "L5": round(l5, 2),
            "L6": round(l6, 2),
        },

        "dh_rows": dh_rows,

        "individual_t": individual_t,
        "cumulative_t": cumulative_t,

        "points_mm": points_mm,

        "tcp_mm": {
            "x": round(float(tcp_mat[0, 3]), 2),
            "y": round(float(tcp_mat[1, 3]), 2),
            "z": round(float(tcp_mat[2, 3]), 2),
            **_rpy_deg(tcp_mat),
        },
    }


def link_points(j):
    dh_data = compute_dh_payload(j)
    points = dh_data["points_mm"]

    d1 = float(j["d1"])
    th2 = math.radians(float(j["th2"]))

    c = math.cos(th2)
    s = math.sin(th2)

    pts_side = []

    for x, y, z in points[3:]:

        # Signed radial projection into the arm's local R-Z plane.
        r = (x - d1) * c + y * s

        pts_side.append([
            round(r, 2),
            round(z, 2)
        ])

    return pts_side


# ============================================================
# VELOCITY PROFILE
# ============================================================

class VelocityProfile:
    """Trapezoidal speed profile; triangular for short moves."""

    def __init__(self, length, vmax=V_MAX, amax=A_MAX):

        self.L = max(0.0, float(length))
        self.a = float(amax)

        if self.L <= 1e-9:
            self.v = 0.0
            self.ta = 0.0
            self.tc = 0.0
            self.T = 0.0
            return

        self.v = min(
            float(vmax),
            math.sqrt(self.a * self.L),
        )

        self.ta = self.v / self.a

        self.tc = max(
            0.0,
            (self.L - self.v * self.ta) / self.v
        )

        self.T = 2.0 * self.ta + self.tc

    def at(self, t):

        if self.L <= 1e-9:
            return 0.0, 0.0

        if t >= self.T:
            return self.L, 0.0

        if t < self.ta:
            return (
                0.5 * self.a * t * t,
                self.a * t,
            )

        if t < self.ta + self.tc:
            return (
                0.5 * self.v * self.ta
                + self.v * (t - self.ta),
                self.v,
            )

        td = self.T - t

        return (
            self.L - 0.5 * self.a * td * td,
            self.a * td,
        )


# ============================================================
# CARTESIAN PATH
# ============================================================

def plan_path(p0, psi0, p1, psi1):
    """
    Straight-line TCP trajectory with shortest-path yaw interpolation.
    """

    dpsi = (psi1 - psi0 + 180.0) % 360.0 - 180.0

    L = max(
        float(np.linalg.norm(p1 - p0)),
        YAW_MM_PER_DEG * abs(dpsi),
    )

    def f(s):

        u = (
            0.0
            if L < 1e-9
            else min(max(s / L, 0.0), 1.0)
        )

        return (
            p0 + u * (p1 - p0),
            psi0 + u * dpsi,
        )

    return L, f


# ============================================================
# MOTION CONTROLLER
# ============================================================

class Motion:

    def __init__(self):

        self.lock = threading.RLock()

        self.joints = dict(START)

        self.links_mm = [
            float(x)
            for x in (L2, L3, L4, L5, L6)
        ]

        self.tip, self.psi = fk_pose(self.joints)

        self.jaw = 0.0
        self.gripper_open = True

        self.job = None
        self.target = None

        self.status = "idle"
        self.halted = False

        self.speed = 0.0
        self.seq = 0

        self.last_tick = None

        self.mode = "manual"

        self.vision_state = (
            "IDLE - Align 6 planes in Manual, "
            "then click Pick & Sort"
        )

        self.vision_sees = "Waiting for vision_master.py..."

        self.planes = {}
        self.latest_frame_jpg = b""

    # --------------------------------------------------------
    # CARTESIAN COMMAND
    # --------------------------------------------------------

    def command(self, msg):
        """
        Plans a Cartesian move to x,y,z.

        psi is optional.
        If omitted, the IK solution determines the final yaw.
        """

        try:
            x = float(msg["x"])
            y = float(msg["y"])
            z = float(msg["z"])

            psi = (
                float(msg["psi"])
                if msg.get("psi") is not None
                else None
            )

        except (KeyError, TypeError, ValueError):
            return {
                "ok": False,
                "error": "need numeric x, y, z (psi optional)",
            }

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "busy: a trajectory is already running",
                }

            j0 = dict(self.joints)
            p0 = self.tip.copy()
            psi0 = self.psi

        try:

            sol = ik(
                x,
                y,
                z,
                prefer=(j0["th3"], j0["th4"]),
                psi=psi,
            )

        except IKError as e:

            return {
                "ok": False,
                "error": str(e),
            }

        p, psi_fk = pose(
            fk(
                sol["d1"],
                sol["th2"],
                sol["th3"],
                sol["th4"],
            )
        )

        p = np.asarray(p, dtype=float)

        err_p = float(
            np.linalg.norm(
                p - np.array([x, y, z], dtype=float)
            )
        )

        if psi is None:
            psi = float(psi_fk)

        err_psi = abs(
            (psi - psi_fk + 180.0) % 360.0 - 180.0
        )

        if err_p > POS_TOL or err_psi > YAW_TOL:

            return {
                "ok": False,
                "error": (
                    f"FK check failed "
                    f"(pos err {err_p:.2f}, "
                    f"yaw err {err_psi:.2f})"
                ),
            }

        L, path = plan_path(
            p0,
            psi0,
            np.array([x, y, z], dtype=float),
            psi,
        )

        prof = VelocityProfile(L)

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "another move started",
                }

            self.job = {
                "path": path,
                "prof": prof,
                "sol": sol,
                "t0": time.monotonic(),
            }

            self.target = {
                "x": x,
                "y": y,
                "z": z,
                "psi": psi,
            }

            self.status = "moving"
            self.seq += 1

        return {
            "ok": True,
            **{
                k: float(v)
                for k, v in sol.items()
            },
        }

    # --------------------------------------------------------
    # MANUAL FORWARD KINEMATICS
    # --------------------------------------------------------

    def set_fwd(self, msg):
        """
        Manual forward-angle command.

        Accepted:
            d1_mm
            d1_cm
            th2
            th3
            th4

        The update is atomic: invalid configurations are rejected
        without changing the current state.
        """

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "busy: a trajectory is already running",
                }

            candidate = dict(self.joints)

            try:

                if msg.get("d1_mm") is not None:
                    candidate["d1"] = float(msg["d1_mm"])

                elif msg.get("d1_cm") is not None:
                    candidate["d1"] = float(msg["d1_cm"]) * 10.0

                for k in ("th2", "th3", "th4"):

                    if msg.get(k) is not None:
                        candidate[k] = float(msg[k])

            except (TypeError, ValueError):

                return {
                    "ok": False,
                    "error": "joint values must be numeric",
                }

            valid, error = validate_configuration(candidate)

            if not valid:
                return {
                    "ok": False,
                    "error": error,
                }

            new_tip, new_psi = fk_pose(candidate)

            self.joints = candidate

            self.tip = new_tip
            self.psi = new_psi

            self.links_mm = [
                float(x)
                for x in (L2, L3, L4, L5, L6)
            ]

            self.status = "manual_fwd"
            self.speed = 0.0
            self.last_tick = None

        return {"ok": True}

    # --------------------------------------------------------
    # GRIPPER
    # --------------------------------------------------------

    def set_gripper(self, msg):

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if (
                isinstance(msg, dict)
                and msg.get("toggle")
            ):

                target_open = not self.gripper_open

            elif isinstance(msg, dict) and "open" in msg:

                target_open = bool(msg["open"])

            elif isinstance(msg, dict) and "state" in msg:

                s = str(msg["state"]).strip().lower()

                if s in ("open", "1", "true"):
                    target_open = True

                elif s in ("close", "closed", "0", "false"):
                    target_open = False

                else:
                    return {
                        "ok": False,
                        "error": "state must be 'open' or 'close'",
                    }

            else:

                target_open = not self.gripper_open

            self.gripper_open = target_open
            self.jaw = 1.0 if target_open else 0.0

            if self.job is None:

                self.status = (
                    "gripper_open"
                    if target_open
                    else "gripper_closed"
                )

        return {
            "ok": True,
            "gripper_open": self.gripper_open,
            "jaw": self.jaw,
        }

    # --------------------------------------------------------
    # INDIVIDUAL JOINT COMMAND
    # --------------------------------------------------------

    def set_joint(self, msg):

        try:

            key = str(msg["key"]).upper()
            val = float(msg["value"])

        except (KeyError, TypeError, ValueError):

            return {
                "ok": False,
                "error": "need key and numeric value",
            }

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "busy: a move is already running",
                }

            if key == "G_JAW":

                self.jaw = val
                self.gripper_open = val > 0.5

                self.status = (
                    "gripper_open"
                    if self.gripper_open
                    else "gripper_closed"
                )

                return {
                    "ok": True,
                    "jaw": self.jaw,
                    "gripper_open": self.gripper_open,
                }

            if key not in GUI_MAP:

                return {
                    "ok": False,
                    "error": f"unknown joint {key}",
                }

            joint, scale, offset = GUI_MAP[key]

            candidate = dict(self.joints)

            candidate[joint] = (val - offset) / scale

            valid, error = validate_configuration(candidate)

            if not valid:
                return {
                    "ok": False,
                    "error": error,
                }

            new_tip, new_psi = fk_pose(candidate)

            self.joints = candidate

            self.tip = new_tip
            self.psi = new_psi

            self.status = "manual"
            self.speed = 0.0
            self.last_tick = None

        return {"ok": True}

    # --------------------------------------------------------
    # HOME
    # --------------------------------------------------------

    def home(self):

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "busy: a move is already running",
                }

            start = dict(self.joints)
            goal = dict(HOME)

            # Validate the complete HOME trajectory before starting.
            max_steps = max(
                100,
                int(abs(goal["d1"] - start["d1"]) / 5.0),
                int(abs(goal["th2"] - start["th2"])),
                int(abs(goal["th3"] - start["th3"])),
                int(abs(goal["th4"] - start["th4"])),
            )

            for i in range(max_steps + 1):

                u = i / max_steps

                candidate = {
                    joint: (
                        start[joint]
                        + u * (goal[joint] - start[joint])
                    )
                    for joint in JOINTS
                }

                valid, error = validate_configuration(candidate)

                if not valid:
                    return {
                        "ok": False,
                        "error": (
                            f"HOME path is unsafe at "
                            f"{u * 100:.1f}%: {error}"
                        ),
                    }

            self.job = {
                "joint": True,
                "start": start,
                "goal": goal,
                "duration": HOME_DURATION,
                "t0": time.monotonic(),
            }

            self.target = None
            self.status = "homing"
            self.speed = 0.0
            self.last_tick = None
            self.seq += 1

        return {
            "ok": True,
            "message": "Returning robot to HOME",
            "duration": HOME_DURATION,
            "home": goal,
        }

    # --------------------------------------------------------
    # PICK AND PLACE
    # --------------------------------------------------------

    def command_pick_place(self, msg):

        try:

            pick = msg["pick"]
            place = msg["place"]

            for k in ("x", "y", "z"):
                float(pick[k])

            for k in ("x", "y"):
                float(place[k])

            if place.get("z") is not None:
                float(place["z"])

        except (KeyError, TypeError, ValueError):

            return {
                "ok": False,
                "error": "need pick {x, y, z} and place {x, y[, z]}",
            }

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "busy: a move is already running",
                }

            start = dict(self.joints)

            start["gripper_open"] = self.gripper_open

        try:

            plan = plan_pick_place(
                start,
                pick,
                place,
            )

        except PlanError as e:

            return {
                "ok": False,
                "error": str(e),
            }

        with self.lock:

            if self.halted:
                return {
                    "ok": False,
                    "error": "halted by E-stop",
                }

            if self.job is not None:
                return {
                    "ok": False,
                    "error": "another move started",
                }

            self.job = {
                "plan": plan,
                "t0": time.monotonic(),
            }

            self.status = "pick & place"
            self.seq += 1

            if "vision_state" in msg:
                self.vision_state = str(msg["vision_state"])

            if "vision_sees" in msg:
                self.vision_sees = str(msg["vision_sees"])

        return {
            "ok": True,
            "duration": round(plan.T, 2),
            "segments": [
                [n, round(t, 2)]
                for n, t in plan.summary()
            ],
        }

    # --------------------------------------------------------
    # PICK AND PLACE TICK
    # --------------------------------------------------------

    def _tick_plan(self, job, now):

        plan = job["plan"]
        t = now - job["t0"]

        state, seg = plan.at(
            min(max(t, 0.0), plan.T)
        )

        self.joints = {
            k: float(state[k])
            for k in JOINTS
        }

        # Path_plan uses gripper_open, not jaw.
        if state.get("gripper_open") is not None:

            self.gripper_open = bool(state["gripper_open"])

            self.jaw = (
                1.0
                if self.gripper_open
                else 0.0
            )

        self.tip, self.psi = fk_pose(self.joints)

        self.status = seg.name

        goal = (
            plan.pick
            if seg.goal == "pick"
            else plan.place
        )

        self.target = dict(goal)

        self.target.setdefault("psi", self.psi)

        if (
            self.last_tick is None
            or now <= self.last_tick[0]
        ):

            self.speed = 0.0

        else:

            self.speed = float(
                np.linalg.norm(
                    self.tip - self.last_tick[1]
                )
                / (now - self.last_tick[0])
            )

        self.last_tick = (
            now,
            self.tip.copy(),
        )

        if t >= plan.T:

            self.job = None
            self.status = "idle"
            self.speed = 0.0

            self.vision_state = "IDLE - Ready for next item"

        else:

            self.vision_state = f"EXECUTING - {seg.name}"

    # --------------------------------------------------------
    # GENERAL MOTION TICK
    # --------------------------------------------------------

    def tick(self, now=None):

        with self.lock:

            job = self.job

            now = (
                time.monotonic()
                if now is None
                else now
            )

            if job and "plan" in job and not self.halted:

                self._tick_plan(job, now)

            elif job and "joint" in job and not self.halted:

                # --------------------------------------------
                # JOINT-SPACE HOME TRAJECTORY
                # --------------------------------------------

                t = now - job["t0"]

                duration = job["duration"]

                u = min(max(t / duration, 0.0), 1.0)

                # Quintic minimum-jerk interpolation.
                blend = (
                    10.0 * u**3
                    - 15.0 * u**4
                    + 6.0 * u**5
                )

                start = job["start"]
                goal = job["goal"]

                new_joints = {
                    joint: (
                        start[joint]
                        + blend * (goal[joint] - start[joint])
                    )
                    for joint in JOINTS
                }

                self.joints = new_joints

                self.tip, self.psi = fk_pose(self.joints)

                # Estimate TCP speed.
                if (
                    self.last_tick is None
                    or now <= self.last_tick[0]
                ):

                    self.speed = 0.0

                else:

                    self.speed = float(
                        np.linalg.norm(
                            self.tip - self.last_tick[1]
                        )
                        / (now - self.last_tick[0])
                    )

                self.last_tick = (
                    now,
                    self.tip.copy(),
                )

                self.status = "homing"

                if t >= duration:

                    self.joints = dict(goal)

                    self.tip, self.psi = fk_pose(self.joints)

                    self.job = None
                    self.target = None

                    self.status = "idle"
                    self.speed = 0.0
                    self.last_tick = None

            elif job and not self.halted:

                t = now - job["t0"]

                s, v = job["prof"].at(t)

                done = t >= job["prof"].T

                try:

                    if done:

                        new = job["sol"]

                    else:

                        xyz, psi = job["path"](s)

                        new = ik(
                            *xyz,
                            prefer=(
                                self.joints["th3"],
                                self.joints["th4"],
                            ),
                            psi=psi,
                        )

                    self.joints = {
                        k: float(new[k])
                        for k in JOINTS
                    }

                    self.tip, self.psi = fk_pose(self.joints)

                    self.speed = 0.0 if done else v

                    if done:

                        self.job = None
                        self.status = "idle"

                        self.target = None

                except IKError as e:

                    self.job = None
                    self.speed = 0.0

                    self.status = f"aborted: {e}"

            return self.snapshot()

    # --------------------------------------------------------
    # E-STOP
    # --------------------------------------------------------

    def estop(self):

        with self.lock:

            self.job = None
            self.halted = False
            self.mode = "manual"

            self.speed = 0.0
            self.status = "idle"

            self.vision_state = "STOPPED - Ready for next command (Manual)"

    def resume(self):

        with self.lock:

            if self.halted:

                self.halted = False
                self.status = "idle"

                self.vision_state = "IDLE - Resumed"

    # --------------------------------------------------------
    # STATE SNAPSHOT
    # --------------------------------------------------------

    def snapshot(self):

        gui = to_gui(self.joints)

        gui["G_JAW"] = self.jaw

        servo_angles = logical_to_servo(
        self.joints["th2"],
        self.joints["th3"],
        self.joints["th4"])

        pts_side = link_points(self.joints)

        dh_data = compute_dh_payload(
            self.joints,
            self.links_mm,
        )

        return {

            "t": round(time.time(), 3),

            "status": self.status,

            "halted": self.halted,

            "moving": (
                self.job is not None
                and not self.halted
            ),

            "seq": self.seq,

            "mode": self.mode,

            "vision_state": self.vision_state,

            "vision_sees": self.vision_sees,

            "planes": self.planes,

            "has_frame": bool(self.latest_frame_jpg),

            "speed": round(self.speed, 2),

            "gripper_open": self.gripper_open,

            "joints": {
                k: round(v, 3)
                for k, v in self.joints.items()
            },

            "gui": gui,

            "servo": servo_angles,

            "tip": {
                "x": round(float(self.tip[0]), 2),
                "y": round(float(self.tip[1]), 2),
                "z": round(float(self.tip[2]), 2),
                "psi": round(self.psi, 2),
            },

            "target": self.target,

            "pts": pts_side,

            "R": pts_side[-1][0],

            "viz": dh_data,
        }


# ============================================================
# SSE HUB
# ============================================================

class Hub:

    def __init__(self):

        self.lock = threading.Lock()
        self.clients = set()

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


# ============================================================
# GLOBAL OBJECTS
# ============================================================

motion = Motion()
hub = Hub()

WS = {"ready": False}


# ============================================================
# WORKSPACE
# ============================================================

def build_workspace():
    global WS

    import traceback

    t0 = time.time()

    try:
        WS = workspace.compute()
        print(f"workspace ready ({time.time() - t0:.1f} s)")

    except Exception as e:
        print(f"workspace error: {e}")
        traceback.print_exc()
        WS = {"ready": False, "error": str(e)}


# ============================================================
# STREAM LOOP
# ============================================================

def stream_loop():

    dt = 1.0 / STREAM_HZ
    nxt = time.monotonic()

    while True:

        try:

            snap = motion.tick()

            hub.publish(
                json.dumps(snap)
            )

        except Exception as e:

            print(f"stream_loop error: {e}")
            traceback.print_exc()

        nxt += dt

        time.sleep(
            max(0.0, nxt - time.monotonic())
        )


# ============================================================
# HTTP GUI HANDLER
# ============================================================

class GuiHandler(BaseHTTPRequestHandler):

    def log_message(self, *a):
        pass

    def _head(self, code, ctype="application/json", extra=()):

        self.send_response(code)

        self.send_header("Content-Type", ctype)

        self.send_header(
            "Access-Control-Allow-Origin",
            "*",
        )

        self.send_header(
            "Access-Control-Allow-Methods",
            "GET, POST, OPTIONS",
        )

        self.send_header(
            "Access-Control-Allow-Headers",
            "Content-Type",
        )

        for k, v in extra:
            self.send_header(k, v)

        self.end_headers()

    def _json_reply(self, reply):

        body = json.dumps(reply).encode()

        self._head(
            200,
            "application/json",
            [("Content-Length", str(len(body)))],
        )

        self.wfile.write(body)

    def do_OPTIONS(self):

        self._head(204)

    # --------------------------------------------------------
    # GET
    # --------------------------------------------------------

    def do_GET(self):

        if self.path.startswith("/events"):

            self._head(
                200,
                "text/event-stream",
                [("Cache-Control", "no-cache")],
            )

            q = hub.add()

            try:

                while True:

                    try:

                        data = q.get(timeout=5)

                        self.wfile.write(
                            b"data: "
                            + data.encode()
                            + b"\n\n"
                        )

                    except queue.Empty:

                        self.wfile.write(
                            b": keep-alive\n\n"
                        )

                    self.wfile.flush()

            except OSError:
                pass

            finally:

                hub.remove(q)

        elif self.path.startswith("/state"):

            with motion.lock:
                body = json.dumps(
                    motion.snapshot()
                ).encode()

            self._head(
                200,
                "application/json",
                [("Content-Length", str(len(body)))],
            )

            self.wfile.write(body)

        elif self.path.startswith("/frame.jpg"):

            with motion.lock:
                jpg = motion.latest_frame_jpg

            if not jpg:

                self._head(204)
                return

            self._head(
                200,
                "image/jpeg",
                [
                    ("Content-Length", str(len(jpg))),
                    ("Cache-Control", "no-store"),
                ],
            )

            self.wfile.write(jpg)

        elif self.path.startswith("/workspace"):

            body = json.dumps(WS).encode()

            self._head(
                200,
                "application/json",
                [("Content-Length", str(len(body)))],
            )

            self.wfile.write(body)

        elif self.path in ("/", "/index.html"):

            if not GUI_HTML.exists():

                self._head(404)
                return

            body = GUI_HTML.read_bytes()

            self._head(
                200,
                "text/html; charset=utf-8",
                [("Content-Length", str(len(body)))],
            )

            self.wfile.write(body)

        else:

            self._head(404)

    # --------------------------------------------------------
    # POST
    # --------------------------------------------------------

    def do_POST(self):

        n = int(
            self.headers.get("Content-Length", 0) or 0
        )

        raw = self.rfile.read(n) if n > 0 else b""

        if self.path == "/estop":

            motion.estop()

            print("E-STOP from GUI: motion halted")

        elif self.path == "/resume":

            motion.resume()

        elif self.path == "/home":

            reply = motion.home()

            self._json_reply(reply)
            return

        elif self.path == "/mode":

            try:
                data = json.loads(raw or b"{}")
            except json.JSONDecodeError:
                data = {}

            with motion.lock:

                motion.mode = str(
                    data.get("mode", "manual")
                )

                motion.vision_state = (
                    f"MODE: {motion.mode.upper()} - Active"
                )

        elif self.path == "/frame":

            with motion.lock:
                motion.latest_frame_jpg = raw

        elif self.path == "/vision_status":

            try:
                data = json.loads(raw or b"{}")
            except json.JSONDecodeError:
                data = {}

            with motion.lock:

                if (
                    "vision_state" in data
                    and motion.job is None
                ):

                    motion.vision_state = str(
                        data["vision_state"]
                    )

                if "vision_sees" in data:

                    motion.vision_sees = str(
                        data["vision_sees"]
                    )

                if (
                    "planes" in data
                    and isinstance(data["planes"], dict)
                ):

                    motion.planes = data["planes"]

        elif self.path == "/fwd":

            try:

                reply = motion.set_fwd(
                    json.loads(raw or b"{}")
                )

            except (ValueError, json.JSONDecodeError):

                reply = {
                    "ok": False,
                    "error": "bad JSON",
                }

            self._json_reply(reply)
            return

        elif self.path == "/gripper":

            try:

                reply = motion.set_gripper(
                    json.loads(raw or b"{}")
                )

            except (ValueError, json.JSONDecodeError):

                reply = {
                    "ok": False,
                    "error": "bad JSON",
                }

            self._json_reply(reply)
            return

        elif self.path == "/joint":

            try:

                reply = motion.set_joint(
                    json.loads(raw or b"{}")
                )

            except (ValueError, json.JSONDecodeError):

                reply = {
                    "ok": False,
                    "error": "bad JSON",
                }

            self._json_reply(reply)
            return

        else:

            self._head(404)
            return

        self._head(200)

        self.wfile.write(
            b'{"ok":true}'
        )


# ============================================================
# TCP CLIENT HANDLER
# ============================================================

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

                    print("target:", msg)

                    if msg.get("cmd") == "home":

                        reply = motion.home()

                    elif "gripper" in msg:

                        g_payload = (
                            msg["gripper"]
                            if isinstance(msg["gripper"], dict)
                            else {"state": msg["gripper"]}
                        )

                        reply = motion.set_gripper(g_payload)

                    elif msg.get("cmd") in (
                        "open_gripper",
                        "close_gripper",
                        "toggle_gripper",
                        "gripper",
                    ):

                        cmd_name = msg.get("cmd")

                        if cmd_name == "open_gripper":

                            reply = motion.set_gripper({
                                "open": True
                            })

                        elif cmd_name == "close_gripper":

                            reply = motion.set_gripper({
                                "open": False
                            })

                        elif cmd_name == "toggle_gripper":

                            reply = motion.set_gripper({
                                "toggle": True
                            })

                        else:

                            reply = motion.set_gripper(msg)

                    elif "pick" in msg:

                        reply = motion.command_pick_place(msg)

                    else:

                        reply = motion.command(msg)

                except json.JSONDecodeError:

                    reply = {
                        "ok": False,
                        "error": "bad JSON",
                    }

                except Exception as e:

                    traceback.print_exc()

                    reply = {
                        "ok": False,
                        "error": f"{type(e).__name__}: {e}",
                    }

                if not reply["ok"]:

                    print(
                        "  rejected:",
                        reply["error"],
                    )

                conn.sendall(
                    (
                        json.dumps(reply) + "\n"
                    ).encode()
                )

    print("CV disconnected")


# ============================================================
# MAIN
# ============================================================

def main():

    print(
        f"Starting Robotics Node ({Path(__file__).resolve()})"
    )

    print(
        f"GUI HTML target: {GUI_HTML} "
        f"(exists={GUI_HTML.exists()})"
    )

    threading.Thread(
        target=stream_loop,
        daemon=True,
    ).start()

    threading.Thread(
        target=build_workspace,
        daemon=True,
    ).start()

    try:

        gui = ThreadingHTTPServer(
            (GUI_HOST, GUI_PORT),
            GuiHandler,
        )

    except OSError as e:

        print(
            f"ERROR binding HTTP GUI server "
            f"on {GUI_HOST}:{GUI_PORT} -> {e}"
        )

        return

    gui.daemon_threads = True

    threading.Thread(
        target=gui.serve_forever,
        daemon=True,
    ).start()

    print(
        f"GUI stream on http://{GUI_HOST}:{GUI_PORT}/ "
        f"(serves {GUI_HTML.name})"
    )

    with socket.socket(
        socket.AF_INET,
        socket.SOCK_STREAM,
    ) as srv:

        srv.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1,
        )

        try:

            srv.bind((HOST, PORT))

        except OSError as e:

            print(
                f"ERROR binding CV socket "
                f"on {HOST}:{PORT} -> {e}"
            )

            return

        srv.listen(4)

        print(
            f"Waiting for target positions on {HOST}:{PORT} ..."
        )

        try:

            while True:

                conn, addr = srv.accept()

                threading.Thread(
                    target=handle_client,
                    args=(conn, addr),
                    daemon=True,
                ).start()

        except KeyboardInterrupt:

            print("\nstopped")


if __name__ == "__main__":
    main()