#!/usr/bin/env python3
"""
WILLY WONKA arm kinematics: rail + base + shoulder + elbow, with joint angle limits.

Uses spatialmath (SE3 chains), numpy and matplotlib:
    pip install spatialmath-python numpy matplotlib

Usage:
    python arm_kinematics.py                         # demo: solve a target and plot it
    python arm_kinematics.py --target 300 220 0      # solve (x y z in mm)
    python arm_kinematics.py --target 300 220 0 --rail 300 --free
    python arm_kinematics.py --workspace             # reachable region with and without limits
    python arm_kinematics.py --save out.png          # save the figure instead of opening a window

Angle conventions (REAL joint angles, the ones the dashboard draws):
    BASE : degrees from the +X rail axis in the XY plane (90 = straight out, perpendicular to the rail)
    ARM1 : upper arm from horizontal, positive = up   (90 = vertical)
    ARM2 : forearm from horizontal, positive = DOWN   (0 = level, negative = pointing up)

Servo angle <-> real angle (same as the dashboard's Joint Angle Calibration panel):
    real = m * servo + b
Copy m and b from that panel after you calibrate. Limits are given in SERVO degrees
(same as the Servo Angle Limits panel); you can also add an extra limit in REAL degrees.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np
from spatialmath import SE3

# ============================================================
# Robot geometry (mm) - same numbers as the dashboard
# ============================================================
RAIL_MAX_MM = 1000.0
L0 = 127.00        # base to shoulder height
L1 = 148.00        # upper arm
L2 = 160.00        # forearm
L_WRIST = 35.35    # horizontal offset from the wrist bolt to the gripper axis
L_DROP = 147.69    # gripper axis down to the fingertip

# IK guard: angle between the two links must stay in this window (degrees)
INTERNAL_MIN_DEG = 35.0
INTERNAL_MAX_DEG = 170.0


# ============================================================
# Joints: calibration + limits  (EDIT THIS SECTION)
# ============================================================
@dataclass
class Joint:
    name: str
    m: float                      # real = m * servo + b
    b: float
    servo_min: float              # limits in SERVO degrees
    servo_max: float
    real_min: float | None = None  # optional extra limits in REAL degrees
    real_max: float | None = None

    def to_real(self, servo: float) -> float:
        return self.m * servo + self.b

    def to_servo(self, real: float) -> float:
        return (real - self.b) / self.m

    @property
    def real_range(self) -> tuple[float, float]:
        """Allowed real-angle range: servo limits converted, then intersected with the real limits."""
        a, b = self.to_real(self.servo_min), self.to_real(self.servo_max)
        lo, hi = min(a, b), max(a, b)
        if self.real_min is not None:
            lo = max(lo, self.real_min)
        if self.real_max is not None:
            hi = min(hi, self.real_max)
        return lo, hi


JOINTS = {
    #                 m     b    servo limits   optional real-angle limits
    "BASE": Joint("BASE", 1.0, 0.0, 0.0, 180.0),
    "ARM1": Joint("ARM1", -1.0, 180.0, 15.0, 135.0),   # e.g. add real_min=20, real_max=110 to tighten
    "ARM2": Joint("ARM2", -1.0, 90.0, 45.0, 155.0),
}


# ============================================================
# Pose and limits
# ============================================================
@dataclass
class Pose:
    rail_mm: float
    base_deg: float   # real angles
    t1_deg: float
    t2_deg: float


def limit_violations(p: Pose, tol: float = 1e-6) -> list[str]:
    """Return a list of human readable limit violations (empty list = pose is allowed)."""
    out = []
    if not (-tol <= p.rail_mm <= RAIL_MAX_MM + tol):
        out.append(f"RAIL {p.rail_mm:.0f} mm outside 0..{RAIL_MAX_MM:.0f}")
    for key, val in (("BASE", p.base_deg), ("ARM1", p.t1_deg), ("ARM2", p.t2_deg)):
        lo, hi = JOINTS[key].real_range
        if val < lo - tol or val > hi + tol:
            out.append(f"{key} {val:.1f} deg outside {lo:.1f}..{hi:.1f} (real angle)")
    return out


def servo_angles(p: Pose) -> dict[str, float]:
    """Servo degrees for a pose."""
    return {
        "BASE": JOINTS["BASE"].to_servo(p.base_deg),
        "ARM1": JOINTS["ARM1"].to_servo(p.t1_deg),
        "ARM2": JOINTS["ARM2"].to_servo(p.t2_deg),
    }


def commands(p: Pose) -> list[str]:
    """Commands in the ESP32 protocol (RAIL is in cm)."""
    s = servo_angles(p)
    return [f"RAIL:{p.rail_mm / 10.0:.1f}", f"BASE:{s['BASE']:.1f}",
            f"ARM1:{s['ARM1']:.1f}", f"ARM2:{s['ARM2']:.1f}"]


def pose_from_servos(rail_cm: float, base: float, arm1: float, arm2: float) -> Pose:
    return Pose(rail_cm * 10.0, JOINTS["BASE"].to_real(base),
                JOINTS["ARM1"].to_real(arm1), JOINTS["ARM2"].to_real(arm2))


# ============================================================
# Forward kinematics (spatialmath SE3 chain)
# ============================================================
def fk_frames(p: Pose) -> dict[str, SE3]:
    """All link frames. Arm plane: x radial, z up. Ry(-t1) tips the upper arm up by t1,
    Ry(t1 + t2) turns the forearm to t2 below level, Ry(-t2) brings the gripper back to level."""
    T_carriage = SE3.Tx(p.rail_mm)
    T_base = T_carriage * SE3.Rz(p.base_deg, unit="deg")
    T_shoulder = T_base * SE3.Tz(L0)
    T_elbow = T_shoulder * SE3.Ry(-p.t1_deg, unit="deg") * SE3.Tx(L1)
    T_wrist = T_elbow * SE3.Ry(p.t1_deg + p.t2_deg, unit="deg") * SE3.Tx(L2)
    T_grip = T_wrist * SE3.Ry(-p.t2_deg, unit="deg") * SE3.Tx(L_WRIST)
    T_tip = T_grip * SE3.Tz(-L_DROP)
    return {"carriage": T_carriage, "shoulder": T_shoulder, "elbow": T_elbow,
            "wrist": T_wrist, "grip": T_grip, "tip": T_tip}


def fk(p: Pose) -> np.ndarray:
    """Fingertip position (x, y, z) in mm."""
    return fk_frames(p)["tip"].t


def tip_rz(t1_deg, t2_deg):
    """Closed form fingertip (reach r, height z) in the arm plane. Works on numpy arrays."""
    t1, t2 = np.radians(t1_deg), np.radians(t2_deg)
    r = L1 * np.cos(t1) + L2 * np.cos(t2) + L_WRIST
    z = L0 + L1 * np.sin(t1) - L2 * np.sin(t2) - L_DROP
    return r, z


# ============================================================
# Inverse kinematics (analytic) with limit checks
# ============================================================
@dataclass
class IKResult:
    ok: bool
    msg: str
    pose: Pose | None = None
    elbow: str = ""          # which of the two solutions was used


def solve_ik(x: float, y: float, z: float, rail_mm: float = 0.0,
             ortho: bool = True, try_alternate: bool = True) -> IKResult:
    """Fingertip target (x, y, z) in mm.
    ortho=True : the rail slides under the target so the arm points straight out (base = 90 deg).
    ortho=False: keep the rail where it is unless the target is out of reach, then move it.
    try_alternate: if the preferred shoulder solution breaks a limit, try the other one."""
    if y < 0:
        return IKResult(False, "Y < 0 (behind the rail)")

    x_rail = rail_mm
    if ortho:
        x_rail = float(np.clip(x, 0.0, RAIL_MAX_MM))
    else:
        r_c = math.hypot(x - x_rail, y)
        if r_c < 130.0 or r_c > 325.0:
            x_rail = float(np.clip(x, 0.0, RAIL_MAX_MM))

    dx, dy = x - x_rail, y
    R = math.hypot(dx, dy)
    base = 90.0 if R < 1e-4 else math.degrees(math.atan2(dy, dx))

    r_w = R - L_WRIST
    z_w = (z + L_DROP) - L0
    if r_w <= 0.0:
        return IKResult(False, "Target too close radially")

    D = math.hypot(r_w, z_w)
    if D > L1 + L2 or D < abs(L1 - L2):
        return IKResult(False, f"Out of reach (D = {D:.0f} mm)")

    alpha = math.acos(float(np.clip((L1 * L1 + D * D - L2 * L2) / (2.0 * L1 * D), -1.0, 1.0)))
    gamma = math.atan2(z_w, r_w)

    first_problem = ""
    candidates = [(+1, "shoulder-high"), (-1, "shoulder-low")] if try_alternate else [(+1, "shoulder-high")]
    for sign, name in candidates:
        t1 = gamma + sign * alpha
        t2 = math.atan2(L1 * math.sin(t1) - z_w, r_w - L1 * math.cos(t1))
        pose = Pose(x_rail, base, math.degrees(t1), math.degrees(t2))

        problems = limit_violations(pose)
        internal = 180.0 - (pose.t1_deg + pose.t2_deg)
        if not (INTERNAL_MIN_DEG <= internal <= INTERNAL_MAX_DEG):
            problems.append(f"singularity guard (internal angle {internal:.0f} deg)")

        if not problems:
            return IKResult(True, "REACHABLE", pose, name)
        if not first_problem:
            first_problem = "; ".join(problems)

    return IKResult(False, "Blocked by limits: " + first_problem)


# ============================================================
# Plots
# ============================================================
def draw_pose_3d(ax, p: Pose, target=None):
    F = fk_frames(p)
    x0, x1 = max(0.0, p.rail_mm - 300.0), min(RAIL_MAX_MM, p.rail_mm + 300.0)
    ax.plot([x0, x1], [0, 0], [0, 0], color="orange", lw=2, ls="--", label="rail")
    pts = np.array([F[k].t for k in ("carriage", "shoulder", "elbow", "wrist", "grip", "tip")])
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color="tab:blue", lw=3, ms=5, label="arm")
    ax.scatter(*F["tip"].t, color="tab:green", s=60, label="fingertip")
    if target is not None:
        ax.scatter(*target, color="tab:red", marker="x", s=80, label="target")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")
    xlim = (p.rail_mm - 300.0, p.rail_mm + 300.0)
    ylim = (-50.0, 400.0)
    zlim = (-50.0, 350.0)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_zlim(*zlim)
    ax.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]))
    ax.legend(loc="upper left", fontsize=8)
    ax.set_title("Pose (3D)")


def draw_side_view(ax, p: Pose, target_rz=None):
    F = fk_frames(p)
    base_xy = np.array([F["carriage"].t[0], F["carriage"].t[1]])
    unit = np.array([math.cos(math.radians(p.base_deg)), math.sin(math.radians(p.base_deg))])

    def rz(T):
        v = T.t
        return float(np.dot(v[:2] - base_xy, unit)), float(v[2])

    pts = np.array([(0.0, 0.0)] + [rz(F[k]) for k in ("shoulder", "elbow", "wrist", "grip", "tip")])
    ax.plot(pts[:, 0], pts[:, 1], "-o", color="tab:blue", lw=3, ms=5)
    if target_rz is not None:
        ax.scatter(*target_rz, color="tab:red", marker="x", s=80, zorder=5)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("reach r (mm)")
    ax.set_ylabel("height z (mm)")
    ax.set_title("Side view (R-Z)")


def draw_workspace(ax, n: int = 160):
    """Fingertip reach in the arm plane: grey = whole servo range, colour = inside the limits."""
    j1, j2 = JOINTS["ARM1"], JOINTS["ARM2"]
    s1, s2 = np.meshgrid(np.linspace(0, 180, n), np.linspace(0, 180, n))
    r_all, z_all = tip_rz(j1.to_real(s1), j2.to_real(s2))
    ax.scatter(r_all, z_all, s=2, color="lightgrey", label="full servo range (0-180)")

    lo1, hi1 = j1.real_range
    lo2, hi2 = j2.real_range
    a1, a2 = np.meshgrid(np.linspace(lo1, hi1, n), np.linspace(lo2, hi2, n))
    internal = 180.0 - (a1 + a2)
    ok = (internal >= INTERNAL_MIN_DEG) & (internal <= INTERNAL_MAX_DEG)
    r, z = tip_rz(a1[ok], a2[ok])
    ax.scatter(r, z, s=3, color="tab:blue", label="inside limits")

    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("reach r (mm)")
    ax.set_ylabel("height z (mm)")
    ax.set_title(f"Reachable fingertip region\nARM1 {lo1:.0f}..{hi1:.0f} deg, ARM2 {lo2:.0f}..{hi2:.0f} deg (real)")
    ax.legend(loc="lower left", fontsize=8, markerscale=4)


# ============================================================
# Self-check: SE3 chain must match the closed form used by the dashboard
# ============================================================
def self_check() -> None:
    rng = np.random.default_rng(0)
    for _ in range(200):
        p = Pose(rng.uniform(0, 1000), rng.uniform(0, 180), rng.uniform(0, 135), rng.uniform(-60, 90))
        r, z = tip_rz(p.t1_deg, p.t2_deg)
        x = p.rail_mm + r * math.cos(math.radians(p.base_deg))
        y = r * math.sin(math.radians(p.base_deg))
        assert np.allclose(fk(p), [x, y, z], atol=1e-6), "SE3 chain and closed form disagree"


# ============================================================
# Main
# ============================================================
def main() -> None:
    ap = argparse.ArgumentParser(description="WILLY WONKA arm FK/IK with angle limits")
    ap.add_argument("--target", nargs=3, type=float, metavar=("X", "Y", "Z"), default=[300.0, 220.0, 0.0])
    ap.add_argument("--rail", type=float, default=0.0, help="current rail position in mm (used with --free)")
    ap.add_argument("--free", action="store_true", help="keep the rail where it is when possible (not orthogonal mode)")
    ap.add_argument("--workspace", action="store_true", help="plot the reachable region instead of solving")
    ap.add_argument("--save", metavar="FILE", help="save the figure instead of showing it")
    args = ap.parse_args()

    self_check()

    print("Joint ranges (real angles):")
    for j in JOINTS.values():
        lo, hi = j.real_range
        print(f"  {j.name}: servo {j.servo_min:.0f}..{j.servo_max:.0f}  ->  real {lo:.1f}..{hi:.1f}  (real = {j.m:g} * servo + {j.b:g})")

    if args.workspace:
        fig, ax = plt.subplots(figsize=(7, 6))
        draw_workspace(ax)
    else:
        x, y, z = args.target
        res = solve_ik(x, y, z, rail_mm=args.rail, ortho=not args.free)
        print(f"\nTarget ({x:.0f}, {y:.0f}, {z:.0f}) mm -> {res.msg}" + (f"  [{res.elbow}]" if res.ok else ""))
        if not res.ok:
            raise SystemExit(1)
        p = res.pose
        s = servo_angles(p)
        print(f"  rail {p.rail_mm / 10:.1f} cm | real angles: base {p.base_deg:.1f}, arm1 {p.t1_deg:.1f}, arm2 {p.t2_deg:.1f}")
        print(f"  servo angles: BASE {s['BASE']:.1f}, ARM1 {s['ARM1']:.1f}, ARM2 {s['ARM2']:.1f}")
        print("  commands:", "  ".join(commands(p)))
        print(f"  FK check: {np.round(fk(p), 1)} mm")

        fig = plt.figure(figsize=(12, 5.5))
        ax3 = fig.add_subplot(1, 2, 1, projection="3d")
        draw_pose_3d(ax3, p, target=(x, y, z))
        ax2 = fig.add_subplot(1, 2, 2)
        draw_side_view(ax2, p, target_rz=(math.hypot(x - p.rail_mm, y), z))

    fig.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=130)
        print("saved", args.save)
    else:
        plt.show()


if __name__ == "__main__":
    main()