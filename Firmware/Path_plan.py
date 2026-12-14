"""
Pick-and-place path planner.

Motion axes:
    d1   : rail
    th2  : yaw
    th3  : arm joint 1
    th4  : arm joint 2

Gripper:
    gripper_open = None  -> unknown / not commanded
    gripper_open = True  -> open
    gripper_open = False -> closed

Restrictions:
    - Rail travel: 0..RAIL_D
    - Mechanical joint-angle limits (defined in ik.py)
    - Minimum arm radius: R_MIN (defined in ik.py)
    - Planar reachability (calculated by ik.py)
    - Rail collision / keep-out (calculated by safety.py)
"""

import math

import numpy as np

from fwd import L2, L3, L4, L5, L6

from ik import (
    planar,
    arm_intrudes,
    RAIL_D,
    R_MIN,
    LIM_TH2,
    LIM_TH3,
    LIM_TH4,
)

from safety import intrudes


# ============================================================
# Tunables (mm, deg, s)
# ============================================================

Z_SAFE = 140.0
Z_MARGIN = 6.0

N_SCAN = 120
MAX_OPTIONS = 6

TH4_RAIL_OVER = -20.0

V_ARM = 80.0
V_RAIL = 100.0
W_YAW = 60.0

T_MIN = 0.5
T_JAW = 1.0

YAW_QDD0 = 0.0
YAW_QDDF = 0.0

DT = 0.02
PEAK = 1.875

K = ("d1", "th2", "th3", "th4")


class PlanError(Exception):
    pass


# ============================================================
# Configuration validation
# ============================================================

def validate_configuration(
    d1,
    th2,
    th3,
    th4,
    label="Configuration",
    check_collision=True,
):
    """Validate rail position, mechanical limits and collision."""

    values = {
        "d1": d1,
        "th2": th2,
        "th3": th3,
        "th4": th4,
    }

    for name, value in values.items():
        if not math.isfinite(float(value)):
            raise PlanError(
                f"{label}: invalid {name}."
            )

    if not 0.0 <= d1 <= RAIL_D:
        raise PlanError(
            f"{label}: rail position {d1:.2f} mm "
            f"is outside 0..{RAIL_D} mm."
        )

    if not LIM_TH2[0] <= th2 <= LIM_TH2[1]:
        raise PlanError(
            f"{label}: th2 = {th2:.2f}° is outside "
            f"{LIM_TH2[0]}..{LIM_TH2[1]}°."
        )

    if not LIM_TH3[0] <= th3 <= LIM_TH3[1]:
        raise PlanError(
            f"{label}: th3 = {th3:.2f}° is outside "
            f"{LIM_TH3[0]}..{LIM_TH3[1]}°."
        )

    if not LIM_TH4[0] <= th4 <= LIM_TH4[1]:
        raise PlanError(
            f"{label}: th4 = {th4:.2f}° is outside "
            f"{LIM_TH4[0]}..{LIM_TH4[1]}°."
        )

    if check_collision and arm_intrudes(
        d1,
        th2,
        th3,
        th4,
    ):
        raise PlanError(
            f"{label}: arm enters the rail keep-out zone."
        )


# ============================================================
# Planar IK interface
# ============================================================

def _planar_solutions(r, z):
    """
    Obtain planar IK solutions from ik.py.

    Expected planar(r, z) return formats:

        (solutions, reason)

    or:

        solutions

    Each solution must contain:
        (th3, th4)

    Mechanical limits and inverse kinematics remain owned by ik.py.
    """

    if r < R_MIN - 1e-6:
        return [], "carriage"

    result = planar(float(r), float(z))

    if (
        isinstance(result, tuple)
        and len(result) == 2
        and isinstance(result[1], str)
    ):
        solutions, reason = result
    else:
        solutions = result
        reason = ""

    if solutions is None:
        return [], reason or "reach"

    return list(solutions), reason


# ============================================================
# Geometry
# ============================================================

def tip_rz(th3, th4):
    """
    Return the tip radius and height in the arm plane.

    Must match fwd.py:

        r = L3*cos(th3) + L4*cos(th4) + L5
        z = L2 + L3*sin(th3) + L4*sin(th4) - L6
    """

    t3 = math.radians(th3)
    t4 = math.radians(th4)

    r = (
        L3 * math.cos(t3)
        + L4 * math.cos(t4)
        + L5
    )

    z = (
        L2
        + L3 * math.sin(t3)
        + L4 * math.sin(t4)
        - L6
    )

    return r, z


# ============================================================
# Safe lift calculation
# ============================================================

def rail_over_z(
    r,
    z_min=Z_SAFE,
    th4_target=TH4_RAIL_OVER,
):
    """
    Find a reachable lift height at radius r.

    Searches for a configuration with th4 near the preferred
    rail-over angle.
    """

    best_z = float(z_min)
    t4 = math.radians(th4_target)

    for th3_deg in np.linspace(
        LIM_TH3[0],
        LIM_TH3[1],
        191,
    ):

        t3 = math.radians(th3_deg)

        r_cand = (
            L3 * math.cos(t3)
            + L4 * math.cos(t4)
            + L5
        )

        if abs(r_cand - r) > 12.0:
            continue

        z_cand = (
            L2
            + L3 * math.sin(t3)
            + L4 * math.sin(t4)
            - L6
        )

        if z_cand <= best_z:
            continue

        solutions, _ = _planar_solutions(
            r,
            z_cand,
        )

        if solutions:
            best_z = float(z_cand)

    return best_z


def z_ceiling(r):
    """Find the highest reachable tip height at radius r."""

    z_max = L2 + L3 + L4 + L5 - L6 + 20.0

    for z in np.arange(
        z_max,
        -200.0,
        -1.0,
    ):

        solutions, _ = _planar_solutions(
            r,
            z,
        )

        if solutions:
            return float(z)

    return None


def lift_height(
    radii,
    z_min,
    th4_target=TH4_RAIL_OVER,
):
    """
    Calculate a safe lift height over the complete radial sweep.

    The selected height must be reachable at every sampled radius.
    """

    r_lo = min(radii)
    r_hi = max(radii)

    sampled_radii = np.linspace(
        r_lo,
        r_hi,
        20,
    )

    ceilings = [
        z_ceiling(r)
        for r in sampled_radii
    ]

    if any(c is None for c in ceilings):
        raise PlanError(
            "Cannot calculate a safe lift height: "
            "part of the required radial range is unreachable."
        )

    cap = min(ceilings) - Z_MARGIN

    if cap < z_min:
        raise PlanError(
            "Cannot find a safe lift height above "
            f"{z_min:.1f} mm within the reachable workspace."
        )

    preferred_height = rail_over_z(
        radii[0],
        z_min,
        th4_target,
    )

    selected_height = min(
        preferred_height,
        cap,
    )

    # Verify the selected height across the complete sweep.
    for r in sampled_radii:

        solutions, _ = _planar_solutions(
            r,
            selected_height,
        )

        if not solutions:
            raise PlanError(
                "The selected lift height is not reachable "
                f"at radius {r:.1f} mm."
            )

    return float(selected_height)


# ============================================================
# Trajectory functions
# ============================================================

def blend(s):
    """5th-order minimum-jerk blend."""

    return (
        10.0 * s**3
        - 15.0 * s**4
        + 6.0 * s**5
    )


def quintic(
    q0,
    qf,
    T,
    qdd0=0.0,
    qddf=0.0,
):
    """
    5th-order polynomial with zero initial/final velocity
    and specified initial/final acceleration.
    """

    d = qf - q0

    a = [
        q0,
        0.0,
        qdd0 / 2.0,

        (
            20.0 * d
            - (3.0 * qdd0 - qddf) * T**2
        ) / (2.0 * T**3),

        (
            -30.0 * d
            + (3.0 * qdd0 - 2.0 * qddf) * T**2
        ) / (2.0 * T**4),

        (
            12.0 * d
            - (qdd0 - qddf) * T**2
        ) / (2.0 * T**5),
    ]

    return lambda t: sum(
        c * t**i
        for i, c in enumerate(a)
    )


def _times(T):
    return np.linspace(
        0.0,
        T,
        max(2, math.ceil(T / DT) + 1),
    )


# ============================================================
# Segment
# ============================================================

class Segment:

    def __init__(
        self,
        name,
        goal,
        T,
        rows,
        gripper_open=None,
    ):
        self.name = name
        self.goal = goal
        self.T = float(T)

        self.rows = np.asarray(
            rows,
            dtype=float,
        )

        if (
            self.rows.ndim != 2
            or self.rows.shape[1] != 4
        ):
            raise PlanError(
                f"{name}: expected four joint columns."
            )

        self.ts = np.linspace(
            0.0,
            self.T,
            len(self.rows),
        )

        self.gripper_open = gripper_open

    def at(self, t):
        """Interpolate the four continuous motion axes."""

        return [
            float(
                np.interp(
                    t,
                    self.ts,
                    self.rows[:, k],
                )
            )
            for k in range(4)
        ]

    def end(self):
        return {
            k: float(v)
            for k, v in zip(K, self.rows[-1])
        }


# ============================================================
# Segment validation
# ============================================================

def _finish(seg, q):
    """
    Validate every sampled configuration in a segment.

    Checks:
        - Rail travel
        - Mechanical joint limits
        - Rail collision / keep-out
    """

    d1, th2, th3, th4 = seg.rows.T

    # Rail travel
    if (
        d1.min() < -1e-6
        or d1.max() > RAIL_D + 1e-6
    ):
        raise PlanError(
            f"{seg.name}: rail position leaves "
            f"0..{RAIL_D} mm."
        )

    # Mechanical joint limits
    bad_limits = (
        (th2 < LIM_TH2[0] - 1e-6)
        | (th2 > LIM_TH2[1] + 1e-6)
        | (th3 < LIM_TH3[0] - 1e-6)
        | (th3 > LIM_TH3[1] + 1e-6)
        | (th4 < LIM_TH4[0] - 1e-6)
        | (th4 > LIM_TH4[1] + 1e-6)
    )

    if bad_limits.any():

        idx = int(
            np.flatnonzero(bad_limits)[0]
        )

        raise PlanError(
            f"{seg.name}: mechanical joint limit exceeded "
            f"at t={seg.ts[idx]:.2f} s "
            f"(th2={th2[idx]:.1f}°, "
            f"th3={th3[idx]:.1f}°, "
            f"th4={th4[idx]:.1f}°)."
        )

    # Rail collision / keep-out
    bad = np.atleast_1d(
        intrudes(
            d1,
            th2,
            th3,
            th4,
            RAIL_D,
        )
    )

    if bad.any():

        idx = int(
            np.flatnonzero(bad)[0]
        )

        raise PlanError(
            f"{seg.name}: arm enters the rail keep-out "
            f"at t={seg.ts[idx]:.2f} s."
        )

    # Update continuous joints
    q.update(seg.end())

    # Update gripper state
    q["gripper_open"] = seg.gripper_open

    return seg


# ============================================================
# Arm-plane movement
# ============================================================

def seg_planar(
    name,
    goal,
    q,
    r1,
    z1,
    prefer_th4=None,
):
    """
    Move the tip through the arm plane.

    Uses:
        - Minimum-jerk task-space interpolation
        - Planar IK from ik.py
        - Nearest-solution selection for continuity
    """

    r0, z0 = tip_rz(
        q["th3"],
        q["th4"],
    )

    L = math.hypot(
        r1 - r0,
        z1 - z0,
    )

    if L < 1e-6:
        return None

    T = max(
        T_MIN,
        PEAK * L / V_ARM,
    )

    start_th4 = q["th4"]

    prev = (
        q["th3"],
        q["th4"],
    )

    rows = []

    for t in _times(T):

        s = blend(t / T)

        r = r0 + (r1 - r0) * s
        z = z0 + (z1 - z0) * s

        if r < R_MIN - 1e-6:
            raise PlanError(
                f"{name}: tip radius {r:.1f} mm "
                f"is below R_MIN={R_MIN}."
            )

        solutions, reason = _planar_solutions(
            r,
            z,
        )

        if not solutions:

            if reason == "limits":
                raise PlanError(
                    f"{name}: no planar IK solution within "
                    f"the mechanical limits at "
                    f"r={r:.1f}, z={z:.1f} mm."
                )

            raise PlanError(
                f"{name}: tip at r={r:.1f}, z={z:.1f} mm "
                "is outside planar reach."
            )

        if prefer_th4 is not None:

            target_th4 = (
                start_th4
                + (prefer_th4 - start_th4) * s
            )

            selected = min(
                solutions,
                key=lambda a: (
                    abs(a[1] - target_th4)
                    + 0.05 * abs(a[0] - prev[0])
                    + 0.05 * abs(a[1] - prev[1])
                ),
            )

        else:

            selected = min(
                solutions,
                key=lambda a: (
                    abs(a[0] - prev[0])
                    + abs(a[1] - prev[1])
                ),
            )

        prev = (
            float(selected[0]),
            float(selected[1]),
        )

        rows.append([
            q["d1"],
            q["th2"],
            prev[0],
            prev[1],
        ])

    seg = Segment(
        name,
        goal,
        T,
        rows,
        gripper_open=q["gripper_open"],
    )

    try:
        return _finish(seg, q)

    except PlanError:

        if prefer_th4 is None:
            raise

        # Retry without the preferred th4 angle.
        prev = (
            q["th3"],
            q["th4"],
        )

        fallback_rows = []

        for t in _times(T):

            s = blend(t / T)

            r = r0 + (r1 - r0) * s
            z = z0 + (z1 - z0) * s

            solutions, _ = _planar_solutions(
                r,
                z,
            )

            if not solutions:
                raise PlanError(
                    f"{name}: fallback planar IK failed."
                )

            selected = min(
                solutions,
                key=lambda a: (
                    abs(a[0] - prev[0])
                    + abs(a[1] - prev[1])
                ),
            )

            prev = (
                float(selected[0]),
                float(selected[1]),
            )

            fallback_rows.append([
                q["d1"],
                q["th2"],
                prev[0],
                prev[1],
            ])

        return _finish(
            Segment(
                name,
                goal,
                T,
                fallback_rows,
                gripper_open=q["gripper_open"],
            ),
            q,
        )


# ============================================================
# Rail + yaw movement
# ============================================================

# ============================================================
# Sequential rail then yaw movement
# ============================================================

def seg_rail_yaw(
    name,
    goal,
    q,
    d1_f,
    th2_f,
):
    """Move rail first, then rotate yaw."""

    segments = []

    dd = d1_f - q["d1"]
    dq = th2_f - q["th2"]

    # --------------------------------------------------------
    # 1. Move rail while keeping yaw fixed
    # --------------------------------------------------------

    if abs(dd) >= 1e-6:

        T_rail = max(
            T_MIN,
            PEAK * abs(dd) / V_RAIL,
        )

        rows = [
            [
                q["d1"] + dd * blend(t / T_rail),
                q["th2"],
                q["th3"],
                q["th4"],
            ]
            for t in _times(T_rail)
        ]

        segments.append(
            _finish(
                Segment(
                    f"{name} - rail",
                    goal,
                    T_rail,
                    rows,
                    gripper_open=q["gripper_open"],
                ),
                q,
            )
        )

    # --------------------------------------------------------
    # 2. Rotate yaw while keeping rail fixed
    # --------------------------------------------------------

    if abs(dq) >= 1e-6:

        T_yaw = max(
            T_MIN,
            PEAK * abs(dq) / W_YAW,
        )

        yaw = quintic(
            q["th2"],
            th2_f,
            T_yaw,
            YAW_QDD0,
            YAW_QDDF,
        )

        rows = [
            [
                q["d1"],
                yaw(t),
                q["th3"],
                q["th4"],
            ]
            for t in _times(T_yaw)
        ]

        segments.append(
            _finish(
                Segment(
                    f"{name} - base",
                    goal,
                    T_yaw,
                    rows,
                    gripper_open=q["gripper_open"],
                ),
                q,
            )
        )

    return segments


# ============================================================
# Binary gripper
# ============================================================

def seg_gripper(
    name,
    goal,
    q,
    target_open,
):
    """
    Discrete gripper command.

    True  -> OPEN
    False -> CLOSE

    The state changes at the beginning of this segment.
    The segment then waits T_JAW seconds.
    """

    if not isinstance(
        target_open,
        (bool, np.bool_),
    ):
        raise PlanError(
            f"{name}: target_open must be True or False."
        )

    target_open = bool(target_open)

    if q["gripper_open"] is target_open:
        return None

    rows = [
        [
            q["d1"],
            q["th2"],
            q["th3"],
            q["th4"],
        ]
        for _ in _times(T_JAW)
    ]

    return _finish(
        Segment(
            name,
            goal,
            T_JAW,
            rows,
            gripper_open=target_open,
        ),
        q,
    )


# ============================================================
# Reach configuration search
# ============================================================

def aim_options(x, y, z, label):
    """
    Find possible rail/yaw configurations for a target.

    Coordinate convention from fwd.py:

        x - d1 = r*cos(th2)
        y     = r*sin(th2)

    Therefore:

        th2 = atan2(y, x-d1)

    Returns:
        [(d1, th2, r), ...]
    """

    if x < 0.0:
        raise PlanError(
            f"{label}: x={x:.1f} mm is outside the "
            "reachable rail coordinate range."
        )

    d_first = min(
        x,
        float(RAIL_D),
    )

    candidates = (
        [d_first]
        + list(
            np.linspace(
                d_first,
                0.0,
                N_SCAN,
            )[1:]
        )
    )

    found = []

    for d1 in candidates:

        dx = x - d1

        # With th2 limited to -90..90 degrees,
        # the arm must point into the positive radial half-plane.
        if dx < -1e-6:
            continue

        th2 = float(
            math.degrees(
                math.atan2(y, dx)
            )
        )

        if not LIM_TH2[0] <= th2 <= LIM_TH2[1]:
            continue

        r = float(
            math.hypot(dx, y)
        )

        if r < R_MIN - 1e-6:
            continue

        solutions, _ = _planar_solutions(
            r,
            z,
        )

        if not solutions:
            continue

        # Keep only configurations that do not collide with the rail.
        safe_solution = any(
            not arm_intrudes(
                d1,
                th2,
                th3,
                th4,
            )
            for th3, th4 in solutions
        )

        if safe_solution:
            found.append((
                float(d1),
                th2,
                r,
            ))

    if not found:
        raise PlanError(
            f"{label}: ({x:.1f}, {y:.1f}, {z:.1f}) mm "
            "is outside the workspace "
            "(reach, mechanical limits, R_MIN or rail keep-out)."
        )

    if len(found) > MAX_OPTIONS:

        indices = np.unique(
            np.linspace(
                0,
                len(found) - 1,
                MAX_OPTIONS,
            ).round().astype(int)
        )

        found = [
            found[i]
            for i in indices
        ]

    return found


# ============================================================
# Plan
# ============================================================

class Plan:

    def __init__(
        self,
        segs,
        pick,
        place,
    ):
        self.segs = [
            s for s in segs
            if s is not None
        ]

        self.t0s = np.cumsum(
            [0.0] + [
                s.T for s in self.segs
            ]
        )[:-1]

        self.T = float(
            sum(
                s.T for s in self.segs
            )
        )

        self.pick = pick
        self.place = place

    def at(self, t):
        """
        Return:
            (state, segment)

        State:
            d1
            th2
            th3
            th4
            gripper_open
        """

        if not self.segs:
            raise PlanError(
                "The plan contains no segments."
            )

        t = min(
            max(float(t), 0.0),
            self.T,
        )

        for seg, t0 in zip(
            self.segs,
            self.t0s,
        ):

            if t < t0 + seg.T:
                break

        else:
            seg = self.segs[-1]
            t0 = self.t0s[-1]

        values = seg.at(
            min(
                max(t - t0, 0.0),
                seg.T,
            )
        )

        state = {
            k: x
            for k, x in zip(K, values)
        }

        state["gripper_open"] = seg.gripper_open

        return state, seg

    def summary(self):
        return [
            (s.name, s.T)
            for s in self.segs
        ]

    def sample(self, dt=0.1):
        """Return (time, state, segment name) samples."""

        if dt <= 0:
            raise ValueError(
                "dt must be positive."
            )

        result = []

        for t in np.arange(
            0.0,
            self.T + 1e-9,
            dt,
        ):

            state, seg = self.at(t)

            result.append((
                float(t),
                state,
                seg.name,
            ))

        return result


# ============================================================
# Plan construction
# ============================================================

def _build(
    start,
    pick,
    place,
    aim_p,
    aim_q,
):

    q = {
        k: float(start[k])
        for k in K
    }

    gripper_open = start.get(
        "gripper_open",
        None,
    )

    if gripper_open is not None:

        if not isinstance(
            gripper_open,
            (bool, np.bool_),
        ):
            raise PlanError(
                "gripper_open must be True, False or None."
            )

        gripper_open = bool(gripper_open)

    q["gripper_open"] = gripper_open

    px = float(pick["x"])
    qx = float(place["x"])

    d1p, th2p, rp = aim_p
    d1q, th2q, rq = aim_q

    zp = float(pick["z"])
    zq = float(place.get("z", Z_SAFE))

    r0, z0 = tip_rz(
        q["th3"],
        q["th4"],
    )

    z_over = lift_height(
        [r0, rp, rq],
        max(z0, Z_SAFE),
        TH4_RAIL_OVER,
    )

    z_carry = max(
        z_over,
        zq if qx <= RAIL_D else z_over,
    )

    segs = []

    # 1. Lift arm
    segs.append(
        seg_planar(
            "1 lift arm",
            "pick",
            q,
            r0,
            z_over,
            prefer_th4=TH4_RAIL_OVER,
        )
    )

    # 1b. Extend arm for rail end
    if px > RAIL_D:

        segs.append(
            seg_planar(
                "1b extend arm for rail end",
                "pick",
                q,
                rp,
                z_over,
                prefer_th4=TH4_RAIL_OVER,
            )
        )

    segs.extend(
        seg_rail_yaw(
            "2 move to pick",
            "pick",
            q,
            d1p,
            th2p,
        )
    )

    # 3. Reach over object
    segs.append(
        seg_planar(
            "3 reach over object",
            "pick",
            q,
            rp,
            z_over,
        )
    )

    # 4. Open gripper
    segs.append(
        seg_gripper(
            "4 open gripper",
            "pick",
            q,
            True,
        )
    )

    # 5. Descend to object
    segs.append(
        seg_planar(
            "5 descend to object",
            "pick",
            q,
            rp,
            zp,
        )
    )

    # 6. Close gripper
    segs.append(
        seg_gripper(
            "6 close gripper",
            "pick",
            q,
            False,
        )
    )

    # 7. Carry to place radius
    segs.append(
        seg_planar(
            "7 carry to place radius",
            "place",
            q,
            rq,
            z_carry,
            prefer_th4=TH4_RAIL_OVER,
        )
    )

    # 7b. Extend arm for rail end
    if qx > RAIL_D:

        segs.append(
            seg_planar(
                "7b extend arm for rail end",
                "place",
                q,
                rq,
                z_carry,
                prefer_th4=TH4_RAIL_OVER,
            )
        )

    segs.extend(
        seg_rail_yaw(
            "8 move to place",
            "place",
            q,
            d1q,
            th2q,
        )
    )

    # 8b. Adjust Z at place
    if abs(zq - z_carry) > 1e-6:

        segs.append(
            seg_planar(
                "8b adjust Z at place",
                "place",
                q,
                rq,
                zq,
            )
        )

    # 9. Open gripper (drop)
    segs.append(
        seg_gripper(
            "9 open gripper (drop)",
            "place",
            q,
            True,
        )
    )

    return Plan(
        segs,
        {
            "x": px,
            "y": float(pick["y"]),
            "z": zp,
        },
        {
            "x": qx,
            "y": float(place["y"]),
            "z": zq,
        },
    )


# ============================================================
# Public API
# ============================================================

def plan_pick_place(
    start,
    pick,
    place,
):
    """
    start:
        {
            "d1": ...,
            "th2": ...,
            "th3": ...,
            "th4": ...,
            "gripper_open": True / False / None
        }

    pick:
        {
            "x": ...,
            "y": ...,
            "z": ...
        }

    place:
        {
            "x": ...,
            "y": ...,
            "z": ...       # optional
        }

    All coordinates are in mm.
    """

    # Validate start joints.
    for k in K:

        if k not in start:
            raise PlanError(
                f"Missing start joint: {k}"
            )

        if not math.isfinite(
            float(start[k])
        ):
            raise PlanError(
                f"Invalid start joint value: {k}"
            )

    validate_configuration(
        float(start["d1"]),
        float(start["th2"]),
        float(start["th3"]),
        float(start["th4"]),
        "Starting configuration",
    )

    # Validate gripper state.
    gripper_open = start.get(
        "gripper_open",
        None,
    )

    if (
        gripper_open is not None
        and not isinstance(
            gripper_open,
            (bool, np.bool_),
        )
    ):
        raise PlanError(
            "gripper_open must be True, False or None."
        )

    # Read target coordinates.
    try:
        px = float(pick["x"])
        py = float(pick["y"])
        pz = float(pick["z"])

        qx = float(place["x"])
        qy = float(place["y"])

        zq = float(
            place.get("z", Z_SAFE)
        )

    except (KeyError, TypeError, ValueError) as e:
        raise PlanError(
            f"Invalid pick/place target: {e}"
        ) from e

    if not all(
        math.isfinite(v)
        for v in (
            px,
            py,
            pz,
            qx,
            qy,
            zq,
        )
    ):
        raise PlanError(
            "Pick/place coordinates must be finite."
        )

    # Find valid reach configurations.
    opts_p = aim_options(
        px,
        py,
        pz,
        "pick",
    )

    opts_q = aim_options(
        qx,
        qy,
        zq,
        "place",
    )

    first_err = None

    for ap in opts_p:

        for aq in opts_q:

            try:
                return _build(
                    start,
                    pick,
                    place,
                    ap,
                    aq,
                )

            except PlanError as e:

                if first_err is None:
                    first_err = e

    if first_err is not None:
        raise first_err

    raise PlanError(
        "No valid pick-and-place trajectory found."
    )