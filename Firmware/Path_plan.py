"""Pick-and-place path plan: rail + yaw, arm1/arm2 in the arm plane, gripper.

  1 lift arm                 arm1/arm2 up to a safe height above the rail zone (task space, tip r constant)
  1b extend arm for rail end (if pick x > RAIL_D) extend arm in (r, z) before rail+yaw to 90 deg
  2 rail + yaw to pick       rail and yaw move together until the arm is aligned with the pick point
  3 reach over object        arm1/arm2 move along r (tip height constant) until the gripper is above the point
  4 open gripper
  5 descend to object        arm1/arm2 move along z down to the pick point
  6 close gripper
  7 carry                    arm1/arm2 move in the arm plane to the place point's radius (mirrored onto the
                             side the arm is on: radius = |y|) and height
  7b extend arm for rail end (if place x > RAIL_D) extend arm in (r, z) before rail+yaw to 90 deg
  8 rail + yaw to place      rail and yaw move together until the tip is over the place point
  8b adjust Z at place       (if place x > RAIL_D and z != z_carry) move along z to place height
  9 open gripper (drop)

Yaw (th2) is a 5th-order joint polynomial q = a0 + a1 t + ... + a5 t^5 (q' = 0 at both ends, end accelerations
YAW_QDD0 / YAW_QDDF). The rail uses the 10 s^3 - 15 s^4 + 6 s^5 blend and arm1/arm2 use the same blend in task
space P = P0 + (Pf - P0) * blend, then the planar IK from ik.py. All limits, R_MIN and the rail keep-out from
ik.py / safety.py are checked on every sample of the plan before it is accepted.

Plan.at(t) -> (state, segment) with state = {d1, th2, th3, th4, th6, jaw} (jaw is None until it is first commanded).
"""
import math

import numpy as np

from fwd import L3, L4, L5, L2, L6
from ik import planar, LIM_TH6, LIM_TH2, LIM_TH3, LIM_TH4, SUM_LIM, RAIL_D, R_MIN
from safety import intrudes

# ---- tunables (mm, deg, s) ----
Z_SAFE = 140.0          # minimum tip height held while crossing over the rail zone
TH4_RAIL_OVER = -20.0   # desired th4 (-20 deg -> ARM2 = 110 deg) when lifting/moving over the rail
R_ALIGN_Y0 = 200.0      # arm radius used for points on the rail line (y = 0): the rail stops at x - this
Y_ZERO_TOL = 1.0        # |y| below this counts as y = 0
YAW_PLUS_Y, YAW_AXIS, YAW_MINUS_Y = 0.0, 90.0, 180.0   # th2 for y > 0, y = 0, y < 0 (as fwd.py / ik.py)
V_ARM = 80.0            # mm/s    peak tip speed, arm moves
V_RAIL = 150.0          # mm/s    peak rail speed
W_YAW = 60.0            # deg/s   peak yaw speed
T_MIN = 0.5             # s       shortest move
JAW_OPEN, JAW_CLOSE = 0.0, 140.0    # logical jaw state markers (0 open, 140 closed)
T_JAW = 1.0             # s       time allowed for the gripper to open / close
YAW_QDD0 = 0.0          # deg/s^2 yaw acceleration at the start / end of a move. 0 keeps acceleration continuous
YAW_QDDF = 0.0          #         with the rest before and after it (the minimum-jerk choice)
DT = 0.02               # s       plan sample spacing
PEAK = 1.875            # peak speed / mean speed of the blend (used to turn a speed limit into a duration)
K = ("d1", "th2", "th3", "th4", "th6", "jaw")


class PlanError(Exception):
    pass


def tip_rz(th3, th4):
    t3, t4 = math.radians(th3), math.radians(th4)
    return L3 * math.cos(t3) + L4 * math.cos(t4) + L5, L2 + L3 * math.sin(t3) - L4 * math.sin(t4) - L6


def rail_over_z(r, z_min=Z_SAFE, th4_target=TH4_RAIL_OVER):
    """Return lift height z >= z_min that allows th4 near th4_target at radius r when valid."""
    best_z = z_min
    t4 = math.radians(th4_target)
    for th3_deg in np.linspace(LIM_TH3[0], LIM_TH3[1], 281):
        if not (SUM_LIM[0] <= th3_deg + th4_target <= SUM_LIM[1]):
            continue
        t3 = math.radians(th3_deg)
        r_cand = L3 * math.cos(t3) + L4 * math.cos(t4) + L5
        if abs(r_cand - r) <= 12.0:
            z_cand = L2 + L3 * math.sin(t3) - L4 * math.sin(t4) - L6
            if z_cand > best_z and planar(r, z_cand)[0]:
                best_z = float(z_cand)
    return best_z


def blend(s):
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def quintic(q0, qf, T, qdd0=0.0, qddf=0.0):
    """q(t) = a0 + a1 t + ... + a5 t^5 with q(0) = q0, q'(0) = 0, q''(0) = qdd0, q(T) = qf, q'(T) = 0, q''(T) = qddf."""
    d = qf - q0
    a = [
        q0,
        0.0,
        qdd0 / 2.0,
        (20.0 * d - (3.0 * qdd0 - qddf) * T**2) / (2.0 * T**3),
        (-30.0 * d + (3.0 * qdd0 - 2.0 * qddf) * T**2) / (2.0 * T**4),
        (12.0 * d - (qdd0 - qddf) * T**2) / (2.0 * T**5),
    ]
    return lambda t: sum(c * t**i for i, c in enumerate(a))


class Segment:
    def __init__(self, name, goal, T, rows):
        self.name, self.goal, self.T = name, goal, T
        self.rows = np.array(rows, float)
        self.ts = np.linspace(0.0, T, len(rows))

    def at(self, t):
        return [float(np.interp(t, self.ts, self.rows[:, k])) for k in range(6)]

    def end(self):
        return {k: (None if math.isnan(v) else float(v)) for k, v in zip(K, self.rows[-1])}


def _times(T):
    return np.linspace(0.0, T, max(2, math.ceil(T / DT) + 1))


def _jaw(q):
    return float("nan") if q["jaw"] is None else q["jaw"]


def _finish(seg, q):
    d1, th2, th3, th4, th6 = seg.rows[:, :5].T
    if d1.min() < -1e-6 or d1.max() > RAIL_D + 1e-6:
        raise PlanError(f"{seg.name}: rail position leaves 0..{RAIL_D} mm")
    if th2.min() < LIM_TH2[0] - 1e-6 or th2.max() > LIM_TH2[1] + 1e-6:
        raise PlanError(f"{seg.name}: yaw leaves {LIM_TH2}")
    if th6.min() < LIM_TH6[0] - 1e-6 or th6.max() > LIM_TH6[1] + 1e-6:
        raise PlanError(f"{seg.name}: wrist leaves {LIM_TH6}")
    bad = np.atleast_1d(intrudes(d1, th2, th3, th4, RAIL_D))
    if bad.any():
        raise PlanError(f"{seg.name}: arm enters the rail keep-out at t = {seg.ts[int(bad.argmax())]:.2f} s")
    q.update(seg.end())
    return seg


def seg_planar(name, goal, q, r1, z1, prefer_th4=None):
    """Tip from its current (r, z) to (r1, z1) in the arm plane: 5th-order blend in task space + planar IK."""
    r0, z0 = tip_rz(q["th3"], q["th4"])
    L = math.hypot(r1 - r0, z1 - z0)
    if L < 1e-6:
        return None
    T = max(T_MIN, PEAK * L / V_ARM)
    start_th4 = q["th4"]
    prev, rows = (q["th3"], q["th4"]), []
    for t in _times(T):
        s = blend(t / T)
        r, z = r0 + (r1 - r0) * s, z0 + (z1 - z0) * s
        if r < R_MIN - 1e-6:
            raise PlanError(f"{name}: tip radius {r:.0f} mm is below R_MIN = {R_MIN}")
        sols, why = planar(r, z)
        if not sols:
            raise PlanError(
                f"{name}: tip at r = {r:.0f}, z = {z:.0f} is "
                + ("out of reach" if why == "reach" else "outside the th3/th4 limits")
            )
        if prefer_th4 is not None:
            tgt_th4 = start_th4 + (prefer_th4 - start_th4) * s
            prev = min(sols, key=lambda a: abs(a[1] - tgt_th4) + 0.05 * abs(a[0] - prev[0]))
        else:
            prev = min(sols, key=lambda a: abs(a[0] - prev[0]) + abs(a[1] - prev[1]))
        rows.append([q["d1"], q["th2"], prev[0], prev[1], q["th6"], _jaw(q)])
    try:
        return _finish(Segment(name, goal, T, rows), q)
    except PlanError:
        if prefer_th4 is None:
            raise
        prev, fallback_rows = (q["th3"], q["th4"]), []
        for t in _times(T):
            s = blend(t / T)
            r, z = r0 + (r1 - r0) * s, z0 + (z1 - z0) * s
            sols, _ = planar(r, z)
            prev = min(sols, key=lambda a: abs(a[0] - prev[0]) + abs(a[1] - prev[1]))
            fallback_rows.append([q["d1"], q["th2"], prev[0], prev[1], q["th6"], _jaw(q)])
        return _finish(Segment(name, goal, T, fallback_rows), q)


def seg_rail_yaw(name, goal, q, d1_f, th2_f):
    """Rail (blend) and yaw (5th-order joint polynomial) move together and arrive together."""
    dd, dq = d1_f - q["d1"], th2_f - q["th2"]
    if abs(dd) < 1e-6 and abs(dq) < 1e-6:
        return None
    T = max(T_MIN, PEAK * abs(dd) / V_RAIL, PEAK * abs(dq) / W_YAW)
    yaw = quintic(q["th2"], th2_f, T, YAW_QDD0, YAW_QDDF)
    rows = [[q["d1"] + dd * blend(t / T), yaw(t), q["th3"], q["th4"], q["th6"], _jaw(q)] for t in _times(T)]
    return _finish(Segment(name, goal, T, rows), q)


def seg_jaw(name, goal, q, target):
    j0 = q["jaw"]
    if j0 == target:
        return None
    rows = [
        [q["d1"], q["th2"], q["th3"], q["th4"], q["th6"],
         target if j0 is None else j0 + (target - j0) * blend(t / T_JAW)]
        for t in _times(T_JAW)
    ]
    return _finish(Segment(name, goal, T_JAW, rows), q)


def aim(x, y, label):
    """(rail d1, yaw th2, arm radius r) that put the arm over (x, y): three yaw positions only."""
    max_reach = L3 + L4 + L5
    if x > RAIL_D:
        if not 0.0 <= x <= RAIL_D + max_reach:
            raise PlanError(f"{label}: x = {x:.0f} is beyond reach ({RAIL_D + max_reach:.0f} mm)")
        d1 = float(RAIL_D)
        th2 = YAW_AXIS  # 90 deg along +X when rail is at its end limit
        r = float(x - RAIL_D)
    elif abs(y) < Y_ZERO_TOL:
        if x < 0.0:
            raise PlanError(f"{label}: x = {x:.0f} is outside the rail (0..{RAIL_D})")
        d1 = min(max(x - R_ALIGN_Y0, 0.0), RAIL_D)
        th2, r = YAW_AXIS, x - d1
    else:
        if x < 0.0:
            raise PlanError(f"{label}: x = {x:.0f} is outside the rail (0..{RAIL_D})")
        d1, th2, r = x, (YAW_PLUS_Y if y > 0 else YAW_MINUS_Y), abs(y)
    if not R_MIN <= r <= max_reach:
        raise PlanError(f"{label}: needs an arm radius of {r:.0f} mm, allowed {R_MIN}..{max_reach:.0f}")
    return d1, th2, r


class Plan:
    def __init__(self, segs, pick, place):
        self.segs = [s for s in segs if s is not None]
        self.t0s = np.cumsum([0.0] + [s.T for s in self.segs])[:-1]
        self.T = float(sum(s.T for s in self.segs))
        self.pick, self.place = pick, place

    def at(self, t):
        for seg, t0 in zip(self.segs, self.t0s):
            if t < t0 + seg.T:
                break
        v = seg.at(min(max(t - t0, 0.0), seg.T))
        return {k: (None if math.isnan(x) else x) for k, x in zip(K, v)}, seg

    def summary(self):
        return [(s.name, s.T) for s in self.segs]

    def sample(self, dt=0.1):
        """[(t, state, segment name)] for streaming or for a controller-side waypoint buffer."""
        return [(float(t), *(lambda r: (r[0], r[1].name))(self.at(t))) for t in np.arange(0.0, self.T + 1e-9, dt)]


def plan_pick_place(start, pick, place):
    """start: {d1, th2, th3, th4, th6, jaw (None if unknown)}; pick {x, y, z}; place {x, y[, z]} (mm)."""
    q = {k: start.get(k) for k in K}
    px, py = float(pick["x"]), float(pick["y"])
    qx, qy = float(place["x"]), float(place["y"])
    d1p, th2p, rp = aim(px, py, "pick")
    d1q, th2q, rq = aim(qx, qy, "place")
    zp, zq = float(pick["z"]), float(place.get("z", Z_SAFE))
    r0, z0 = tip_rz(q["th3"], q["th4"])
    z_over = rail_over_z(r0, max(z0, Z_SAFE), TH4_RAIL_OVER)
    z_carry = max(z_over, zq if qx <= RAIL_D else z_over)

    segs = [
        seg_planar("1 lift arm", "pick", q, r0, z_over, prefer_th4=TH4_RAIL_OVER),
    ]
    if px > RAIL_D:
        segs.append(seg_planar("1b extend arm for rail end", "pick", q, rp, z_over, prefer_th4=TH4_RAIL_OVER))
    segs += [
        seg_rail_yaw("2 rail + yaw to pick", "pick", q, d1p, th2p),
        seg_planar("3 reach over object", "pick", q, rp, z_over),
        seg_jaw("4 open gripper", "pick", q, JAW_OPEN),
        seg_planar("5 descend to object", "pick", q, rp, zp),
        seg_jaw("6 close gripper", "pick", q, JAW_CLOSE),
        seg_planar("7 carry to place radius", "place", q, rq, z_carry, prefer_th4=TH4_RAIL_OVER),
    ]
    if qx > RAIL_D:
        segs.append(seg_planar("7b extend arm for rail end", "place", q, rq, z_carry, prefer_th4=TH4_RAIL_OVER))
    segs += [
        seg_rail_yaw("8 rail + yaw to place", "place", q, d1q, th2q),
    ]
    if abs(zq - z_carry) > 1e-6:
        segs.append(seg_planar("8b adjust Z at place", "place", q, rq, zq))
    segs.append(seg_jaw("9 open gripper (drop)", "place", q, JAW_OPEN))

    return Plan(segs, {"x": px, "y": py, "z": zp}, {"x": qx, "y": qy, "z": zq})