import numpy as np
from fwd import fk, pose, L2, L3, L4, L5, L6
from safety import intrudes

RAIL_D = 835                     # rail length d (d1 range is 0..RAIL_D)

# servo limits in degrees
LIM_TH2 = (0.0, 180.0)
LIM_TH3 = (25.0, 135.0)             # measured from horizontal (min lowered from 30 so the tip reaches the ground out to R ~ 313)
LIM_TH4 = (0.0, 75.0)             # measured from horizontal (+ = forearm pointing down); max raised from 65 to reach the ground at R = 100
SUM_LIM = (10.0, 160.0)             # allowed th3 + th4 (internal elbow angle 20..170 deg); max raised from 145 to reach the ground at R = 100
R_MIN = 87.6                        # carriage clearance: minimum horizontal reach of the tip (same unit as links)
LIM_TH6 = (-180.0, 180.0)           # set to your wrist servo range


class IKError(Exception):
    pass


def wrap_deg(a):
    """Wrap an angle to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def in_lim(v, lim, tol=1e-6):
    return lim[0] - tol <= v <= lim[1] + tol


def arm_intrudes(d1, th2, th3, th4):
    """True if the arm in this pose enters the rail no-go zone (angles in degrees)."""
    return bool(intrudes(d1, th2, th3, th4, RAIL_D))


def pitch_ok(th3, th4, tol=1e-6):
    """th3/th4 inside their limits and the elbow angle inside SUM_LIM."""
    return (in_lim(th3, LIM_TH3) and in_lim(th4, LIM_TH4) and
            SUM_LIM[0] - tol <= th3 + th4 <= SUM_LIM[1] + tol)


def planar(r, z):
    """Elbow solutions inside the limits. Returns (list of (th3, th4) in deg, reason)."""
    if r < R_MIN - 1e-6:
        return [], "carriage"
    rp = r - L5
    zp = z - L2 + L6
    R = np.hypot(rp, zp)
    if R < 1e-9:
        return [], "reach"
    K = (rp**2 + zp**2 + L4**2 - L3**2) / (2 * L4)
    c = K / R
    if abs(c) > 1:
        return [], "reach"
    delta_ang = np.arctan2(zp, rp)
    sols = []
    for s in (+1, -1):
        th4 = -delta_ang + s * np.arccos(c)
        th3 = np.arctan2(zp + L4 * np.sin(th4), rp - L4 * np.cos(th4))
        th3d = wrap_deg(np.degrees(th3))
        th4d = wrap_deg(np.degrees(th4))
        if pitch_ok(th3d, th4d):
            sols.append((th3d, th4d))
    return (sols, "") if sols else ([], "limits")


def ik(x, y, z, psi, prefer=None, n_scan=200):
    """
    Target tip position (x, y, z) and tool yaw psi in degrees.
    The slider goes under the target first. If that fails (out of reach, limits, or the arm would
    cross the rail zone), the slider is moved toward x = 0 in n_scan steps and the yaw takes up
    the difference, using the first slider position that gives a valid, rail-safe solution.
    prefer: optional (th3, th4) in degrees to pick between two valid elbows.
    """
    if x < 0:
        raise IKError("x < 0: needs negative yaw, outside the workspace")

    d_first = min(x, RAIL_D)
    candidates = [d_first] + list(np.linspace(d_first, 0.0, n_scan)[1:])
    why = set()

    for d1 in candidates:
        delta = max(x - d1, 0.0)
        th2 = float(np.degrees(np.arctan2(delta, y)))      # 0 if y>0 on the rail, 180 if y<0
        if not in_lim(th2, LIM_TH2):
            why.add("yaw")
            continue
        r = float(np.hypot(delta, y))
        sols, w = planar(r, z)
        if not sols:
            why.add(w)
            continue
        th6 = wrap_deg(-th2 - psi)
        if not in_lim(th6, LIM_TH6):
            why.add("wrist")
            continue
        free = [s for s in sols if not arm_intrudes(d1, th2, s[0], s[1])]
        if not free:
            why.add("rail")
            continue
        if prefer is not None and len(free) > 1:
            free.sort(key=lambda t: abs(t[0] - prefer[0]) + abs(t[1] - prefer[1]))
        th3d, th4d = free[0]
        return dict(d1=float(d1), th2=th2, th3=th3d, th4=th4d, th6=th6)

    if "rail" in why:
        raise IKError("reachable, but every solution crosses the rail no-go zone")
    if "limits" in why:
        raise IKError("reachable, but both elbows violate the th3/th4/elbow-angle limits")
    if "carriage" in why:
        raise IKError(f"tip would be closer than R_MIN = {R_MIN} to the yaw axis (carriage clearance)")
    if "wrist" in why:
        raise IKError("th6 outside the wrist limits")
    if "yaw" in why:
        raise IKError("th2 outside the yaw limits")
    raise IKError("out of reach")


def round_trip(q, label):
    """q = (d1, th2, th3, th4, th6). FK -> target -> IK -> FK again."""
    p, psi = pose(fk(*q))
    try:
        s = ik(p[0], p[1], p[2], psi, prefer=(q[2], q[3]))
    except IKError as e:
        print(f"{label}: IK failed: {e}")
        return
    p2, psi2 = pose(fk(s["d1"], s["th2"], s["th3"], s["th4"], s["th6"]))
    print(label)
    print("  target   :", np.round(p, 3), " psi:", round(psi, 3))
    print("  IK result:", {k: round(float(v), 3) for k, v in s.items()})
    print(f"  FK(IK) position error: {np.linalg.norm(p - p2):.2e}   "
          f"yaw error: {abs(wrap_deg(psi - psi2)):.2e} deg")


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    round_trip((120.0, 0.0, 60.0, 20.0, -10.0), "Case 1: on the rail")
    round_trip((RAIL_D, 35.0, 70.0, 10.0, 25.0), "Case 2: past the rail end")
    round_trip((150.0, 180.0, 55.0, 30.0, 0.0), "Behind the rail")

    # a target low over the rail: must be rejected, not solved through the rail zone
    for tgt in [(150.0, 0.0, 10.0, 0.0), (-10, 100, 0, 0), (100, 1000, 0, 0)]:
        try:
            print(tgt, "->", ik(*tgt))
        except IKError as e:
            print(f"target {tgt}: {e}")