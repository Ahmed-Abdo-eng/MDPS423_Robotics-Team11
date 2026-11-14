import numpy as np
from fwd import fk, pose, L2, L3, L4, L5, L6   # FK and link lengths come from fwd.py

RAIL_D = 835.0                      # rail length d (d1 range is 0..RAIL_D)

# servo limits in degrees
LIM_TH2 = (0.0, 180.0)              # measured from rail axis, 0 = out of page, 90 = along rail, 180 = into page
LIM_TH3 = (45.0, 90.0)              # measured from horizontal arm1
LIM_TH4 = (0.0, 45.0)               # measured from horizontal and reversed arm2
LIM_TH6 = (-180, 180.0)           # set to your wrist servo range 


class IKError(Exception):
    pass


def wrap_deg(a):
    """Wrap an angle to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def in_lim(v, lim, tol=1e-6):
    return lim[0] - tol <= v <= lim[1] + tol


def ik(x, y, z, psi, prefer=None):
    """
    Target tip position (x, y, z) and tool yaw psi in degrees.
    prefer: optional (th3, th4) in degrees, used to pick between two valid elbows.
    Returns dict of d1, th2, th3, th4, th6 (angles in degrees).
    """
    if x < 0:
        raise IKError("x < 0: needs negative yaw, outside the workspace")

    # Step 1: slider and yaw
    d1 = min(x, RAIL_D)
    delta = max(x - d1, 0.0)
    th2 = np.degrees(np.arctan2(delta, y))      # 0 if y>0 on the rail, 180 if y<0
    r = np.hypot(delta, y)
    if not in_lim(th2, LIM_TH2):
        raise IKError(f"th2 = {th2:.1f} deg outside limits")

    # Step 2: planar part (position analysis)
    rp = r - L5
    zp = z - L2 + L6
    R = np.hypot(rp, zp)
    if R < 1e-9:
        raise IKError("target is on the pitch axis, th3/th4 undefined")
    K = (rp**2 + zp**2 + L4**2 - L3**2) / (2 * L4)
    c = K / R
    if abs(c) > 1:
        raise IKError("out of reach (|K/R| > 1)")

    delta_ang = np.arctan2(zp, rp)
    sols = []
    for s in (+1, -1):
        th4 = -delta_ang + s * np.arccos(c)
        th3 = np.arctan2(zp + L4 * np.sin(th4), rp - L4 * np.cos(th4))
        th3d = wrap_deg(np.degrees(th3))
        th4d = wrap_deg(np.degrees(th4))
        if in_lim(th3d, LIM_TH3) and in_lim(th4d, LIM_TH4):
            sols.append((th3d, th4d))
    if not sols:
        raise IKError("reachable, but both elbows violate th3/th4 limits")

    if prefer is not None and len(sols) > 1:
        sols.sort(key=lambda t: abs(t[0] - prefer[0]) + abs(t[1] - prefer[1]))
    th3d, th4d = sols[0]

    # Step 3: wrist
    th6 = wrap_deg(-th2 - psi)
    if not in_lim(th6, LIM_TH6):
        raise IKError(f"th6 = {th6:.1f} deg outside limits")

    return dict(d1=d1, th2=th2, th3=th3d, th4=th4d, th6=th6)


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
    for tgt in [(-10, 100, 0, 0), (100, 1000, 0, 0)]:
        try:
            ik(*tgt)
        except IKError as e:
            print(f"target {tgt}: {e}")