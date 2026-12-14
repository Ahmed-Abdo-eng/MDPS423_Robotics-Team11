import numpy as np

from fwd import fk, pose, L2, L3, L4, L5, L6
from safety import intrudes


RAIL_D = 835.0
R_MIN = 87.6

# Mechanical joint limits (degrees)
LIM_TH2 = (-90.0, 90.0)
LIM_TH3 = (30.0, 125.0)
LIM_TH4 = (-55.0, 10.0)


class IKError(Exception):
    pass


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def within_limits(th2, th3, th4):
    """Check all mechanical joint limits."""

    return (
        LIM_TH2[0] - 1e-6 <= th2 <= LIM_TH2[1] + 1e-6
        and LIM_TH3[0] - 1e-6 <= th3 <= LIM_TH3[1] + 1e-6
        and LIM_TH4[0] - 1e-6 <= th4 <= LIM_TH4[1] + 1e-6
    )


def arm_intrudes(d1, th2, th3, th4):
    return intrudes(d1, th2, th3, th4, RAIL_D)


def planar(r, z):
    """Calculate elbow solutions and enforce ARM1/ARM2 limits."""

    if r < R_MIN - 1e-6:
        return [], "carriage"

    rp = r - L5
    zp = z - L2 + L6

    R = np.hypot(rp, zp)

    if R < 1e-9:
        return [], "reach"

    K = (rp**2 + zp**2 + L4**2 - L3**2) / (2.0 * L4)
    c = K / R

    if abs(c) > 1.0:
        return [], "reach"

    delta_ang = np.arctan2(zp, rp)

    sols = []

    for s in (+1, -1):

        th4 = delta_ang - s * np.arccos(c)

        th3 = np.arctan2(
            zp - L4 * np.sin(th4),
            rp - L4 * np.cos(th4)
        )

        th3d = wrap_deg(np.degrees(th3))
        th4d = wrap_deg(np.degrees(th4))

        if (
            LIM_TH3[0] - 1e-6 <= th3d <= LIM_TH3[1] + 1e-6
            and LIM_TH4[0] - 1e-6 <= th4d <= LIM_TH4[1] + 1e-6
        ):
            sols.append((th3d, th4d))

    return sols, "" if sols else "limits"


def ik(x, y, z, prefer=None, n_scan=200):
    """
    Target tip position (x, y, z).

    The slider goes under the target first. If that fails,
    the slider moves toward x = 0 and the base yaw takes up
    the difference.

    Enforces mechanical limits:
        th2: -90 to 90 degrees
        th3:  30 to 125 degrees
        th4: -55 to 10 degrees

    Returns:
        d1, th2, th3, th4
    """

    if x < 0:
        raise IKError(
            "x < 0: needs negative yaw, outside the workspace"
        )

    d_first = min(x, RAIL_D)

    candidates = (
        [d_first]
        + list(np.linspace(d_first, 0.0, n_scan)[1:])
    )

    why = set()

    for d1 in candidates:

        delta = max(x - d1, 0.0)

        th2 = float(
            np.degrees(np.arctan2(y, delta))
        )

        if not (LIM_TH2[0] - 1e-6 <= th2 <= LIM_TH2[1] + 1e-6):
            why.add("limits")
            continue

        r = float(np.hypot(delta, y))

        sols, w = planar(r, z)

        if not sols:
            why.add(w)
            continue

        free = [
            s for s in sols
            if not arm_intrudes(d1, th2, s[0], s[1])
        ]

        if not free:
            why.add("rail")
            continue

        if prefer is not None and len(free) > 1:
            free.sort(
                key=lambda t:
                abs(t[0] - prefer[0]) +
                abs(t[1] - prefer[1])
            )

        th3d, th4d = free[0]

        return {
            "d1": float(d1),
            "th2": th2,
            "th3": th3d,
            "th4": th4d
        }

    if "rail" in why:
        raise IKError(
            "reachable, but every solution crosses the rail no-go zone"
        )

    if "carriage" in why:
        raise IKError(
            f"tip would be closer than R_MIN = {R_MIN} "
            "to the yaw axis (carriage clearance)"
        )

    if "limits" in why:
        raise IKError(
            "target requires joint angles outside mechanical limits "
            f"(th2={LIM_TH2}, th3={LIM_TH3}, th4={LIM_TH4})"
        )

    raise IKError("out of reach")


def round_trip(q, label):
    """
    q = (d1, th2, th3, th4).

    FK -> target -> IK -> FK again.
    """

    p, _ = pose(fk(*q))

    try:
        s = ik(
            p[0],
            p[1],
            p[2],
            prefer=(q[2], q[3])
        )

    except IKError as e:
        print(f"{label}: IK failed: {e}")
        return

    p2, _ = pose(
        fk(
            s["d1"],
            s["th2"],
            s["th3"],
            s["th4"]
        )
    )

    print(label)
    print("  target   :", np.round(p, 3))
    print(
        "  IK result:",
        {k: round(float(v), 3) for k, v in s.items()}
    )
    print(
        f"  FK(IK) position error: "
        f"{np.linalg.norm(p - p2):.2e}"
    )


if __name__ == "__main__":

    np.set_printoptions(precision=3, suppress=True)

    round_trip(
        (120.0, 0.0, 60.0, 0.0),
        "Case 1: on the rail"
    )

    round_trip(
        (RAIL_D, 35.0, 70.0, 10.0),
        "Case 2: past the rail end"
    )

    round_trip(
        (150.0, 35.0, 55.0, -20.0),
        "Case 3: angled from the rail"
    )

    for tgt in [
        (150.0, 0.0, 10.0),
        (-10, 100, 0),
        (100, 1000, 0)
    ]:

        try:
            print(tgt, "->", ik(*tgt))

        except IKError as e:
            print(f"target {tgt}: {e}")