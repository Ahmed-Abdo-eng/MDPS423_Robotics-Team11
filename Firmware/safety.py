import numpy as np
from fwd import L2, L3, L4, L5, L6

# ---- rail no-go zone: EDIT THESE (same unit as the link lengths) ----
# Nothing on links 3..6 may come closer than RAIL_RADIUS to the rail axis (a capsule: the rail line
# plus the same radius around its two ends). Must stay <= L2: the shoulder itself sits L2 above the rail.
RAIL_RADIUS = 70.0      # placeholder = old W2 / 2 + CLEARANCE; set to the real rail + carriage radius
RAIL_AXIS_Z = 0.0       # height of the rail axis in the world frame (z = 0 is the rail level)
N_SAMPLES = 8           # sample points per link


def plane_samples(th3_deg, th4_deg):
    """
    (r, z) sample points along links 3..6 in the arm's own plane.
    r = horizontal distance from the yaw axis, z = height above the rail.
    th3_deg and th4_deg are scalars or arrays of the same shape; the result has shape
    th.shape + (4 * N_SAMPLES,).
    """
    t3 = np.radians(np.asarray(th3_deg, float))[..., None]
    t4 = np.radians(np.asarray(th4_deg, float))[..., None]
    s = np.linspace(0.0, 1.0, N_SAMPLES)

    r2, z2 = 0.0, L2                                   # shoulder (top of the yaw column)
    r3, z3 = L3 * np.cos(t3), L2 + L3 * np.sin(t3)     # end of link 3
    r4, z4 = r3 + L4 * np.cos(t4), z3 - L4 * np.sin(t4)  # end of link 4
    r5, z5 = r4 + L5, z4                               # end of link 5 (wrist), horizontal
    r6, z6 = r5, z5 - L6                               # tip, L6 straight down

    pts = [(r2, z2), (r3, z3), (r4, z4), (r5, z5), (r6, z6)]
    R = np.concatenate([ra + (rb - ra) * s for (ra, _), (rb, _) in zip(pts[:-1], pts[1:])], axis=-1)
    Z = np.concatenate([za + (zb - za) * s for (_, za), (_, zb) in zip(pts[:-1], pts[1:])], axis=-1)
    return R, Z


def intrudes(d1, th2_deg, th3_deg, th4_deg, rail_d):
    """
    True if any point of links 3..6 is closer than RAIL_RADIUS to the rail.
    Works with scalars or broadcastable arrays (returns an array of bools in that case).
    """
    d1 = np.asarray(d1, float)[..., None]
    t2 = np.radians(np.asarray(th2_deg, float))[..., None]
    R, Z = plane_samples(th3_deg, th4_deg)
    x = d1 + R * np.sin(t2)                            # world x (along the rail)
    y = R * np.cos(t2)                                 # world y (across the rail)
    dx = np.maximum(np.maximum(-x, x - rail_d), 0.0)   # how far past either rail end (0 along the rail)
    dist = np.sqrt(dx ** 2 + y ** 2 + (Z - RAIL_AXIS_Z) ** 2)
    return (dist < RAIL_RADIUS - 1e-6).any(axis=-1)