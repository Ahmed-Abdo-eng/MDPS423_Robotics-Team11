import numpy as np

from fwd import link_points


# ============================================================
# Mechanical clearance settings
# ============================================================

RAIL_RADIUS = 65.0
RAIL_AXIS_Z = 0.0
N_SAMPLES = 8


# ============================================================
# Rail collision detection
# ============================================================

def intrudes(d1, th2_deg, th3_deg, th4_deg, rail_d):
    """
    Check whether any sampled point along the arm intersects
    the rail clearance region.

    Geometry comes directly from fwd.py.

    Parameters:
        d1       : Rail position (mm).
        th2_deg  : Base yaw angle (degrees).
        th3_deg  : First arm angle (degrees).
        th4_deg  : Second arm angle (degrees).
        rail_d   : Total rail length (mm).

    Returns:
        bool or ndarray:
            True if the arm intrudes into the clearance region.
    """

    # Actual world XYZ positions from the DH model.
    points = link_points(
        d1,
        th2_deg,
        th3_deg,
        th4_deg
    )

    # Consecutive link endpoints.
    start = points[..., :-1, :]
    end = points[..., 1:, :]

    # Sample along each link.
    s = np.linspace(0.0, 1.0, N_SAMPLES)

    samples = (
        start[..., :, None, :]
        + (end - start)[..., :, None, :]
        * s.reshape((1,) * (start.ndim - 1) + (N_SAMPLES, 1))
    )

    # Flatten all link samples into one point dimension.
    samples = samples.reshape(samples.shape[:-3] + (-1, 3))

    X = samples[..., 0]
    Y = samples[..., 1]
    Z = samples[..., 2]

    # Distance to finite rail segment:
    # X = [0, rail_d], Y = 0, Z = RAIL_AXIS_Z.

    dx = np.maximum(
        np.maximum(-X, X - rail_d),
        0.0
    )

    dy = Y
    dz = Z - RAIL_AXIS_Z

    distance = np.sqrt(dx**2 + dy**2 + dz**2)

    collision = distance < (RAIL_RADIUS - 1e-6)

    return np.any(collision, axis=-1)