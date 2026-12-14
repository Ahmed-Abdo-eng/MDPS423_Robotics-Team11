import numpy as np

# link lengths (same unit as d1). Edit here only; IK imports them.
L2, L3, L4, L5, L6 = 151.7, 148.0, 160.0, 35.45, 148.23


def dh(theta, d, a, alpha):
    """Standard DH: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def dh_rows(d1, th2, th3, th4, deg=True):
    """
    THE single definition of the arm. Returns the 7 DH rows (theta, d, a, alpha),
    base to tool, in radians / length units. Everything else (fk, link_points,
    the Jacobian) is built from this function, so edit the arm here only.

    Row parameters may be scalars or numpy arrays (arrays broadcast in link_points).
    Only theta and d may depend on the joint variables; a and alpha must stay
    constant (jacobian.py checks this).
    """
    if deg:
        th2, th3, th4 = np.radians(th2), np.radians(th3), np.radians(th4)

    ths2 = np.pi / 2 - th2
    ths3 = 125 * np.pi / 180 - th3
    ths4 = th4 + 55 * np.pi / 180

    return (
        (np.pi / 2,                      0.0,  0.0, np.pi / 2),   # base
        (0.0,                             d1,  0.0, np.pi / 2),   # rail
        (ths2,                           -L2,  0.0, np.pi / 2),   # base yaw
        (ths3 - 125 * np.pi / 180,       0.0,       L3, np.pi),       # arm 1
        (ths4 + ths3 - np.pi,            0.0,         L4, 0.0),         # arm 2
        (-ths4 + 55 * np.pi / 180,       0.0,   L5, np.pi / 2),   # wrist offset
        (0.0,                             L6,      0.0, np.pi),       # tool
    )


def fk(d1, th2, th3, th4, deg=True):
    """Returns T06 in the world frame (x along rail, y out of page, z up)."""
    T = np.eye(4)
    for row in dh_rows(d1, th2, th3, th4, deg):
        T = T @ dh(*row)
    return T


def logical_to_servo(th2, th3, th4):
    """
    Convert logical joint angles into servo command angles.
    """
    return {
        "BASE": 90.0 - th2,
        "ARM1": 125.0 - th3,
        "ARM2": th4 + 55.0,
    }


def pose(T):
    """Tip position and tool yaw psi (deg) from T06."""
    return T[:3, 3].copy(), np.degrees(np.arctan2(-T[0, 0], T[1, 0]))


def link_points(d1, th2, th3, th4, deg=True):
    """
    Vectorized physical arm points using the existing DH model.

    Returns shape (..., 5, 3).

    Point indices:
        0: Shoulder
        1: Elbow
        2: Wrist bolt
        3: Gripper axis
        4: Fingertip
    """

    d1, th2, th3, th4 = np.broadcast_arrays(
        np.asarray(d1, dtype=float),
        np.asarray(th2, dtype=float),
        np.asarray(th3, dtype=float),
        np.asarray(th4, dtype=float)
    )

    shape = d1.shape

    def batch_dh(theta, d, a, alpha):

        # Make every parameter match the batch dimensions.
        B = lambda x: np.broadcast_to(np.asarray(x, dtype=float), shape)

        theta = B(theta)
        d = B(d)
        a = B(a)
        alpha = B(alpha)

        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)

        return np.stack([
            np.stack([ct, -st * ca,  st * sa, a * ct], axis=-1),
            np.stack([st,  ct * ca, -ct * sa, a * st], axis=-1),
            np.stack([B(0.0), sa, ca, d], axis=-1),
            np.stack([B(0.0), B(0.0), B(0.0), B(1.0)], axis=-1)
        ], axis=-2)

    transforms = [batch_dh(*row) for row in dh_rows(d1, th2, th3, th4, deg)]

    T = np.broadcast_to(
        np.eye(4),
        shape + (4, 4)
    ).copy()

    points = []

    for i, A in enumerate(transforms):

        T = T @ A

        if i >= 2:
            points.append(T[..., :3, 3])

    return np.stack(points, axis=-2)


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    T = fk(0, -90, 90, 0)  # d1 rail, th2 base, th3 arm1, th4 arm2
    print(T)
    print(pose(T))