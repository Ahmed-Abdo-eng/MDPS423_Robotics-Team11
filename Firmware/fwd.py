import numpy as np

# link lengths (same unit as d1). Edit here only; IK imports them.
L2, L3, L4, L5, L6 = 142.0, 148.0, 160.0, 35.45, 148.23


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


def fk(d1, th2, th3, th4, th6, deg=True):
    """Returns T06 in the world frame (x along rail, y out of page, z up)."""
    if deg:
        th2, th3, th4, th6 = np.radians([th2, th3, th4, th6])

    A_base = dh(np.pi / 2,   0,  0,  np.pi / 2)
    A1     = dh(0,           d1, 0, -np.pi / 2)
    A2     = dh(-th2,        L2, 0,  np.pi / 2)
    A3     = dh(th3,         0,  L3, 0)
    A4     = dh(-th4 - th3,  0,  L4, 0)
    A5     = dh(th4,         0,  L5, np.pi / 2)
    A6     = dh(th6,         L6, 0,  0)

    T = np.eye(4)
    for A in (A_base, A1, A2, A3, A4, A5, A6):
        T = T @ A
    return T


def pose(T):
    """Tip position and tool yaw psi (deg) from T06."""
    return T[:3, 3].copy(), np.degrees(np.arctan2(-T[0, 0], T[1, 0]))


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    T = fk(0, 0, 90, 0, 0) #d1 rail, th2 base, th3 arm1, th4 arm2, th6 wrist
    print(T)
    print(pose(T))