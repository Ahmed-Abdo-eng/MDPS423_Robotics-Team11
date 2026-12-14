"""
Jacobian of the arm, built ONLY from fwd.py (fwd.dh_rows is the single definition of the arm).

Nothing about the arm's structure is written here: not the DH rows, not the signs or
offsets between the logical joints and the DH angles. If you change the arm in
fwd.dh_rows, this file follows automatically (check() proves it on every run).

Variables, in this order:  q = [d1, th2, th3, th4]
    d1 in length units, th* in DEGREES (deg=True, same as fwd.fk).
Jacobian columns: d1 -> per unit length;  angles -> per RADIAN.
Rows: vx, vy, vz, wx, wy, wz in the world frame (x along the rail, z up).

How it works
    For each DH row i, the frame before it (F[i]) has a z axis z_i and origin p_i.
      - if theta_i changes with q_j: the tip moves like a rotation about z_i through p_i
      - if d_i changes with q_j:     the tip moves along z_i
    How theta_i and d_i depend on q_j is read from fwd.dh_rows by differencing it
    (it is affine, so this is exact), so signs/offsets never need to be repeated here.
"""

import sys
import numpy as np

from fwd import dh, dh_rows, fk, pose, L3, L4

W_SLIDER = L3 + L4      # cost scale: makes the solver prefer the slider over base yaw


def _to_rad(q, deg):
    q = np.array(q, float)
    if deg:
        q[1:] = np.radians(q[1:])
    return q


def _rows(qr):
    return np.array(dh_rows(*qr, deg=False), float)          # (7, 4): theta, d, a, alpha


def _row_derivatives(qr, h=1e-4):
    """dRows[j, i, :] = d(theta_i, d_i, a_i, alpha_i) / d q_j   (q in radians / length)."""
    out = np.zeros((4, 7, 4))
    for j in range(4):
        dq = np.zeros(4)
        dq[j] = h
        out[j] = (_rows(qr + dq) - _rows(qr - dq)) / (2 * h)
    if np.abs(out[:, :, 2:]).max() > 1e-9:
        raise ValueError("fwd.dh_rows: a or alpha depends on a joint variable; "
                         "this Jacobian only supports joint-dependent theta and d")
    return out


def frames(q, deg=True):
    """F[i] = frame BEFORE DH row i (F[0] = identity); F[7] = T06 (tool tip)."""
    qr = _to_rad(q, deg)
    F = [np.eye(4)]
    for row in dh_rows(*qr, deg=False):
        F.append(F[-1] @ dh(*row))
    return F


def tool_position(q, deg=True):
    return frames(q, deg)[-1][:3, 3]


def jacobian(q, deg=True):
    """6x4 Jacobian w.r.t. [d1, th2, th3, th4]."""
    qr = _to_rad(q, deg)
    F = frames(q, deg)
    pe = F[-1][:3, 3]
    dR = _row_derivatives(qr)

    J = np.zeros((6, 4))
    for i in range(7):
        z, p = F[i][:3, 2], F[i][:3, 3]
        lin_rot = np.cross(z, pe - p)
        for j in range(4):
            dth, dd = dR[j, i, 0], dR[j, i, 1]
            J[:3, j] += dth * lin_rot + dd * z
            J[3:, j] += dth * z
    return J


def jacobian_pos(q, deg=True):
    """3x4 position Jacobian (rows vx, vy, vz). Used for control."""
    return jacobian(q, deg)[:3]


def jacobian_numeric(q, deg=True, h=1e-6):
    """3x4 central-difference position Jacobian straight from fwd.fk (for verification)."""
    qr = _to_rad(q, deg)
    J = np.zeros((3, 4))
    for i in range(4):
        dq = np.zeros(4)
        dq[i] = h
        J[:, i] = (fk(*(qr + dq), deg=False)[:3, 3] - fk(*(qr - dq), deg=False)[:3, 3]) / (2 * h)
    return J


# ---------------- redundancy, singularities ----------------
def null_direction(q, deg=True):
    """Unit joint-space direction that moves the arm without moving the tip (slider vs yaw)."""
    _, _, Vt = np.linalg.svd(jacobian_pos(q, deg))
    n = Vt[-1]
    return n if n[0] >= 0 else -n


def analyze(q, deg=True):
    J = jacobian_pos(q, deg)
    sv = np.linalg.svd(J, compute_uv=False)
    return dict(sigma_max=sv[0], sigma_min=sv[-1], cond=sv[0] / sv[-1],
                manipulability=float(np.sqrt(np.linalg.det(J @ J.T))))


# ---------------- resolved rate: tip velocity -> joint rates ----------------
def joint_rates(q, v, lam=0.01, deg=True):
    """
    q: [d1, th2, th3, th4]; v: tip velocity (vx, vy, vz) in unit/s.
    Damped least squares on the 3x4 position Jacobian; the slider weight makes the
    solver prefer moving the slider over yawing. Raise lam near singularities.
    Returns [d1_dot (unit/s), th2_dot, th3_dot, th4_dot (rad/s)].
    """
    J = jacobian_pos(q, deg)
    Wd = np.diag([W_SLIDER, 1.0, 1.0, 1.0])
    Jw = J @ Wd
    sdot = Jw.T @ np.linalg.solve(Jw @ Jw.T + lam**2 * np.eye(3), np.asarray(v, float))
    return Wd @ sdot


# ---------------- optional symbolic derivation (also built from fwd.dh_rows) ----------------
def symbolic():
    import sympy as sp
    d1, t2, t3, t4 = sp.symbols("d1 th2 th3 th4", real=True)

    def D(th, d, a, al):
        ct, st, ca, sa = sp.cos(th), sp.sin(th), sp.cos(al), sp.sin(al)
        return sp.Matrix([[ct, -st * ca,  st * sa, a * ct],
                          [st,  ct * ca, -ct * sa, a * st],
                          [0,   sa,       ca,      d],
                          [0,   0,        0,       1]])

    T = sp.eye(4)
    for row in dh_rows(d1, t2, t3, t4, deg=False):       # same rows as fk, symbolic joints
        T = T * D(*row)
    p = T[:3, 3].applyfunc(sp.simplify)
    Jv = p.jacobian([d1, t2, t3, t4]).applyfunc(sp.simplify)
    print("tip position p ="); sp.pprint(p)
    print("\nJv (3x4 position Jacobian) ="); sp.pprint(Jv)

    f = sp.lambdify((d1, t2, t3, t4), Jv, "numpy")
    rng = np.random.default_rng(1)
    q = np.array([rng.uniform(0, 800), *np.radians([rng.uniform(-90, 90),
                                                     rng.uniform(30, 125),
                                                     rng.uniform(-55, 10)])])
    print("\nsymbolic vs numeric max error:",
          np.abs(np.array(f(*q), float) - jacobian_numeric(q, deg=False)).max())


# ---------------- tests / demo ----------------
def random_q(rng):
    return np.array([rng.uniform(0, 835.0), rng.uniform(-90, 90),
                     rng.uniform(30, 125), rng.uniform(-55, 10)])


def check():
    rng = np.random.default_rng(0)
    e_tip = e_jac = 0.0
    for _ in range(200):
        q = random_q(rng)
        e_tip = max(e_tip, np.abs(tool_position(q) - pose(fk(*q))[0]).max())
        e_jac = max(e_jac, np.abs(jacobian_pos(q) - jacobian_numeric(q)).max())
    print(f"200 random poses: tip vs fk {e_tip:.1e} | Jacobian vs finite differences {e_jac:.1e}")

    q = np.array([100.0, 40.0, 60.0, 0.0])
    print("\nJ (6x4) at q =", q, " columns [d1, th2, th3, th4], rows vx vy vz wx wy wz")
    print(jacobian(q))
    print("\nPosition Jacobian is 3x4, so there is 4 - 3 = 1 spare DOF.")
    print("null direction [d1, th2, th3, th4]:", null_direction(q))
    print("analysis:", {k: round(float(v), 3) for k, v in analyze(q).items()})


def demo():
    from ik import LIM_TH2, LIM_TH3, LIM_TH4, RAIL_D, arm_intrudes
    q = np.array([100.0, 0.0, 70.0, 0.0])
    v = np.array([20.0, 0.0, 0.0])               # tip velocity, unit/s (here: +x along the rail)
    dt, T = 0.01, 3.0
    lo = np.array([0.0, LIM_TH2[0], LIM_TH3[0], LIM_TH4[0]])
    hi = np.array([RAIL_D, LIM_TH2[1], LIM_TH3[1], LIM_TH4[1]])
    p0 = pose(fk(*q))[0]
    for _ in range(int(T / dt)):
        qd = joint_rates(q, v)
        q = np.clip(q + dt * np.array([qd[0], *np.degrees(qd[1:])]), lo, hi)
        if arm_intrudes(*q):
            print("stopped: the arm would enter the rail no-go zone")
            break
    p1 = pose(fk(*q))[0]
    print("\nResolved-rate demo: tip velocity", v, "unit/s for", T, "s")
    print("  start tip :", np.round(p0, 2))
    print("  end tip   :", np.round(p1, 2))
    print("  expected  :", np.round(p0 + v * T, 2))
    print("  end q     :", np.round(q, 2))


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    check()
    demo()
    if "--symbolic" in sys.argv:
        symbolic()