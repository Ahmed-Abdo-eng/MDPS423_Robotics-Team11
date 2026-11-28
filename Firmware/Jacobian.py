import sys
import numpy as np

from fwd import fk, pose, dh, L2, L3, L4, L5, L6
from ik import LIM_TH2, LIM_TH3, LIM_TH4, SUM_LIM, RAIL_D, arm_intrudes

# Servo variables, in this order: q = [d1, th2, th3, th4]   (d1 in your length unit, th* in DEGREES)
# The wrist (th6) is NOT part of the arm Jacobian: it only sets the tool yaw, psi = -(th2 + th6).
# Jacobian columns: d1 -> per unit length; angles -> per RADIAN.
# Rows: vx, vy, vz, wx, wy, wz in the z-up world frame (x along rail, y out of page, z up).

# DH joint variables from servo variables: [d1, -th2, th3, -th4-th3, th4] = M @ q
M = np.array([[1,  0,  0,  0],
              [0, -1,  0,  0],
              [0,  0,  1,  0],
              [0,  0, -1, -1],
              [0,  0,  0,  1]], float)

W_SLIDER = L3 + L4           # "cost" scale: makes the solver prefer the slider over yaw


# ---------------- geometric Jacobian from the DH frames ----------------
def frames(d1, th2, th3, th4, deg=True):
    """T[0] = A_base, T[k] = A_base*A1*...*Ak (k = 1..5). The tool offset L6 is added in jacobian_dh."""
    if deg:
        th2, th3, th4 = np.radians([th2, th3, th4])
    rows = [dh(0,          d1, 0,  -np.pi / 2),
            dh(-th2,       L2, 0,   np.pi / 2),
            dh(th3,        0,  L3,  0),
            dh(-th4 - th3, 0,  L4,  0),
            dh(th4,        0,  L5,  np.pi / 2)]
    T = [dh(np.pi / 2, 0, 0, np.pi / 2)]
    for A in rows:
        T.append(T[-1] @ A)
    return T


def tool_position(q, deg=True):
    """Tip = frame 5 plus the fixed tool offset L6 along z5 (same as fwd.fk with th6 = 0)."""
    return (frames(*q, deg=deg)[5] @ dh(0, L6, 0, 0))[:3, 3]


def jacobian_dh(q, deg=True):
    """6x5 geometric Jacobian w.r.t. the five DH joint variables (joint 1 prismatic, 2..5 revolute)."""
    T = frames(*q, deg=deg)
    pe = tool_position(q, deg)
    J = np.zeros((6, 5))
    for i in range(5):
        z, p = T[i][:3, 2], T[i][:3, 3]          # joint i+1 moves along/about z of frame i
        if i == 0:
            J[:3, i] = z                         # prismatic
        else:
            J[:3, i] = np.cross(z, pe - p)       # revolute
            J[3:, i] = z
    return J


def jacobian(q, deg=True):
    """6x4 Jacobian w.r.t. the servo variables [d1, th2, th3, th4] (chain rule through M)."""
    return jacobian_dh(q, deg) @ M


def jacobian_pos(q, deg=True):
    """3x4 position Jacobian (rows vx, vy, vz). This is the one used for control."""
    return jacobian(q, deg)[:3]


# ---------------- closed form (hand derivation) ----------------
def jacobian_analytic(q, deg=True):
    d1, th2, th3, th4 = q
    if deg:
        th2, th3, th4 = np.radians([th2, th3, th4])
    s2, c2, s3, c3, s4, c4 = np.sin(th2), np.cos(th2), np.sin(th3), np.cos(th3), np.sin(th4), np.cos(th4)
    r = L3 * c3 + L4 * c4 + L5
    J = np.zeros((6, 4))
    J[0] = [1,  r * c2, -L3 * s3 * s2, -L4 * s4 * s2]
    J[1] = [0, -r * s2, -L3 * s3 * c2, -L4 * s4 * c2]
    J[2] = [0,  0,       L3 * c3,      -L4 * c4]
    J[5] = [0, -1,       0,             0]
    return J


# ---------------- numeric check (finite differences of fk with th6 = 0) ----------------
def jacobian_numeric(q, deg=True, h=1e-6):
    """3x4 central-difference position Jacobian."""
    qr = np.array(q, float)
    if deg:
        qr[1:] = np.radians(qr[1:])
    J = np.zeros((3, 4))
    for i in range(4):
        dq = np.zeros(4)
        dq[i] = h
        J[:, i] = (fk(*(qr + dq), 0.0, deg=False)[:3, 3] - fk(*(qr - dq), 0.0, deg=False)[:3, 3]) / (2 * h)
    return J


# ---------------- redundancy, singularities ----------------
def null_direction(q, deg=True):
    """Unit joint-space direction that moves the arm without moving the tip (slider vs yaw)."""
    _, _, Vt = np.linalg.svd(jacobian_pos(q, deg))
    n = Vt[-1]
    return n if n[0] >= 0 else -n


def analyze(q, deg=True):
    sv = np.linalg.svd(jacobian_pos(q, deg), compute_uv=False)
    return dict(sigma_max=sv[0], sigma_min=sv[-1], cond=sv[0] / sv[-1],
                manipulability=float(np.sqrt(np.linalg.det(jacobian_pos(q, deg) @ jacobian_pos(q, deg).T))))


# ---------------- resolved rate: tip velocity -> joint rates ----------------
def joint_rates(q, v, lam=0.01, deg=True):
    """
    q: [d1, th2, th3, th4]; v: tip velocity (vx, vy, vz) in unit/s.
    Damped least squares on the 3x4 position Jacobian. The slider weight makes the solver prefer
    moving the slider over yawing. Raise lam near singularities.
    Returns [d1_dot (unit/s), th2_dot, th3_dot, th4_dot (rad/s)].
    """
    J = jacobian_pos(q, deg)
    Wd = np.diag([W_SLIDER, 1.0, 1.0, 1.0])
    Jw = J @ Wd
    sdot = Jw.T @ np.linalg.solve(Jw @ Jw.T + lam**2 * np.eye(3), np.asarray(v, float))
    return Wd @ sdot


def wrist_rate(th2_dot, psi_dot=0.0):
    """Wrist rate (rad/s) that holds or changes the tool yaw: psi = -(th2 + th6)."""
    return -th2_dot - psi_dot


# ---------------- optional symbolic derivation ----------------
def symbolic():
    import sympy as sp
    d1, t2, t3, t4, l2, l3, l4, l5, l6 = sp.symbols("d1 th2 th3 th4 L2 L3 L4 L5 L6", real=True)

    def D(th, d, a, al):
        ct, st, ca, sa = sp.cos(th), sp.sin(th), sp.cos(al), sp.sin(al)
        return sp.Matrix([[ct, -st * ca,  st * sa, a * ct],
                          [st,  ct * ca, -ct * sa, a * st],
                          [0,   sa,       ca,      d],
                          [0,   0,        0,       1]])

    T = (D(sp.pi / 2, 0, 0, sp.pi / 2) * D(0, d1, 0, -sp.pi / 2) * D(-t2, l2, 0, sp.pi / 2) *
         D(t3, 0, l3, 0) * D(-t4 - t3, 0, l4, 0) * D(t4, 0, l5, sp.pi / 2) * D(0, l6, 0, 0))
    T = T.applyfunc(sp.simplify)
    p = T[:3, 3]
    Jv = p.jacobian([d1, t2, t3, t4]).applyfunc(sp.simplify)
    print("tip position p ="); sp.pprint(p)
    print("\nJv (3x4 position Jacobian) ="); sp.pprint(Jv)

    f = sp.lambdify((d1, t2, t3, t4, l2, l3, l4, l5, l6), Jv, "numpy")
    rng = np.random.default_rng(1)
    qr = [rng.uniform(0, RAIL_D), *np.radians([rng.uniform(*LIM_TH2), rng.uniform(*LIM_TH3),
                                              rng.uniform(*LIM_TH4)])]
    print("\nsymbolic vs analytic max error:",
          np.abs(np.array(f(*qr, L2, L3, L4, L5, L6), float) - jacobian_analytic(qr, deg=False)[:3]).max())


# ---------------- tests / demo ----------------
def random_q(rng):
    return np.array([rng.uniform(0, RAIL_D), rng.uniform(*LIM_TH2), rng.uniform(*LIM_TH3),
                     rng.uniform(*LIM_TH4)])


def check():
    rng = np.random.default_rng(0)
    e_tip = e_geo = e_num = 0.0
    for _ in range(200):
        q = random_q(rng)
        e_tip = max(e_tip, np.abs(tool_position(q) - pose(fk(*q, 0.0))[0]).max())     # frames vs fwd.fk
        e_geo = max(e_geo, np.abs(jacobian(q) - jacobian_analytic(q)).max())           # DH frames vs closed form
        e_num = max(e_num, np.abs(jacobian_analytic(q)[:3] - jacobian_numeric(q)).max())  # closed form vs numeric
    print(f"200 random poses: tip vs fk {e_tip:.1e} | J_dh vs closed form {e_geo:.1e} | closed form vs numeric {e_num:.1e}")

    q = np.array([100.0, 40.0, 60.0, 20.0])
    print("\nJ (6x4) at q =", q, " columns [d1, th2, th3, th4], rows vx vy vz wx wy wz")
    print(jacobian(q))
    print("\nPosition Jacobian is 3x4, so there is 4 - 3 = 1 spare DOF.")
    print("null direction [d1, th2, th3, th4]:", null_direction(q))
    print("analysis:", {k: round(float(v), 3) for k, v in analyze(q).items()})

    g3, g4 = np.meshgrid(np.linspace(*LIM_TH3, 91), np.linspace(*LIM_TH4, 91))
    ok = (g3 + g4 >= SUM_LIM[0]) & (g3 + g4 <= SUM_LIM[1])      # elbow-angle window from ik.py
    det = (L3 * L4 * np.sin(np.radians(g3 + g4)))[ok]
    print(f"\nplanar (th3, th4) block: det = L3*L4*sin(th3+th4) in [{det.min():.1f}, {det.max():.1f}]"
          " inside the limits and the th3+th4 window -> never zero")


def demo():
    q = np.array([100.0, 0.0, 70.0, 15.0])
    v = np.array([20.0, 0.0, 0.0])                 # tip velocity, unit/s (here: +x along the rail)
    dt, T = 0.01, 3.0
    lo = np.array([0.0, LIM_TH2[0], LIM_TH3[0], LIM_TH4[0]])
    hi = np.array([RAIL_D, LIM_TH2[1], LIM_TH3[1], LIM_TH4[1]])
    p0 = pose(fk(*q, 0.0))[0]
    th6_dot_total = 0.0
    for _ in range(int(T / dt)):
        qd = joint_rates(q, v)
        th6_dot_total += wrist_rate(qd[1]) * dt                     # keeps the tool yaw constant
        q = np.clip(q + dt * np.array([qd[0], *np.degrees(qd[1:])]), lo, hi)
        if arm_intrudes(*q):
            print("stopped: the arm would enter the rail no-go zone")
            break
    p1 = pose(fk(*q, 0.0))[0]
    print("\nResolved-rate demo: tip velocity", v, "unit/s for", T, "s")
    print("  start tip :", np.round(p0, 2))
    print("  end tip   :", np.round(p1, 2))
    print("  expected  :", np.round(p0 + v * T, 2))
    print("  end q     :", np.round(q, 2), " wrist moved", round(np.degrees(th6_dot_total), 2), "deg")


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    check()
    demo()
    if "--symbolic" in sys.argv:
        symbolic()