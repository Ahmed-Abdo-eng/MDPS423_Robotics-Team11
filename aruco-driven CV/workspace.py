"""Tip workspace for the dashboard, from fwd.py (geometry), ik.py (limits) and safety.py (rail no-go zone).

side : outline of the tip's reachable (r, z) region in the arm's own plane (th3 / th4 limits).
top  : X-Y cells the tip can reach for any d1, th2, th3, th4 inside the limits and outside the
       rail no-go zone (projected over all heights), as runs [row, first_col, last_col].
"""
import numpy as np

from fwd import L2, L3, L4, L5, L6
from ik import LIM_TH2, LIM_TH3, LIM_TH4, SUM_LIM, R_MIN, RAIL_D
from safety import intrudes, RAIL_RADIUS, RAIL_AXIS_Z

CELL = 20.0                         # mm, top-view cell size


def tip_rz(th3, th4):
    t3, t4 = np.radians(th3), np.radians(th4)
    return L3 * np.cos(t3) + L4 * np.cos(t4) + L5, L2 + L3 * np.sin(t3) - L4 * np.sin(t4) - L6


def feasible(th3, th4):
    """(th3, th4) allowed by the limits, the elbow-angle window and the carriage clearance."""
    r, _ = tip_rz(th3, th4)
    return (th3 + th4 >= SUM_LIM[0]) & (th3 + th4 <= SUM_LIM[1]) & (r >= R_MIN)


def side_outline(n=600, dz=2.0):
    """Closed outline of the tip's reachable (r, z) region. Each horizontal slice of the region is
    one interval, so the outline is the left edge going up and the right edge coming back down."""
    a3, a4 = np.meshgrid(np.linspace(*LIM_TH3, n), np.linspace(*LIM_TH4, n))
    ok = feasible(a3, a4)
    r, z = tip_rz(a3[ok], a4[ok])
    k = np.floor((z - z.min()) / dz).astype(int)
    lo = np.full(k.max() + 1, np.inf)
    hi = np.full(k.max() + 1, -np.inf)
    np.minimum.at(lo, k, r)
    np.maximum.at(hi, k, r)
    zc = z.min() + (np.arange(len(lo)) + 0.5) * dz
    rows = np.isfinite(lo)
    left = [[round(float(a), 1), round(float(b), 1)] for a, b in zip(lo[rows], zc[rows])]
    right = [[round(float(a), 1), round(float(b), 1)] for a, b in zip(hi[rows][::-1], zc[rows][::-1])]
    return left + right


def top_cells(step_d1=10.0, step_th2=2.0, n_arm=24):
    T3, T4 = np.meshgrid(np.linspace(*LIM_TH3, n_arm), np.linspace(*LIM_TH4, n_arm), indexing="ij")
    r, _ = tip_rz(T3, T4)
    feas = feasible(T3, T4)
    r_max = r[feas].max()
    th2 = np.arange(LIM_TH2[0], LIM_TH2[1] + 1e-9, step_th2)[:, None, None]
    y0 = -np.ceil(r_max / CELL) * CELL
    nx = int(np.ceil((RAIL_D + r_max) / CELL)) + 1
    ny = int(np.ceil((r_max - y0) / CELL)) + 1
    occ = np.zeros((ny, nx), bool)
    for d1 in np.arange(0.0, RAIL_D + 1e-9, step_d1):
        ok = ~intrudes(d1, th2, T3, T4, RAIL_D) & feas                # (th2, th3, th4)
        x = d1 + r * np.sin(np.radians(th2))
        y = r * np.cos(np.radians(th2))
        ix = np.floor(x / CELL).astype(int)
        iy = np.floor((y - y0) / CELL).astype(int)
        occ[iy[ok], ix[ok]] = True
    runs = []
    for iy in range(ny):
        ix = 0
        while ix < nx:
            if occ[iy, ix]:
                j = ix
                while j + 1 < nx and occ[iy, j + 1]:
                    j += 1
                runs.append([iy, ix, j])
                ix = j + 1
            else:
                ix += 1
    return {"cell": CELL, "x0": 0.0, "y0": float(y0), "runs": runs}


def compute():
    return {
        "ready": True,
        "rail": RAIL_D,
        "keepout": {"radius": RAIL_RADIUS, "z": RAIL_AXIS_Z, "x0": 0.0, "x1": RAIL_D},
        "side": side_outline(),
        "top": top_cells(),
    }


if __name__ == "__main__":
    import json
    import time
    t0 = time.time()
    ws = compute()
    print(f"{time.time() - t0:.2f} s, {len(ws['top']['runs'])} runs, {len(json.dumps(ws)) // 1024} KB")