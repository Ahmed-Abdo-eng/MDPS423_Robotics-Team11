"""Tip workspace for the dashboard.

Sources of truth:
    fwd.py:
        Forward kinematics and robot geometry.

    ik.py:
        Mechanical joint limits, carriage clearance,
        rail dimensions and collision checking.

Side:
    Reachable (r, z) region in the arm's radial plane.

Top:
    Reachable X-Y cells, excluding configurations rejected
    by ik.arm_intrudes().
"""

import numpy as np

from fwd import fk, pose

from ik import (
    RAIL_D,
    R_MIN,
    LIM_TH2,
    LIM_TH3,
    LIM_TH4,
    arm_intrudes,
)

from safety import RAIL_RADIUS, RAIL_AXIS_Z


CELL = 20.0


# ---------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------

def tip_position(d1, th2, th3, th4):
    """Return the TCP position using fwd.py.

    All angles are in degrees.
    Position is returned in millimetres.
    """

    T = fk(
        d1=d1,
        th2=th2,
        th3=th3,
        th4=th4,
        deg=True
    )

    p, _ = pose(T)

    return np.asarray(p, dtype=float)


def tip_rz(th3, th4):
    """Return radial distance and height.

    th2 is set to zero to obtain the arm's radial-plane
    position. Geometry comes exclusively from fwd.py.
    """

    p = tip_position(
        d1=0.0,
        th2=0.0,
        th3=th3,
        th4=th4
    )

    r = float(np.hypot(p[0], p[1]))
    z = float(p[2])

    return r, z


# ---------------------------------------------------------
# Feasibility
# ---------------------------------------------------------

def feasible(th2, th3, th4):
    """Check the mechanical joint limits and carriage clearance."""

    r, _ = tip_rz(th3, th4)

    return (
        LIM_TH2[0] <= th2 <= LIM_TH2[1]
        and LIM_TH3[0] <= th3 <= LIM_TH3[1]
        and LIM_TH4[0] <= th4 <= LIM_TH4[1]
        and r >= R_MIN
    )


# ---------------------------------------------------------
# Side workspace
# ---------------------------------------------------------

def side_outline(n=300, dz=2.0):
    """Calculate the reachable radial-plane outline."""

    th3_values = np.linspace(*LIM_TH3, n)
    th4_values = np.linspace(*LIM_TH4, n)

    points = []

    for th3 in th3_values:
        for th4 in th4_values:

            r, z = tip_rz(th3, th4)

            if r >= R_MIN:
                points.append((r, z))

    if not points:
        return []

    points = np.asarray(points, dtype=float)

    r = points[:, 0]
    z = points[:, 1]

    z_min = float(z.min())

    bins = np.floor((z - z_min) / dz).astype(int)

    count = int(bins.max()) + 1

    lo = np.full(count, np.inf)
    hi = np.full(count, -np.inf)

    np.minimum.at(lo, bins, r)
    np.maximum.at(hi, bins, r)

    zc = z_min + (np.arange(count) + 0.5) * dz

    valid = np.isfinite(lo)

    left = [
        [round(float(a), 1), round(float(b), 1)]
        for a, b in zip(lo[valid], zc[valid])
    ]

    right = [
        [round(float(a), 1), round(float(b), 1)]
        for a, b in zip(
            hi[valid][::-1],
            zc[valid][::-1]
        )
    ]

    return left + right


# ---------------------------------------------------------
# Top workspace
# ---------------------------------------------------------

def top_cells(
    step_d1=10.0,
    step_th2=2.0,
    n_arm=24,
    chunk_size=50000
):
    """Vectorized top workspace calculation."""

    th2_values = np.arange(
        LIM_TH2[0], LIM_TH2[1] + 1e-9, step_th2
    )

    th3_values = np.linspace(*LIM_TH3, n_arm)
    th4_values = np.linspace(*LIM_TH4, n_arm)

    d1_values = np.arange(
        0.0, RAIL_D + 1e-9, step_d1
    )

    # Generate arm configurations.
    t3, t4 = np.meshgrid(th3_values, th4_values)

    arm_th3 = t3.ravel()
    arm_th4 = t4.ravel()

    # FK is evaluated once per arm configuration.
    arm_r = np.empty(len(arm_th3))
    
    for i, (a, b) in enumerate(zip(arm_th3, arm_th4)):
        arm_r[i], _ = tip_rz(a, b)

    feasible = arm_r >= R_MIN

    arm_th3 = arm_th3[feasible]
    arm_th4 = arm_th4[feasible]
    arm_r = arm_r[feasible]

    if len(arm_r) == 0:
        return {"cell": CELL, "x0": 0.0, "y0": 0.0, "runs": []}

    # Generate every combination of d1, th2 and arm configuration.
    D, T2, A = np.meshgrid(
        d1_values,
        th2_values,
        np.arange(len(arm_r)),
        indexing="ij"
    )

    D = D.ravel()
    T2 = T2.ravel()
    A = A.ravel()

    r_max = float(arm_r.max())

    x0 = 0.0
    y0 = -np.ceil(r_max / CELL) * CELL

    nx = int(np.ceil((RAIL_D + r_max) / CELL)) + 1
    ny = int(np.ceil((2.0 * r_max) / CELL)) + 1

    occ = np.zeros((ny, nx), dtype=bool)

    import time

    collision_time = 0.0
    coordinate_time = 0.0

    # Process configurations in batches to control memory usage.
    for start in range(0, len(D), chunk_size):

        end = min(start + chunk_size, len(D))
        sl = slice(start, end)

        d = D[sl]
        t2 = T2[sl]
        a = A[sl]

        th3 = arm_th3[a]
        th4 = arm_th4[a]
        r = arm_r[a]

        # Vectorized collision checking.        
        tc = time.perf_counter()

        blocked = arm_intrudes(d, t2, th3, th4)

        collision_time += time.perf_counter() - tc

        valid = ~np.asarray(blocked, dtype=bool)

        if not np.any(valid):
            continue

        # Vectorized coordinates.
        rad = np.radians(t2)

        x = d + r * np.cos(rad)
        y = r * np.sin(rad)

        tc = time.perf_counter()

        ix = np.floor((x - x0) / CELL).astype(int)
        iy = np.floor((y - y0) / CELL).astype(int)

        valid &= (
            (ix >= 0) & (ix < nx) &
            (iy >= 0) & (iy < ny)
        )

        occ[iy[valid], ix[valid]] = True

        coordinate_time += time.perf_counter() - tc

    # Compress occupied cells.
    runs = []

    for iy in range(ny):

        edges = np.diff(
            np.r_[False, occ[iy], False].astype(int)
        )

        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0] - 1

        runs.extend([
            [int(iy), int(a), int(b)]
            for a, b in zip(starts, ends)
        ])

    print(f"[TOP] Collision checking: {collision_time:.2f}s")
    print(f"[TOP] Coordinate processing: {coordinate_time:.2f}s")

    return {
        "cell": CELL,
        "x0": float(x0),
        "y0": float(y0),
        "runs": runs
    }


# ---------------------------------------------------------
# Complete workspace
# ---------------------------------------------------------

def compute():
    import time

    t0 = time.perf_counter()

    side = side_outline(n=200)

    t1 = time.perf_counter()
    print(f"[WORKSPACE] Side outline: {t1 - t0:.2f}s")

    top = top_cells(
        step_d1=15.0,
        step_th2=3.0,
        n_arm=18
    )

    t2 = time.perf_counter()
    print(f"[WORKSPACE] Top workspace: {t2 - t1:.2f}s")

    print(f"[WORKSPACE] Total: {t2 - t0:.2f}s")

    return {
        "ready": True,
        "rail": RAIL_D,

        "mechanical_limits": {
            "th2": list(LIM_TH2),
            "th3": list(LIM_TH3),
            "th4": list(LIM_TH4)
        },

        "keepout": {
            "radius": RAIL_RADIUS,
            "z": RAIL_AXIS_Z,
            "x0": 0.0,
            "x1": RAIL_D
        },

        "side": side,
        "top": top
    }


# ---------------------------------------------------------
# Test
# ---------------------------------------------------------

if __name__ == "__main__":

    import json
    import time

    t0 = time.time()

    ws = compute()

    elapsed = time.time() - t0

    print(f"Workspace calculated in {elapsed:.2f} seconds")
    print(f"Side outline points: {len(ws['side'])}")
    print(f"Top workspace runs: {len(ws['top']['runs'])}")
    print(f"JSON size: {len(json.dumps(ws)) // 1024} KB")