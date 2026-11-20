import numpy as np
import matplotlib.pyplot as plt
from functools import lru_cache
from matplotlib.widgets import Slider, TextBox, Button, CheckButtons
from matplotlib.patches import Rectangle
from matplotlib.ticker import MultipleLocator
from spatialmath import SE3

from fwd import fk, pose, L2, L3, L4, L5, L6
from ik import ik, IKError, arm_intrudes, LIM_TH2, LIM_TH3, LIM_TH4, LIM_TH6, RAIL_D
from safety import intrudes, plane_samples, W2, CLEARANCE, KEEPOUT_Z

# ---------------- settings ----------------
SCALE, UNIT = 0.1, "cm"          # display = raw * SCALE. 0.1 assumes links/rail are in mm
RAIL_H = 30.0                    # rail height below z = 0 (raw units), drawing only
GRID_STEP = 3.0                  # raw units, workspace shading resolution
HW = W2 / 2 + CLEARANCE          # half-width of the no-go zone

BG, PANEL, GRID, TXT = "#05070f", "#0b1020", "#1b2133", "#d7e0f5"
YEL, RED, CYA, GRN, ORG, LAV = "#f0b400", "#e5484d", "#22b8cf", "#3ddc84", "#ff7a1a", "#a99cff"


# ---------------- kinematics (spatialmath, same DH rows as fwd.py) ----------------
def A(theta, d, a, alpha):
    return SE3.Rz(theta) * SE3.Tz(d) * SE3.Tx(a) * SE3.Rx(alpha)


def arm_points(d1, th2, th3, th4, th6=0.0):
    """Origins: slider, shoulder, elbow, end of L4, wrist, tip (raw units, world frame)."""
    t2, t3, t4, t6 = np.radians([th2, th3, th4, th6])
    rows = [(np.pi / 2, 0, 0, np.pi / 2), (0, d1, 0, -np.pi / 2), (-t2, L2, 0, np.pi / 2),
            (t3, 0, L3, 0), (-t4 - t3, 0, L4, 0), (t4, 0, L5, np.pi / 2), (t6, L6, 0, 0)]
    T, pts = SE3(), []
    for row in rows:
        T = T * A(*row)
        pts.append(T.t)
    return np.array(pts[1:])


def reach_height(th3_deg, th4_deg):
    t3, t4 = np.radians(th3_deg), np.radians(th4_deg)
    return L3 * np.cos(t3) + L4 * np.cos(t4) + L5, L2 + L3 * np.sin(t3) - L4 * np.sin(t4) - L6


q = (100.0, 40.0, 60.0, 20.0, 15.0)
assert np.allclose(arm_points(*q)[-1], pose(fk(*q))[0], atol=1e-6), "chain != fwd.py"
_r, _z = reach_height(q[2], q[3])
assert np.allclose(arm_points(*q)[-1], [q[0] + _r * np.sin(np.radians(q[1])),
                                        _r * np.cos(np.radians(q[1])), _z]), "safety geometry != chain"


def arc_pts(cx, cy, a0, a1, rad):
    a = np.radians(np.linspace(a0, a1, 40))
    return cx + rad * np.cos(a), cy + rad * np.sin(a)


def _dilate(m):
    p = np.pad(m, 1)
    out = np.zeros_like(m)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            out |= p[1 + dy:1 + dy + m.shape[0], 1 + dx:1 + dx + m.shape[1]]
    return out


def _close(m, n=2):
    for _ in range(n):
        m = _dilate(m)
    for _ in range(n):
        m = ~_dilate(~m)
    return m


# ---------------- workspace data (only poses that do NOT cross the rail zone) ----------------
class Combos:
    """Grid of (th3, th4) pairs with their tip reach/height and whether the arm can go low."""
    def __init__(self, n3, n4):
        g3, g4 = np.meshgrid(np.linspace(*LIM_TH3, n3), np.linspace(*LIM_TH4, n4))
        self.g3, self.g4 = g3.ravel(), g4.ravel()
        self.r, self.z = reach_height(self.g3, self.g4)
        _, Zp = plane_samples(self.g3, self.g4)
        self.low = (Zp < KEEPOUT_Z - 1e-6).any(axis=-1)      # only these can ever hit the rail zone


def ok_mask(d1, yaw_col, C):
    """(n_yaw, n_combo) bool: True where the arm does not enter the no-go zone."""
    ok = np.ones((len(yaw_col), len(C.g3)), bool)
    idx = np.where(C.low)[0]
    if idx.size:
        d1a = np.broadcast_to(d1, ok.shape)[:, idx]
        ok[:, idx] = ~intrudes(d1a, yaw_col, C.g3[None, idx], C.g4[None, idx], RAIL_D)
    return ok


C_TOP, C_SEC = Combos(28, 14), Combos(36, 18)
rmin, rmax = C_SEC.r.min(), C_SEC.r.max()
zmin, zmax = C_SEC.z.min(), C_SEC.z.max()
print(f"reach r: {rmin:.1f}..{rmax:.1f}   height z: {zmin:.1f}..{zmax:.1f}")

# ----- top view workspace -----
xs = np.arange(0.0, RAIL_D + rmax + GRID_STEP, GRID_STEP)
ys = np.arange(-rmax, rmax + GRID_STEP, GRID_STEP)
X, Y = np.meshgrid(xs, ys)


def top_workspace():
    C = C_TOP
    yaws = np.linspace(*LIM_TH2, 91)
    yr = np.radians(yaws)
    grid = np.zeros(X.shape, bool)
    for d1 in np.linspace(0.0, RAIL_D, int(RAIL_D / (2 * GRID_STEP)) + 1):
        ok = ok_mask(d1, yaws[:, None], C)
        xt = d1 + C.r[None, :] * np.sin(yr)[:, None]
        yt = C.r[None, :] * np.cos(yr)[:, None]
        ix = np.clip(np.round((xt[ok] - xs[0]) / GRID_STEP).astype(int), 0, len(xs) - 1)
        iy = np.clip(np.round((yt[ok] - ys[0]) / GRID_STEP).astype(int), 0, len(ys) - 1)
        grid[iy, ix] = True
    return _close(grid)


top_ok = top_workspace()
img = np.zeros(X.shape + (4,))
img[top_ok] = (0.13, 0.72, 0.81, 0.30)
ext = np.array([xs[0] - GRID_STEP / 2, xs[-1] + GRID_STEP / 2,
                ys[0] - GRID_STEP / 2, ys[-1] + GRID_STEP / 2]) * SCALE

# ----- section grid (Y-Z) -----
yf = np.arange(-rmax, rmax + GRID_STEP, GRID_STEP)
zf = np.arange(zmin - GRID_STEP, zmax + 2 * GRID_STEP, GRID_STEP)
Yf, Zf = np.meshgrid(yf, zf)
keep_f = (np.abs(Yf) < HW) & (Zf < KEEPOUT_Z)
ext_f = np.array([yf[0] - GRID_STEP / 2, yf[-1] + GRID_STEP / 2,
                  zf[0] - GRID_STEP / 2, zf[-1] + GRID_STEP / 2]) * SCALE


@lru_cache(maxsize=256)
def section_image(key):
    """Tip positions that lie exactly in the plane x = key*5 with no part of the arm in the no-go zone."""
    xc = key * 5.0
    C = C_SEC
    yaws = np.linspace(*LIM_TH2, 181)
    yr = np.radians(yaws)
    d1 = xc - C.r[None, :] * np.sin(yr)[:, None]              # slider needed to put the tip on the plane
    inr = (d1 >= 0.0) & (d1 <= RAIL_D)
    ok = inr & ok_mask(np.clip(d1, 0.0, RAIL_D), yaws[:, None], C)
    yt = C.r[None, :] * np.cos(yr)[:, None]
    zt = np.broadcast_to(C.z[None, :], d1.shape)
    iy = np.clip(np.round((yt[ok] - yf[0]) / GRID_STEP).astype(int), 0, len(yf) - 1)
    iz = np.clip(np.round((zt[ok] - zf[0]) / GRID_STEP).astype(int), 0, len(zf) - 1)
    grid = np.zeros(Yf.shape, bool)
    grid[iz, iy] = True
    grid = _close(grid) & ~keep_f
    out = np.zeros(grid.shape + (4,))
    out[grid] = (0.13, 0.72, 0.81, 0.30)
    return out


# ---------------- figure ----------------
fig = plt.figure(figsize=(14, 9), facecolor=BG)
ax_front = fig.add_axes([0.04, 0.55, 0.68, 0.39], facecolor=PANEL)
ax_top = fig.add_axes([0.04, 0.07, 0.68, 0.40], facecolor=PANEL)


def style(ax, title):
    ax.set_title(title, color="#8aa0c8", loc="left", fontsize=10, fontweight="bold")
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors="#6b7a99", labelsize=8)
    for sp in ax.spines.values():
        sp.set_color(GRID)
    ax.set_aspect("equal", adjustable="box")


# ----- section A-A (Y-Z at x = x_cut) -----
style(ax_front, "")
zlo, zhi = -5, (L2 + L3) * SCALE + 10
lim_y = rmax * SCALE + 8
ax_front.set_xlim(-lim_y, lim_y)
ax_front.set_ylim(zlo, zhi)
sec_im = ax_front.imshow(section_image(int(round(RAIL_D / 2 / 5.0))), origin="lower", extent=ext_f,
                         interpolation="nearest", aspect="equal", zorder=0)
ax_front.axhline(0, color=ORG, ls="--", lw=1.2)
ax_front.add_patch(Rectangle((-W2 / 2 * SCALE, -RAIL_H * SCALE), W2 * SCALE, RAIL_H * SCALE,
                             facecolor="#4b5568", edgecolor="#8892a6", zorder=1))
ax_front.add_patch(Rectangle((-HW * SCALE, 0), 2 * HW * SCALE, KEEPOUT_Z * SCALE, facecolor="red", alpha=0.18,
                             hatch="//", edgecolor="red", lw=1, zorder=1))
ax_front.text(0, KEEPOUT_Z * SCALE + 1.5, "no-go", color="#ff9b9f", fontsize=8, ha="center")
front_proj = [ax_front.plot([], [], color=c, lw=5, alpha=0.30, solid_capstyle="round", zorder=3)[0]
              for c in (YEL, RED, CYA, GRN, GRN)]
front_solid = [ax_front.plot([], [], color=c, lw=6, solid_capstyle="round", zorder=4)[0]
               for c in (YEL, RED, CYA, GRN, GRN)]
cut_pts, = ax_front.plot([], [], "o", mfc="none", mec="white", mew=2, ms=11, zorder=6)
tgt_front, = ax_front.plot([], [], "*", color=GRN, ms=14, zorder=6)
hdr = [ax_front.text(0.99, 0.97 - 0.07 * i, "", transform=ax_front.transAxes, ha="right", va="top",
                     color=c, fontsize=9, fontweight="bold", family="monospace")
       for i, c in enumerate((YEL, "#ff9b9f", CYA, LAV))]

# ----- top view (X-Y) -----
style(ax_top, "TOP VIEW · X–Y")
ax_top.set_xlim(ext[0], ext[1])
ax_top.set_ylim(ext[2], ext[3])
ax_top.xaxis.set_major_locator(MultipleLocator(25))
ax_top.yaxis.set_major_locator(MultipleLocator(25))
ax_top.imshow(img, origin="lower", extent=ext, interpolation="nearest", aspect="equal", zorder=0)
ax_top.add_patch(Rectangle((-CLEARANCE * SCALE, -HW * SCALE), (RAIL_D + 2 * CLEARANCE) * SCALE, 2 * HW * SCALE,
                           facecolor="red", alpha=0.12, hatch="//", edgecolor="red", ls="--", lw=1, zorder=1))
ax_top.add_patch(Rectangle((0, -W2 / 2 * SCALE), RAIL_D * SCALE, W2 * SCALE, facecolor="#4b5568",
                           edgecolor="#8892a6", alpha=0.95, zorder=1))
sec_line = ax_top.axvline(RAIL_D * SCALE / 2, color="white", ls="-.", lw=1.2, zorder=2)
sec_lab = ax_top.text(0, 0, "A", color="white", fontsize=10, fontweight="bold", ha="center", va="bottom")
carriage = Rectangle((0, -1.6), 6, 3.2, facecolor=YEL, edgecolor=BG, zorder=3)
ax_top.add_patch(carriage)
top_arm, = ax_top.plot([], [], color=RED, lw=5, solid_capstyle="round", zorder=4)
top_tip, = ax_top.plot([], [], "o", color=GRN, ms=9, zorder=5)
base_ref, = ax_top.plot([], [], "--", color=YEL, lw=1)
base_arc, = ax_top.plot([], [], color=YEL, lw=1.5)
base_txt = ax_top.text(0, 0, "", color=YEL, fontsize=10, fontweight="bold")
tgt_top, = ax_top.plot([], [], "*", color=GRN, ms=14, zorder=6)
rail_box = ax_top.text(0.99, 0.97, "", transform=ax_top.transAxes, ha="right", va="top", color="#8fd3ff",
                       fontsize=10, family="monospace",
                       bbox=dict(boxstyle="round,pad=0.4", fc="#0e2236", ec="#1d4f7a"))


# ---------------- controls ----------------
def mk_slider(y, label, lo_, hi_, init, color):
    ax = fig.add_axes([0.80, y, 0.17, 0.028], facecolor="#11162a")
    s = Slider(ax, label, lo_, hi_, valinit=init, valfmt="%.1f", color=color)
    s.label.set_color(TXT)
    s.valtext.set_color(TXT)
    return s


s_d1 = mk_slider(0.90, f"RAIL d1 ({UNIT})", 0.0, RAIL_D * SCALE, 0.0, YEL)
s_yaw = mk_slider(0.85, "yaw th2 (deg)", *LIM_TH2, 0.0, YEL)
s_th3 = mk_slider(0.80, "ARM1 th3 (deg)", *LIM_TH3, 86.5, RED)
s_th4 = mk_slider(0.75, "ARM2 th4 (deg)", *LIM_TH4, 13.5, CYA)
s_th6 = mk_slider(0.70, "G_ROT th6 (deg)", *LIM_TH6, 0.0, LAV)
s_sec = mk_slider(0.65, f"SECTION x ({UNIT})", 0.0, RAIL_D * SCALE, RAIL_D * SCALE / 2, "#ffffff")
chk = CheckButtons(fig.add_axes([0.80, 0.585, 0.17, 0.045], facecolor="#11162a"), ["section follows carriage"], [False])
for t in chk.labels:
    t.set_color(TXT)
    t.set_fontsize(9)

fig.text(0.80, 0.545, f"IK target ({UNIT}, deg)", color="#8aa0c8", fontsize=10, fontweight="bold")
boxes = []
for i, (lab, init) in enumerate([("x", "40"), ("y", "19"), ("z", "4"), ("psi", "0")]):
    ax = fig.add_axes([0.83, 0.50 - 0.05 * i, 0.11, 0.035])
    tb = TextBox(ax, lab + "  ", initial=init, color="#11162a", hovercolor=GRID)
    tb.label.set_color(TXT)
    tb.text_disp.set_color(TXT)
    boxes.append(tb)
btn = Button(fig.add_axes([0.83, 0.27, 0.11, 0.045]), "Solve IK", color=CYA, hovercolor=GRN)
msg = fig.text(0.80, 0.21, "", color=TXT, fontsize=9, family="monospace", va="top")
status = fig.text(0.80, 0.09, "", fontsize=10, family="monospace", va="top")

# ---------------- rail-zone limit on the geometry sliders ----------------
geom = [s_d1, s_yaw, s_th3, s_th4]               # the four sliders that move the arm geometry
last = [s.val for s in geom]                     # last pose that was clear of the no-go zone
state = {"busy": False, "note": ""}


def blocked(vals):
    return arm_intrudes(vals[0] / SCALE, vals[1], vals[2], vals[3])


if blocked(last):
    print("warning: the starting pose is inside the rail no-go zone")


def make_cb(idx):
    def cb(val):
        if state["busy"]:
            return
        trial = list(last)
        trial[idx] = val
        if blocked(trial):                        # stop the slider at the boundary (bisection)
            good, bad = last[idx], val
            for _ in range(24):
                mid = 0.5 * (good + bad)
                t = list(last)
                t[idx] = mid
                if blocked(t):
                    bad = mid
                else:
                    good = mid
            state["busy"] = True
            geom[idx].set_val(good)
            state["busy"] = False
            last[idx] = good
            state["note"] = "limit: rail no-go zone"
        else:
            last[idx] = val
            state["note"] = ""
        update()
    return cb


def update(_=None):
    if state["busy"]:
        return
    d1 = s_d1.val / SCALE
    yaw, t3, t4, t6 = s_yaw.val, s_th3.val, s_th4.val, s_th6.val
    P = arm_points(d1, yaw, t3, t4, t6) * SCALE
    d1s = d1 * SCALE
    z = P[:, 2]

    # ---- section plane ----
    xc = d1s if chk.get_status()[0] else s_sec.val
    sec_im.set_data(section_image(int(round(xc / SCALE / 5.0))))
    sec_line.set_xdata([xc, xc])
    sec_lab.set_position((xc, ax_top.get_ylim()[0] + 1.5))
    ax_front.set_title(f"SECTION A–A · Y–Z at x = {xc:.1f} {UNIT} (cut perpendicular to the rail)",
                       color="#8aa0c8", loc="left", fontsize=10, fontweight="bold")

    tol = 0.05                                               # display units
    hits = []
    for k in range(5):
        a, b = P[k], P[k + 1]
        front_proj[k].set_data([a[1], b[1]], [a[2], b[2]])
        if abs(a[0] - xc) < tol and abs(b[0] - xc) < tol:    # link lies in the plane
            front_solid[k].set_data([a[1], b[1]], [a[2], b[2]])
        else:
            front_solid[k].set_data([], [])
            if (a[0] - xc) * (b[0] - xc) < 0:                # link pierces the plane
                tt = (xc - a[0]) / (b[0] - a[0])
                hits.append((a[1] + tt * (b[1] - a[1]), a[2] + tt * (b[2] - a[2])))
    cut_pts.set_data([h[0] for h in hits], [h[1] for h in hits])

    a2 = -t4                                                  # absolute pitch of link 4
    phi = 90.0 - yaw                                          # BASE vs RAIL
    for t, s in zip(hdr, (f"BASE vs RAIL {phi:+.1f}°", f"ARM1 vs +R {t3:+.1f}°",
                          f"ARM2 vs +R {a2:+.1f}°", f"G_ROT {t6:.1f}°")):
        t.set_text(s)

    carriage.set_x(d1s - 3)
    top_arm.set_data(P[:5, 0], P[:5, 1])
    top_tip.set_data([P[5, 0]], [P[5, 1]])
    base_ref.set_data([d1s, d1s + 9], [0, 0])
    base_arc.set_data(*arc_pts(d1s, 0, 0, phi, 6))
    m = np.radians(phi / 2)
    base_txt.set_position((d1s + 8 * np.cos(m), 8 * np.sin(m)))
    base_txt.set_text(f"{phi:.1f}°")
    rail_box.set_text(f"RAIL {d1s:.1f} {UNIT} | BASE {phi:.1f}°")

    bad = arm_intrudes(d1, yaw, t3, t4)
    status.set_text(f"tip  x={P[5,0]:6.1f} y={P[5,1]:6.1f} z={P[5,2]:5.1f} {UNIT}\n"
                    f"rail zone: {'INTRUDES' if bad else 'clear'}\n{state['note']}")
    status.set_color("#ff6b6b" if (bad or state["note"]) else GRN)
    fig.canvas.draw_idle()


def solve(_):
    try:
        x, y, z, psi = [float(b.text) for b in boxes]
    except ValueError:
        msg.set_text("enter numbers in all four boxes")
        msg.set_color("#ff6b6b")
        fig.canvas.draw_idle()
        return
    xr, yr, zr = x / SCALE, y / SCALE, z / SCALE
    try:
        s = ik(xr, yr, zr, psi, prefer=(s_th3.val, s_th4.val))
    except IKError as e:
        msg.set_text(f"IK failed:\n{e}")
        msg.set_color("#ff6b6b")
        fig.canvas.draw_idle()
        return
    tgt_top.set_data([x], [y])
    tgt_front.set_data([y], [z])
    state["busy"] = True
    for sl, v in ((s_d1, s["d1"] * SCALE), (s_yaw, s["th2"]), (s_th3, s["th3"]),
                  (s_th4, s["th4"]), (s_th6, s["th6"])):
        sl.set_val(v)
    state["busy"] = False
    last[:] = [sl.val for sl in geom]
    state["note"] = ""
    msg.set_text("IK ok:\n" + "\n".join(f"{k} = {float(v):.2f}" for k, v in s.items()))
    msg.set_color(GRN)
    update()


for i, s in enumerate(geom):
    s.on_changed(make_cb(i))
for s in (s_th6, s_sec):
    s.on_changed(update)
chk.on_clicked(update)
btn.on_clicked(solve)
update()
plt.show()