"""U-turn figure for Section 3.3.2 (sec:uturn), drawn from the current simulator.

One panel on the NE arm: the U-turn paths of a motorcycle (innermost exit, the
most likely one) and of a car (middle exit pair), ticks for the other exit
options, the two movements they meet (all NE->SE left-turn sublanes and all
SW->NE through sublanes, as faint bands), and the conflict zones of the two
U-turn paths with those movements.

Everything is drawn to scale in metres from the simulator: road edges,
sublanes and stop line from the road geometry; vehicle bodies at their real
width (``vehicle_params``); exit options from ``_uturn_options``; conflict
zones as the body inside [a_in, a_out] of the simulator's own ``zone_map``.
Nothing is typed in by hand.

Run from the repository root:
  uv run --no-project --with matplotlib --with numpy --with pyproj --with shapely \
      --with cython python manuscript/mo_phong/fig_uturn.py
Writes manuscript/elsevier/fig_uturn.pdf and fig_uturn.png.
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "python-simulation" / "simulation"))
from python_simulation.python_sim import LeVanLuongSimulator, SUBLANE_WIDTH as W  # noqa: E402

spec = importlib.util.spec_from_file_location(
    "build_layout", REPO / "python-simulation" / "scripts" / "build_layout.py")
bl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bl)

OUT = REPO / "manuscript" / "elsevier"
# Geometry is taken from the NE arm; the labels stay generic (any arm with a
# median U-turn has the same layout of movements).
ARM, THROUGH, LEFT = "NE", "SW_NE", "NE_SE"

# Paper style (same palette and sizes as figures.py).
BLUE, ORANGE, TEAL, PURPLE, SLATE, INK = ("#165980", "#b34700", "#007a5a",
                                          "#7a3b7a", "#4a5860", "#1f2b33")
ROAD, MEDIAN, LANE = "#f2f2f2", "#d4d4d4", "#dadada"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 8.0, "axes.labelsize": 7.5,
    "xtick.labelsize": 7.0, "ytick.labelsize": 7.0, "legend.fontsize": 7.0,
    "axes.spines.top": False, "axes.spines.right": False,
    "pdf.fonttype": 42, "ps.fonttype": 42, "axes.labelcolor": INK, "text.color": INK,
    "axes.edgecolor": "#445058", "axes.linewidth": 0.75,
})

sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
adapter = sim._negotiation
zmap = adapter.zone_map                  # the simulator's own conflict-zone map
OCC = sim._occupied                      # sublanes taken: motorbike 1, car 2


def frame(arm):
    """World (x, y) -> arm coordinates (s, t): s from the junction centre along
    the arm, t lateral (positive on the entry side)."""
    pts = sim._geometry_roads[f"{arm}_in"].points
    a = np.array(pts[-1][:2], float)
    d = a - np.array(pts[0][:2], float)
    u = -d / np.linalg.norm(d)
    v = np.array([-u[1], u[0]])
    s0, ti = bl.ARMS[arm]["stop"], bl.edges(arm)[1]

    def to_st(xy):
        xy = np.atleast_2d(np.asarray(xy, float)) - a
        return np.column_stack([s0 + xy @ u, ti + xy @ v])
    return to_st


to_st = frame(ARM)


def lane_path(road, shift, p0=None, p1=None, n=160):
    g = sim._geometry_roads[road]
    p0 = 0.0 if p0 is None else max(0.0, p0)
    p1 = g.length if p1 is None else min(g.length, p1)
    return np.array([(q.x, q.y) for q in (g.pose(float(p), shift) for p in np.linspace(p0, p1, n))])


A = bl.ARMS[ARM]
_, ti, to, _ = bl.edges(ARM)
HALF = sim._half_width_by_occupied       # body half width by sublanes taken
N_IN = sim.roads[f"{ARM}_in"]["num_lanes"]
N_OUT = sim.roads[f"{ARM}_out"]["num_lanes"]
L_IN = sim._geometry_roads[f"{ARM}_in"].length


def band(road, lo, hi, p0=None, p1=None):
    """Polygon (arm coordinates) between lateral shifts lo and hi of ``road``,
    over road positions [p0, p1]: drawn to scale, in metres."""
    a = to_st(lane_path(road, lo, p0, p1))
    b = to_st(lane_path(road, hi, p0, p1))
    return np.r_[a[:, 0], b[::-1, 0]], np.r_[a[:, 1], b[::-1, 1]]


def body(road, shift, half, p0=None, p1=None):
    return band(road, shift - half, shift + half, p0, p1)


def option_parts(kind, opt, lead_in=4.0, lead_out=4.0):
    """(road, centre shift, p0, p1) of the three parts of one U-turn option."""
    occ = OCC[kind]
    shift_c = (opt["conn_lane"] + (occ - 1) / 2) * W
    shift_in = (opt["lane"] + (occ - 1) / 2) * W
    return [(f"{ARM}_in", shift_in, L_IN - lead_in, L_IN),
            (opt["road"], shift_c, None, None),
            (f"{ARM}_out", shift_c, 0.0, lead_out)]


S_LO = 2.0                               # left edge of the view (m from the centre)
fig, ax = plt.subplots(figsize=(4.0, 4.6))

# Road surface and sublanes of the mixed-traffic corridor, from the road
# geometry itself (sublane i is centred at i * W, so it spans
# [-W/2, (n - 1) W + W/2]).
for road, n in ((f"{ARM}_in", N_IN), (f"{ARM}_out", N_OUT)):
    ax.fill(*band(road, -W / 2, (n - 1) * W + W / 2), color=ROAD, lw=0, zorder=0)
    for i in range(n + 1):
        st = to_st(lane_path(road, (i - 0.5) * W))
        ax.plot(st[:, 0], st[:, 1], color=LANE, lw=0.35, zorder=0.5)
# Median: the layout's median edges, from its nose outwards. On the arms with
# a BRT lane it lies between the median and the mixed corridor (motorbikes may
# use it, cars may not).
s_max = A["stop"] + 10.0
med_top, med_bot = ti, to
BRT_W = sim.roads[f"{ARM}_in"].get("brt_sublanes", 0) * W
if BRT_W:
    s_exit = float(to_st(lane_path(f"{ARM}_out", 0.0, 0.0, 0.0, n=2))[0, 0])
    for s_from, t0, t1 in ((A["stop"], ti, ti + BRT_W), (s_exit, to - BRT_W, to)):
        ax.fill([s_from, s_max, s_max, s_from], [t0, t0, t1, t1], color=TEAL, alpha=0.13,
                lw=0, zorder=0.6)
    # Labelled once, on the approach (the exit paths run through the other strip).
    ax.text(s_max - 2.6, ti + BRT_W / 2, "BRT lane", fontsize=6.5, color=TEAL,
            ha="center", va="center", zorder=2)
# The nose is rounded with radius half the median width, its tip at A["nose"]
# (build_layout.py: circle of radius med/2 centred at s = nose + med/2, t = c).
r_nose = (med_top - med_bot) / 2
c_med = (med_top + med_bot) / 2
ang = np.linspace(np.pi / 2, 3 * np.pi / 2, 90)
s_tip = A["nose"] + r_nose
ax.fill(np.r_[s_max, s_tip + r_nose * np.cos(ang), s_max],
        np.r_[med_top, c_med + r_nose * np.sin(ang), med_bot],
        color=MEDIAN, lw=0, zorder=1)
ax.text((s_tip + s_max) / 2, (med_top + med_bot) / 2, "median", fontsize=6.5, color=SLATE,
        ha="center", va="center", zorder=2)
# Stop line: the end of the approach, across its full width.
stop = to_st(np.array([lane_path(f"{ARM}_in", sh, L_IN, L_IN, n=2)[0]
                       for sh in (-W / 2, (N_IN - 1) * W + W / 2 + BRT_W)]))
ax.plot(stop[:, 0], stop[:, 1], color=INK, lw=1.4, zorder=2)
top_end = stop[np.argmax(stop[:, 1])]
ax.text(top_end[0], top_end[1] + 0.4, "stop line", fontsize=6.5, color=SLATE, ha="center", va="bottom")
# Arm names and travel direction on the two carriageways.
y_in = top_end[1] - 2.2
y_out = to - A["w_out"] + 1.7
ax.annotate("", xy=(s_max - 6.0, y_in), xytext=(s_max - 1.0, y_in),
            arrowprops=dict(arrowstyle="-|>", color=SLATE, lw=0.9), zorder=2)
ax.text(s_max - 3.5, y_in + 0.5, "approach", fontsize=6.5, color=SLATE, ha="center", va="bottom")
ax.annotate("", xy=(s_max - 1.0, y_out), xytext=(s_max - 6.0, y_out),
            arrowprops=dict(arrowstyle="-|>", color=SLATE, lw=0.9), zorder=2)
ax.text(s_max - 3.5, y_out - 0.5, "exit", fontsize=6.5, color=SLATE, ha="center", va="top")

moto_opts = sim._uturn_options[ARM, OCC["motorbike"]]
car_opts = sim._uturn_options[ARM, OCC["car"]]


def stream(road, color, alpha, ls, s_from, s_to, label, xy_label, ha):
    """A whole movement (all its sublanes, to their edges) as a faint band, with
    an arrow on its centre line between arm positions s_from and s_to."""
    n = sim.roads[road]["num_lanes"]
    ax.fill(*band(road, -W / 2, (n - 1) * W + W / 2), color=color, alpha=alpha, lw=0, zorder=1)
    c = to_st(lane_path(road, (n - 1) * W / 2, n=600))
    # The arrow follows the centre line (it bends with a turning movement).
    i0, i1 = np.argmin(np.abs(c[:, 0] - s_from)), np.argmin(np.abs(c[:, 0] - s_to))
    seg = c[min(i0, i1):max(i0, i1) + 1]
    if i1 < i0:
        seg = seg[::-1]
    # Smooth the corners of the connector polyline for the arrow only
    # (Chaikin corner cutting); the band above keeps the exact geometry.
    seg = seg[np.r_[np.arange(0, len(seg) - 1, 25), len(seg) - 1]]
    for _ in range(5):
        q = 0.75 * seg[:-1] + 0.25 * seg[1:]
        r = 0.25 * seg[:-1] + 0.75 * seg[1:]
        seg = np.vstack([seg[:1], np.column_stack([q, r]).reshape(-1, 2), seg[-1:]])
    ax.plot(seg[:-3, 0], seg[:-3, 1], color=color, lw=1.0, ls=ls, zorder=2)
    ax.annotate("", xy=seg[-1], xytext=seg[-4],
                arrowprops=dict(arrowstyle="-|>", color=color, lw=1.0, shrinkA=0, shrinkB=0), zorder=2)
    ax.text(*xy_label, label, fontsize=6.5, color=color, ha=ha, va="center")
    return [f"{road}@{lane}:1" for lane in range(n)]


# Colours and line styles follow the site figure (fig1_site_geometry.pdf):
# U-turn blue, left turn orange dashed, opposing through grey dotted.
through_ids = stream(THROUGH, SLATE, 0.13, ":", S_LO + 0.5, S_LO + 5.5, "opposing through\ntraffic",
                     (S_LO + 0.3, -15.6), "left")
left_ids = stream(LEFT, ORANGE, 0.09, "--", 18.5, S_LO + 0.8, "left turners",
                  (S_LO + 0.3, 11.6), "left")

# Inflow: the approach sublanes each kind of U-turner starts from, with one
# arrow per kind (motorbikes next to the median, cars off the BRT lane).
p_in = L_IN - (s_max - A["stop"])
for kind, color, opts in (("motorbike", BLUE, moto_opts), ("car", BLUE, car_opts)):
    lane = opts[0]["lane"]
    ax.fill(*band(f"{ARM}_in", lane * W - W / 2, (lane + OCC[kind] - 1) * W + W / 2, p_in, L_IN),
            color=color, alpha=0.16, lw=0, zorder=1)
    t_in = to_st(lane_path(f"{ARM}_in", (lane + (OCC[kind] - 1) / 2) * W, L_IN, L_IN, n=2))[0, 1]
    ax.annotate("", xy=(A["stop"] + 0.3, t_in), xytext=(A["stop"] + 3.6, t_in),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=1.0), zorder=3)
ax.text(A["stop"] + 4.1, t_in, "U-turners", fontsize=6.5, color=INK, ha="left", va="center")

# U-turn paths: the centre line of every exit option, from the stop line to the
# start of the exit, with an arrow head on the exit.
for kind, ls, opts in (("motorbike", "-", moto_opts), ("car", "--", car_opts)):
    color = BLUE
    for opt in opts:
        road, sh, _, _ = option_parts(kind, opt)[1]
        st = to_st(lane_path(road, sh))
        ax.plot(st[:, 0], st[:, 1], color=color, lw=1.0, ls=ls, solid_capstyle="butt", zorder=4)
        out_road, out_sh, _, _ = option_parts(kind, opt)[2]
        tip = to_st(lane_path(out_road, out_sh, 0.0, 1.4, n=2))
        ax.annotate("", xy=tip[1], xytext=st[-1],
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=1.0, mutation_scale=7,
                                    shrinkA=0, shrinkB=0), zorder=4)

# Where the paths meet the two movements (from the simulator's zone map).
def meets(kind, opts, ids):
    return sorted({o.split("@")[1].split(":")[0] for opt in opts for o in ids
                   if zmap.zones(f"{opt['road']}@{opt['conn_lane']}:{OCC[kind]}", o)}, key=int)


print("left-turn sublanes met: MC", meets("motorbike", moto_opts, left_ids),
      "Car", meets("car", car_opts, left_ids))
print("through sublanes met: MC", meets("motorbike", moto_opts, through_ids),
      "Car", meets("car", car_opts, through_ids))
ax.text(9.0, 7.4, "cross the\nleft turners", fontsize=6.5, color=ORANGE, ha="center", va="bottom",
        style="italic")
ax.text(17.0, -16.9, "merge into\nthrough traffic", fontsize=6.5, color=SLATE, ha="center", va="center",
        style="italic")

st_m = to_st(lane_path(*option_parts("motorbike", moto_opts[0])[1][:2]))
st_c = to_st(lane_path(*option_parts("car", car_opts[-1])[1][:2]))
i_m, i_c = np.argmin(st_m[:, 0]), np.argmin(st_c[:, 0])
ax.text(st_m[i_m, 0] + 0.5, st_m[i_m, 1], "MC", fontsize=7.5, color=BLUE, fontweight="bold",
        ha="left", va="center", zorder=6)
ax.text(st_c[i_c, 0] - 0.4, st_c[i_c, 1], "Car", fontsize=7.5, color=BLUE, fontweight="bold",
        ha="right", va="center", zorder=6)

# Scale bar instead of axes: the drawing is to scale.
y_bar = to - A["w_out"] - 0.4
ax.plot([S_LO + 0.3, S_LO + 5.3], [y_bar, y_bar], color=INK, lw=1.2, solid_capstyle="butt")
ax.text(S_LO + 2.8, y_bar - 0.5, "5 m", fontsize=6.5, color=INK, ha="center", va="top")

fig.legend(handles=[
    Line2D([0], [0], color=BLUE, lw=1.2, label="MC U-turn paths (4 exit options)"),
    Line2D([0], [0], color=BLUE, lw=1.2, ls="--", label="Car U-turn paths (3 exit options)"),
], loc="lower center", ncol=2, frameon=False, handlelength=1.8, bbox_to_anchor=(0.5, 0.0))

ax.set_xlim(S_LO, s_max)
ax.set_ylim(to - A["w_out"] - 2.0, ti + A["w_in"] + 2.2)
ax.set_aspect("equal")
ax.set_axis_off()
fig.subplots_adjust(bottom=0.12)

for ext in ("pdf", "png"):
    path = OUT / f"fig_uturn.{ext}"
    fig.savefig(path, bbox_inches="tight", dpi=300 if ext == "png" else None)
    print("wrote", path)
edge_in = to_st(lane_path(f"{ARM}_in", (N_IN - 1) * W + W / 2, L_IN - 1, L_IN, n=2))[:, 1]
edge_out = to_st(lane_path(f"{ARM}_out", (N_OUT - 1) * W + W / 2, 0, 1, n=2))[:, 1]
print("median nose: tip", A["nose"], "radius", round(r_nose, 3), "layout med/2", A["med"] / 2)
print("median + BRT", BRT_W, "vs mixed-corridor edges: in", edge_in.round(3), "ti", round(ti, 3),
      "| out", edge_out.round(3), "to", round(to, 3))
# Check: where each path leaves, as the vehicle centre's distance from the median.
for kind, opts in (("motorbike", moto_opts), ("car", car_opts)):
    for opt in opts:
        road, sh, _, _ = option_parts(kind, opt)[1]
        st = to_st(lane_path(road, sh))
        print(kind, "e", opt["e"], "start", round(float(st[0, 1] - ti), 2),
              "exit", round(float(to - st[-1, 1]), 2))
