"""Hình minh họa cho QUAY_DAU.md (và bản cũ MO_HINH_QUAY_DAU.md trong git), vẽ từ hình học và số liệu thật của mô phỏng.

uv run --no-project --with matplotlib --with numpy --with pyproj --with shapely python ve_hinh_quay_dau.py
"""
import importlib.util
import json
import math
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle, FancyBboxPatch  # noqa: E402

REPO = Path("/home/lynxadmin/project/Traffic-Light-ABM")
sys.path.insert(0, str(REPO / "python-simulation" / "simulation"))
from python_simulation.python_sim import (LeVanLuongSimulator, ARMS, SUBLANE_WIDTH as W,  # noqa: E402
                                          uturn_exit_weights)
from python_simulation.junction_negotiation import ZoneMap, travel_time  # noqa: E402

spec = importlib.util.spec_from_file_location("bl", REPO / "python-simulation" / "scripts" / "build_layout.py")
bl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bl)

OUT = REPO / "tai_lieu" / "hinh_quay_dau"
OUT.mkdir(parents=True, exist_ok=True)

# Bảng màu tham chiếu (dataviz): 3 slot đầu, chữ và lưới trung tính.
C1, C2, C3 = "#257de0", "#f47230", "#00b894"
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"
ROAD, MEDIAN, LANE = "#f4f4f4", "#d6d6d6", "#dcdcdc"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10, "text.color": INK,
    "axes.edgecolor": "#bdbdbd", "axes.labelcolor": INK2, "axes.titlesize": 11,
    "axes.titleweight": "bold", "axes.titlecolor": INK, "xtick.color": INK2,
    "ytick.color": INK2, "axes.grid": False, "grid.color": GRID, "grid.linewidth": 0.8,
    "legend.frameon": False, "figure.dpi": 150, "savefig.dpi": 150,
    "savefig.bbox": "tight", "savefig.facecolor": "white", "lines.linewidth": 2,
})


def vn(x, nd=1):
    """Số kiểu Việt Nam (dấu phẩy thập phân)."""
    return f"{x:.{nd}f}".replace(".", ",")


sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
adapter = sim._negotiation
zmap = ZoneMap(adapter._sample, lateral_margin=0.2)


def frame(a):
    """(s, t) của nhánh a từ toạ độ GeoJSON: gốc ở mép trong vạch dừng."""
    pts = sim._geometry_roads[f"{a}_in"].points
    A = np.array(pts[-1][:2], float)
    d = A - np.array(pts[0][:2], float)
    u = -d / np.linalg.norm(d)
    v = np.array([-u[1], u[0]])
    s0, ti = bl.ARMS[a]["stop"], bl.edges(a)[1]

    def to_st(xy):
        xy = np.atleast_2d(np.asarray(xy, float)) - A
        return np.column_stack([s0 + xy @ u, ti + xy @ v])
    return to_st


def lane_path(road, shift, p0=None, p1=None, n=200, offset=0.0):
    g = sim._geometry_roads[road]
    p0 = 0.0 if p0 is None else max(0.0, p0)
    p1 = g.length if p1 is None else min(g.length, p1)
    out = []
    for p in np.linspace(p0, p1, n):
        q = g.pose(float(p), shift)
        # dịch sang trái chiều đi một đoạn ``offset`` (pháp tuyến trái = (-ty, tx))
        out.append((q.x - q.ty * offset, q.y + q.tx * offset))
    return np.array(out)


def arm_geom(a, occ=2):
    """Hình học nhánh a và connector của lựa chọn làn ra GẦN NHẤT của loại xe chiếm
    ``occ`` sublane (1: xe máy, k = 0; 2: ô tô, mục 1.3). Các lựa chọn khác: mục 11, Hình 12."""
    A = bl.ARMS[a]
    _, ti, to, _ = bl.edges(a)
    to_st = frame(a)
    exit_s = float(to_st(sim._geometry_roads[f"{a}_out"].points[0][:2])[0, 0])
    opt = sim._uturn_options[a, occ][0]
    k, j = opt["k"], opt["j"]
    s_c = min(A["stop"], exit_s, A["nose"]) - bl.UTURN_NOSE_CLEARANCE
    r = (A["med"] + k * W) / 2
    n_in, n_out = bl.n_sub(A["w_in"]), bl.n_sub(A["w_out"])
    conn = opt["road"]
    n = sim.roads[conn]["num_lanes"]
    lane = opt["conn_lane"]
    return dict(A=A, ti=ti, to=to, to_st=to_st, exit_s=exit_s, k=k, j=j, s_c=s_c, r=r,
                t_c=ti - r, n_in=n_in, n_out=n_out, n=n, conn=conn, lane=lane, approach_lane=opt["lane"],
                path=f"{conn}@{lane}:{occ}", shift=(lane + (occ - 1) / 2) * W)


def draw_arm_background(ax, g, s_max, lanes=True, labels=True):
    A, ti, to = g["A"], g["ti"], g["to"]
    ax.add_patch(Rectangle((A["stop"], ti), s_max - A["stop"], A["w_in"], color=ROAD, zorder=0))
    ax.add_patch(Rectangle((g["exit_s"], to - A["w_out"]), s_max - g["exit_s"], A["w_out"], color=ROAD, zorder=0))
    ax.add_patch(Rectangle((A["nose"], to), s_max - A["nose"], A["med"], color=MEDIAN, zorder=1))
    if lanes:
        for i in range(g["n_in"] + 1):
            ax.plot([A["stop"], s_max], [ti + i * W] * 2, color=LANE, lw=0.6, zorder=1)
        for i in range(g["n_out"] + 1):
            ax.plot([g["exit_s"], s_max], [to - i * W] * 2, color=LANE, lw=0.6, zorder=1)
    ax.plot([A["stop"]] * 2, [ti, ti + A["w_in"]], color=INK, lw=2.2, zorder=2)
    if not labels:
        return
    ax.text(A["stop"] + 0.3, ti + A["w_in"] + 0.4, "vạch dừng", color=INK2, fontsize=8)
    ax.text((A["nose"] + s_max) / 2, (ti + to) / 2, "dải phân cách", color=INK2, fontsize=8,
            ha="center", va="center")
    ax.text(s_max - 0.3, ti + A["w_in"] - 0.5, "chiều vào ←", color=INK2, fontsize=8, ha="right", va="top")
    ax.text(s_max - 0.3, to - A["w_out"] + 0.5, "chiều ra →", color=INK2, fontsize=8, ha="right", va="bottom")


def save(fig, name):
    path = OUT / name
    fig.savefig(path)
    plt.close(fig)
    print("wrote", path)


# ---------------------------------------------------------------- Hình 1a: hệ toạ độ (s, t)
g = arm_geom("NE")
to_st = g["to_st"]
areas = json.loads((REPO / "python-simulation" / "simulation" / "python_simulation" / "includes" / "areas.geojson")
                   .read_text(encoding="utf-8"))
fig, (axa, axb) = plt.subplots(1, 2, figsize=(15, 7.2), gridspec_kw=dict(width_ratios=[1.05, 1]))
# (a) toàn cảnh ngã tư trong hệ (s, t) của nhánh NE
for f in areas["features"]:
    kind, geom = f["properties"]["kind"], f["geometry"]
    if geom["type"] == "Polygon" and kind in ("asphalt", "median", "crosswalk"):
        ring = to_st([q[:2] for q in geom["coordinates"][0]])
        fc = {"asphalt": ROAD, "median": MEDIAN, "crosswalk": "#e9e9e9"}[kind]
        axa.fill(ring[:, 0], ring[:, 1], color=fc, ec="#c9c9c9" if kind != "asphalt" else "#bdbdbd",
                 lw=0.6, zorder={"asphalt": 0, "crosswalk": 1, "median": 2}[kind])
    elif kind == "stopline":
        line = to_st([q[:2] for q in geom["coordinates"]])
        axa.plot(line[:, 0], line[:, 1], color=INK, lw=1.6, zorder=3)
for conn, col, ls, lab in (("NE_NE_k1", C2, "-", "Γ ô tô, làn ra gần nhất (NE_NE_k1, k = 1)"),
                          ("NE_NE_k0", INK, (0, (3, 2)), "Γ xe máy, làn ra gần nhất (NE_NE_k0, k = 0)")):
    gam = to_st([q[:2] for q in sim._geometry_roads[conn].points])
    axa.plot(gam[:, 0], gam[:, 1], color=col, lw=2.0, ls=ls, zorder=4, label=lab)
for a in ARMS:
    far = to_st(sim._geometry_roads[f"{a}_in"].points[0][:2])[0]
    d = far / np.linalg.norm(far)
    axa.text(*(d * 37), a, fontsize=11, fontweight="bold", ha="center", va="center", color=INK,
             bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none"), zorder=6)
L = 46
axa.annotate("", xy=(L, 0), xytext=(-L, 0), arrowprops=dict(arrowstyle="-|>", color=C1, lw=1.6), zorder=5)
axa.annotate("", xy=(0, 20), xytext=(0, -20), arrowprops=dict(arrowstyle="-|>", color=C1, lw=1.6), zorder=5)
axa.text(L, 1.2, "s", color=C1, fontsize=13, fontweight="bold", ha="right")
axa.text(0.9, 19.5, "t", color=C1, fontsize=13, fontweight="bold", va="top")
axa.text(-46, 1.0, "t = 0: trục nhánh NE", color=INK2, fontsize=8.5, ha="left", va="bottom")
axa.plot(0, 0, "o", color=INK, ms=7, zorder=6)
axa.annotate("O = tâm nút (s = 0, t = 0)\nđiểm giữa ngã tư: trung bình\n4 điểm giao trên OpenStreetMap",
             xy=(0, 0), xytext=(-44, 13), fontsize=8.5,
             bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=INK2, lw=0.6),
             arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7), zorder=7)
axa.add_patch(Rectangle((8, -12), 22, 17, fill=False, ec=INK, lw=1, ls=(0, (4, 3)), zorder=6))
axa.text(30, -12.6, "phần phóng to ở (b)", fontsize=8.5, ha="right", va="top")
axa.set_xlim(-50, 50)
axa.set_ylim(-46, 40)
axa.set_aspect("equal")
axa.set_xlabel("s (m)")
axa.set_ylabel("t (m)")
axa.legend(loc="lower left", fontsize=8.5)
axa.set_title("(a) Toàn cảnh ngã tư, đã xoay để nhánh NE nằm ngang", loc="left", fontsize=10.5)
# (b) phóng to: các mốc và ba đoạn của Γ
draw_arm_background(axb, g, 30, labels=False)
axb.text(g["A"]["stop"] + 0.3, g["ti"] + 3.6, "vạch dừng", color=INK2, fontsize=8)
axb.text(29.6, g["ti"] + 3.6, "chiều vào ←", color=INK2, fontsize=8, ha="right")
axb.text(25.0, (g["ti"] + g["to"]) / 2, "dải phân cách", color=INK2, fontsize=8, ha="center", va="center")
axb.text(29.6, g["to"] - g["k"] * W - 2.4, "chiều ra →", color=INK2, fontsize=8, ha="right")
s_c, r, ti, to, k = g["s_c"], g["r"], g["ti"], g["to"], g["k"]
t_c, s_stop, s_nose, s_exit = g["t_c"], g["A"]["stop"], g["A"]["nose"], g["exit_s"]
phi = np.linspace(0, math.pi, 120)
arc = np.column_stack([s_c - r * np.sin(phi), t_c + r * np.cos(phi)])
axb.plot([s_stop, s_c], [ti, ti], color=C1, lw=3.2, zorder=5, solid_capstyle="butt")
axb.plot(arc[:, 0], arc[:, 1], color=C2, lw=3.2, zorder=5)
axb.plot([s_c, s_exit], [to - k * W] * 2, color=C3, lw=3.2, zorder=5, solid_capstyle="butt")
axb.annotate("", xy=(s_c + 0.9, ti + 0.0), xytext=(s_c + 2.0, ti), arrowprops=dict(arrowstyle="-|>", color=C1, lw=1.4), zorder=6)
axb.annotate("", xy=(s_exit - 1.5, to - k * W), xytext=(s_exit - 3.2, to - k * W),
             arrowprops=dict(arrowstyle="-|>", color=C3, lw=1.4), zorder=6)
axb.text((s_stop + s_c) / 2, ti + 0.55, f"L₁ = {vn(s_stop - s_c)} m", ha="center", fontsize=9, color=INK,
         bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=C1, lw=0.8), zorder=7)
axb.text(s_c - r / 2 - 0.2, t_c + 2.4, f"C: nửa vòng tròn\nr = {vn(r, 3)} m\ndài π·r = {vn(math.pi * r)} m",
         ha="center", va="center", fontsize=8.5, bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=C2, lw=0.8), zorder=7)
axb.text((s_c + s_exit) / 2, to - k * W - 0.75, f"L₂ = {vn(s_exit - s_c)} m", ha="center", va="top", fontsize=9,
         bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=C3, lw=0.8), zorder=7)
axb.plot(s_c, t_c, "o", color=INK, ms=6, zorder=7)
rm = g["A"]["med"] / 2
arc_m = np.column_stack([s_c - rm * np.sin(phi), ti - rm + rm * np.cos(phi)])
axb.plot(np.r_[s_stop, arc_m[:, 0], s_exit], np.r_[ti, arc_m[:, 1], to], color=INK, lw=1.2,
         ls=(0, (3, 2)), zorder=6)
axb.text(s_c - 2 * rm - 0.3, ti - rm, f"Γ xe máy: k = 0,\nr = m/2 = {vn(rm, 3)} m", fontsize=8, ha="right",
         va="center", bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=INK2, lw=0.6), zorder=7)
axb.annotate("", xy=(s_c - r * math.sin(2.3), t_c + r * math.cos(2.3)), xytext=(s_c, t_c),
             arrowprops=dict(arrowstyle="->", color=C2, lw=1.2), zorder=6)
axb.text(s_c + 0.3, t_c - 0.3, "tâm quay (s_c, t_c)", fontsize=8.5, va="top")
ybot = to - k * W - 3.2
for x, lab, dy in ((s_c, f"s_c = {vn(s_c)}", 0.0), (s_nose, f"s_nose = {vn(s_nose)}", -1.15),
                   (s_stop, f"s_stop = {vn(s_stop)}", -2.3), (s_exit, f"s_exit = {vn(s_exit)}", 0.0)):
    axb.plot([x, x], [ybot + dy + 0.45, ti + g["A"]["w_in"] * 0.25], color=INK2, lw=0.8, ls=":", zorder=4)
    axb.text(x, ybot + dy, lab, ha="center", va="top", fontsize=8.5, color=INK,
             bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"), zorder=7)
for y, lab in ((ti, f"t_i = {vn(ti)} (mép dải PC, chiều vào)"), (t_c, f"t_c = t_i − r = {vn(t_c, 3)}"),
               (to, f"t_o = {vn(to)} (mép dải PC, chiều ra)"), (to - k * W, f"t_o − k·W = {vn(to - k * W, 2)}")):
    axb.plot([6.2, 8.6], [y, y], color=INK2, lw=0.8, ls=":", zorder=4)
    axb.text(6.1, y, lab, ha="right", va="center", fontsize=8.5)
axb.set_xlim(-6.5, 30)
axb.set_ylim(ybot - 3.6, ti + 4.6)
axb.text(-6.0, ybot - 0.2,
         "Chỗ bắt đầu quay phải sâu hơn cả 3 mốc:\n"
         f"s_c = min(s_stop, s_nose, s_exit) − 0,5\n"
         f"    = min({vn(s_stop)}; {vn(s_nose)}; {vn(s_exit)}) − 0,5 = {vn(s_c)} m",
         fontsize=8.5, va="top", bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=INK2, lw=0.6), zorder=7)
axb.set_aspect("equal")
axb.set_xlabel("s (m): khoảng cách tới tâm nút O")
axb.set_ylabel("t (m)")
axb.set_title("(b) Nhánh NE: các mốc trên trục s, t và ba đoạn của Γ ô tô (L₁ → C → L₂); nét đứt: Γ xe máy",
              loc="left", fontsize=10.5)
fig.suptitle("Hình 1a. Hệ toạ độ (s, t) của một nhánh và đường tham chiếu Γ của hai connector quay đầu",
             x=0.01, ha="left", fontsize=12, fontweight="bold")
save(fig, "hinh01a_he_toa_do.png")

# ---------------------------------------------------------------- Hình 1b
fig, axes = plt.subplots(1, 2, figsize=(13.5, 6.4))
for ax, a in zip(axes, ("NE", "SE")):
    g = arm_geom(a)
    gm = arm_geom(a, 1)
    to_st, k = g["to_st"], g["k"]
    s_max = g["s_c"] + 15
    draw_arm_background(ax, g, s_max)
    for gg, ls in ((gm, (0, (2, 2))), (g, (0, (5, 3)))):
        gamma = to_st([p[:2] for p in sim._geometry_roads[gg["conn"]].points])
        ax.plot(gamma[:, 0], gamma[:, 1], color=INK, lw=1.1, ls=ls, zorder=4)
    ax.plot([], [], color=INK, lw=1.1, ls=(0, (5, 3)), label="Γ: mép trái mỗi connector (phía dải PC)")
    for gg, occ, col, name in ((gm, 1, C1, "xe máy"), (g, 2, C2, "ô tô")):
        conn, shift = gg["conn"], gg["shift"]
        path = to_st(lane_path(conn, shift))
        hw = sim._half_width_by_occupied[occ]
        lo = to_st(lane_path(conn, shift, offset=-hw))
        hi = to_st(lane_path(conn, shift, offset=hw))
        ax.fill(np.r_[lo[:, 0], hi[::-1, 0]], np.r_[lo[:, 1], hi[::-1, 1]], color=col, alpha=0.18, lw=0, zorder=3)
        ax.plot(path[:, 0], path[:, 1], color=col, lw=2, zorder=5,
                label=f"{name} trên {conn} (dải mờ: bề rộng thân)")
        in_shift = (gg["approach_lane"] + (occ - 1) / 2) * W
        ap = to_st(lane_path(f"{a}_in", in_shift, sim._geometry_roads[f"{a}_in"].length - 12))
        ex = to_st(lane_path(f"{a}_out", shift, 0, 10))
        ax.plot(ap[:, 0], ap[:, 1], color=col, lw=1.2, alpha=0.7, zorder=5)
        ax.plot(ex[:, 0], ex[:, 1], color=col, lw=1.2, alpha=0.7, zorder=5)
        R = sim._path_min_radius(conn, shift)
        ang = math.radians(115 if occ == 1 else 150)
        px, py = gg["s_c"] - R * math.sin(ang), gg["t_c"] + R * math.cos(ang)
        ax.annotate("", xy=(px, py), xytext=(gg["s_c"], gg["t_c"]),
                    arrowprops=dict(arrowstyle="->", color=col, lw=1.3), zorder=6)
        ax.plot(gg["s_c"], gg["t_c"], "o", color=col, ms=5, zorder=7)
        ax.text((px + gg["s_c"]) / 2 + 0.3, (py + gg["t_c"]) / 2, f"R {name} = {vn(R, 2)} m",
                color=INK, fontsize=8.5, ha="left", va="center",
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=col, lw=0.8), zorder=7)
    xk = s_max - 2.5
    if k:
        ax.annotate("", xy=(xk, g["to"] - k * W), xytext=(xk, g["to"]),
                    arrowprops=dict(arrowstyle="<->", color=INK, lw=1), zorder=6)
        ax.text(xk + 0.3, g["to"] - k * W / 2, f"k ô tô = {k}\n= {vn(k * W, 2)} m", fontsize=8, va="center")
    ax.set_title(f"{a}: dải phân cách {vn(g['A']['med'])} m\n"
                 f"ô tô: {g['conn']} {g['n']} sublane, k = {k}, j = {g['j']};  xe máy: {gm['conn']} {gm['n']} sublane, k = 0",
                 fontsize=10)
    ax.set_xlim(g["s_c"] - 11, s_max)
    ax.set_ylim(g["to"] - g["A"]["w_out"] - 1, g["ti"] + g["A"]["w_in"] + 1.5)
    ax.set_aspect("equal")
    ax.set_xlabel("s: khoảng cách tới tâm nút (m)")
    ax.set_ylabel("t: lệch ngang (m)")
    ax.legend(loc="lower left", fontsize=8)
fig.suptitle("Hình 1b. Làn ra gần nhất của mỗi loại xe: xe máy quay sát dải phân cách (k = 0), ô tô đi cung ngoài "
             "đủ R ≥ 6,4 m (các làn ra khác: Hình 12)",
             x=0.01, ha="left", fontsize=12, fontweight="bold")
save(fig, "hinh01b_hinh_hoc.png")

# ---------------------------------------------------------------- Hình 2
fig, axes = plt.subplots(1, 4, figsize=(14, 3.9), sharey=True)
for ax, a in zip(axes, ("NE", "SW", "SE", "NW")):
    A = bl.ARMS[a]
    n_in, n_out = bl.n_sub(A["w_in"]), bl.n_sub(A["w_out"])
    ks = np.arange(0, n_out - 1)
    kc, jc = bl.uturn_design(a)
    for j, col in zip(range(3), (C1, C2, C3)):
        R = (A["med"] + ks * W) / 2 + (j + 1) * W
        fits = np.array([j + 2 <= min(n_in, n_out - k) for k in ks])
        ax.plot(ks, R, color=col, lw=1.5, label=f"j = {j}")
        ax.scatter(ks[fits], R[fits], color=col, s=26, zorder=3)
        ax.scatter(ks[~fits], R[~fits], facecolor="white", edgecolor=col, s=26, zorder=3, lw=1.2)
    ax.axhline(6.4, color=INK, ls=(0, (4, 3)), lw=1, label="R_P = 6,4 m (AASHTO P)")
    Rc = (A["med"] + kc * W) / 2 + (jc + 1) * W
    ax.scatter([kc], [Rc], marker="*", s=260, color=INK, zorder=4)
    wide = A["med"] > 5
    ax.annotate(f"chọn k={kc}, j={jc}\nlàn ra e = {kc + jc}\nR={vn(Rc, 2)} m", xy=(kc, Rc),
                xytext=((kc + 1.0, Rc - 3.2) if wide else (kc - 3.6, Rc + 2.2)),
                fontsize=8.5, bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=INK2, lw=0.6),
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6), zorder=5)
    ax.set_title(f"{a} (dải phân cách {vn(A['med'])} m)")
    ax.set_xlabel("k (sublane lệch ở đầu ra)")
    ax.grid(True, axis="y")
    ax.set_xticks(ks)
axes[0].set_ylabel("bán kính tâm ô tô (m)")
axes[0].legend(loc="upper left", fontsize=8, title="vị trí xuất phát", title_fontsize=8)
fig.text(0.01, -0.06, "Điểm đặc: ô tô nằm trọn trong connector (j + 2 ≤ n). Điểm rỗng: không vừa. "
         "Ngôi sao: trong các cặp vừa connector và có R ≥ 6,4 m, cặp có làn ra e = j + k nhỏ nhất\n"
         "(ô tô ra gần dải phân cách nhất, cắt ít làn đi thẳng nhất); hoà thì j nhỏ hơn.",
         fontsize=9, color=INK2)
fig.suptitle("Hình 2. Chọn độ lệch đầu ra k và vị trí xuất phát j của ô tô (mục 1.3)", x=0.01, y=1.04, ha="left",
             fontsize=12, fontweight="bold")
save(fig, "hinh02_chon_k_j.png")

# ---------------------------------------------------------------- Hình 3
g = arm_geom("SE")
fig, ax = plt.subplots(figsize=(9, 5.2))
to, k, n, n_out = g["to"], g["k"], g["n"], g["n_out"]
for l in range(n_out):
    y0 = to - (n_out - l) * W
    ax.add_patch(Rectangle((4.4, y0), 1.6, W, fc=ROAD, ec="#9e9e9e", lw=0.8))
    ax.text(5.2, y0 + W / 2, f"làn {l}", ha="center", va="center", fontsize=8)
for l in range(n):
    y0 = to - k * W - (n - l) * W
    ax.add_patch(Rectangle((0.0, y0), 1.6, W, fc="#e8f1fc", ec=C1, lw=0.8))
    ax.text(0.8, y0 + W / 2, f"làn {l}", ha="center", va="center", fontsize=8)
    yc = y0 + W / 2
    ax.annotate("", xy=(4.4, yc), xytext=(1.6, yc), arrowprops=dict(arrowstyle="->", color=C1, lw=1.6))
    ax.annotate("", xy=(4.4, yc + k * W - 0.1), xytext=(1.6, yc + 0.1),
                arrowprops=dict(arrowstyle="->", color=C2, lw=1.1, ls=(0, (3, 2))))
ax.plot([-0.4, 6.4], [to, to], color=INK, lw=2)
ax.text(6.45, to, "mép dải phân cách (t = t_o)", va="center", fontsize=8)
ax.plot([-0.4, 6.4], [to - n_out * W] * 2, color=INK2, lw=1, ls=":")
ax.text(6.45, to - n_out * W, "biên phải lưới sublane", va="center", fontsize=8, color=INK2)
ax.annotate("", xy=(-0.25, to - k * W), xytext=(-0.25, to), arrowprops=dict(arrowstyle="<->", color=INK, lw=1))
ax.text(-0.35, to - k * W / 2, f"k·W = {vn(k * W, 2)} m", ha="right", va="center", fontsize=8)
ax.text(0.8, to + 0.35, f"cuối connector ô tô SE_SE\n(n = {n} sublane)", ha="center", va="bottom", fontsize=9)
ax.text(5.2, to + 0.35, f"đầu đường ra SE_out\n(n_out = {n_out} sublane)", ha="center", va="bottom", fontsize=9)
ax.plot([], [], color=C1, lw=1.6, label="theo hình học: làn ℓ → làn ℓ (đúng, MĐ 4)")
ax.plot([], [], color=C2, lw=1.1, ls=(0, (3, 2)), label="căn theo dải phân cách: làn ℓ → ℓ + k (sai)")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), ncol=1, fontsize=9)
ax.set_xlim(-2.4, 10.5)
ax.set_ylim(to - n_out * W - 0.5, to + 1.6)
ax.set_aspect("equal")
ax.axis("off")
ax.set_title("Hình 3. Mối nối connector ô tô → đường ra ở SE: hai lưới sublane trùng nhau vì n = n_out − k (MĐ 4)\n"
             "(connector SE_SE_k0 của xe máy có k = 0, n = n_out: trùng hiển nhiên)",
             loc="left")
save(fig, "hinh03_moi_noi.png")

# ---------------------------------------------------------------- Hình 4
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "d.csv"
    path.write_text("1,0,0,40,3,0\n", encoding="utf-8")
    s4 = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0)
    prog, spd = [], []
    for _ in range(1500):
        s4.step(1)
        for v in s4.vehicles:
            if v.road == v.conn_road:
                prog.append(v.position - v.approach_end)
                spd.append(v.speed)
        if s4.passed:
            break
g = arm_geom("NE", 1)
shift = g["shift"]
caps = np.array(sim._curve_profile(g["conn"], shift)[0])
ref = np.arange(len(caps)) * sim.CURVE_STEP
L1 = g["A"]["stop"] - g["s_c"]
Larc = math.pi * g["r"]
fig, ax = plt.subplots(figsize=(9.5, 4.4))
ax.axvspan(L1, L1 + Larc, color="#f0f0f0", zorder=0)
R = sim._path_min_radius(g["conn"], shift)
ax.text(L1 + Larc / 2, 0.3, f"nửa vòng tròn (R = {vn(R, 2)} m)", ha="center", fontsize=8, color=INK2)
ax.axhline(math.sqrt(3 * R), color=INK, ls=(0, (4, 3)), lw=1)
ax.text(L1 + Larc / 2, math.sqrt(3 * R) - 0.25, f"√(a_lat·R) = √(3·{vn(R, 2)}) = {vn(math.sqrt(3 * R), 2)} m/s",
        fontsize=8.5, ha="center", va="top")
ax.plot(ref, caps, color=C1, label="giới hạn tốc độ theo vị trí (đã gồm phanh trước cua)")
ax.plot(prog, spd, color=C2, lw=1.6, label="tốc độ thực của một xe máy quay đầu (mô phỏng)")
ax.set_xlabel("vị trí trên connector NE_NE_k0 (m, đường tham chiếu)")
ax.set_ylabel("tốc độ (m/s)")
ax.set_ylim(0, 12)
ax.set_xlim(0, ref[-1])
ax.grid(True, axis="y")
ax.legend(loc="upper center", fontsize=8.5)
ax.set_title("Hình 4. Tốc độ xe máy trên connector quay đầu NE_NE_k0: v ≤ √(a_lat·R) trên cung, "
             "tăng tốc lại trên đoạn thẳng ra",
             loc="left")
save(fig, "hinh04_toc_do.png")

# ---------------------------------------------------------------- Hình 5
fig, ax = plt.subplots(figsize=(10, 2.6))
rows = [("p_U = 0,03 (mặc định)", [("trái", .20, C1), ("phải", .20, C2), ("quay đầu", .03, C3), ("thẳng", .57, "#bdbdbd")]),
        ("p_U = 0 (như cũ)", [("trái", .20, C1), ("phải", .20, C2), ("thẳng", .60, "#bdbdbd")])]
for y, (label, segs) in zip((1, 0), rows):
    x = 0.0
    for name, w, col in segs:
        ax.barh(y, w - 0.004, left=x + 0.002, height=0.55, color=col, edgecolor="white", lw=0)
        txt = f"{name}\n{vn(w, 2)}"
        if w >= 0.1:
            ax.text(x + w / 2, y, txt, ha="center", va="center", fontsize=9, color=INK)
        else:
            ax.annotate(txt.replace("\n", " "), xy=(x + w / 2, y + 0.28), xytext=(x + w / 2 + 0.06, y + 0.55),
                        ha="left", fontsize=8.5, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
        x += w
    ax.text(-0.01, y, label, ha="right", va="center", fontsize=9)
for xv in (0.4, 0.43):
    ax.axvline(xv, color=INK2, lw=0.6, ls=":", ymax=0.75)
ax.text(0.395, -0.55, "p_L + p_R = 0,40", ha="right", fontsize=8, color=INK2)
ax.text(0.435, -0.55, "p_L + p_R + p_U = 0,43", ha="left", fontsize=8, color=INK2)
ax.set_xlim(0, 1)
ax.set_ylim(-0.7, 1.9)
ax.set_yticks([])
ax.set_xticks([0, 0.2, 0.4, 0.6, 0.8, 1.0])
ax.set_xlabel("giá trị U của một lần rút ngẫu nhiên, U ~ U[0, 1)")
for sp in ("left", "right", "top"):
    ax.spines[sp].set_visible(False)
ax.set_title("Hình 5. Một lần rút chọn hướng: dải quay đầu nằm ngay sau rẽ phải; p_U = 0 làm dải này rỗng (MĐ 6, 7)",
             loc="left")
save(fig, "hinh05_dai_xac_suat.png")

# ---------------------------------------------------------------- Hình 6
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4.4))
d, a_half = 20.0, 1.0
vm = np.linspace(1.0, 12.0, 400)
T = [travel_time(d, 0.0, a_half, x) for x in vm]
ax1.plot(vm, T, color=C1)
v_acc = math.sqrt(2 * a_half * d)
ax1.axvline(v_acc, color=INK2, lw=0.7, ls=":")
ax1.text(v_acc + 0.15, max(T) * 0.92, f"v_m = √(2a'd) = {vn(v_acc, 2)}\n(d = d_acc): T không đổi\nkhi v_m lớn hơn",
         fontsize=8, color=INK2)
g6 = arm_geom("NE", 1)
cap_ne = math.sqrt(3 * sim._path_min_radius(g6["conn"], g6["shift"]))
for x, lab in ((cap_ne, f"trần cua xe máy NE\n{vn(cap_ne, 2)} m/s"), (40 / 3.6, "40 km/h\n11,1 m/s")):
    y = travel_time(d, 0.0, a_half, x)
    ax1.plot([x], [y], "o", color=C2, ms=6, zorder=3)
    ax1.annotate(f"{lab}\nT = {vn(y)} s", xy=(x, y), xytext=(x + (0.6 if x < 6 else -3.2), y + 1.2),
                 fontsize=8, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
ax1.set_xlabel("trần tốc độ v_m (m/s)")
ax1.set_ylabel("thời gian rời vùng T (s)")
ax1.grid(True, axis="y")
ax1.set_title("(a) Bổ đề 1: T không tăng theo v_m\n(d = 20 m, xuất phát đứng yên, a' = 1 m/s²)", loc="left", fontsize=10)
tg = np.linspace(-2, 5, 400)
pm = 1 / (1 + np.exp(-(2.449 * tg + 0.198 - 2.257)))
pc = 1 / (1 + np.exp(-(2.887 * tg - 4.225)))
ax2.plot(tg, pm, color=C1, label="xe máy (MC1 = 1, EWT = 0)")
ax2.plot(tg, pc, color=C2, label="ô tô (EWT = 0, V1 = 0)")
ax2.axhline(0.5, color=INK2, lw=0.6, ls=":")
for t50, col, (dx, dy, ha) in ((2.059 / 2.449, C1, (-0.15, 0.06, "right")), (4.225 / 2.887, C2, (0.15, -0.08, "left"))):
    ax2.plot([t50], [0.5], "o", color=col, ms=7, mec="white", mew=1.5, zorder=3)
    ax2.text(t50 + dx, 0.5 + dy, f"TG* = {vn(t50, 2)} s", fontsize=8.5, color=INK, ha=ha)
ax2.set_xlabel("khe tổng TG = LG − LaG (s)")
ax2.set_ylabel("P(chấp nhận)")
ax2.grid(True, axis="y")
ax2.legend(loc="upper left", fontsize=8.5)
ax2.set_title("(b) MĐ 8: P tăng ngặt theo TG\n(Vu & Shimizu 2010, Bảng 1)", loc="left", fontsize=10)
fig.suptitle("Hình 6. Giới hạn cua làm LaG lớn hơn → TG nhỏ hơn → P nhỏ hơn: xe quay đầu chỉ thận trọng hơn",
             x=0.01, y=1.05, ha="left", fontsize=12, fontweight="bold")
save(fig, "hinh06_bo_de_logit.png")

# ---------------------------------------------------------------- Hình 7
g = arm_geom("NE")
gm = arm_geom("NE", 1)
to_st = g["to_st"]
moto = adapter._sample(gm["path"])
car = adapter._sample(g["path"])
cap_m = min(sim._curve_profile(gm["conn"], gm["shift"])[0])
cap_c = min(sim._curve_profile(g["conn"], g["shift"])[0])
TG50_M, TG50_C = 2.059 / 2.449, 4.225 / 2.887
fig, ax = plt.subplots(figsize=(12, 7.6))
draw_arm_background(ax, g, 34, lanes=False)
for lane in (8, 9, 10, 11):
    p = adapter._sample(f"SW_NE@{lane}:1")
    st = to_st(p.points)
    ax.plot(st[:, 0], st[:, 1], color="#9e9e9e", lw=1, zorder=2)
    end_ = st[np.argmin(np.abs(st[:, 0] - 26.0))]
    ax.text(26.8, end_[1], f"{lane}", fontsize=8, color=INK2, va="center")
left = adapter._sample("NE_SE@7:1")
stl = to_st(left.points)
ax.plot(stl[:, 0], stl[:, 1], color="#9e9e9e", lw=1.6, ls=(0, (4, 2)), zorder=3,
        label="xe máy rẽ trái NE→SE (sublane trong cùng)")
stm, stc = to_st(moto.points), to_st(car.points)
ax.plot(stm[:, 0], stm[:, 1], color=C1, lw=2, zorder=4, label=f"xe máy quay đầu {gm['path']}")
ax.plot(stc[:, 0], stc[:, 1], color=C2, lw=2, zorder=4, label=f"ô tô quay đầu {g['path']} (tâm thân)")
notes = []
for sample, st, path, length, a_half, cap, tg50, who in (
        (moto, stm, gm["path"], 1.9, 1.0, cap_m, TG50_M, "xe máy"),
        (car, stc, g["path"], 4.5, 1.25, cap_c, TG50_C, "ô tô"),
        (left, stl, "NE_SE@7:1", 1.9, 1.0, 40 / 3.6, TG50_M, "rẽ trái")):
    for lane in (11, 10, 9, 8):
        if who == "rẽ trái" and lane != 11:
            continue
        for z in zmap.zones(path, f"SW_NE@{lane}:1"):
            mask = (sample.s >= z.a_in) & (sample.s <= z.a_out)
            seg = st[mask]
            ax.plot(seg[:, 0], seg[:, 1], color=C3, lw=6, alpha=0.8, zorder=5, solid_capstyle="butt")
            lg = travel_time(z.a_out + length, 0.0, a_half, min(40 / 3.6, cap)) + tg50
            kind = "nhập dòng" if z.kind == "merge" else "cắt"
            notes.append((seg[len(seg) // 2], f"{who} {kind} sublane {lane}: khe cần {vn(lg)} s"))
for i, (mid, text) in enumerate(notes):
    ax.annotate(text, xy=mid, xytext=(1.0, g["to"] - 5.0 - 1.45 * i), fontsize=8,
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=C3, lw=0.8),
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5), zorder=6)
ax.plot([], [], color=C3, lw=6, alpha=0.8, label="vùng xung đột (ZoneMap)")
ax.set_xlim(-14, 34)
ax.text(26.8, g["to"] + 0.25, "đi thẳng SW→NE,\nsublane:", fontsize=7.5, color=INK2, va="bottom")
ax.set_ylim(g["to"] - g["A"]["w_out"] - 1, g["ti"] + g["A"]["w_in"] + 1)
ax.set_aspect("equal")
ax.set_xlabel("s (m), hệ toạ độ nhánh NE")
ax.set_ylabel("t (m)")
ax.legend(loc="upper left", fontsize=8.5)
ax.set_title("Hình 7. Vùng xung đột của xe quay đầu ở NE với dòng đi thẳng SW→NE (mục 4)\n"
             "Khe dọc cần để P(chấp nhận) = 50 %: xe đi thẳng 50 km/h, xe quay đầu xuất phát đứng yên ở vạch dừng",
             loc="left", fontsize=10.5)
save(fig, "hinh07_vung_xung_dot_NE.png")

# ---------------------------------------------------------------- Hình 8: luồng quyết định
fig, ax = plt.subplots(figsize=(13, 9.6))
ax.axis("off")
DEC, ACT, GO, NET = "#dbe9fb", "#fde3d6", "#d5f2ea", "#eeeeee"


def box(x, y, w, h, text, fc, ec="#9e9e9e", fs=8.6, bold=False):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0.06", fc=fc, ec=ec, lw=1.1))
    ax.text(x, y, text, ha="center", va="center", fontsize=fs, fontweight="bold" if bold else "normal")


def arrow(p, q, text="", col=INK2, off=(0.08, 0.0), ha="left", rad=0.0):
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="-|>", color=col, lw=1.2,
                                                    connectionstyle=f"arc3,rad={rad}"))
    if text:
        ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, fontsize=8.2, color=INK, ha=ha,
                va="center")


X, XR = 3.6, 9.3
box(X, 9.2, 4.2, 0.62, "Xe quay đầu tới gần vạch dừng\n(đã rút làn ra e; vào đúng 1 sublane)", NET, bold=True)
box(X, 8.1, 4.2, 0.72, "(a) Đèn nhánh xanh? Vàng: dừng nếu dừng kịp.\nĐếm ngược: tự chọn dừng nếu không kịp qua", DEC)
box(X, 6.95, 4.2, 0.72, "(b) Được cấp quyền vào nút?\n(entry grant, đường ra còn chỗ)", DEC)
box(X, 5.8, 4.2, 0.72, "Thân xe đã nằm trong một vùng\nxung đột có đối thủ?", DEC, ec=C1)
box(X, 4.05, 4.8, 1.75, "Xét từng vùng xung đột còn ở phía trước (theo thứ tự\ntrên đường đi), với từng đối thủ f:\n"
    "(c) f là luồng chính xanh → logit Vu & Shimizu + an toàn\n"
    "(d) f là luồng phụ / xe đã cam kết → đi sau f, hoặc\n      đi trước f đủ khe τ; không thì uturn_yield\n"
    "(e) đi theo nhóm    (f) đã nhường f thì chờ f\n(i) không dừng kịp trước vùng → đi", DEC, fs=8.3)
box(X, 2.45, 4.2, 0.72, "(g) Mọi vùng đều ok?\n(chờ đủ khe cả đường)", DEC, ec=C1)
box(X, 1.15, 4.6, 0.72, "(h) Đã qua vạch dừng, đang chạy (v > 0,5 m/s)\nvà không bám sau xe rẽ trái cùng nhánh?", DEC, ec=C1)
box(X, -0.15, 4.6, 0.72, "Đi, chưa cam kết: (j) IDM, v₀ = min(desired, 40 km/h, √(3R))\n"
    "(k) xe máy lách khi v ≥ 1 m/s; xe đi thẳng được né", GO, fs=8.2)
box(XR, 8.1, 3.4, 0.6, "Dừng ở vạch dừng, chờ lượt sau", ACT)
box(XR, 5.8, 3.9, 0.95, "Cam kết (đặt t_commit) rồi đi (j), (k):\nđi hết đường như xe đã cam kết; luồng\n"
    "chính nhường nếu phanh được ở 1,5·b", GO, ec=C1)
box(XR, 2.45, 3.9, 0.95, "Dừng trước vùng đầu tiên còn ở phía trước\n(a_in − s₀), không nhận vùng nào;\n"
    "xét lại ở tick sau", ACT, ec=C1)
box(XR, -1.55, 4.4, 1.0, "(l) Không bỏ quay đầu, không đổi đường giữa chừng\n(m) Lưới an toàn: chặn chồng thân, ép qua sau 8 s,\n"
    "_break_cycles, gỡ xe đứng > 120 s trong nút", NET, fs=8.2)
arrow((X, 8.89), (X, 8.47))
arrow((X, 7.74), (X, 7.32), "có")
arrow((X, 6.59), (X, 6.17), "có")
arrow((X, 5.44), (X, 4.94), "chưa (hoặc bám sau xe rẽ trái cùng nhánh)", off=(0.08, 0.02))
arrow((X, 3.17), (X, 2.82))
arrow((X, 2.09), (X, 1.52), "có")
arrow((X, 0.79), (X, 0.22), "chưa")
arrow((X + 2.1, 8.1), (XR - 1.7, 8.1), "không", off=(0, 0.16), ha="center")
arrow((X + 2.1, 6.95), (XR - 1.0, 8.1 - 0.31), "không", off=(0.05, -0.12), ha="center", rad=0.15)
arrow((X + 2.1, 5.8), (XR - 1.95, 5.8), "rồi", off=(0, 0.16), ha="center")
arrow((X + 2.1, 2.45), (XR - 1.95, 2.45), "không", off=(0, 0.16), ha="center")
ax.plot([X + 2.3, 11.75, 11.75], [1.15, 1.15, 5.8], color=INK2, lw=1.2)
arrow((11.75, 5.8), (XR + 1.95, 5.8))
ax.text(6.4, 1.3, "có", fontsize=8.2, color=INK, ha="left", va="bottom")
ax.text(0.95, -2.35, "Viền xanh: luật thêm ngày 29/11/2026. (g) Trước luật này, xe nhận vùng lần lượt như xe rẽ trái "
        "và có thể dừng giữa dòng xe đi thẳng.\n(h) Xe cam kết ngay khi đã được đi cả đường và đang lăn bánh trong nút, "
        "nên đối thủ đến sau không làm nó dừng giữa chừng.", fontsize=8.5, color=INK2, va="top")
ax.set_xlim(0.9, 12.2)
ax.set_ylim(-3.0, 9.7)
ax.set_title("Hình 8. Một xe quay đầu quyết định đi hay chờ trong mỗi tick (mục 4.4; chữ cái là dòng của Bảng 4)",
             loc="left")
save(fig, "hinh08_luong_quyet_dinh.png")

# ---------------------------------------------------------------- Hình 9
fig, ax = plt.subplots(figsize=(11, 4.8))
ax.axis("off")
nodes = {"T": (1.0, 2.6, "xe đi thẳng\n(luồng chính)", "#e0e0e0"),
         "L": (4.0, 3.4, "rẽ trái\n(luồng phụ)", "#fde3d6"),
         "R": (4.0, 1.6, "rẽ phải khi đỏ\n(luồng phụ)", "#fde3d6"),
         "U1": (7.6, 3.4, "quay đầu NE", "#dbe9fb"),
         "U2": (7.6, 1.6, "quay đầu SW", "#dbe9fb")}
for key, (x, y, label, fc) in nodes.items():
    ax.add_patch(FancyBboxPatch((x - 0.9, y - 0.42), 1.8, 0.84, boxstyle="round,pad=0.05", fc=fc,
                                ec=C1 if key.startswith("U") else "#9e9e9e", lw=1.2))
    ax.text(x, y, label, ha="center", va="center", fontsize=9)


def edge(a, b, text, col, rad=0.0, off=(0, 0.18)):
    (x1, y1, *_), (x2, y2, *_) = nodes[a], nodes[b]
    ax.annotate("", xy=(x2 - 0.92 if x2 > x1 else x2 + 0.92, y2), xytext=(x1 + 0.92 if x2 > x1 else x1 - 0.92, y1),
                arrowprops=dict(arrowstyle="-|>", color=col, lw=1.4, connectionstyle=f"arc3,rad={rad}"))
    ax.text((x1 + x2) / 2 + off[0], (y1 + y2) / 2 + off[1], text, ha="center", fontsize=8, color=INK)


edge("T", "L", "logit /\nimpatience", "#757575", off=(-0.35, 0.12))
edge("T", "R", "nhường", "#757575", off=(0, -0.35))
edge("L", "U1", "uturn_yield", C1)
edge("R", "U1", "uturn_yield", C1, rad=0.0, off=(0.3, -0.55))
edge("T", "U1", "", "#757575", rad=-0.42)
ax.text(4.3, 4.55, "logit Vu & Shimizu (xe quay đầu chờ khe của luồng chính)", fontsize=8, color=INK2, ha="center")
ax.text(7.6, 0.55, "không có vùng chung giữa quay đầu\ncác nhánh khác nhau (MĐ 11)", ha="center", fontsize=8, color=INK2)
ax.plot([7.6, 7.6], [2.0, 2.98], color="#bdbdbd", lw=1, ls=":")
ax.text(4.0, 0.45, "① xét trước", ha="center", fontsize=9, fontweight="bold")
ax.text(8.75, 3.95, "② xét sau cùng", ha="center", fontsize=9, fontweight="bold")
ax.text(0.1, -0.15, "Mũi tên X → Y: Y phải chờ X. Mọi mũi tên của luật mới đều đi VÀO xe quay đầu; "
        "không có mũi tên nào đi RA từ xe quay đầu tới luồng phụ (MĐ 9, 10) → xe quay đầu không nằm trên chu trình.",
        fontsize=8.5, color=INK2)
ax.set_xlim(-0.2, 9.2)
ax.set_ylim(-0.4, 4.9)
ax.set_title("Hình 9. Thứ tự xét luồng phụ và đồ thị chờ (mục 5)", loc="left")
save(fig, "hinh09_do_thi_cho.png")

# ---------------------------------------------------------------- Hình 10
g = arm_geom("SE")
gm = arm_geom("SE", 1)
to_st = g["to_st"]
fig, ax = plt.subplots(figsize=(11, 7.4))
draw_arm_background(ax, g, g["s_c"] + 13)
car = adapter._sample(g["path"])
stc = to_st(car.points)
hw = sim._half_width_by_occupied[2]
lo = to_st(lane_path(g["conn"], g["shift"], offset=-hw))
hi = to_st(lane_path(g["conn"], g["shift"], offset=hw))
ax.fill(np.r_[lo[:, 0], hi[::-1, 0]], np.r_[lo[:, 1], hi[::-1, 1]], color=C2, alpha=0.18, lw=0)
ax.plot(stc[:, 0], stc[:, 1], color=C2, lw=2.2,
        label=f"ô tô quay đầu {g['path']} (xuất phát sublane {g['j']}–{g['j'] + 1} tính từ dải phân cách)")
mot = to_st(adapter._sample(gm["path"]).points)
ax.plot(mot[:, 0], mot[:, 1], color=C3, lw=1.8,
        label=f"xe máy quay đầu {gm['path']} (sublane trong cùng): không cắt ai cùng nhánh")
n_cross = 0
for conn, lanes, col, name, ls in (("SE_SW", (8, 9, 10), C1, "xe máy rẽ trái SE→SW (3 sublane trong cùng)", "-"),
                                    ("SE_NW", (7, 8), "#7a7a7a", "xe máy đi thẳng SE→NW (2 sublane trong cùng)",
                                     (0, (4, 2)))):
    first = True
    for lane in lanes:
        p = adapter._sample(f"{conn}@{lane}:1")
        st = to_st(p.points)
        ax.plot(st[:, 0], st[:, 1], color=col, lw=1.3, ls=ls, label=name if first else None)
        first = False
        for z in zmap.zones(g["path"], f"{conn}@{lane}:1"):
            mask = (car.s >= z.a_in) & (car.s <= z.a_out)
            seg = stc[mask]
            mid = seg[len(seg) // 2]
            if z.kind == "cross":
                ax.plot(*mid, marker="X", ms=10, color=INK, mec="white", zorder=6)
                ax.annotate(f"cắt {conn} sublane {lane}", xy=mid,
                            xytext=(g["s_c"] - 15.5, g["ti"] + g["A"]["w_in"] - 0.6 - 1.25 * n_cross), fontsize=8,
                            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=INK2, lw=0.6),
                            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5), zorder=7)
                n_cross += 1
            else:
                ax.plot(*seg[0], marker="o", ms=6, color=INK2, zorder=6)
ax.plot([], [], "X", color=INK, ms=9, label="vùng cắt ngang: ô tô quay đầu nhường (uturn_yield / logit)")
ax.plot([], [], "o", color=INK2, ms=6, label="vùng tách làn (cùng điểm xuất phát): chỉ bám xe")
ax.set_xlim(g["s_c"] - 16, g["s_c"] + 13)
ax.set_ylim(g["to"] - g["A"]["w_out"] - 1, g["ti"] + g["A"]["w_in"] + 1)
ax.set_aspect("equal")
ax.set_xlabel("s (m), hệ toạ độ nhánh SE")
ax.set_ylabel("t (m)")
ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.1), fontsize=8.5, ncol=1)
ax.set_title("Hình 10. Vì sao phải xét cặp xe cùng nhánh (MĐ 12): ở SE, ô tô quay đầu xuất phát ngoài sublane "
             "trong cùng\nnên cắt đường xe máy rẽ trái và đi thẳng ở các sublane sát dải phân cách", loc="left",
             fontsize=10.5)
save(fig, "hinh10_cung_nhanh_SE.png")

# ---------------------------------------------------------------- Hình 11
fig, ax = plt.subplots(figsize=(8.5, 3.8))
rmax = {}
for a in ("NE", "SW", "SE", "NW"):
    A = bl.ARMS[a]
    n_in, n_out = bl.n_sub(A["w_in"]), bl.n_sub(A["w_out"])
    best = 0.0
    for k in range(n_out):
        n = min(n_in, n_out - k)
        j = min(2, n - 3)
        if j < 0:
            continue
        best = max(best, (A["med"] + k * W) / 2 + (j + 1.5) * W)
    rmax[a] = best
xs = np.arange(4)
ax.bar(xs, list(rmax.values()), width=0.55, color=C1)
for x, (a, v) in zip(xs, rmax.items()):
    ax.text(x, v - 0.35, f"{vn(v, 2)} m", ha="center", va="top", fontsize=9.5, color="white", fontweight="bold")
ax.axhline(11.6, color=INK, ls=(0, (4, 3)), lw=1)
ax.text(3.35, 11.75, "cần 11,6 m (AASHTO SU-30)", ha="right", fontsize=8.5)
ax.set_xticks(xs, [f"{a}\n(dải PC {vn(bl.ARMS[a]['med'])} m)" for a in rmax])
ax.set_ylabel("bán kính lớn nhất đạt được (m)")
ax.set_ylim(0, 13.2)
ax.set_axisbelow(True)
ax.grid(True, axis="y")
for sp in ("top", "right"):
    ax.spines[sp].set_visible(False)
ax.set_title("Hình 11. Xe nặng xuất phát từ làn trái không đủ bán kính ở nhánh nào, với mọi k (MĐ 13)", loc="left",
             fontsize=10.5)
save(fig, "hinh11_xe_nang.png")

# ---------------------------------------------------------------- Hình 12: làn ra ngẫu nhiên
Q = 0.5
fig, axes = plt.subplots(1, 2, figsize=(15, 6.6))
for ax, a in zip(axes, ("NE", "NW")):
    g = arm_geom(a)
    to_st = g["to_st"]
    s_max = g["s_c"] + 15
    draw_arm_background(ax, g, s_max)
    for occ, col, name, dx in ((1, C1, "xe máy", 0.4), (2, C2, "ô tô", 11.0)):
        opts = sim._uturn_options[a, occ]
        w = uturn_exit_weights([o["e"] for o in opts], Q)
        tot = sum(w)
        for o, wi in zip(opts, w):
            shift = (o["conn_lane"] + (occ - 1) / 2) * W
            st = to_st(lane_path(o["road"], shift))
            ax.plot(st[:, 0], st[:, 1], color=col, lw=0.8 + 3.2 * wi / tot, alpha=0.9, zorder=4)
            ax.text(s_max + dx, st[-1, 1], f"e = {o['e']} (j = {o['j']}): {vn(100 * wi / tot, 0)} %",
                    fontsize=7.6, color=col, va="center")
        ax.plot([], [], color=col, lw=2.2, label=f"{name}: {len(opts)} lựa chọn")
    ax.text(s_max + 0.4, g["ti"] + g["A"]["w_in"] + 0.6, "xe máy", fontsize=8.5, color=C1, fontweight="bold")
    ax.text(s_max + 11.0, g["ti"] + g["A"]["w_in"] + 0.6, "ô tô", fontsize=8.5, color=C2, fontweight="bold")
    ax.set_xlim(g["s_c"] - 11, s_max + 21)
    ax.set_ylim(g["to"] - g["A"]["w_out"] - 1, g["ti"] + g["A"]["w_in"] + 1.5)
    ax.set_aspect("equal")
    ax.set_xlabel("s: khoảng cách tới tâm nút (m)")
    ax.set_ylabel("t: lệch ngang (m)")
    ax.set_title(f"{a} (dải phân cách {vn(g['A']['med'])} m)", fontsize=10.5)
    ax.legend(loc="upper left", fontsize=8.5)
fig.suptitle("Hình 12. Làn ra ngẫu nhiên (mục 11): mọi lựa chọn ở NE và NW; e là sublane ra tính từ dải phân cách, "
             "j là vị trí xuất phát;\nđộ dày nét và số % là P(e) ∝ q^(e − e_min) với q = 0,5",
             x=0.01, ha="left", fontsize=11.5, fontweight="bold")
save(fig, "hinh12_lan_ra_ngau_nhien.png")
