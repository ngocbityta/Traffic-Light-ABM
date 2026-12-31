"""Generate two separate, clean, minimalist publication figures (zero text clutter):
  1. fig_camera_plan.pdf / .png : Top-down plan view (North up) showing BRG Le Van Luong & FOV footprint
  2. fig_camera_side.pdf / .png : Side elevation view showing height (44.3 m), pitch (38.5 deg), & box coverage

All detailed optics numbers (resolution, f, HFOV/VFOV, near/center/far distances) live in the caption/text.
"""
import json
import math
import re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPoly, Rectangle, Wedge

UI_HTML = Path(__file__).resolve().parents[1] / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/mo_phong/trang/index.html"
OUT_EXP = Path(__file__).resolve().parents[1] / "calibration_20261228_v2/exports"
OUT_MS = Path(__file__).resolve().parents[1] / "manuscript"


def load_map():
    m = re.search(r"const MAP=(\{.*?\});", UI_HTML.read_text())
    assert m, "MAP not found"
    return json.loads(m.group(1))


def frustum_ground_quad(cam_xy, target_xy, h=44.3, pitch_deg=38.5, w_px=3840, h_px=2160, f_px=3462.0):
    fwd2 = target_xy - cam_xy
    fwd2 = fwd2 / np.linalg.norm(fwd2)
    right2 = np.array([fwd2[1], -fwd2[0]])
    p = math.radians(pitch_deg)
    z_cam = np.array([fwd2[0] * math.cos(p), fwd2[1] * math.cos(p), -math.sin(p)])
    x_cam = np.array([right2[0], right2[1], 0.0])
    y_cam = np.cross(z_cam, x_cam)
    if y_cam[2] > 0:
        y_cam = -y_cam
    cam3 = np.array([cam_xy[0], cam_xy[1], h])
    pts = []
    for u, v in [(-w_px / 2, -h_px / 2), (w_px / 2, -h_px / 2), (w_px / 2, h_px / 2), (-w_px / 2, h_px / 2)]:
        ray = (u / f_px) * x_cam + (v / f_px) * y_cam + z_cam
        t = -cam3[2] / ray[2]
        pts.append((cam3 + t * ray)[:2])
    t_c = -cam3[2] / z_cam[2]
    return np.array(pts), (cam3 + t_c * z_cam)[:2]


def main():
    MAP = load_map()
    h = 44.3
    pitch = 38.5
    f_px = 3462.0
    hfov = math.degrees(2 * math.atan(3840 / (2 * f_px)))
    vfov = math.degrees(2 * math.atan(2160 / (2 * f_px)))
    d_near = h / math.tan(math.radians(pitch + vfov / 2))
    d_ctr = h / math.tan(math.radians(pitch))
    d_far = h / math.tan(math.radians(pitch - vfov / 2))

    target = np.array([0.0, 0.0])
    az = math.radians(-7.0)
    cam_xy = np.array([d_ctr * math.cos(az), d_ctr * math.sin(az)])
    quad, ctr = frustum_ground_quad(cam_xy, target, h=h, pitch_deg=pitch, f_px=f_px)

    ang_b = math.radians(-42.0)
    ub = np.array([math.cos(ang_b), math.sin(ang_b)])
    vb = np.array([-math.sin(ang_b), math.cos(ang_b)])
    p0 = cam_xy + np.array([2.0, -0.5])
    bldg = np.array([
        p0 - 4 * ub + 2 * vb,
        p0 + 34 * ub + 2 * vb,
        p0 + 34 * ub + 38 * vb,
        p0 - 2 * ub + 38 * vb,
        p0 - 11 * ub + 20 * vb,
    ])

    # ================= FIGURE 1: TOP-DOWN PLAN VIEW =================
    fig, ax = plt.subplots(figsize=(6.4, 5.2), dpi=220)
    ax.set_facecolor("#f7f8f6")
    for poly in MAP["asphalt"]:
        ax.add_patch(MplPoly(poly, closed=True, facecolor="#dcdfe0", edgecolor="#b5bcc0", lw=0.45, zorder=1))
    for poly in MAP["brt"]:
        ax.add_patch(MplPoly(poly, closed=True, facecolor="#ecdab8", edgecolor="none", zorder=2))
    for poly in MAP["crosswalk"]:
        ax.add_patch(MplPoly(poly, closed=True, facecolor="#cbd0d1", edgecolor="none", zorder=3))
    for poly in MAP["median"]:
        ax.add_patch(MplPoly(poly, closed=True, facecolor="#a6bda2", edgecolor="#7d9878", lw=0.4, zorder=4))
    for _, st in MAP["stop"].items():
        p1, p2 = st[0], st[1]
        ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color="#ffffff", lw=2.0, zorder=5)
        ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color="#4a5860", lw=0.8, ls="--", zorder=5)

    # Clean FOV footprint & optical axis
    ax.add_patch(MplPoly(quad, closed=True, facecolor="#2268A6", alpha=0.14, edgecolor="#2268A6", lw=1.5, ls="--", zorder=6))
    for k in (0, 1, 2, 3):
        ax.plot([cam_xy[0], quad[k, 0]], [cam_xy[1], quad[k, 1]], color="#2268A6", lw=0.65, alpha=0.4, ls=":", zorder=6)
    ax.annotate("", xy=ctr, xytext=cam_xy, arrowprops=dict(arrowstyle="-|>,head_width=0.35,head_length=0.55", color="#C85200", lw=1.8), zorder=8)
    ax.scatter([ctr[0]], [ctr[1]], color="#C85200", s=26, marker="+", lw=1.8, zorder=9)

    in_ang = math.degrees(math.atan2(target[1] - cam_xy[1], target[0] - cam_xy[0]))
    ax.add_patch(Wedge(cam_xy, 14.5, in_ang - hfov / 2, in_ang + hfov / 2, facecolor="#C85200", alpha=0.18, edgecolor="#C85200", lw=1.0, zorder=7))
    ax.text(cam_xy[0] - 20.5, cam_xy[1] + 5.2, f"{hfov:.0f}°", color="#9c3f00", fontsize=8.4, fontweight="bold", zorder=10)

    # BRG Le Van Luong building
    ax.add_patch(MplPoly(bldg, closed=True, facecolor="#cfd5da", edgecolor="#4a5860", lw=1.2, hatch="///", alpha=0.88, zorder=7))
    bctr = bldg.mean(axis=0)
    ax.text(bctr[0] - 2.0, bctr[1] - 1.5, "BRG\nLe Van Luong", ha="center", va="center", fontsize=8.2, fontweight="bold", color="#222e36",
            bbox=dict(boxstyle="round,pad=0.25", facecolor="white", edgecolor="#9aa6ae", alpha=0.92), zorder=11)

    # Camera pin
    ax.scatter([cam_xy[0]], [cam_xy[1]], color="#C82828", edgecolor="white", lw=1.6, s=125, marker="o", zorder=12)
    ax.text(cam_xy[0] - 1.5, cam_xy[1] - 6.8, "Camera", ha="center", fontsize=8.2, fontweight="bold", color="#9e1c1c",
            bbox=dict(boxstyle="round,pad=0.16", facecolor="white", edgecolor="#e0b0b0", alpha=0.92), zorder=12)

    # Minimal arm labels
    for arm, pos in (("NE", (34, 34)), ("SW", (-37, -34)), ("NW", (-35, 36)), ("SE", (36, -42))):
        ax.text(pos[0], pos[1], arm, ha="center", va="center", fontsize=8.6, fontweight="bold", color="#16202a",
                bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="none", alpha=0.82), zorder=10)

    # North arrow + clean 20 m scale bar
    ax.annotate("", xy=(-55, 52), xytext=(-55, 38), arrowprops=dict(arrowstyle="-|>,head_width=0.35,head_length=0.5", color="#16202a", lw=1.6), zorder=12)
    ax.text(-55, 54.0, "N", ha="center", va="bottom", fontsize=9.5, fontweight="bold", color="#16202a")
    ax.plot([63, 83], [-54, -54], color="#16202a", lw=2.2, zorder=12)
    ax.plot([63, 63], [-55.6, -52.4], color="#16202a", lw=1.4, zorder=12)
    ax.plot([83, 83], [-55.6, -52.4], color="#16202a", lw=1.4, zorder=12)
    ax.text(73, -51.4, "20 m", ha="center", fontsize=8.0, fontweight="bold", color="#16202a")

    ax.set_xlim(-64, 92)
    ax.set_ylim(-62, 62)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_edgecolor("#b5bcc0")
        sp.set_lw(0.8)
    fig.tight_layout(pad=0.6)
    fig.savefig(OUT_EXP / "fig_camera_plan.png", dpi=220)
    fig.savefig(OUT_EXP / "fig_camera_plan.pdf")
    fig.savefig(OUT_MS / "fig_camera_plan.pdf")
    plt.close(fig)

    # ================= FIGURE 2: SIDE ELEVATION VIEW =================
    fig, ax = plt.subplots(figsize=(6.8, 3.6), dpi=220)
    ax.set_facecolor("#fbfcfa")
    ax.plot([-20, 126], [0, 0], color="#4a5860", lw=1.8, zorder=3)
    ax.add_patch(Rectangle((-20, -6), 146, 6, facecolor="#e2e5e6", edgecolor="none", zorder=1))

    # BRG tower
    ax.add_patch(Rectangle((-14, 0), 14, 48.0, facecolor="#cfd5da", edgecolor="#4a5860", lw=1.2, hatch="///", zorder=2))
    ax.text(-7, 24, "BRG\nLe Van\nLuong", ha="center", va="center", fontsize=7.6, fontweight="bold", color="#222e36",
            bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="#9aa6ae", alpha=0.92), zorder=5)

    # Intersection box marker
    ax.add_patch(Rectangle((d_ctr - 22, -0.6), 44, 2.0, facecolor="#ecdab8", edgecolor="#C85200", lw=1.1, zorder=4))
    ax.text(d_ctr, -8.0, "Intersection box", ha="center", va="top", fontsize=8.2, color="#8a3800", fontweight="bold")

    # Viewing cone & optical axis
    ax.add_patch(MplPoly([(0, h), (d_near, 0), (d_far, 0)], closed=True, facecolor="#2268A6", alpha=0.14, edgecolor="#2268A6", lw=1.4, ls="--", zorder=3))
    ax.plot([0, 32], [h, h], color="#666666", lw=0.9, ls=":", zorder=3)
    ax.annotate("", xy=(d_ctr, 0), xytext=(0, h), arrowprops=dict(arrowstyle="-|>,head_width=0.35,head_length=0.55", color="#C85200", lw=1.9), zorder=6)

    # Pitch angle arc only (clean!)
    ax.add_patch(Wedge((0, h), 19.0, -pitch, 0, facecolor="#C85200", alpha=0.22, edgecolor="#C85200", lw=1.0, zorder=5))
    ax.text(21.5, h - 5.5, f"{pitch:.1f}°", fontsize=8.6, fontweight="bold", color="#9c3f00",
            bbox=dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.88), zorder=7)

    # Camera marker
    ax.scatter([0], [h], color="#C82828", edgecolor="white", lw=1.6, s=125, marker="o", zorder=8)
    ax.text(2.5, h + 3.0, "Camera", fontsize=8.4, fontweight="bold", color="#9e1c1c", ha="left")

    # Height arrow only (clean!)
    ax.annotate("", xy=(-16.8, h), xytext=(-16.8, 0), arrowprops=dict(arrowstyle="<->", color="#222", lw=1.1))
    ax.text(-18.5, h / 2, f"{h:.1f} m", rotation=90, va="center", ha="right", fontsize=8.4, fontweight="bold")

    # Horizontal ground distance arrow to box center (55.7 m)
    ax.annotate("", xy=(d_ctr, 6.2), xytext=(0, 6.2), arrowprops=dict(arrowstyle="<->", color="#4a5860", lw=1.0))
    ax.text(d_ctr * 0.45, 7.8, f"{d_ctr:.1f} m", ha="center", va="bottom", fontsize=7.8, color="#333e45", fontweight="bold")

    ax.set_xlim(-24, 126)
    ax.set_ylim(-15, 55)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_edgecolor("#b5bcc0")
        sp.set_lw(0.8)
    fig.tight_layout(pad=0.6)
    fig.savefig(OUT_EXP / "fig_camera_side.png", dpi=220)
    fig.savefig(OUT_EXP / "fig_camera_side.pdf")
    fig.savefig(OUT_MS / "fig_camera_side.pdf")
    plt.close(fig)
    print("Saved fig_camera_plan.png/.pdf and fig_camera_side.png/.pdf cleanly!")


if __name__ == "__main__":
    main()
