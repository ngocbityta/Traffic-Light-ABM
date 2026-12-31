"""Compute exact cycle-level validation across Hour-2 signal cycles for:
  - Video v2 (NEW Output LeVanLuong)
  - Z6 (v2g04_0, seed 101)
  - SUMO_fair_v2 (sv2g10_0, seed 101)
vs the Hour-1 mean baseline, producing exact CkN, CkBoxR/E/S, CkLeftR/E/S,
CkTonR/E/S, CkTimeLE, CkTimeTE macros.
"""
import base64
import json
import zlib
from pathlib import Path
import numpy as np

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
UI_DATA = Path(__file__).resolve().parents[1] / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/mo_phong/trang/data"
H1 = ("12h30_12h50", "12h50_13h10", "13h10_13h30")
H2 = ("13h30_13h50", "13h50_14h00", "14h00_14h20", "14h20_14h30")


def unpack_track(obj, step=0.5):
    raw = zlib.decompress(base64.b64decode(obj["b"]))
    m = obj["m"]
    dx = np.frombuffer(raw, dtype=np.int16, count=m, offset=0)
    dy = np.frombuffer(raw, dtype=np.int16, count=m, offset=2 * m)
    pos = 0
    recs = []
    for cls, mv, arm, to, ti, to_, f, n, x0, y0, _ in obj["xe"]:
        # Reconstruct positions in meters (0.05 m units)
        if n > 1:
            d1x = np.cumsum(dx[pos:pos + n - 1].astype(np.int64))
            d1y = np.cumsum(dy[pos:pos + n - 1].astype(np.int64))
            xs = np.r_[x0, x0 + np.cumsum(d1x)] * 0.05
            ys = np.r_[y0, y0 + np.cumsum(d1y)] * 0.05
            pos += n - 1
        else:
            xs = np.array([x0 * 0.05])
            ys = np.array([y0 * 0.05])
        ts = (f + np.arange(n)) * step
        recs.append((arm, mv, ti, to_, ts, xs, ys))
    return recs


def cycle_stats(recs, g_lvl, g_nw):
    """Per-cycle metrics for one LVL green [a, b] followed by NW green onset g_nw."""
    a, b = g_lvl
    # In-box approximation in UI coords: radius < 22 m from center (0, 0) ~ box interior,
    # Wait: use exact (ti <= t <= to_) for vehicles inside the box!
    box_n, left_n, ton_nw = [], [], 0
    ts_grid = np.arange(a + 5.0, b, 5.0)
    if len(ts_grid) == 0:
        return None
    # Count vehicles in box (ti <= t < to_) across 5s grid of LVL green
    t_in_arr = np.array([r[2] if r[2] is not None else -1e9 for r in recs])
    t_out_arr = np.array([r[3] if r[3] is not None else 1e9 for r in recs])
    arm_arr = np.array([r[0] for r in recs])
    mv_arr = np.array([r[1] for r in recs])
    has_ti = np.array([r[2] is not None for r in recs])
    has_to = np.array([r[3] is not None for r in recs])
    is_lvl = np.isin(arm_arr, ("NE", "SW"))
    is_lvl_L = is_lvl & (mv_arr == "L")
    is_lvl_T = is_lvl & (mv_arr == "T")

    for t in ts_grid:
        in_box = has_ti & (t_in_arr <= t) & (t < t_out_arr) & (t - t_in_arr < 100.0)
        box_n.append(float(in_box.sum()))
        left_n.append(float((in_box & is_lvl_L).sum()))
    # Vehicles still in the box when NW gets green (from LVL green cycle [a, g_nw))
    ton = int((has_ti & (t_in_arr >= a) & (t_in_arr < g_nw) & (t_out_arr > g_nw) & (is_lvl)).sum())
    # Traversal times for LVL left & through entering during [a, b+4]
    mL = has_ti & has_to & is_lvl_L & (t_in_arr >= a) & (t_in_arr < b + 4.0)
    mT = has_ti & has_to & is_lvl_T & (t_in_arr >= a) & (t_in_arr < b + 4.0)
    ttL = float(np.mean(t_out_arr[mL] - t_in_arr[mL])) if mL.any() else float("nan")
    ttT = float(np.mean(t_out_arr[mT] - t_in_arr[mT])) if mT.any() else float("nan")
    return dict(box=float(np.mean(box_n)), left=float(np.mean(left_n)), ton=float(ton), ttL=ttL, ttT=ttT)


def collect(clips):
    out = {"video": [], "model": [], "sumo": []}
    for c in clips:
        d = json.loads((UI_DATA / f"{c}.json").read_text())
        dv = json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())
        lvls = d["green"]["LVL"]
        nws = [g[0] for g in d["green"]["NW_T"]]
        tracks = {k: unpack_track(d[k], d["step"]) for k in ("video", "model", "sumo")}
        for a, b in lvls:
            if a < 5.0 or b > d["len"] - 10.0:
                continue
            gnw = next((x for x in nws if x > b), None)
            if gnw is None or gnw > d["len"] - 2.0:
                continue
            for k in ("video", "model", "sumo"):
                st = cycle_stats(tracks[k], (a, b), gnw)
                if st is not None:
                    out[k].append(st)
    return out


def main():
    c1 = collect(H1)
    c2 = collect(H2)
    n_cyc = len(c2["video"])
    print(f"Cycles collected: H1={len(c1['video'])}, H2={n_cyc}")
    res = dict(n_cycles_h1=len(c1["video"]), n_cycles_h2=n_cyc, metrics={})
    for m in ("box", "left", "ton", "ttL", "ttT"):
        v1 = np.array([x[m] for x in c1["video"]], float)
        v2 = np.array([x[m] for x in c2["video"]], float)
        z2 = np.array([x[m] for x in c2["model"]], float)
        s2 = np.array([x[m] for x in c2["sumo"]], float)
        ok = np.isfinite(v2) & np.isfinite(z2) & np.isfinite(s2)
        v2, z2, s2 = v2[ok], z2[ok], s2[ok]
        mu1 = float(np.nanmean(v1))
        mae_naive = float(np.mean(np.abs(mu1 - v2)))
        mae_z6 = float(np.mean(np.abs(z2 - v2)))
        mae_su = float(np.mean(np.abs(s2 - v2)))
        r_z6 = float(np.corrcoef(v2, z2)[0, 1]) if np.std(z2) > 0 else 0.0
        r_su = float(np.corrcoef(v2, s2)[0, 1]) if np.std(s2) > 0 else 0.0
        res["metrics"][m] = dict(
            h1_mean=round(mu1, 2), h2_vid_mean=round(float(v2.mean()), 2),
            mae_naive=round(mae_naive, 2), mae_z6=round(mae_z6, 2), mae_sumo=round(mae_su, 2),
            pct_of_naive_z6=round(100.0 * mae_z6 / max(1e-6, mae_naive), 1),
            pct_of_naive_sumo=round(100.0 * mae_su / max(1e-6, mae_naive), 1),
            r_z6=round(r_z6, 3), r_sumo=round(r_su, 3),
        )
        print(f"  {m:5s}: r_Z6={r_z6:.3f} (err={100*mae_z6/mae_naive:.0f}% of H1-mean) | r_SUMO={r_su:.3f} (err={100*mae_su/mae_naive:.0f}% of H1-mean)")
    (WORK / "sec7_z6" / "cycle_regression_v2.json").write_text(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
