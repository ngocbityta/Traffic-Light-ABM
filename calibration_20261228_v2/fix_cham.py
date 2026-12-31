"""Set cham = min speed before crossing stop line (m/s) in all 7 dau_vao_*.json files,
matching mo_phong.py's moving-arrival check (cham >= 2.0 m/s) identically to the original data.
"""
import json
import multiprocessing as mp
import os
import sys
from pathlib import Path
import numpy as np
import pandas as pd

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

OLD = Path(__file__).resolve().parents[1] / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/ma_nguon/kho_ma_nguon_20261227"
NEW = Path(__file__).resolve().parents[1] / "Output LeVanLuong"
V2 = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
sys.path[:0] = [str(OLD / "analysis"), str(OLD / "simulator")]
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import reproduce as R  # noqa: E402


def fix_clip(clip):
    dv = json.loads((V2 / f"du_lieu/dau_vao_{clip}.json").read_text())
    d = pd.read_csv(NEW / f"output_trajectories_{clip}/trajectories_all.csv").sort_values(["cid", "time_sec"])
    H = Q.phep_chieu(d)
    q = pd.DataFrame(dict(cid=d.cid, cls=d.veh_type.map(Q.LOAI), t=d.time_sec, x=d.x_m, y=d.y_m))
    D = Q.lam_tron(q, H)
    g = d.groupby("cid")
    M = pd.DataFrame(dict(
        cls=g.veh_type.first().map(Q.LOAI),
        arm=g.entry_arm.first(),
        to=g.exit_arm.first(),
        move=g.direction.first().map(Q.HUONG),
    ))
    W = Q.bang_xe(D, M, Q.VACH)
    T = W[(W.vao >= 0) & (W.vao < dv["dai"])]
    pre = D.merge(T[["tin"]].reset_index(), on="cid")
    pre = pre[pre.t <= pre.tin + 0.05]
    vmin_pre = pre.groupby("cid").v.apply(lambda s: float(np.maximum(0.0, s.abs().min())))
    xe_new = {}
    for arm in ("NE", "SW", "NW", "SE"):
        sub = T[T.arm == arm].sort_values("vao")
        rows = []
        for cid, row in sub.iterrows():
            tin = float(row.vao)
            cls = str(row.cls)
            mv = str(row.move) if pd.notna(row.move) and str(row.move) in ("L", "T", "R", "U") else None
            cham = float(vmin_pre.loc[cid]) if (pd.notna(row.tin) and cid in vmin_pre.index) else None
            rows.append([tin, cls, mv, cham])
        xe_new[arm] = rows
    dv["xe"] = xe_new
    (V2 / f"du_lieu/dau_vao_{clip}.json").write_text(json.dumps(dv, separators=(",", ":")))
    return clip


def main():
    clips = list(R.HOUR[1]) + list(R.HOUR[2])
    with mp.get_context("spawn").Pool(7) as pool:
        done = pool.map(fix_clip, clips)
    print("Fixed cham in:", done)
    dv_n = json.loads((V2 / "du_lieu/dau_vao_12h30_12h50.json").read_text())
    ck = [g[0] + 4.0 + max(g[2] + 4.0, g[1] + 4.0 + g[3] + 4.0) for g in dv_n["xanh"]]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - dv_n["lvl1"])
    bat_list = dau - t0
    xs = [(r[0] - bat_list[max(0, np.searchsorted(bat_list, r[0]) - 1)], r[3]) for r in dv_n["xe"]["NE"] if r[3] is not None]
    arr = np.array(xs)
    print("NEW FIXED cham NE buckets:")
    for lo, hi in ((0, 5), (5, 11), (11, 25), (25, 65)):
        m = (arr[:, 0] >= lo) & (arr[:, 0] < hi)
        if m.sum():
            print(f"  dt_green [{lo:2d},{hi:2d}): n={m.sum():3d} med_cham={np.median(arr[m,1]):.2f} p90={np.quantile(arr[m,1],0.9):.2f} frac>=2={np.mean(arr[m,1]>=2):.3f}")


if __name__ == "__main__":
    main()
