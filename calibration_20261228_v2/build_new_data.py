"""Rebuild video_*.json.gz, dau_vao_*.json, and Table 2 logit (LGT) directly from the
updated /Users/mac/Documents/GAMA/Output LeVanLuong dataset (pickup trucks corrected HV -> CAR).

Uses the exact same measurement pipeline (do_chi_so_tu_quy_dao, danh_gia, chi_so_nhin, luat_thu_tu)
and exact same cycle-by-cycle signal plan (xanh, dai, lvl1) from the original dau_vao_*.json files.
"""
import gzip
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path
import numpy as np
import pandas as pd

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

OLD_ROOT = Path(__file__).resolve().parents[1] / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/ma_nguon/kho_ma_nguon_20261227"
NEW_TRAJ = Path(__file__).resolve().parents[1] / "Output LeVanLuong"
OUT = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
(OUT / "video").mkdir(parents=True, exist_ok=True)
(OUT / "du_lieu").mkdir(parents=True, exist_ok=True)
(OUT / "encounters").mkdir(parents=True, exist_ok=True)

sys.path[:0] = [str(OLD_ROOT / "analysis"), str(OLD_ROOT / "simulator")]
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import danh_gia as DG  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import luat_thu_tu as LT  # noqa: E402
import reproduce as R  # noqa: E402

VANG = 4.0


def signal_from_dau_vao(dv):
    xanh, dai = dv["xanh"], float(dv["dai"])
    ck = [g[0] + VANG + max(g[2] + VANG, g[1] + VANG + g[3] + VANG) for g in xanh]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - dv["lvl1"])
    den = [[], [], [], []]
    for s, g in zip(dau, xanh):
        h = s + g[0] + VANG
        den[0].append((float(s), float(s + g[0])))
        den[1].append((float(h), float(h + g[1])))
        den[2].append((float(h), float(h + g[2])))
        den[3].append((float(h + g[1] + VANG), float(h + g[1] + VANG + g[3])))
    den_rel = [[(a - t0, b - t0) for a, b in z] for z in den]
    ON = {p: np.array([a for a, _ in den_rel[i]], float) for p, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
    return den_rel, ON, dai


def process_clip(clip):
    t_wall = time.time()
    dv_old = json.loads((OLD_ROOT / f"simulator/du_lieu/dau_vao_{clip}.json").read_text())
    den_rel, ON, dai = signal_from_dau_vao(dv_old)

    # Read new trajectories_all.csv (pickup trucks reclassified HV -> CAR)
    d = pd.read_csv(NEW_TRAJ / f"output_trajectories_{clip}/trajectories_all.csv").sort_values(["cid", "time_sec"])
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
    V = Q.bang_xe(D, M, Q.VACH)
    X = dict(D=D, V=V, ON=ON, L=dai, K=Q.KV, N=Q.VACH)

    # Measure video metrics using exact same code as simulator!
    res = DG.tho(X, True)
    res["them"] = CS.tho_them(X, den_rel)

    # Save new video_<clip>.json.gz
    with gzip.open(OUT / f"video/video_{clip}.json.gz", "wt", compresslevel=5) as f:
        json.dump(res, f, separators=(",", ":"))

    # Build new dau_vao_<clip>.json matching old schema identically
    W = LT.bang(X)
    T = W[(W.vao >= 0) & (W.vao < dai)].copy()
    # cham = time vehicle was visible before crossing the stop line (tin - t_first_seen)
    t_first = D.groupby("cid").t.min()
    # Check if vehicle had visible queued/approach segment before crossing
    xe_new = {}
    luu_new = {}
    co_cau_new = {}
    for arm in ("NE", "SW", "NW", "SE"):
        sub = T[T.arm == arm].sort_values("vao")
        rows = []
        for cid, row in sub.iterrows():
            tin = float(row.vao)
            cls = str(row.cls)
            mv = str(row.move) if pd.notna(row.move) and str(row.move) in ("L", "T", "R", "U") else None
            # cham = time observed before crossing stop line (None if extrapolated / not seen early)
            if pd.notna(row.tin) and cid in t_first.index:
                ch = float(row.tin - t_first.loc[cid])
                cham = ch if ch >= 0.0 else None
            else:
                cham = None
            rows.append([tin, cls, mv, cham])
        xe_new[arm] = rows
        luu_new[arm] = 3600.0 * len(sub) / dai
        known = sub[sub.move.isin(["L", "T", "R", "U"])]
        vc = known.groupby(["cls", "move"]).size()
        tot = float(vc.sum())
        co_cau_new[arm] = [[str(c), str(m), float(cnt / tot)] for (c, m), cnt in sorted(vc.items())]

    dv_new = dict(
        doan=clip,
        dai=dai,
        lvl1=dv_old["lvl1"],
        xanh=dv_old["xanh"],
        xe=xe_new,
        luu=luu_new,
        co_cau=co_cau_new,
    )
    (OUT / f"du_lieu/dau_vao_{clip}.json").write_text(json.dumps(dv_new, separators=(",", ":")))

    # Also extract encounter tables (L and U) for Table 2 logit re-estimation
    enc_L = LT.mau(X, arms=("NE", "SW"), re="L")
    enc_L["clip"] = clip
    enc_L["hour"] = 1 if clip in R.HOUR[1] else 2
    enc_U = LT.mau(X, arms=("NE", "SW"), re="U")
    enc_U["clip"] = clip
    enc_U["hour"] = 1 if clip in R.HOUR[1] else 2
    enc_L.to_csv(OUT / f"encounters/enc_L_{clip}.csv.gz", index=False)
    enc_U.to_csv(OUT / f"encounters/enc_U_{clip}.csv.gz", index=False)

    # Also extract class-movement counts for summary comparison
    cls_counts = {c: int((T.cls == c).sum()) for c in ("MC", "CAR", "HV")}
    return clip, cls_counts, res["q"], len(enc_L), len(enc_U), round(time.time() - t_wall, 1), float(d.time_sec.max())


def main():
    clips = list(R.HOUR[1]) + list(R.HOUR[2])
    with mp.get_context("spawn").Pool(7) as pool:
        outs = pool.map(process_clip, clips)
    print("=== REBUILT VIDEO DATA FROM Output LeVanLuong ===")
    for clip, cc, q, nL, nU, wall, tmax in outs:
        dv_old = json.loads((OLD_ROOT / f"simulator/du_lieu/dau_vao_{clip}.json").read_text())
        old_cc = {c: sum(1 for r in sum(dv_old["xe"].values(), []) if r[1] == c) for c in ("MC", "CAR", "HV")}
        print(f"  {clip}: old={old_cc} -> new={cc} | q={q} | encL={nL} encU={nU} | tmax={tmax:.1f}s (dai={dv_old['dai']}) ({wall}s)", flush=True)

    # Compare pooled Hour 1 and Hour 2 video metrics (old vs new)
    for h in (1, 2):
        v_old = R.pool(json.loads(gzip.open(str(OLD_ROOT / f"results/video/video_{c}.json.gz"), "rt").read()) for c in R.HOUR[h])
        v_new = R.pool(json.loads(gzip.open(str(OUT / f"video/video_{c}.json.gz"), "rt").read()) for c in R.HOUR[h])
        print(f"\n=== HOUR {h} POOLED VIDEO DIFF (old -> new) ===")
        for k in ("q_NE", "q_SW", "q_NW", "q_SE", "tb_LVL_L", "med_LVL_L", "tb_LVL_T", "med_LVL_T",
                  "tb_NW_L", "tb_SE_L", "trai_truoc", "nguong", "phanh_med", "phanh_dung", "vc_med",
                  "trai_dung_pct", "xe_nut", "xa10_LVL", "xa10_NW", "xa10_SE", "khe_1", "dung0", "khe50",
                  "giat85", "tbTO_L", "tbTO_T", "sotTO"):
            print(f"  {k:15s}: old={v_old[k]:8.3f}  ->  new={v_new[k]:8.3f}  (diff={v_new[k]-v_old[k]:+7.3f})")

    # Re-estimate Table 2 logit (L and U) on NEW Hour 1 and evaluate on NEW Hour 2
    print("\n=== TABLE 2 LOGIT RE-ESTIMATION (NEW DATA) ===")
    enc_L = pd.concat([pd.read_csv(OUT / f"encounters/enc_L_{c}.csv.gz") for c in clips], ignore_index=True)
    enc_U = pd.concat([pd.read_csv(OUT / f"encounters/enc_U_{c}.csv.gz") for c in clips], ignore_index=True)
    logit_summary = {}
    for name, df in (("L", enc_L), ("U", enc_U)):
        f1 = df[df.hour == 1]
        f2 = df[df.hour == 2]
        cot = LT.COT
        b_all, se_all, acc1 = LT.khop(f1, cot, 0.0)
        b_lead, _, acc1_lead = LT.khop(f1, ["lead"], 0.0)
        p2, y2 = LT.doan(f2, b_all, cot)
        acc2 = float(((p2 > 0.5) == (y2 > 0.5)).mean())
        p2l, y2l = LT.doan(f2, b_lead, ["lead"])
        acc2_lead = float(((p2l > 0.5) == (y2l > 0.5)).mean())
        n1 = int(f1[cot].notna().all(axis=1).sum())
        n2 = int(f2[cot].notna().all(axis=1).sum())
        print(f"  [{name}] H1 n={n1} acc_full={acc1*100:.2f}% acc_lead={acc1_lead*100:.2f}% | H2 n={n2} acc_full={acc2*100:.2f}% acc_lead={acc2_lead*100:.2f}%")
        print(f"       beta (const, lead, cm, cf, sm, sf, gm, gf) = {[round(float(x), 3) for x in b_all]}")
        print(f"       SE                                         = {[round(float(x), 3) for x in se_all]}")
        logit_summary[name] = dict(
            n1=n1, n2=n2, acc1=acc1, acc1_lead=acc1_lead, acc2=acc2, acc2_lead=acc2_lead,
            beta=[float(x) for x in b_all], se=[float(x) for x in se_all],
            beta_lead=[float(x) for x in b_lead],
        )
    (OUT / "logit_new.json").write_text(json.dumps(logit_summary, indent=2))
    print("\nSaved ->", OUT / "logit_new.json")


if __name__ == "__main__":
    main()
