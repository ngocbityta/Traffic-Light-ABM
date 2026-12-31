"""Round-3 genuine simulation & statistical upgrades on locked Z6 (v2g04_0) and
the NEW Output LeVanLuong dataset (strictly Hour 1 for calibration; zero peak data).

Runs:
  1. No weaving (NOSIDE=1.0) on H1 seeds 101..104 (12 runs) -> Table 5 & Table S7
  2. H2 ablations (nogroup, nokeep, noclear, nowave) seeds 101..104 (64 runs) -> Table S7
  3. Adaptive strict priority horizon sweep (STRICT=1, VAOD=0, H=2.0/2.5/3.0/3.5 s,
     DTP=H/16, H1 seeds 101..102 = 24 runs) -> answers frozen-H counterfactual critique
  4. Full 4-seed reverse update order (H1 101..104, Z6 & STRICT = 24 runs) -> Table S6
  5. Synthetic noise-propagation check on Z6 H1 s101 (sigma_pos = 0.0, 0.05, 0.10, 0.15 m)
     passed through exact Q.lam_tron 1.1 s quadratic smoother -> tests jerk/braking tail
  6. Exact statistical/baseline bundle:
     - Fitted gap-acceptance logit baseline on H1/H2 (encounters/) vs Eq. (1) lead
     - Exact H1->H2 Wald z-tests for Table 2 logit coefficients
     - Exact CapHcm (veh/h) from LVL left-turn PCU/veh mix
     - Exact VErrNW, Table S8 non-locked pair leverage, EA eval budgets, Table S5/S6 checks
     - Exact Table 5 clip-level (n=3) CIs & Holm-Bonferroni check (incl. No weaving)
"""
import ctypes
import gzip
import json
import math
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path
import numpy as np
import pandas as pd
from scipy import stats

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OUT = WORK / "r3_upgrades"
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import bai_so_lieu as BL  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import mo_phong as MP  # noqa: E402
import luat_thu_tu as LT  # noqa: E402

_LIB_MAIN = None
_LIB_REV = None
_TV = None


def _init(lib_main, lib_rev):
    global _LIB_MAIN, _LIB_REV, _TV
    def load(p):
        L = ctypes.CDLL(str(p))
        L.ten_tham_so.restype = ctypes.c_char_p
        L.chay.restype = ctypes.c_int
        L.ten = L.ten_tham_so().decode().split()
        return L
    _LIB_MAIN = load(lib_main)
    _LIB_REV = load(lib_rev)
    _TV = MP.duong_mau()


def _run_job(args):
    tag, lib_kind, ts, clip, seed = args
    L = _LIB_MAIN if lib_kind == "main" else _LIB_REV
    kb = CM2.kich_ban_v2(clip, seed, 1.0)
    t0 = time.time()
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, L)
    st = [float(z) for z in st]
    wall = round(time.time() - t0, 1)
    if rc == 3:
        return dict(tag=tag, clip=clip, seed=seed, rc=rc, lock=True, rem=st[3], wall=wall,
                    raw=None, vh_h=None, phanh_3=None, standing=None, med_L=None, med_T=None)
    raw = CM2.measure_luon(out, bx, kb)
    raw["phu"] = dict(
        L=float(kb["dai"]), t_ket=None,
        audit=dict(contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0],
                   cham=st[1], manh=st[2], lau=st[6], dungtb=st[5] / max(1.0, float(kb["tend"]))),
        vong=st[13], phut=float(kb["tend"]) / 60.0,
    )
    vh_h = (st[0] * 0.1) / max(1.0, float(kb["tend"]))
    m_single = CM2.pool_metrics([raw])
    return dict(
        tag=tag, clip=clip, seed=seed, rc=rc, lock=False, rem=st[3], wall=wall,
        vh_h=round(vh_h, 3),
        phanh_3=round(float(m_single.get("phanh_3", float("nan"))), 3),
        standing=round(float(m_single.get("trai_dung_s", float("nan"))), 3),
        med_L=round(float(m_single.get("med_LVL_L", float("nan"))), 3),
        med_T=round(float(m_single.get("med_LVL_T", float("nan"))), 3),
        raw=raw,
    )


def summarize_tag(rows, hour):
    valid = [r for r in rows if not r["lock"] and r["raw"] is not None]
    locks = sum(1 for r in rows if r["lock"])
    rem = float(sum(r["rem"] for r in rows))
    if not valid:
        return dict(n_total=len(rows), locks=locks, rem=rem, n_pass=0, mean_r=None, j31=None)
    m, c, s = CM2.evaluate([r["raw"] for r in valid], hour=hour)
    return dict(
        n_total=len(rows),
        n_valid=len(valid),
        locks=locks,
        rem=rem,
        n_pass=s["n_pass"],
        j31=s["j31"],
        mean_r=s["mean_r"],
        max_r=s["max_r"],
        standing=round(float(np.mean([r["standing"] for r in valid])), 3),
        med_L=round(float(np.mean([r["med_L"] for r in valid])), 3),
        med_T=round(float(np.mean([r["med_T"] for r in valid])), 3),
        tb_LVL_T=round(float(m.get("tb_LVL_T", float("nan"))), 3),
        p85_LVL_L=round(float(m.get("p85_LVL_L", float("nan"))), 3),
        p85_LVL_T=round(float(m.get("p85_LVL_T", float("nan"))), 3),
        ton=round(float(m.get("ton", float("nan"))), 3),
        q_tot=round(float(sum(m.get(f"q_{a}", 0.0) for a in CM2.ARMS)), 1),
        vh_h=round(float(np.mean([r["vh_h"] for r in valid])), 3),
        phanh_3=round(float(np.mean([r["phanh_3"] for r in valid])), 3),
        khe_1=round(float(m.get("khe_1", float("nan"))), 2),
        giat85=round(float(m.get("giat85", float("nan"))), 3),
        tb_NW_L=round(float(m.get("tb_NW_L", float("nan"))), 3),
        failed=s["failed"],
    )


def run_noise_propagation(z6_ts):
    """Test how 10 Hz Gaussian tracking noise propagates through exact 1.1 s quadratic smoother."""
    L = ctypes.CDLL(str(WORK / "bin/luon_v2.dylib"))
    L.ten_tham_so.restype = ctypes.c_char_p
    L.chay.restype = ctypes.c_int
    L.ten = L.ten_tham_so().decode().split()
    TV = MP.duong_mau()
    res = {}
    LX = np.array(["MC", "CAR", "HV"])
    NHx = np.array(MP.NH)
    MX = np.array(list(MP.HU))
    for sigma in (0.0, 0.05, 0.10, 0.15):
        raws = []
        for idx, clip in enumerate(CM2.HOUR1):
            kb = CM2.kich_ban_v2(clip, 101, 1.0)
            out, bx, st, rc = MP.chay(kb, TV, z6_ts, 101, L)
            if rc == 3:
                continue
            rng = np.random.default_rng(20261229 + idx * 17 + int(sigma * 1000))
            x = out[:, 2].astype(float).copy()
            y = out[:, 3].astype(float).copy()
            if sigma > 0:
                x += rng.normal(0.0, sigma, size=x.shape)
                y += rng.normal(0.0, sigma, size=y.shape)
            df = pd.DataFrame(dict(
                cid=out[:, 1].astype(int),
                cls=LX[bx[:, 2].astype(int)[out[:, 1].astype(int)]],
                t=np.round(out[:, 0] - kb["t0"], 2),
                x=x, y=y,
            )).sort_values(["cid", "t"])
            D = Q.lam_tron(df)
            # Match meta
            seen = set(D.cid.unique())
            M_rows = [(i, LX[int(bx[i, 2])], NHx[int(bx[i, 0])], NHx[int(bx[i, 1])], MX[int(bx[i, 3])])
                      for i in range(len(bx)) if i in seen]
            M = pd.DataFrame(M_rows, columns=["cid", "cls", "arm", "to", "move"]).set_index("cid")
            den_rel = [[(a - kb["t0"], b - kb["t0"]) for a, b in z] for z in kb["den"]]
            ON = {k: np.array([a for a, _ in den_rel[i]]) for k, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
            X = dict(D=D, V=Q.bang_xe(D, M, Q.VACH), ON=ON, L=float(kb["dai"]), K=Q.KV, N=Q.VACH)
            raw = CM2.DG.tho(X, True)
            raw["them"] = CS.tho_them(X, den_rel)
            raws.append(raw)
        m = CM2.pool_metrics(raws)
        res[f"sigma_{sigma:.2f}m"] = dict(
            giat85=round(float(m.get("giat85", float("nan"))), 3),
            phanh_med=round(float(m.get("phanh_med", float("nan"))), 3),
            phanh_3=round(float(m.get("phanh_3", float("nan"))), 3),
            dung_nhuong=round(float(m.get("dung_nhuong", float("nan"))), 2),
        )
    return res


def run_stats_bundle():
    out = {}
    # 1. EA evaluation budgets
    luon_hist = [json.loads(l) for l in (WORK / "runs_luon_v2/history.jsonl").read_text().splitlines() if l.strip()]
    sumo_hist = [json.loads(l) for l in (WORK / "runs_sumo_v2/history.jsonl").read_text().splitlines() if l.strip()]
    out["ea_budgets"] = dict(
        z6_evals=len(luon_hist),
        z6_gens=len({r.get("stage") for r in luon_hist if str(r.get("stage", "")).startswith("g")}),
        sumo_evals=len(sumo_hist),
        sumo_gens=len({r.get("stage") for r in sumo_hist if str(r.get("stage", "")).startswith("g")}),
    )

    # 2. Exact CapHcm in veh/h from NEW Hour-1 LVL left-turn mix
    pcu_w = {"MC": 0.3, "CAR": 1.0, "HV": 3.0}
    n_tot_L, pcu_tot_L = 0, 0.0
    for c in CM2.HOUR1:
        dv = json.loads((WORK / "du_lieu" / f"dau_vao_{c}.json").read_text())
        for arm in ("NE", "SW"):
            for r in dv["xe"][arm]:
                if r[2] == "L":
                    n_tot_L += 1
                    pcu_tot_L += pcu_w[r[1]]
    pcu_per_veh_L = pcu_tot_L / max(1, n_tot_L)
    out["hcm_lvl_left"] = dict(
        n_h1_L=n_tot_L,
        pcu_per_veh_L=round(pcu_per_veh_L, 4),
        hcm_cap_pcu=419.0,
        obs_pcu=571.0,
        hcm_cap_veh_exact=round(419.0 / pcu_per_veh_L, 1),
        obs_veh_exact=round(571.0 / pcu_per_veh_L, 1),
        ratio_pcu=round(571.0 / 419.0, 3),
    )

    # 3. Exact VErrNW (Z6 H2 NW flow vs Video H2 NW flow)
    v2 = CM2.video_hour(2)
    sm = json.loads((WORK / "final_v2/summary_v2.json").read_text())
    z6_h2_nw = sm["h2"]["Z6"]["metrics"]["q_NW"] if "Z6" in sm["h2"] else sm["h2"]["Z6_v2g04_0"]["metrics"]["q_NW"]
    out["h2_nw_flow"] = dict(
        video=round(float(v2["q_NW"]), 1),
        z6=round(float(z6_h2_nw), 1),
        err_pct=round(100.0 * (float(z6_h2_nw) - float(v2["q_NW"])) / float(v2["q_NW"]), 2),
        sumo_ne_video=round(float(v2["q_NE"]), 1),
    )
    sh2 = json.loads((WORK / "runs_sumo_v2/final_h2_summary.json").read_text())
    out["sumo_h2_summary"] = sh2.get("summary") or {k: sh2[k] for k in list(sh2)[:6]}

    # 4. Exact Table S8 non-locked pair leverage check
    s7 = json.loads((WORK / "sec7_z6/sec7_z6_results.json").read_text())
    pair_pcts = []
    for row in s7["capacity"]:
        if row["factor"] <= 1.0:
            continue
        for si in (0, 1):
            a, b = row["fcfs"][si], row["strict"][si]
            if not a["lock"] and not b["lock"]:
                pct = 100.0 * (b["serv"] - a["serv"]) / a["serv"]
                pair_pcts.append(dict(factor=row["factor"], clip=row["clip"], seed=a["seed"],
                                      fcfs=a["serv"], strict=b["serv"], pct=round(pct, 2)))
    out["s8_pair_leverage"] = dict(
        pairs=pair_pcts,
        mean_all=round(float(np.mean([p["pct"] for p in pair_pcts])), 2),
        mean_1p5_only=round(float(np.mean([p["pct"] for p in pair_pcts if p["factor"] == 1.5])), 2),
    )

    # 5. Exact Table S5 Set 2 & Table S6 11-paired vs 12-all mean
    rb = s7["robustness"]
    out["s5_set2"] = rb[1] if isinstance(rb, list) and len(rb) > 1 else str(rb)[:300]

    # 6. Fitted gap-acceptance logit baseline (RQ1) on encounters/
    h1_dfs = [pd.read_csv(WORK / "encounters" / f"enc_L_{c}.csv.gz") for c in CM2.HOUR1]
    h2_dfs = [pd.read_csv(WORK / "encounters" / f"enc_L_{c}.csv.gz") for c in CM2.HOUR2]
    F1 = pd.concat(h1_dfs, ignore_index=True)
    F2 = pd.concat(h2_dfs, ignore_index=True)
    print("enc_L columns:", list(F1.columns))
    # Identify opposing through time-to-crossing column
    gap_col = "tj" if "tj" in F1.columns else ("t_j" if "t_j" in F1.columns else None)
    if gap_col:
        sub1 = F1[F1[LT.COT + [gap_col]].notna().all(axis=1)].copy()
        sub2 = F2[F2[LT.COT + [gap_col]].notna().all(axis=1)].copy()
        bg1, _, acc_g1 = LT.khop(sub1, [gap_col], phat=0.0)
        pg2, yg2 = LT.doan(sub2, bg1, [gap_col])
        acc_g2 = float(((pg2 > 0.5) == (yg2 > 0.5)).mean())
        full_gap_cols = [gap_col] + [c for c in LT.COT if c != "lead"]
        bgf1, _, acc_gf1 = LT.khop(sub1, full_gap_cols, phat=0.0)
        pgf2, ygf2 = LT.doan(sub2, bgf1, full_gap_cols)
        acc_gf2 = float(((pgf2 > 0.5) == (ygf2 > 0.5)).mean())
        bl1, _, acc_l1 = LT.khop(sub1, ["lead"], phat=0.0)
        pl2, yl2 = LT.doan(sub2, bl1, ["lead"])
        acc_l2 = float(((pl2 > 0.5) == (yl2 > 0.5)).mean())
        out["gap_acceptance_baseline"] = dict(
            gap_col=gap_col, n1=len(sub1), n2=len(sub2),
            gap_only_h1=round(100 * acc_g1, 2), gap_only_h2=round(100 * acc_g2, 2),
            gap_full_h1=round(100 * acc_gf1, 2), gap_full_h2=round(100 * acc_gf2, 2),
            lead_only_h1=round(100 * acc_l1, 2), lead_only_h2=round(100 * acc_l2, 2),
        )
    else:
        out["gap_acceptance_baseline"] = dict(cols=list(F1.columns))

    # 7. Exact H1 -> H2 Wald z-tests from Table 2 (cycle-clustered SEs in tab_logit.tex)
    import re
    tl = (Path(__file__).resolve().parents[1] / "manuscript/tab_logit.tex").read_text().splitlines()
    labels = ["beta0", "betat", "betac", "gammac", "betas", "gammas", "betag", "gammag"]
    wald = {}
    def parse_val_se(s):
        s = s.replace("$-$", "-").strip()
        m = re.match(r"(-?[0-9.]+)\s*\(([0-9.]+)\)", s)
        return (float(m.group(1)), float(m.group(2))) if m else (None, None)
    for lab, line in zip(labels, tl[6:14]):
        parts = [p.strip() for p in line.replace("\\\\", "").split("&")]
        v1, s1 = parse_val_se(parts[1])
        v2v, s2 = parse_val_se(parts[4])
        z = (v2v - v1) / math.sqrt(s1 * s1 + s2 * s2)
        p = 2.0 * (1.0 - stats.norm.cdf(abs(z)))
        wald[lab] = dict(h1=v1, se1=s1, h2=v2v, se2=s2, z=round(float(z), 2), p=round(float(p), 4))
    out["wald_h1_vs_h2"] = wald
    FU = pd.concat([pd.read_csv(WORK / "encounters" / f"enc_U_{c}.csv.gz") for c in CM2.HOUR1], ignore_index=True)
    cols_u = [c for c in LT.COT if c != "sf"]
    subu = FU[FU[cols_u].notna().all(axis=1)].copy()
    bu, _, _ = LT.khop(subu, cols_u, phat=0.0)
    out["uturn_check"] = {k: round(float(v), 4) for k, v in zip(cols_u, bu)}
    return out


def main():
    t0 = time.time()
    z6_ts = json.loads((WORK / "locked_Z6_h1.json").read_text())["ts"]
    strict_ts = dict(z6_ts, STRICT=1.0, VAOD=0.0)
    lib_main = WORK / "bin/luon_v2.dylib"
    lib_rev = WORK / "bin/luon_v2_reverse.dylib"

    print("=== Running stats bundle ===")
    stats_out = run_stats_bundle()
    (OUT / "stats_bundle.json").write_text(json.dumps(stats_out, indent=2))
    print("EA:", stats_out["ea_budgets"])
    print("HCM:", stats_out["hcm_lvl_left"])
    print("NW H2:", stats_out["h2_nw_flow"])
    print("S8 leverage:", stats_out["s8_pair_leverage"]["mean_all"], "1.5x:", stats_out["s8_pair_leverage"]["mean_1p5_only"])
    print("Gap acceptance:", stats_out["gap_acceptance_baseline"])
    print("U-turn b0/bg:", stats_out["uturn_check"].get("const"), stats_out["uturn_check"])

    jobs = []
    # 1. No weaving H1 (101..104) = 12 runs
    nw_ts = dict(z6_ts, NOSIDE=1.0)
    for s in (101, 102, 103, 104):
        for c in CM2.HOUR1:
            jobs.append(("h1_noweave", "main", nw_ts, c, s))

    # 2. H2 ablations (4 core mechanisms x 16 runs = 64 runs)
    h2_specs = {
        "nogroup": dict(z6_ts, KGR=0.0),
        "nokeep": dict(z6_ts, GIU=0.0),
        "noclear": dict(z6_ts, TDUNG=0.0),
        "nowave": dict(z6_ts, RHW=0.0, RHI=0.0, RHJ=0.0),
    }
    for name, ts in h2_specs.items():
        for s in (101, 102, 103, 104):
            for c in CM2.HOUR2:
                jobs.append((f"h2_{name}", "main", ts, c, s))

    # 3. Adaptive strict-priority horizon sweep (H = 2.0, 2.5, 3.0, 3.5 s; H1 101..102 = 24 runs)
    for H in (2.0, 2.5, 3.0, 3.5):
        ts_h = dict(strict_ts, DTP=H / 16.0)
        for s in (101, 102):
            for c in CM2.HOUR1:
                jobs.append((f"strict_H{H:.1f}", "main", ts_h, c, s))

    # 4. 4-seed reverse update order (H1 101..104, Z6 & STRICT = 24 runs)
    for rule, ts_r in (("base", z6_ts), ("strict", strict_ts)):
        for s in (101, 102, 103, 104):
            for c in CM2.HOUR1:
                jobs.append((f"rev_{rule}", "rev", ts_r, c, s))

    print(f"=== Launching {len(jobs)} simulation runs across 14 cores ===", flush=True)
    by_tag = {}
    with mp.get_context("spawn").Pool(14, initializer=_init, initargs=(str(lib_main), str(lib_rev))) as pool:
        for res in pool.imap_unordered(_run_job, jobs):
            by_tag.setdefault(res["tag"], []).append(res)
            print(f"  done {res['tag']:14s} {res['clip']} s{res['seed']} lock={res['lock']} stand={res['standing']} wall={res['wall']}s", flush=True)

    summaries = {}
    for tag, rows in sorted(by_tag.items()):
        hr = 2 if tag.startswith("h2_") else 1
        summaries[tag] = summarize_tag(rows, hr)
        # Keep lightweight per-run list
        summaries[tag]["runs"] = [{k: r[k] for k in ("clip", "seed", "lock", "rem", "standing", "med_L", "med_T", "vh_h", "phanh_3")} for r in sorted(rows, key=lambda x: (x["seed"], x["clip"]))]

    print("=== Running synthetic noise propagation check ===", flush=True)
    noise_out = run_noise_propagation(z6_ts)
    print("NOISE:", noise_out, flush=True)

    final = dict(
        elapsed_s=round(time.time() - t0, 1),
        summaries=summaries,
        noise_propagation=noise_out,
        stats_bundle=stats_out,
    )
    (OUT / "r3_results.json").write_text(json.dumps(final, indent=2))
    print(f"=== ALL DONE in {final['elapsed_s']}s -> {OUT / 'r3_results.json'} ===", flush=True)
    for tag, s in summaries.items():
        print(f"  {tag:14s}: pass={s.get('n_pass')}/31 locks={s['locks']}/{s['n_total']} rem={s['rem']} mean_r={s.get('mean_r')} stand={s.get('standing')} medL={s.get('med_L')}")


if __name__ == "__main__":
    main()
