"""R4 genuine simulation upgrades on locked Z6 (v2g04_0):
1. FCFS 0.05 s half-step check across ALL 4 hour-1 seeds (101..104, 12 runs) + 0.1 s baseline (12 runs for CRN pairing).
2. Complete H-sweep (H = 2.0, 2.5, 3.0, 3.5, 4.1 s; DTP = H/16) for BOTH FCFS (control!) AND Strict priority
   (hour 1, seeds 101..102 = 60 runs), archiving full traversal/throughput/lock/standing/pass/J31 metrics.
3. Section S5 cross-cycle pairing attenuation check natively on Z6 (beta0=0, Z6, Strict)
   on hour 1 seeds 101..104 (36 runs), computing both seed-101 and 4-seed pooled real vs cross-cycle
   even-chances lead and attenuation share.
"""
import ctypes
import json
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
OUT = WORK / "r4_checks"
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(WORK))

import common_v2 as CM2  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import kiem_pb as PB  # noqa: E402
import luat_thu_tu as LT  # noqa: E402
import mo_phong as MP  # noqa: E402

_LIB_MAIN = None
_LIB_HALF = None
_TV = None
_LX = np.array(["MC", "CAR", "HV"])
_NHX = np.array(MP.NH)
_MX = np.array(list(MP.HU))


def _init(lib_main, lib_half):
    global _LIB_MAIN, _LIB_HALF, _TV

    def load(p):
        L = ctypes.CDLL(str(p))
        L.ten_tham_so.restype = ctypes.c_char_p
        L.chay.restype = ctypes.c_int
        L.ten = L.ten_tham_so().decode().split()
        return L

    _LIB_MAIN = load(lib_main)
    _LIB_HALF = load(lib_half)
    _TV = MP.duong_mau()


def _build_X(out, bx, kb):
    TO = MP.RA_NHANH
    c = out[:, 1].astype(int)
    df = pd.DataFrame(
        dict(
            cid=c,
            cls=_LX[bx["cls"][c]],
            t=np.round(out[:, 0] - kb["t0"], 2),
            x=out[:, 2],
            y=out[:, 3],
        )
    )
    D = Q.lam_tron(df.sort_values(["cid", "t"]))
    ids = np.unique(D.cid.values)
    M = pd.DataFrame(
        dict(
            cls=_LX[bx["cls"][ids]],
            arm=_NHX[bx["arm"][ids]],
            to=[TO.get((_NHX[bx["arm"][i]], _MX[bx["mv"][i]]), _NHX[bx["arm"][i]]) for i in ids],
            move=_MX[bx["mv"][ids]],
        ),
        index=ids,
    )
    M.index.name = "cid"
    den_rel = [[(a - kb["t0"], b - kb["t0"]) for a, b in z] for z in kb["den"]]
    ON = {k: np.array([a for a, _ in den_rel[i]]) for k, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
    return dict(D=D, V=Q.bang_xe(D, M, Q.VACH), ON=ON, L=float(kb["dai"]), K=Q.KV, N=Q.VACH), den_rel


def _nguong(F):
    q = PB.ok(F)
    if len(q) < 20:
        return float("nan"), float("nan"), len(q)
    b, _, acc = LT.khop(q, ["lead"], phat=0.0)
    return float(-b[0] / b[1]), float(100.0 * acc), int(len(q))


def _run_job(args):
    tag, lib_kind, ts, clip, seed, do_s5 = args
    L = _LIB_MAIN if lib_kind == "main" else _LIB_HALF
    kb = CM2.kich_ban_v2(clip, seed, 1.0)
    t0 = time.time()
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, L)
    st = [float(z) for z in st]
    wall = round(time.time() - t0, 1)
    if rc == 3:
        return dict(
            tag=tag, clip=clip, seed=seed, rc=rc, lock=True, rem=st[3], wall=wall,
            raw=None, vh_h=None, standing=None, med_L=None, med_T=None, tb_T=None, q_tot=None,
            s5_real=None, s5_fake=None,
        )
    X, den_rel = _build_X(out, bx, kb)
    raw = CM2.DG.tho(X, True)
    raw["them"] = CS.tho_them(X, den_rel)
    raw["phu"] = dict(
        L=float(kb["dai"]), t_ket=None,
        audit=dict(
            contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0],
            cham=st[1], manh=st[2], lau=st[6], dungtb=st[5] / max(1.0, float(kb["tend"])),
        ),
        vong=st[13], phut=float(kb["tend"]) / 60.0,
    )
    dt_step = 0.05 if lib_kind == "half" else 0.1
    vh_h = (st[0] * dt_step) / max(1.0, float(kb["tend"]))
    m_single = CM2.pool_metrics([raw])
    s5_real = s5_fake = None
    if do_s5:
        Fr = pd.concat([LT.cap(X, a) for a in ("NE", "SW")], ignore_index=True)
        Fr["lead"] = Fr.ej - Fr.ei
        Fr["cm"] = (Fr.ci != "MC") * 1.0
        Fr["cf"] = (Fr.cj != "MC") * 1.0
        Fr["sm"] = (Fr.vi < 1) * 1.0
        Fr["sf"] = (Fr.vj < 1) * 1.0
        Fr["y"] = (Fr.ti < Fr.tj) * 1.0
        Fg = pd.concat([PB.khac_chu_ky(X, b) for b in (1, 2, 3)], ignore_index=True)
        s5_real = PB.ok(Fr)[["lead", "y"]].to_dict(orient="list")
        s5_fake = PB.ok(Fg)[["lead", "y"]].to_dict(orient="list")
    return dict(
        tag=tag, clip=clip, seed=seed, rc=rc, lock=False, rem=st[3], wall=wall,
        vh_h=round(vh_h, 3),
        standing=round(float(m_single.get("trai_dung_s", float("nan"))), 4),
        med_L=round(float(m_single.get("med_LVL_L", float("nan"))), 4),
        med_T=round(float(m_single.get("med_LVL_T", float("nan"))), 4),
        tb_T=round(float(m_single.get("tb_LVL_T", float("nan"))), 4),
        q_tot=round(float(sum(m_single.get(f"q_{a}", 0.0) for a in CM2.ARMS)), 1),
        raw=raw,
        s5_real=s5_real,
        s5_fake=s5_fake,
    )


def summarize(rows):
    valid = [r for r in rows if not r["lock"] and r["raw"] is not None]
    locks = sum(1 for r in rows if r["lock"])
    rem = float(sum(r["rem"] for r in rows))
    base = dict(
        n_total=len(rows),
        n_valid=len(valid),
        locks=locks,
        rem=rem,
        runs=[
            {k: r[k] for k in ("clip", "seed", "lock", "rem", "standing", "med_L", "med_T", "tb_T", "q_tot", "vh_h")}
            for r in sorted(rows, key=lambda x: (x["seed"], x["clip"]))
        ],
    )
    if not valid:
        return base
    m, _, s = CM2.evaluate([r["raw"] for r in valid], hour=1)
    base.update(
        n_pass=s["n_pass"],
        j31=s["j31"],
        mean_r=s["mean_r"],
        max_r=s["max_r"],
        failed=s["failed"],
        standing=round(float(np.mean([r["standing"] for r in valid])), 3),
        stand_min=round(float(np.min([r["standing"] for r in valid])), 3),
        stand_max=round(float(np.max([r["standing"] for r in valid])), 3),
        med_L=round(float(np.mean([r["med_L"] for r in valid])), 3),
        med_T=round(float(np.mean([r["med_T"] for r in valid])), 3),
        tb_T=round(float(np.mean([r["tb_T"] for r in valid])), 3),
        q_tot=round(float(np.mean([r["q_tot"] for r in valid])), 1),
        vh_h=round(float(np.mean([r["vh_h"] for r in valid])), 3),
        ton=round(float(m.get("ton", float("nan"))), 2),
        dung0=round(float(m.get("dung0", float("nan"))), 2),
    )
    return base


def fit_lead(dict_list):
    if not dict_list:
        return dict(n=0, lead_half=None, acc=None, slope=None)
    F = pd.DataFrame({
        "lead": np.concatenate([d["lead"] for d in dict_list]),
        "y": np.concatenate([d["y"] for d in dict_list]),
    })
    b, _, acc = LT.khop(F, ["lead"], phat=0.0)
    return dict(
        n=int(len(F)),
        lead_half=round(float(-b[0] / b[1]), 4),
        acc=round(float(100.0 * acc), 2),
        slope=round(float(b[1]), 4),
        b0=round(float(b[0]), 4),
    )


def paired_ci(rows_a, rows_b, metric="standing"):
    ma = {(r["clip"], r["seed"]): r[metric] for r in rows_a if not r["lock"] and r[metric] is not None}
    mb = {(r["clip"], r["seed"]): r[metric] for r in rows_b if not r["lock"] and r[metric] is not None}
    keys = sorted(set(ma) & set(mb))
    if len(keys) < 2:
        return dict(n=len(keys), diff=None, ci95=None)
    d = np.array([mb[k] - ma[k] for k in keys], dtype=float)
    half = float(stats.t.ppf(0.975, len(d) - 1) * d.std(ddof=1) / np.sqrt(len(d)))
    return dict(
        n=len(keys),
        mean_a=round(float(np.mean([ma[k] for k in keys])), 4),
        mean_b=round(float(np.mean([mb[k] for k in keys])), 4),
        diff=round(float(d.mean()), 4),
        ci95=round(half, 4),
    )


def main():
    t0 = time.time()
    z6_ts = json.loads((WORK / "locked_Z6_h1.json").read_text())["ts"]
    strict_ts = dict(z6_ts, STRICT=1.0, VAOD=0.0)
    beta0_ts = dict(z6_ts, DB0=2.40)

    lib_main = WORK / "bin/luon_v2.dylib"
    lib_half = WORK / "bin/luon_v2_halfstep.dylib"

    jobs = []
    # 1. FCFS 0.1 s (12 runs, ALSO feeds S5 Z6!) and FCFS 0.05 s (12 runs) across ALL 4 seeds
    for s in (101, 102, 103, 104):
        for c in CM2.HOUR1:
            jobs.append(("s5_fcfs_01", "main", z6_ts, c, s, True))
            jobs.append(("fcfs_half_05", "half", z6_ts, c, s, False))

    # 2. Section S5 variants: beta0=0 and Strict across ALL 4 seeds (24 runs)
    for s in (101, 102, 103, 104):
        for c in CM2.HOUR1:
            jobs.append(("s5_beta0", "main", beta0_ts, c, s, True))
            jobs.append(("s5_strict", "main", strict_ts, c, s, True))

    # 3. Complete H-sweep for BOTH FCFS (control!) and Strict (seeds 101..102, H=2.0, 2.5, 3.0, 3.5)
    #    Note: H=4.1 baseline comes from s5_fcfs_01 (seeds 101..102) and s5_strict (seeds 101..102)!
    for H in (2.0, 2.5, 3.0, 3.5):
        ts_f = dict(z6_ts, DTP=H / 16.0)
        ts_s = dict(strict_ts, DTP=H / 16.0)
        for s in (101, 102):
            for c in CM2.HOUR1:
                jobs.append((f"fcfs_H{H:.1f}", "main", ts_f, c, s, False))
                jobs.append((f"strict_H{H:.1f}", "main", ts_s, c, s, False))

    print(f"=== Launching {len(jobs)} R4 simulation runs across 14 cores ===", flush=True)
    by_tag = {}
    with mp.get_context("spawn").Pool(14, initializer=_init, initargs=(str(lib_main), str(lib_half))) as pool:
        for res in pool.imap_unordered(_run_job, jobs):
            by_tag.setdefault(res["tag"], []).append(res)
            print(
                f"  done {res['tag']:13s} {res['clip']} s{res['seed']} lock={res['lock']} "
                f"stand={res['standing']} medL={res['med_L']} q={res['q_tot']} wall={res['wall']}s",
                flush=True,
            )

    # Note: H=4.1 slices for seeds 101..102
    by_tag["fcfs_H4.1"] = [r for r in by_tag["s5_fcfs_01"] if r["seed"] in (101, 102)]
    by_tag["strict_H4.1"] = [r for r in by_tag["s5_strict"] if r["seed"] in (101, 102)]

    summaries = {tag: summarize(rows) for tag, rows in sorted(by_tag.items())}

    # Paired 0.1 s vs 0.05 s FCFS (all 4 seeds, 12 pairs!)
    fcfs_step_paired = {
        m: paired_ci(by_tag["s5_fcfs_01"], by_tag["fcfs_half_05"], metric=m)
        for m in ("standing", "med_L", "med_T", "tb_T", "q_tot", "vh_h")
    }
    # Check seed-101 only too for comparison
    fcfs_step_s101 = {
        m: paired_ci(
            [r for r in by_tag["s5_fcfs_01"] if r["seed"] == 101],
            [r for r in by_tag["fcfs_half_05"] if r["seed"] == 101],
            metric=m,
        )
        for m in ("standing", "med_L", "med_T")
    }

    # Section S5 results (both seed 101 and all 4 seeds non-locked!)
    s5 = {}
    for label, tag in (("beta0_zero", "s5_beta0"), ("z6_fcfs", "s5_fcfs_01"), ("strict", "s5_strict")):
        rows = by_tag[tag]
        r_s101 = [r for r in rows if r["seed"] == 101 and not r["lock"] and r["s5_real"] is not None]
        r_all = [r for r in rows if not r["lock"] and r["s5_real"] is not None]
        s5[label] = dict(
            n_locks_all=sum(1 for r in rows if r["lock"]),
            n_valid_all=len(r_all),
            s101=dict(
                real=fit_lead([r["s5_real"] for r in r_s101]),
                fake=fit_lead([r["s5_fake"] for r in r_s101]),
            ),
            all4=dict(
                real=fit_lead([r["s5_real"] for r in r_all]),
                fake=fit_lead([r["s5_fake"] for r in r_all]),
            ),
        )
    # Attenuation share: (fake_strict - fake_beta0) / (real_strict - real_beta0)
    for scope in ("s101", "all4"):
        dr = s5["strict"][scope]["real"]["lead_half"] - s5["beta0_zero"][scope]["real"]["lead_half"]
        df = s5["strict"][scope]["fake"]["lead_half"] - s5["beta0_zero"][scope]["fake"]["lead_half"]
        s5[f"attenuation_{scope}"] = dict(
            delta_real=round(dr, 4),
            delta_fake=round(df, 4),
            absorbed_pct=round(100.0 * df / dr, 1) if dr else None,
        )

    out_data = dict(
        elapsed_s=round(time.time() - t0, 1),
        summaries=summaries,
        fcfs_step_paired_12=fcfs_step_paired,
        fcfs_step_paired_s101=fcfs_step_s101,
        s5_z6=s5,
    )
    (OUT / "r4_results.json").write_text(json.dumps(out_data, indent=2))
    print(f"\n=== ALL R4 DONE in {out_data['elapsed_s']}s ===", flush=True)
    print("FCFS 0.05-0.10 (12 pairs):", json.dumps(fcfs_step_paired, indent=2), flush=True)
    print("FCFS 0.05s pooled:", summaries["fcfs_half_05"]["n_pass"], summaries["fcfs_half_05"]["j31"], "locks:", summaries["fcfs_half_05"]["locks"], flush=True)
    print("S5 Z6:", json.dumps(s5, indent=2), flush=True)
    for tag in ("fcfs_H4.1", "fcfs_H3.5", "fcfs_H3.0", "fcfs_H2.5", "fcfs_H2.0",
                "strict_H4.1", "strict_H3.5", "strict_H3.0", "strict_H2.5", "strict_H2.0"):
        s = summaries[tag]
        print(f"  {tag:12s}: locks={s['locks']}/6 n={s['n_valid']} stand={s.get('standing')} medL={s.get('med_L')} medT={s.get('med_T')} tbT={s.get('tb_T')} q={s.get('q_tot')} pass={s.get('n_pass')}", flush=True)


if __name__ == "__main__":
    main()
