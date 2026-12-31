"""Run complete Section 7 & Supplement suite natively on Z6 (v2g04_0) and the NEW
Output LeVanLuong dataset (pickup trucks HV -> CAR), eliminating all Z4/v1 mixing:
  1. Factorial paired ablations (H1 101..104 all variants; H2 101..104 base/strict/beta0=0)
  2. Priority sweep (DB0 in [-1.5, -0.75, 0.0, 0.8, 1.6, 2.4, 3.2] + STRICT, H1 101..102)
  3. Capacity sweep (LVL left-turn factor 1.0, 1.5, 2.0, 2.5; FCFS vs STRICT; H1 101..102)
  4. Parameter perturbation robustness (12 sets +/-10%, FCFS vs STRICT, H1 seed 101)
  5. Numerical step/order checks under STRICT (H1 101..104 halfstep, 101 reverse) + FCFS
  6. Crossing timing at 31 m (HCM vs Video v2 vs Z6 FCFS vs Z6 STRICT, H1 s101)
  7. Beta0=0 sensitivity diagnostic (Z6 vs Z4 parameter compensation check)

Note: Reuses cached Z6 H1 (101..104) and H2 (101..104) base runs where available.
"""
import ctypes
import json
import math
import multiprocessing as mp
import os
import random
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
OUT = WORK / "sec7_z6"
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import bai_so_lieu as BL  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import mo_phong as MP  # noqa: E402

_LIB_MAIN = None
_LIB_REV = None
_LIB_HALF = None
_TV = None


def _init(lib_main, lib_rev, lib_half):
    global _LIB_MAIN, _LIB_REV, _LIB_HALF, _TV
    def load(p):
        L = ctypes.CDLL(str(p))
        L.ten_tham_so.restype = ctypes.c_char_p
        L.chay.restype = ctypes.c_int
        L.ten = L.ten_tham_so().decode().split()
        return L
    _LIB_MAIN = load(lib_main)
    _LIB_REV = load(lib_rev)
    _LIB_HALF = load(lib_half)
    _TV = MP.duong_mau()


def them_trai_v2(clip, seed, factor):
    kb = CM2.kich_ban_v2(clip, seed, 1.0)
    if factor <= 1.0:
        return kb
    them = []
    for nh in ("NE", "SW"):
        r = random.Random(f"xe-re-trai-them:{seed}:{nh}")
        for x in [x for x in kb["xe"] if x[1] == nh and x[3] == "L"]:
            n = int(factor - 1.0) + (r.random() < (factor - 1.0) - int(factor - 1.0))
            them += [(min(max(0.1, x[0] + r.uniform(-10.0, 10.0)), kb["tend"] - 1.0), *x[1:]) for _ in range(n)]
    kb["xe"] = sorted(kb["xe"] + them, key=lambda x: (x[0], x[1]))
    return kb


def _run_job(args):
    tag, lib_kind, ts, clip, seed, left_factor, measure_timing = args
    L = _LIB_MAIN if lib_kind == "main" else _LIB_REV if lib_kind == "rev" else _LIB_HALF
    kb = them_trai_v2(clip, seed, left_factor)
    n_arr_L = sum(1 for x in kb["xe"] if x[1] in ("NE", "SW") and x[3] == "L" and kb["t0"] <= x[0] + 10.0 < kb["t0"] + kb["dai"])
    t0 = time.time()
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, L)
    st = [float(z) for z in st]
    wall = round(time.time() - t0, 1)
    if rc == 3:
        return dict(tag=tag, clip=clip, seed=seed, rc=rc, lock=True, rem=st[3], lau=st[6],
                    n_arr_L=n_arr_L, wall=wall, raw=None, timing=None, vh_h=None, phanh_3=None)
    # Exact left turns served (completed traversal across the box for vehicles entering [0, dai])
    raw = CM2.measure_luon(out, bx, kb)
    n_serv_L = len(raw["tt"]["LVL_L"])
    raw["phu"] = dict(
        L=float(kb["dai"]), t_ket=None,
        audit=dict(contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0],
                   cham=st[1], manh=st[2], lau=st[6], dungtb=st[5] / max(1.0, float(kb["tend"]))),
        vong=st[13], phut=float(kb["tend"]) / 60.0,
    )
    # Time in network (veh-h per hour): vehicle-steps * 0.1 s / tend
    vh_h = (st[0] * 0.1) / max(1.0, float(kb["tend"]))
    # phanh_3: yielding through vehicles braking > 3 m/s^2 (%)
    m_single = CM2.pool_metrics([raw])
    phanh_3 = float(m_single.get("phanh_3", float("nan")))
    timing = None
    if measure_timing:
        timing = calc_crossing_timing_sim(out, bx, kb, clip)
    # Lightweight summary + keep raw only if needed for pooling
    return dict(
        tag=tag, clip=clip, seed=seed, rc=rc, lock=False, rem=st[3], lau=st[6],
        n_arr_L=n_arr_L, n_serv_L=n_serv_L, wall=wall, vh_h=vh_h, phanh_3=phanh_3, timing=timing,
        single=m_single, raw=raw if tag.startswith(("fac_", "pri_", "rob_", "num_", "beta_")) else None,
    )


def calc_crossing_timing_sim(out, bx, kb, clip):
    """Count LVL left-turn crossings at 31 m beyond stop line in PCU/h: (during g_q, rest of green, after green)."""
    pcu_w = {"MC": 0.3, "CAR": 1.0, "HV": 3.0}
    LX = np.array(["MC", "CAR", "HV"])
    NHx = np.array(MP.NH)
    MX = np.array(list(MP.HU))
    c = out[:, 1].astype(int)
    t_rel = out[:, 0] - kb["t0"]
    x, y = out[:, 2], out[:, 3]
    # Compute distance along arm forward axis from stop line
    d_stop = np.full(len(c), np.nan)
    for idx, arm in enumerate(("NE", "SW")):
        m = (NHx[bx["arm"][c]] == arm) & (MX[bx["mv"][c]] == "L")
        if np.any(m):
            p0, _, fw = Q.VACH[arm + "_in"]
            d_stop[m] = (x[m] - p0[0]) * fw[0] + (y[m] - p0[1]) * fw[1]
    ok = np.isfinite(d_stop) & (t_rel >= -10) & (t_rel <= kb["dai"] + 15)
    df = pd.DataFrame(dict(cid=c[ok], cls=LX[bx["cls"][c[ok]]], arm=NHx[bx["arm"][c[ok]]], t=t_rel[ok], d=d_stop[ok]))
    df = df.sort_values(["cid", "t"])
    # Compute g_q per clip from observed opposing through flow
    dv = json.loads((WORK / f"du_lieu/dau_vao_{clip}.json").read_text())
    hr = dv["dai"] / 3600.0
    Gs = [g[0] for g in dv["xanh"]]
    xs = [g[0] + 4 + max(g[2] + 4, g[1] + 4 + g[3] + 4) for g in dv["xanh"]]
    G_mean, x_mean = float(np.mean(Gs)), float(np.mean(xs))
    gq_map = {}
    for a, opp in (("NE", "SW"), ("SW", "NE")):
        vv = sum(pcu_w[r[1]] for r in dv["xe"][opp] if r[2] == "T") / hr
        gq_map[a] = vv * (x_mean - G_mean + 2.0) / (3.0 * 1900.0 - vv) + 2.0
    lvl_greens = [(a - kb["t0"], b - kb["t0"]) for a, b in kb["den"][0]]
    g_starts = np.array([a for a, _ in lvl_greens])
    bins = [0.0, 0.0, 0.0]
    for cid, g in df.groupby("cid"):
        dd = g.d.values
        tt = g.t.values
        idx = np.flatnonzero((dd[:-1] < 31.0) & (dd[1:] >= 31.0))
        if not len(idx):
            continue
        k = idx[0]
        tc = tt[k] + (31.0 - dd[k]) / max(1e-6, dd[k + 1] - dd[k]) * (tt[k + 1] - tt[k])
        if not (0.0 <= tc < kb["dai"]):
            continue
        ci = int(np.searchsorted(g_starts, tc, side="right") - 1)
        if ci < 0:
            continue
        g0, g1 = lvl_greens[ci]
        w = pcu_w[str(g.cls.iloc[0])]
        gq = gq_map[str(g.arm.iloc[0])]
        if tc < g0 + gq:
            bins[0] += w
        elif tc <= g1:
            bins[1] += w
        else:
            bins[2] += w
    return [b / hr for b in bins]


def calc_crossing_timing_video(clip):
    NEW_TRAJ = (Path(__file__).resolve().parents[1] / "Output LeVanLuong")
    pcu_w = {"MC": 0.3, "CAR": 1.0, "HV": 3.0}
    dv = json.loads((WORK / f"du_lieu/dau_vao_{clip}.json").read_text())
    xanh, dai = dv["xanh"], float(dv["dai"])
    hr = dai / 3600.0
    ck = [g[0] + 4.0 + max(g[2] + 4.0, g[1] + 4.0 + g[3] + 4.0) for g in xanh]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - dv["lvl1"])
    lvl_greens = [(float(s - t0), float(s + g[0] - t0)) for s, g in zip(dau, xanh)]
    g_starts = np.array([a for a, _ in lvl_greens])
    Gs = [g[0] for g in xanh]
    xs = ck
    G_mean, x_mean = float(np.mean(Gs)), float(np.mean(xs))
    gq_map = {}
    for a, opp in (("NE", "SW"), ("SW", "NE")):
        vv = sum(pcu_w[r[1]] for r in dv["xe"][opp] if r[2] == "T") / hr
        gq_map[a] = vv * (x_mean - G_mean + 2.0) / (3.0 * 1900.0 - vv) + 2.0
    d = pd.read_csv(NEW_TRAJ / f"output_trajectories_{clip}/trajectories_all.csv").sort_values(["cid", "time_sec"])
    d = d[(d.entry_arm.isin(["NE", "SW"])) & (d.direction.map(Q.HUONG) == "L")].copy()
    H = Q.phep_chieu(pd.read_csv(NEW_TRAJ / f"output_trajectories_{clip}/trajectories_all.csv"))
    q = pd.DataFrame(dict(cid=d.cid, cls=d.veh_type.map(Q.LOAI), t=d.time_sec, x=d.x_m, y=d.y_m))
    D = Q.lam_tron(q, H)
    arm_map = d.groupby("cid").entry_arm.first()
    bins = [0.0, 0.0, 0.0]
    for cid, g in D.groupby("cid"):
        arm = str(arm_map.loc[cid])
        p0, _, fw = Q.VACH[arm + "_in"]
        dd = (g.x.values - p0[0]) * fw[0] + (g.y.values - p0[1]) * fw[1]
        tt = g.t.values
        idx = np.flatnonzero((dd[:-1] < 31.0) & (dd[1:] >= 31.0))
        if not len(idx):
            continue
        k = idx[0]
        tc = tt[k] + (31.0 - dd[k]) / max(1e-6, dd[k + 1] - dd[k]) * (tt[k + 1] - tt[k])
        if not (0.0 <= tc < dai):
            continue
        ci = int(np.searchsorted(g_starts, tc, side="right") - 1)
        if ci < 0:
            continue
        g0, g1 = lvl_greens[ci]
        w = pcu_w[str(g.cls.iloc[0])]
        gq = gq_map[arm]
        if tc < g0 + gq:
            bins[0] += w
        elif tc <= g1:
            bins[1] += w
        else:
            bins[2] += w
    return [b / hr for b in bins]


def perturb_ts(base_ts, rng):
    ts = dict(base_ts)
    keys = ["V0", "V1", "V2", "VAP", "VFL0", "VFL1", "DEN", "VFH0", "VFH1", "VFU",
            "AM0", "AM1", "AM2", "AL0", "AL1", "AL2", "LAGM", "LAGS",
            "TF0", "TF1", "TF2", "CP0", "CP1", "CP2", "CS0", "CS1", "CS2", "CV",
            "TXT", "TXL", "TXLC", "BC", "VAOD", "CHEO", "CD", "CDC", "CDV", "GAIN", "PTL", "PTT"]
    # Perturb class-independent base or each parameter multiplicatively in [0.9, 1.1]
    for k in keys:
        if k in ts and ts[k] != 0:
            ts[k] = float(ts[k]) * rng.uniform(0.90, 1.10)
    # Keep monotonic safety ordering for class margins
    ts["CP1"] = max(ts["CP1"], ts["CP0"] + 0.05)
    ts["CP2"] = max(ts["CP2"], ts["CP1"] + 0.05)
    ts["CS1"] = max(ts["CS1"], ts["CS0"] + 0.05)
    ts["CS2"] = max(ts["CS2"], ts["CS1"] + 0.05)
    return ts


def main():
    t_all = time.time()
    z6_lock = json.loads((WORK / "locked_Z6_h1.json").read_text())
    z6_ts = z6_lock["ts"]
    z6_id = z6_lock["locked_id"]
    lib_main = WORK / "bin/luon_v2.dylib"
    lib_rev = WORK / "bin/luon_v2_reverse.dylib"
    lib_half = WORK / "bin/luon_v2_halfstep.dylib"

    jobs = []
    # 1. Factorial paired suite (H1 101..104, H2 101..104 for base/strict/beta0=0)
    fac_specs = {
        "strict": dict(z6_ts, STRICT=1.0, VAOD=0.0),
        "nogroup": dict(z6_ts, KGR=0.0),
        "nokeep": dict(z6_ts, GIU=0.0),
        "noclear": dict(z6_ts, TDUNG=0.0),
        "nowave": dict(z6_ts, RHW=0.0, RHI=0.0, RHJ=0.0),
        "beta0": dict(z6_ts, DB0=2.40),
    }
    for name, ts in fac_specs.items():
        for s in (101, 102, 103, 104):
            for c in CM2.HOUR1:
                jobs.append((f"fac_h1_{name}", "main", ts, c, s, 1.0, (name == "strict" and s == 101)))
    for name in ("strict", "beta0"):
        for s in (101, 102, 103, 104):
            for c in CM2.HOUR2:
                jobs.append((f"fac_h2_{name}", "main", fac_specs[name], c, s, 1.0, False))
    # Also run Z6 base H1 s101 with measure_timing=True (and vh_h for base!)
    for s in (101, 102, 103, 104):
        for c in CM2.HOUR1:
            jobs.append(("fac_h1_base", "main", z6_ts, c, s, 1.0, (s == 101)))
    for s in (101, 102, 103, 104):
        for c in CM2.HOUR2:
            jobs.append(("fac_h2_base", "main", z6_ts, c, s, 1.0, False))

    # 2. Priority sweep DB0 on Z6 H1 (101..102)
    for db0 in (-1.5, -0.75, 0.8, 1.6, 3.2):
        ts_p = dict(z6_ts, DB0=db0)
        for s in (101, 102):
            for c in CM2.HOUR1:
                jobs.append((f"pri_db{db0:+.2f}", "main", ts_p, c, s, 1.0, False))

    # 3. Capacity sweep (1.5x, 2.0x, 2.5x LVL left turners; FCFS vs STRICT; H1 101..102)
    for fac in (1.5, 2.0, 2.5):
        for rule, ts_r in (("fcfs", z6_ts), ("strict", fac_specs["strict"])):
            for s in (101, 102):
                for c in CM2.HOUR1:
                    jobs.append((f"cap_{rule}_{fac:.1f}", "main", ts_r, c, s, fac, False))

    # 4. Robustness parameter perturbations (12 sets +/-10%, FCFS vs STRICT, H1 s101)
    rng_rob = random.Random(20261228)
    for idx in range(1, 13):
        ts_p = perturb_ts(z6_ts, rng_rob)
        ts_s = dict(ts_p, STRICT=1.0, VAOD=0.0)
        for c in CM2.HOUR1:
            jobs.append((f"rob_fcfs_{idx:02d}", "main", ts_p, c, 101, 1.0, False))
            jobs.append((f"rob_strict_{idx:02d}", "main", ts_s, c, 101, 1.0, False))

    # 5. Numerical checks (rev s101, half s101..104 under STRICT, rev/half s101 under FCFS)
    for c in CM2.HOUR1:
        jobs.append(("num_fcfs_rev", "rev", z6_ts, c, 101, 1.0, False))
        jobs.append(("num_fcfs_half", "half", z6_ts, c, 101, 1.0, False))
        jobs.append(("num_strict_rev", "rev", fac_specs["strict"], c, 101, 1.0, False))
        for s in (101, 102, 103, 104):
            jobs.append(("num_strict_half", "half", fac_specs["strict"], c, s, 1.0, False))

    print(f"Total Z6 Section-7 jobs: {len(jobs)} (workers=8)", flush=True)
    ctx = mp.get_context("fork")
    res_all = []
    with ctx.Pool(8, initializer=_init, initargs=(lib_main, lib_rev, lib_half), maxtasksperchild=4) as pool:
        for i, r in enumerate(pool.imap_unordered(_run_job, jobs, chunksize=1), 1):
            # Save lightweight record (drop raw after pooling? Keep raw only in memory for small groups!)
            res_all.append(r)
            if i % 25 == 0 or i == len(jobs):
                print(f"  progress {i}/{len(jobs)} ({time.time() - t_all:.0f}s)", flush=True)

    # Video crossing timing at 31 m (H1)
    v_tim = np.mean([calc_crossing_timing_video(c) for c in CM2.HOUR1], axis=0)
    # Wait: sum across clips weighted by length / total length -> actually mean PCU/h weighted by clip length!
    lens = [json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())["dai"] for c in CM2.HOUR1]
    w_len = np.array(lens) / sum(lens)
    vid_tim_arr = np.array([calc_crossing_timing_video(c) for c in CM2.HOUR1])
    vid_tim = (vid_tim_arr * w_len[:, None]).sum(axis=0).tolist()

    def group_recs(tag):
        return [r for r in res_all if r["tag"] == tag]

    # Save structured JSON (without giant raw dicts)
    def strip(r):
        return {k: v for k, v in r.items() if k != "raw"}

    # Summarize Factorial paired diffs
    def paired_summary(base_tag, var_tag):
        bm = {(r["clip"], r["seed"]): r for r in group_recs(base_tag) if not r["lock"]}
        vm = {(r["clip"], r["seed"]): r for r in group_recs(var_tag)}
        locks = sum(1 for r in vm.values() if r["lock"])
        rems = sum(r["rem"] for r in vm.values())
        keys = sorted(k for k in vm if not vm[k]["lock"] and k in bm)
        metrics = ("trai_dung_s", "med_LVL_L", "p85_LVL_L", "med_LVL_T", "p85_LVL_T", "tb_LVL_T", "q_tot", "vh_h", "ton", "phanh_3", "khe_1")
        out = dict(n_total=len(vm), locks=locks, rem=rems, n_paired=len(keys), diffs={}, clips_diffs={})
        def get_val(rec, m):
            if m == "q_tot":
                return sum(rec["single"][f"q_{a}"] for a in ("NE", "SW", "NW", "SE"))
            if m == "vh_h":
                return rec["vh_h"]
            return rec["single"][m]
        for m in metrics:
            ds = np.array([get_val(vm[k], m) - get_val(bm[k], m) for k in keys], dtype=float)
            ds = ds[np.isfinite(ds)]
            if len(ds) >= 2:
                mean = float(ds.mean())
                hw = float(stats.t.ppf(0.975, len(ds) - 1) * ds.std(ddof=1) / math.sqrt(len(ds)))
                out["diffs"][m] = dict(mean=round(mean, 4), ci95=round(hw, 4), base_mean=round(float(np.mean([get_val(bm[k], m) for k in keys])), 4))
        # Pooled eval
        raws_v = [r["raw"] for r in vm.values() if r["raw"] is not None]
        if raws_v:
            hour = 1 if "_h1_" in var_tag else 2
            mm, _, ss = CM2.evaluate(raws_v, hour=hour)
            out["pooled"] = dict(n_pass=ss["n_pass"], j31=ss["j31"], mean_r=ss["mean_r"], max_r=ss["max_r"],
                                 failed=ss["failed"], standing=mm["trai_dung_s"], med_L=mm["med_LVL_L"], med_T=mm["med_LVL_T"])
        return out

    factorial = {}
    for nm in ("strict", "nogroup", "nokeep", "noclear", "nowave", "beta0"):
        factorial[f"h1_{nm}"] = paired_summary("fac_h1_base", f"fac_h1_{nm}")
    for nm in ("strict", "beta0"):
        factorial[f"h2_{nm}"] = paired_summary("fac_h2_base", f"fac_h2_{nm}")

    # 7-clip pooled strict vs base (averaging seeds per clip!)
    def strict_7clip():
        out = {}
        for m in ("trai_dung_s", "med_LVL_L", "med_LVL_T", "tb_LVL_T"):
            c_diffs, c_a, c_b = [], [], []
            for h, clips in ((1, CM2.HOUR1), (2, CM2.HOUR2)):
                bm = {(r["clip"], r["seed"]): r for r in group_recs(f"fac_h{h}_base") if not r["lock"]}
                vm = {(r["clip"], r["seed"]): r for r in group_recs(f"fac_h{h}_strict") if not r["lock"]}
                for c in clips:
                    ds = [(vm[(c, s)]["single"][m] - bm[(c, s)]["single"][m]) for s in (101, 102, 103, 104) if (c, s) in vm and (c, s) in bm]
                    as_ = [bm[(c, s)]["single"][m] for s in (101, 102, 103, 104) if (c, s) in vm and (c, s) in bm]
                    bs_ = [vm[(c, s)]["single"][m] for s in (101, 102, 103, 104) if (c, s) in vm and (c, s) in bm]
                    c_diffs.append(np.mean(ds)); c_a.append(np.mean(as_)); c_b.append(np.mean(bs_))
            arr = np.array(c_diffs)
            hw = float(stats.t.ppf(0.975, len(arr) - 1) * arr.std(ddof=1) / math.sqrt(len(arr)))
            out[m] = dict(base=round(float(np.mean(c_a)), 3), strict=round(float(np.mean(c_b)), 3),
                          diff=round(float(arr.mean()), 3), ci95=round(hw, 3),
                          ratio_lo=round(float(np.min(np.array(c_b) / np.array(c_a))), 2),
                          ratio_hi=round(float(np.max(np.array(c_b) / np.array(c_a))), 2))
        return out

    # Priority sweep summary
    pri_sweep = []
    for label, tag in (("db-1.50", "pri_db-1.50"), ("db-0.75", "pri_db-0.75"), ("db+0.00", "fac_h1_base"),
                       ("db+0.80", "pri_db+0.80"), ("db+1.60", "pri_db+1.60"), ("db+2.40", "fac_h1_beta0"),
                       ("db+3.20", "pri_db+3.20"), ("strict", "fac_h1_strict")):
        rs = [r for r in group_recs(tag) if r["seed"] in (101, 102) and not r["lock"]]
        raws = [r["raw"] for r in rs if r["raw"] is not None]
        mm, _, ss = CM2.evaluate(raws, hour=1)
        pri_sweep.append(dict(
            label=label, n=len(rs), n_pass=ss["n_pass"], j31=ss["j31"], mean_r=ss["mean_r"],
            nguong=round(float(mm["nguong"]), 3), standing=round(float(mm["trai_dung_s"]), 3),
            med_L=round(float(mm["med_LVL_L"]), 3), med_T=round(float(mm["med_LVL_T"]), 3),
            ton=round(float(mm["ton"]), 2),
            runs=[dict(clip=r["clip"], seed=r["seed"], nguong=float(r["single"]["nguong"]),
                       standing=float(r["single"]["trai_dung_s"]), med_L=float(r["single"]["med_LVL_L"]),
                       med_T=float(r["single"]["med_LVL_T"]), ton=float(r["single"]["ton"])) for r in rs],
        ))

    # Capacity summary
    cap_rows = []
    for fac in (1.0, 1.5, 2.0, 2.5):
        for c in CM2.HOUR1:
            row = dict(factor=fac, clip=c, fcfs=[], strict=[])
            for rule in ("fcfs", "strict"):
                tag = (f"fac_h1_{'base' if rule=='fcfs' else 'strict'}") if fac == 1.0 else f"cap_{rule}_{fac:.1f}"
                for s in (101, 102):
                    r = next(x for x in group_recs(tag) if x["clip"] == c and x["seed"] == s)
                    hr = json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())["dai"] / 3600.0
                    arr_h = round(r["n_arr_L"] / hr)
                    if r["lock"]:
                        row[rule].append(dict(seed=s, lock=True, arr=arr_h))
                    else:
                        serv_h = round(r["n_serv_L"] / hr) if r.get("n_serv_L") else round(arr_h - r["rem"] / hr)
                        row[rule].append(dict(
                            seed=s, lock=False, arr=arr_h, serv=serv_h, rem=r["rem"],
                            q_NW=round(float(r["single"]["q_NW"])),
                            standing=round(float(r["single"]["trai_dung_s"]), 2),
                        ))
            cap_rows.append(row)

    # Robustness summary
    rob_rows = []
    for idx in range(1, 13):
        rf = [r for r in group_recs(f"rob_fcfs_{idx:02d}")]
        rs = [r for r in group_recs(f"rob_strict_{idx:02d}")]
        f_locks = sum(1 for r in rf if r["lock"])
        s_locks = sum(1 for r in rs if r["lock"])
        ok_clips = [c for c in CM2.HOUR1 if not any(r["lock"] for r in rf if r["clip"] == c) and not any(r["lock"] for r in rs if r["clip"] == c)]
        raws_f = [r["raw"] for r in rf if r["raw"] is not None]
        _, _, sf = CM2.evaluate(raws_f, hour=1) if raws_f else (None, None, dict(n_pass=0))
        def mavg(lst, m):
            vals = [r["single"][m] for r in lst if not r["lock"] and r["clip"] in ok_clips]
            return round(float(np.mean(vals)), 2) if vals else None
        rob_rows.append(dict(
            set=idx, pass_31=sf["n_pass"], fcfs_locks=f_locks, strict_locks=s_locks,
            stand_f=mavg(rf, "trai_dung_s"), stand_s=mavg(rs, "trai_dung_s"),
            medL_f=mavg(rf, "med_LVL_L"), medL_s=mavg(rs, "med_LVL_L"),
            medT_f=mavg(rf, "med_LVL_T"), medT_s=mavg(rs, "med_LVL_T"),
        ))

    # Numerical steps summary
    num_summary = {}
    for tag in ("fac_h1_base", "num_fcfs_rev", "num_fcfs_half", "fac_h1_strict", "num_strict_rev", "num_strict_half"):
        num_summary[tag] = [
            dict(clip=r["clip"], seed=r["seed"], lock=r["lock"], rem=r["rem"],
                 standing=None if r["lock"] else round(float(r["single"]["trai_dung_s"]), 2),
                 med_L=None if r["lock"] else round(float(r["single"]["med_LVL_L"]), 2),
                 med_T=None if r["lock"] else round(float(r["single"]["med_LVL_T"]), 2))
            for r in sorted(group_recs(tag), key=lambda z: (z["seed"], z["clip"]))
        ]

    # Crossing timing (PCU/h, length-weighted across H1 clips, s101)
    def tim_avg(tag):
        rs = [r for r in group_recs(tag) if r["timing"] is not None]
        arr = np.array([r["timing"] for r in rs])
        ls = np.array([json.loads((WORK / f"du_lieu/dau_vao_{r['clip']}.json").read_text())["dai"] for r in rs])
        return (arr * (ls[:, None] / ls.sum())).sum(axis=0).tolist()
    timing_out = dict(
        video=vid_tim,
        fcfs=tim_avg("fac_h1_base"),
        strict=tim_avg("fac_h1_strict"),
    )

    # Also compute base H1/H2 exact metrics summary
    base_h1_m, _, base_h1_s = CM2.evaluate([r["raw"] for r in group_recs("fac_h1_base") if r["raw"] is not None], hour=1)
    base_h2_m, _, base_h2_s = CM2.evaluate([r["raw"] for r in group_recs("fac_h2_base") if r["raw"] is not None], hour=2)
    base_h1_vh = float(np.mean([r["vh_h"] for r in group_recs("fac_h1_base") if r["vh_h"] is not None]))

    final = dict(
        elapsed_s=round(time.time() - t_all, 1),
        z6_id=z6_id,
        base_h1_summary=base_h1_s,
        base_h2_summary=base_h2_s,
        base_h1_vh_h=round(base_h1_vh, 2),
        base_h1_phanh3=round(float(base_h1_m["phanh_3"]), 2),
        base_h1_khe1=round(float(base_h1_m["khe_1"]), 2),
        base_h1_ton=round(float(base_h1_m["ton"]), 2),
        factorial=factorial,
        strict_7clip=strict_7clip(),
        priority_sweep=pri_sweep,
        capacity=cap_rows,
        robustness=rob_rows,
        numerical=num_summary,
        timing=timing_out,
    )
    (OUT / "sec7_z6_results.json").write_text(json.dumps(final, indent=2))
    print(f"\nDONE! Saved sec7_z6_results.json ({time.time() - t_all:.1f}s)", flush=True)
    print("7-clip strict vs base:", final["strict_7clip"])
    print("Timing (video / fcfs / strict):", {k: [round(x, 1) for x in v] for k, v in timing_out.items()})


if __name__ == "__main__":
    main()
