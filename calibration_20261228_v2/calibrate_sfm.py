"""Compile & calibrate textbook 2D Social Force Model (SFM) on NEW Hour 1 strictly,
comparing TWO variants under identical inputs, reference paths, and 31-criterion code:
  1. SFM-sym  (PRIO_W = 1.0 fixed: pure symmetric repulsive force, NO priority rule)
  2. SFM-prio (PRIO_W in [1.5, 10.0] tuned: asymmetric legal-priority repulsion)

Each variant gets 160 LHS + 80 Evolutionary = 240 evaluations on Hour 1 (seed 101),
then winners are confirmed on H1 screening (101..104), H1 fresh (201..204), and H2 (101..104).
"""
import ctypes
import json
import multiprocessing as mp
import os
import random
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OUT = WORK / "runs_sfm_2d"
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(WORK))

import common_v2 as CM2  # noqa: E402
import mo_phong as MP  # noqa: E402

C_SRC = WORK / "bin/sfm_2d.c"
DYLIB = WORK / "bin/sfm_2d.dylib"

# Inherit fixed physical/arrival defaults from Z6 where shared
BASE_FIXED = dict(
    VSD=0.21, ASD=0.12, FHDT=0.86, AL0=2.13, AL1=1.46, AL2=1.17,
    LAGM=0.36, LAGS=0.84, SOM=0.0, SOS=1.0, SOC=-3.55, SOCS=2.0,
    PUR=0.30, XOA=120.0, KHOA=40.0, VRA=14.15, V2=6.80,
)

SPACE = {
    "V0": (7.0, 9.8, 0.40),
    "V1": (6.2, 9.0, 0.40),
    "VFL0": (0.35, 1.05, 0.10),
    "VFL1": (0.35, 1.05, 0.10),
    "VFU": (0.55, 1.05, 0.08),
    "TAU0": (0.30, 2.20, 0.25),
    "TAU1": (0.40, 2.60, 0.30),
    "A_PAR": (0.5, 10.0, 1.2),
    "B_PAR": (0.25, 2.80, 0.35),
    "A_CRS": (0.5, 20.0, 2.2),
    "B_CRS": (0.30, 4.50, 0.55),
    "LAM_DIR": (0.05, 0.90, 0.12),
    "K_BODY": (4.0, 35.0, 5.0),
    "LA_DIST": (3.0, 12.0, 1.3),
    "A_MAX": (1.2, 3.5, 0.35),
    "B_MAX": (2.5, 6.5, 0.60),
    "STOP_BUF": (0.0, 2.0, 0.35),
    "FR_LAT": (0.35, 1.20, 0.15),
}

_LIB = None
_TV = None


def compile_lib():
    cmd = ["gcc", "-O3", "-shared", "-fPIC", "-o", str(DYLIB), str(C_SRC), "-lm"]
    print("Compiling:", " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)


def _init(lib_path):
    global _LIB, _TV
    L = ctypes.CDLL(str(lib_path))
    L.ten_tham_so.restype = ctypes.c_char_p
    L.chay.restype = ctypes.c_int
    L.ten = L.ten_tham_so().decode().split()
    _LIB = L
    _TV = MP.duong_mau()


def _run_one(args):
    ts, clip, seed = args
    kb = CM2.kich_ban_v2(clip, seed, 1.0)
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, _LIB)
    st = [float(z) for z in st]
    if rc == 3:
        return dict(clip=clip, seed=seed, rc=rc, lock=True, rem=st[3], ov_h=None, raw=None)
    raw = CM2.measure_luon(out, bx, kb)
    ov_h = st[1] * 3600.0 / max(1.0, float(kb["dai"]))
    raw["phu"] = dict(
        L=float(kb["dai"]), t_ket=None,
        audit=dict(
            contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0],
            cham=0, manh=0, lau=st[6], dungtb=st[5] / max(1.0, float(kb["tend"])),
        ),
        vong=0.0, phut=float(kb["tend"]) / 60.0,
    )
    return dict(clip=clip, seed=seed, rc=rc, lock=False, rem=st[3], ov_h=round(ov_h, 1), raw=raw)


def eval_many(pool, cand_list, clips, seeds, hour=1):
    """Evaluate a batch of candidates in parallel across all clips/seeds."""
    jobs = []
    for idx, ts in enumerate(cand_list):
        for s in seeds:
            for c in clips:
                jobs.append((ts, c, s))
    n_per = len(clips) * len(seeds)
    outs = pool.map(_run_one, jobs)
    results = []
    for idx in range(len(cand_list)):
        chunk = outs[idx * n_per:(idx + 1) * n_per]
        locks = sum(1 for r in chunk if r["lock"])
        rem = float(sum(r["rem"] for r in chunk))
        valid = [r for r in chunk if not r["lock"] and r["raw"] is not None]
        if not valid:
            results.append(dict(n_pass=0, j31=9.0, mean_r=3.0, max_r=3.0, obj=30.0, locks=locks, rem=rem, ov_h=None, failed=["ALL_LOCK"]))
            continue
        m, _, s = CM2.evaluate([r["raw"] for r in valid], hour=hour)
        ov_h = round(float(np.mean([r["ov_h"] for r in valid])), 1)
        obj = s["obj"] + 3.0 * locks + 0.05 * rem
        results.append(dict(
            n_pass=s["n_pass"], j31=s["j31"], mean_r=s["mean_r"], max_r=s["max_r"],
            obj=round(obj, 5), raw_obj=s["obj"], locks=locks, rem=rem, ov_h=ov_h,
            failed=s["failed"], worst=s["worst"],
            khe_1=round(float(m.get("khe_1", float("nan"))), 1),
            phanh_3=round(float(m.get("phanh_3", float("nan"))), 2),
            phanh_med=round(float(m.get("phanh_med", float("nan"))), 2),
            nguong=round(float(m.get("nguong", float("nan"))), 2),
            trai_dung_s=round(float(m.get("trai_dung_s", float("nan"))), 2),
            med_LVL_L=round(float(m.get("med_LVL_L", float("nan"))), 2),
            med_LVL_T=round(float(m.get("med_LVL_T", float("nan"))), 2),
            chong_h=ov_h,
            xoa_h=round(rem * 3600.0 / max(1.0, sum(CM2.kich_ban_v2(r["clip"], r["seed"])["dai"] for r in valid)), 2),
        ))
    return results


def sample_lhs(n, rng, prio_mode):
    keys = list(SPACE.keys()) + (["PRIO_W"] if prio_mode else [])
    cands = []
    perms = {k: rng.sample(range(n), n) for k in keys}
    for i in range(n):
        ts = dict(BASE_FIXED)
        for k in SPACE:
            lo, hi, _ = SPACE[k]
            u = (perms[k][i] + rng.random()) / n
            ts[k] = round(lo + u * (hi - lo), 4)
        if prio_mode:
            u = (perms["PRIO_W"][i] + rng.random()) / n
            ts["PRIO_W"] = round(1.5 + u * 13.5, 3)
        else:
            ts["PRIO_W"] = 1.0
        cands.append(ts)
    return cands


def mutate(parent, rng, scale, prio_mode):
    ts = dict(parent)
    keys = list(SPACE.keys()) + (["PRIO_W"] if prio_mode else [])
    chosen = [k for k in keys if rng.random() < 0.25] or [rng.choice(keys)]
    for k in chosen:
        if k == "PRIO_W":
            ts[k] = round(min(15.0, max(1.5, ts[k] + rng.gauss(0.0, 1.8 * scale))), 3)
        else:
            lo, hi, sig = SPACE[k]
            ts[k] = round(min(hi, max(lo, ts[k] + rng.gauss(0.0, sig * scale))), 4)
    if not prio_mode:
        ts["PRIO_W"] = 1.0
    return ts


def run_variant(pool, name, prio_mode, n_lhs=48, n_evo=32, seed=20261230):
    t0 = time.time()
    rng = random.Random(seed + (99 if prio_mode else 0))
    print(f"\n=== Calibrating {name} (1-clip screen LHS={n_lhs} -> top-8 3-clip -> EVO={n_evo}) ===", flush=True)

    # Stage 1: fast parallel 1-clip LHS screen on 12h50_13h10 (seed 101)
    lhs_cands = sample_lhs(n_lhs, rng, prio_mode)
    lhs_res = eval_many(pool, lhs_cands, ("12h50_13h10",), (101,), hour=1)
    lhs_hist = [dict(id=f"{name}_lhs{i:03d}", stage="lhs_1clip", ts=lhs_cands[i], summary=lhs_res[i]) for i in range(n_lhs)]
    top8 = sorted(lhs_hist, key=lambda h: h["summary"]["obj"])[:8]
    print(f"  [{name} LHS-1clip best] {top8[0]['id']} pass={top8[0]['summary']['n_pass']}/31 j31={top8[0]['summary']['j31']:.3f} ov={top8[0]['summary']['ov_h']}", flush=True)

    # Promote top-8 to full 3-clip Hour-1 evaluation
    top8_res = eval_many(pool, [h["ts"] for h in top8], CM2.HOUR1, (101,), hour=1)
    hist = [dict(id=top8[i]["id"], stage="init_3clip", ts=top8[i]["ts"], summary=top8_res[i]) for i in range(8)]
    for h in hist:
        s = h["summary"]
        print(f"  [{name} INIT-3clip] {h['id']}: pass={s['n_pass']:2d}/31 j31={s['j31']:.3f} ov={s['ov_h']} locks={s['locks']} rem={s['rem']:.0f}", flush=True)

    # Stage 2: parallel batched 3-clip evolutionary refinement (batch=4 -> 12 clips/wave)
    batch = 4
    n_gens = n_evo // batch
    for gen in range(n_gens):
        elites = sorted(hist, key=lambda h: h["summary"]["obj"])[:8]
        scale = max(0.25, 0.95 - 0.065 * gen)
        cands = []
        for j in range(batch):
            if j == 0:
                ts = mutate(elites[0]["ts"], rng, scale * 0.6, prio_mode)
            elif j == 1 and len(elites) >= 2:
                p1, p2 = elites[0]["ts"], rng.choice(elites[1:min(5, len(elites))])["ts"]
                ts = dict(p1)
                for k in list(SPACE.keys()) + (["PRIO_W"] if prio_mode else []):
                    if rng.random() < 0.5:
                        ts[k] = p2[k]
                ts = mutate(ts, rng, scale * 0.7, prio_mode)
            else:
                ts = mutate(rng.choice(elites[:min(4, len(elites))])["ts"], rng, scale, prio_mode)
            cands.append(ts)
        res_b = eval_many(pool, cands, CM2.HOUR1, (101,), hour=1)
        for j in range(batch):
            cid = f"{name}_g{gen:02d}_{j}"
            hist.append(dict(id=cid, stage=f"g{gen:02d}", ts=cands[j], summary=res_b[j]))
        best_g = min(hist, key=lambda h: h["summary"]["obj"])
        print(f"  [{name} G{gen:02d}] best={best_g['id']} pass={best_g['summary']['n_pass']:2d}/31 j31={best_g['summary']['j31']:.3f} ov={best_g['summary']['ov_h']} locks={best_g['summary']['locks']} PRIO={best_g['ts']['PRIO_W']}", flush=True)

    # Confirm top-3 strictly on Hour-1 seeds 101..104
    top3 = sorted(hist, key=lambda h: h["summary"]["obj"])[:3]
    conf_res = eval_many(pool, [c["ts"] for c in top3], CM2.HOUR1, (101, 102, 103, 104), hour=1)
    conf = [dict(id=top3[i]["id"], ts=top3[i]["ts"], h1_101=top3[i]["summary"], h1_101_104=conf_res[i]) for i in range(3)]
    for x in conf:
        s14 = x["h1_101_104"]
        print(f"  [{name} CONF {x['id']}] H1(101-104): pass={s14['n_pass']}/31 j31={s14['j31']:.3f} mean_r={s14['mean_r']:.3f} ov={s14['ov_h']}/h locks={s14['locks']} xoa_h={s14['xoa_h']}", flush=True)
    winner = min(conf, key=lambda x: x["h1_101_104"]["obj"])
    winner["h1_201_204"] = eval_many(pool, [winner["ts"]], CM2.HOUR1, (201, 202, 203, 204), hour=1)[0]
    winner["h2_101_104"] = eval_many(pool, [winner["ts"]], CM2.HOUR2, (101, 102, 103, 104), hour=2)[0]
    winner["elapsed_s"] = round(time.time() - t0, 1)
    winner["n_lhs_1clip"] = n_lhs
    winner["n_evals_3clip"] = len(hist)
    print(f"==> WINNER {name}: {winner['id']} | H1={winner['h1_101_104']['n_pass']}/31 (J31={winner['h1_101_104']['j31']:.3f}, ov={winner['h1_101_104']['ov_h']}/h, lock={winner['h1_101_104']['locks']}) | H1_fresh={winner['h1_201_204']['n_pass']}/31 | H2={winner['h2_101_104']['n_pass']}/31 (J31={winner['h2_101_104']['j31']:.3f}, ov={winner['h2_101_104']['ov_h']}/h, lock={winner['h2_101_104']['locks']})", flush=True)

    (OUT / f"{name}_history.jsonl").write_text("\n".join(json.dumps(h) for h in lhs_hist + hist) + "\n")
    return winner


def main():
    compile_lib()
    with mp.get_context("spawn").Pool(6, initializer=_init, initargs=(str(DYLIB),), maxtasksperchild=40) as pool:
        sym = run_variant(pool, "SFM_sym", prio_mode=False, n_lhs=48, n_evo=32)
        prio = run_variant(pool, "SFM_prio", prio_mode=True, n_lhs=48, n_evo=32)
    out = dict(SFM_sym=sym, SFM_prio=prio)
    (OUT / "sfm_summary.json").write_text(json.dumps(out, indent=2))
    print("\n=== SAVED -> runs_sfm_2d/sfm_summary.json ===", flush=True)


if __name__ == "__main__":
    main()
