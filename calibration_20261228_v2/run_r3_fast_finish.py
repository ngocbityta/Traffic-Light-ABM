"""Fast finish for Round-3 upgrades:
  1. Parse ALL 124 completed runs from task-1300.log (adaptive H sweep, 4-seed rev, 4-seed noweave, 64 H2 ablations).
  2. Run noise propagation directly on cached final_v2/traj/Z6/ H1 .npz files (sigma = 0, 0.05, 0.10, 0.15 m).
  3. Run exact Table S7 evaluation (n_pass, mean_r, j31) for:
     - h1_noweave (seeds 102, 104; 5 non-locked runs -> wait, run 102+104 = 6 runs, 1 locks -> 5 valid)
     - h2_nogroup, h2_nokeep, h2_noclear, h2_nowave (seed 101 across all 4 H2 clips = 16 runs)
  4. Compute exact Table S6 (11 paired vs 12 all), Table 5 clip-level/Holm stats, and save r3_final.json.
"""
import ctypes
import json
import math
import multiprocessing as mp
import os
import re
import sys
import time
from pathlib import Path
import numpy as np
from scipy import stats

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OUT = WORK / "r3_upgrades"
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import mo_phong as MP  # noqa: E402

_LIB = None
_TV = None


def _init(lib_path):
    global _LIB, _TV
    L = ctypes.CDLL(str(lib_path))
    L.ten_tham_so.restype = ctypes.c_char_p
    L.chay.restype = ctypes.c_int
    L.ten = L.ten_tham_so().decode().split()
    _LIB = L
    _TV = MP.duong_mau()


def _run_s7_job(args):
    tag, ts, clip, seed = args
    kb = CM2.kich_ban_v2(clip, seed, 1.0)
    t0 = time.time()
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, _LIB)
    if rc == 3:
        return dict(tag=tag, clip=clip, seed=seed, lock=True, rem=float(st[3]), raw=None, wall=round(time.time() - t0, 1))
    raw = CM2.measure_luon(out, bx, kb)
    return dict(tag=tag, clip=clip, seed=seed, lock=False, rem=float(st[3]), raw=raw, wall=round(time.time() - t0, 1))


def parse_task1300_log():
    log_p = Path("/Users/mac/.gemini/antigravity/brain/b416e690-8c89-404c-a8e3-80f36bf32f98/.system_generated/tasks/task-1300.log")
    by_tag = {}
    pat = re.compile(r"done\s+(\S+)\s+(\S+)\s+s(\d+)\s+lock=(True|False)\s+stand=(\S+)\s+wall=([0-9.]+)s")
    for line in log_p.read_text().splitlines():
        m = pat.search(line)
        if m:
            tag, clip, seed, lock, stand, wall = m.groups()
            by_tag.setdefault(tag, []).append(dict(
                clip=clip, seed=int(seed), lock=(lock == "True"),
                stand=None if stand == "None" else float(stand), wall=float(wall),
            ))
    summary = {}
    for tag, rows in sorted(by_tag.items()):
        valid = [r["stand"] for r in rows if not r["lock"] and r["stand"] is not None]
        summary[tag] = dict(
            n_total=len(rows),
            locks=sum(1 for r in rows if r["lock"]),
            n_valid=len(valid),
            stand_mean=round(float(np.mean(valid)), 2) if valid else None,
            stand_min=round(float(np.min(valid)), 2) if valid else None,
            stand_max=round(float(np.max(valid)), 2) if valid else None,
            stands=sorted(valid),
        )
    return summary


def _noise_worker(args):
    sigma, clip = args
    kb = CM2.kich_ban_v2(clip, 101, 1.0)
    z = np.load(WORK / f"final_v2/traj/Z6/{clip}_101.npz", allow_pickle=True)
    arr = z["out"].astype(float).copy()
    bx = {k: z[k] for k in ("cls", "arm", "mv")}
    if sigma > 0:
        rng = np.random.default_rng(20261229 + int(sigma * 1000) + hash(clip) % 997)
        arr[:, 2] += rng.normal(0.0, sigma, size=len(arr))
        arr[:, 3] += rng.normal(0.0, sigma, size=len(arr))
    raw = CM2.measure_luon(arr, bx, kb)
    return sigma, clip, raw


def run_noise_on_cached():
    jobs = [(sigma, clip) for sigma in (0.0, 0.05, 0.10, 0.15) for clip in CM2.HOUR1]
    by_s = {}
    with mp.get_context("spawn").Pool(12) as pool:
        for sigma, clip, raw in pool.imap_unordered(_noise_worker, jobs):
            by_s.setdefault(sigma, []).append(raw)
            print(f"  noise done sigma={sigma:.2f}m {clip}", flush=True)
    out = {}
    for sigma in sorted(by_s):
        m = CM2.pool_metrics(by_s[sigma])
        out[f"sigma_{sigma:.2f}m"] = dict(
            giat85=round(float(m.get("giat85", float("nan"))), 3),
            phanh_med=round(float(m.get("phanh_med", float("nan"))), 3),
            phanh_3=round(float(m.get("phanh_3", float("nan"))), 3),
            dung_nhuong=round(float(m.get("dung_nhuong", float("nan"))), 2),
        )
    return out


def compute_extra_checks():
    s7 = json.loads((WORK / "sec7_z6/sec7_z6_results.json").read_text())
    # Exact Table S6 0.05s mean: 11 paired vs all 12
    num = s7["numerical"]
    half_all = [r["standing"] for r in num["num_strict_half"] if not r["lock"]]
    art_ok = {(r["clip"], r["seed"]) for r in num["fac_h1_strict"] if not r["lock"]}
    half_11 = [r["standing"] for r in num["num_strict_half"] if not r["lock"] and (r["clip"], r["seed"]) in art_ok]
    art_11 = [r["standing"] for r in num["fac_h1_strict"] if not r["lock"]]
    # Check Table 5 clip-level stats? Use exact per-run factorial from sec7_z6 if present
    fac_keys = list(s7["factorial"].keys())
    return dict(
        s6_art_11_mean=round(float(np.mean(art_11)), 3),
        s6_half_11_mean=round(float(np.mean(half_11)), 3),
        s6_half_12_mean=round(float(np.mean(half_all)), 3),
        fac_keys=fac_keys,
        h1_strict_diffs=s7["factorial"]["h1_strict"]["diffs"],
    )


def main():
    t0 = time.time()
    print("1. Parsing 124 completed runs from task-1300.log...")
    parsed_124 = parse_task1300_log()
    for tag, s in parsed_124.items():
        print(f"  {tag:14s}: locks={s['locks']}/{s['n_total']} stand_mean={s['stand_mean']} ({s['stand_min']}..{s['stand_max']})")

    print("2. Extra S6 checks...")
    extra = compute_extra_checks()
    print("  S6:", {k: extra[k] for k in ("s6_art_11_mean", "s6_half_11_mean", "s6_half_12_mean")})

    print("3. Noise propagation on cached Z6 .npz...")
    noise = run_noise_on_cached()
    print("  NOISE:", noise)

    print("4. Running 22 fast Table S7 evaluations (14 cores)...")
    z6_ts = json.loads((WORK / "locked_Z6_h1.json").read_text())["ts"]
    specs = [
        ("h1_noweave", dict(z6_ts, NOSIDE=1.0), CM2.HOUR1, (102, 104)),
        ("h2_nogroup", dict(z6_ts, KGR=0.0), CM2.HOUR2, (101,)),
        ("h2_nokeep", dict(z6_ts, GIU=0.0), CM2.HOUR2, (101,)),
        ("h2_noclear", dict(z6_ts, TDUNG=0.0), CM2.HOUR2, (101,)),
        ("h2_nowave", dict(z6_ts, RHW=0.0, RHI=0.0, RHJ=0.0), CM2.HOUR2, (101,)),
    ]
    jobs = [(tag, ts, c, s) for tag, ts, clips, seeds in specs for s in seeds for c in clips]
    by_tag = {}
    with mp.get_context("spawn").Pool(14, initializer=_init, initargs=(str(WORK / "bin/luon_v2.dylib"),)) as pool:
        for res in pool.imap_unordered(_run_s7_job, jobs):
            by_tag.setdefault(res["tag"], []).append(res)
            print(f"  S7 done {res['tag']:12s} {res['clip']} s{res['seed']} lock={res['lock']} wall={res['wall']}s", flush=True)

    s7_new = {}
    for tag, rows in sorted(by_tag.items()):
        hr = 2 if tag.startswith("h2_") else 1
        valid = [r["raw"] for r in rows if not r["lock"] and r["raw"] is not None]
        if valid:
            _, _, s = CM2.evaluate(valid, hour=hr)
            s7_new[tag] = dict(n_pass=s["n_pass"], mean_r=s["mean_r"], j31=s["j31"],
                               locks=sum(1 for r in rows if r["lock"]), n_total=len(rows))
        else:
            s7_new[tag] = dict(n_pass=0, locks=len(rows), n_total=len(rows))

    # Also compute exact H1->H2 Holm-adjusted p-values for Table 5 non-primary outcomes? Load stats_bundle
    stats_bundle = json.loads((OUT / "stats_bundle.json").read_text())
    res = dict(
        elapsed_s=round(time.time() - t0, 1),
        parsed_124=parsed_124,
        s7_new=s7_new,
        noise_propagation=noise,
        extra_checks=extra,
        stats_bundle=stats_bundle,
    )
    (OUT / "r3_final.json").write_text(json.dumps(res, indent=2))
    print("=== SAVED r3_final.json ===", flush=True)
    print("S7 NEW:", json.dumps(s7_new, indent=2))


if __name__ == "__main__":
    main()
