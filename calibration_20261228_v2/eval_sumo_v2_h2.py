"""Lock SUMO_fair_v2 (sv2g10_0) & SUMO_center_v2 (sv2g07_0) strictly from NEW Hour 1,
then evaluate both on held-out NEW Hour 2 (seeds 101..104) plus a fine-grid ablation
(lat_res=0.4, dt=0.1) on H1 seed 101.
"""
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OLD_WORK = Path(__file__).resolve().parents[1] / "calibration_20261227"
sys.path.insert(0, str(OLD_WORK))
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import sumo_runner_v2 as SR2  # noqa: E402


def _run_job(args):
    tag, clip, seed, p, timeout = args
    t0 = time.time()
    try:
        raw = SR2.run_clip_v2(clip, seed, p, timeout=timeout)
        return tag, clip, seed, True, raw, round(time.time() - t0, 1), None
    except Exception as e:
        return tag, clip, seed, False, None, round(time.time() - t0, 1), repr(e)


def main():
    h1_res = json.loads((WORK / "runs_sumo_v2" / "confirm_h1.json").read_text())
    by_id = {r["id"]: r for r in h1_res}
    fair = by_id["sv2g10_0"]
    center = by_id["sv2g07_0"]

    locked = {
        "locked_strictly_on": "NEW Hour 1 (12h30_12h50, 12h50_13h10, 13h10_13h30), seeds 101..104, zero Hour-2 data seen",
        "SUMO_fair_v2": {"id": fair["id"], "p": fair["p"], "h1_101_104": fair["summary"]},
        "SUMO_center_v2": {"id": center["id"], "p": center["p"], "h1_101_104": center["summary"]},
        "SUMO_alt_runner_up": {"id": "sv2g04_1", "p": by_id["sv2g04_1"]["p"], "h1_101_104": by_id["sv2g04_1"]["summary"]},
    }
    (WORK / "locked_SUMO_v2_h1.json").write_text(json.dumps(locked, indent=2))
    print("Locked SUMO_fair_v2 = sv2g10_0 and SUMO_center_v2 = sv2g07_0 strictly on NEW Hour 1.")

    out_dir = WORK / "runs_sumo_v2" / "final_h2"
    out_dir.mkdir(parents=True, exist_ok=True)

    jobs = []
    for tag, p in (("fair_h2", fair["p"]), ("center_h2", center["p"])):
        for clip in CM2.HOUR2:
            for seed in (101, 102, 103, 104):
                jobs.append((tag, clip, seed, p, 240))

    p_fine = dict(fair["p"])
    p_fine["lat_res"] = 0.4
    p_fine["step_len"] = 0.1
    for clip in CM2.HOUR1:
        jobs.append(("fair_fine_h1", clip, 101, p_fine, 360))

    t_start = time.time()
    grouped = {}
    fails = []
    ctx = mp.get_context("spawn")
    with ctx.Pool(processes=6) as pool:
        for tag, clip, seed, ok, raw, dt, err in pool.imap_unordered(_run_job, jobs):
            if ok:
                CM2.save_json_gz(out_dir / f"{tag}_{clip}_s{seed}.tho.json.gz", raw)
                grouped.setdefault(tag, []).append((clip, seed, raw))
                print(f"[{tag:12s}] {clip} s{seed} ok ({dt}s)", flush=True)
            else:
                fails.append((tag, clip, seed, err))
                print(f"[{tag:12s}] {clip} s{seed} FAIL ({dt}s): {err}", flush=True)

    summary_out = {"elapsed_s": round(time.time() - t_start, 1), "fails": fails, "results": {}}
    for tag, hour in (("fair_h2", 2), ("center_h2", 2), ("fair_fine_h1", 1)):
        items = grouped.get(tag, [])
        expected = 16 if hour == 2 else 3
        if len(items) == expected:
            raws = [r for _, _, r in sorted(items)]
            _, _, s = CM2.evaluate(raws, hour=hour)
            summary_out["results"][tag] = s
            print(f"\n=== {tag} ({len(items)}/{expected} clips, H{hour}) ===\n"
                  f"  pass={s['n_pass']}/31 j31={s['j31']:.4f} max_r={s['max_r']:.3f} "
                  f"obj={s['obj']:.4f} ov={s['chong_h']}/h tele={s['xoa_h']}/h\n"
                  f"  failed={s['failed']}", flush=True)
        else:
            summary_out["results"][tag] = {"incomplete": len(items), "expected": expected}
            print(f"\n=== {tag} INCOMPLETE ({len(items)}/{expected}) ===", flush=True)

    (WORK / "runs_sumo_v2" / "final_h2_summary.json").write_text(json.dumps(summary_out, indent=2))
    print("\nSaved final_h2_summary.json")


if __name__ == "__main__":
    main()
