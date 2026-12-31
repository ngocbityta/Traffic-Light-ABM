"""Thorough Hour-1 calibration of SUMO 1.27.1 (SL2015) on the NEW Output LeVanLuong dataset!

Builds directly on our prior SUMO_fair / SUMO_center winners and explores even wider
high-ignore & lateral/car-following knobs (including Krauss & IDM, speedFactor_mc/car,
T_mc/T_car, a_mc/a_car, b_mc/b_car, gap_mc/gap_car/gap_lat, v_left/v_left_hdt/v_uturn/
v_box/v_hdt/v_right, drive_yellow, crossing_gap, gap_minor, blocker, impatience, sigma,
lat_align_mc in {arbitrary, center, compact}).

Strictly Hour 1 ONLY — Hour 2 is held out!
"""
import argparse
import json
import multiprocessing as mp
import os
import random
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

SPACE = {
    "cfm": ("cat", ["Krauss", "IDM"]),
    "v_box": ("r", 23.0, 36.0, 1.6),
    "v_hdt": ("r", 21.0, 34.0, 1.6),
    "v_left": ("r", 10.0, 18.0, 1.2),
    "v_left_hdt": ("r", 15.0, 29.0, 1.8),
    "v_uturn": ("r", 11.0, 18.0, 1.2),
    "v_right": ("r", 14.0, 28.0, 2.0),
    "speedDev": ("r", 0.05, 0.28, 0.035),
    "speedDev_car": ("r", 0.04, 0.25, 0.035),
    "speedFactor_mc": ("r", 0.88, 1.18, 0.04),
    "speedFactor_car": ("r", 0.88, 1.18, 0.04),
    "a_mc": ("r", 1.2, 2.8, 0.22),
    "a_car": ("r", 1.0, 2.4, 0.20),
    "b_mc": ("r", 1.5, 3.8, 0.30),
    "b_car": ("r", 1.5, 3.8, 0.30),
    "T_mc": ("r", 0.22, 0.72, 0.07),
    "T_car": ("r", 0.50, 1.30, 0.10),
    "gap_mc": ("r", 0.15, 0.70, 0.08),
    "gap_car": ("r", 0.45, 1.40, 0.14),
    "sigma": ("r", 0.0, 0.65, 0.08),
    "startup": ("r", 0.0, 0.80, 0.12),
    "a_lat": ("r", 1.8, 4.2, 0.30),
    "gap_minor": ("r", 0.05, 0.60, 0.08),
    "crossing_gap": ("r", 0.5, 6.0, 0.8),
    "drive_yellow": ("r", 0.0, 1.8, 0.25),
    "ignore": ("r", 0.90, 1.00, 0.02),
    "ignore_junc": ("r", 0.90, 1.00, 0.02),
    "ignore_speed": ("r", 15.0, 40.0, 3.5),
    "blocker": ("r", 0.3, 4.0, 0.5),
    "impatience": ("r", 0.0, 0.8, 0.12),
    "t_impatience": ("r", 10.0, 75.0, 10.0),
    "keep_clear": ("cat", [-1, 0, 2, 5]),
    "pushy": ("r", 0.0, 1.0, 0.14),
    "assertive": ("r", 0.8, 2.8, 0.28),
    "lc_imp": ("r", 0.0, 1.0, 0.14),
    "lc_sublane": ("r", 0.5, 5.0, 0.6),
    "lc_speed": ("r", 0.5, 5.0, 0.6),
    "gap_lat": ("r", 0.05, 0.30, 0.04),
    "v_lat_mc": ("r", 0.8, 2.2, 0.22),
    "v_lat_car": ("r", 0.4, 1.4, 0.16),
    "lat_align_mc": ("cat", ["arbitrary", "center", "compact"]),
}


def norm_p(p):
    p = dict(p)
    p["layout"] = "meas"
    p["hv_len"] = 6.5
    p["lat_res"] = 0.8
    p["step_len"] = 0.2
    p["sync_arrival"] = True
    return p


def mutate_p(parent, rng, scale=1.0, p_mut=0.20):
    c = dict(parent)
    keys = list(SPACE.keys())
    chosen = [k for k in keys if rng.random() < p_mut] or [rng.choice(keys)]
    for k in chosen:
        sp = SPACE[k]
        if sp[0] == "cat":
            c[k] = rng.choice(sp[1])
        else:
            _, lo, hi, sig = sp
            c[k] = round(min(hi, max(lo, float(c[k]) + rng.gauss(0.0, sig * scale))), 4)
    return norm_p(c)


def cross_p(p1, p2, rng, scale=0.8):
    c = dict(p1)
    for k, sp in SPACE.items():
        if rng.random() < 0.5:
            c[k] = p2[k]
        elif sp[0] == "r" and rng.random() < 0.3:
            a = rng.uniform(0.2, 0.8)
            c[k] = round(a * float(p1[k]) + (1.0 - a) * float(p2[k]), 4)
        if rng.random() < 0.12:
            if sp[0] == "cat":
                c[k] = rng.choice(sp[1])
            else:
                _, lo, hi, sig = sp
                c[k] = round(min(hi, max(lo, float(c[k]) + rng.gauss(0.0, sig * scale))), 4)
    return norm_p(c)


def _run_one(args):
    p, clip, seed = args
    try:
        raw = SR2.run_clip_v2(clip, seed, p, timeout=200)
        return dict(clip=clip, seed=seed, ok=True, raw=raw, err=None)
    except Exception as e:
        return dict(clip=clip, seed=seed, ok=False, raw=None, err=repr(e)[:200])


def score(chunk):
    if any(not r["ok"] for r in chunk):
        return dict(n_pass=0, n_total=31, j31=9.0, max_r=3.0, obj=25.0, failed=["ERR/TIMEOUT"], worst=[], chong_h=None, xoa_h=None), False
    try:
        _, _, s = CM2.evaluate([r["raw"] for r in chunk], hour=1)
        return s, True
    except Exception as e:
        return dict(n_pass=0, n_total=31, j31=9.0, max_r=3.0, obj=24.0, failed=[str(e)[:40]], worst=[], chong_h=None, xoa_h=None), False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--batch", type=int, default=2)
    ap.add_argument("--generations", type=int, default=12)
    ap.add_argument("--out", type=Path, default=WORK / "runs_sumo_v2")
    ap.add_argument("--seed", type=int, default=20261230)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    log_path = args.out / "history.jsonl"
    best_path = args.out / "best.json"
    rng = random.Random(args.seed)

    old_conf = json.loads((OLD_WORK / "runs_sumo_free/confirm_h1.json").read_text())
    p_s4 = next(d for d in old_conf if d["id"] == "s2g04_1")["p"]
    p_s9 = next(d for d in old_conf if d["id"] == "s2g09_0")["p"]
    p_s12 = next(d for d in old_conf if d["id"] == "s2g12_1")["p"]

    inits = [
        ("s4_on_v2", norm_p(p_s4)),
        ("s9_center_on_v2", norm_p(p_s9)),
        ("s12_on_v2", norm_p(p_s12)),
        ("k_ig98_fast", norm_p(dict(p_s4, ignore=0.98, ignore_junc=0.98, v_box=31.0, v_hdt=28.0, T_mc=0.38, T_car=0.80, speedFactor_mc=1.05, speedFactor_car=1.06, gap_lat=0.10, blocker=0.8))),
        ("k_ig99_center", norm_p(dict(p_s9, ignore=0.99, ignore_junc=0.99, v_box=32.0, v_hdt=29.0, v_left=14.5, v_uturn=15.0, T_mc=0.40, T_car=0.85, speedFactor_mc=1.06, speedFactor_car=1.06, blocker=0.6, drive_yellow=1.5))),
        ("idm_ig98_fast", norm_p(dict(p_s4, cfm="IDM", ignore=0.98, ignore_junc=0.98, v_box=31.0, v_hdt=28.0, T_mc=0.32, T_car=0.75, a_mc=2.0, a_car=1.8, speedFactor_mc=1.06, speedFactor_car=1.06, blocker=0.8))),
        ("k_compact_hi", norm_p(dict(p_s4, lat_align_mc="compact", ignore=0.97, ignore_junc=0.97, v_box=30.0, v_hdt=27.5, v_left=13.5, v_uturn=14.5, T_mc=0.42, T_car=0.85, gap_lat=0.12))),
        ("k_pushy1_sp", norm_p(dict(p_s4, pushy=1.0, assertive=2.4, ignore=0.97, ignore_junc=0.97, speedDev=0.20, speedDev_car=0.16, T_mc=0.36, T_car=0.80, b_mc=2.8, b_car=2.8, gap_mc=0.25, gap_car=0.65, gap_lat=0.06))),
    ]

    history = []
    if log_path.exists():
        history = [json.loads(l) for l in log_path.read_text().splitlines() if l.strip()]
    seen = {h["id"] for h in history}

    print(f"Starting SUMO v2 Hour-1 calibration (NEW data): workers={args.workers}, batch={args.batch}, gens={args.generations}", flush=True)
    with mp.get_context("spawn").Pool(args.workers, maxtasksperchild=6) as pool:
        todo = [(n, p) for n, p in inits if n not in seen]
        for i in range(0, len(todo), args.batch):
            grp = todo[i:i + args.batch]
            jobs = [(p, c, 101) for _, p in grp for c in CM2.HOUR1]
            t0 = time.time()
            outs = pool.map(_run_one, jobs)
            wall_g = round(time.time() - t0, 1)
            for j, (cid, p) in enumerate(grp):
                s, ok = score(outs[j * 3:(j + 1) * 3])
                rec = dict(id=cid, stage="init", ok=ok, p=p, summary=s, wall=wall_g)
                history.append(rec)
                with log_path.open("a") as f:
                    f.write(json.dumps(rec) + "\n")
                print(f"[INIT] {cid:18s} ({p['cfm']:6s} {p['lat_align_mc']:9s} ig={p['ignore']:.2f}/{p['ignore_junc']:.2f}): pass={s['n_pass']:2d}/31 j31={s['j31']:.3f} obj={s['obj']:.3f} ov={s['chong_h']} tele={s['xoa_h']} ({wall_g}s)", flush=True)

        gen_start = sum(1 for h in history if h["stage"].startswith("g")) // args.batch
        for gen in range(gen_start, args.generations):
            elites = sorted([h for h in history if h["ok"]], key=lambda h: h["summary"]["obj"])[:8]
            scale = max(0.30, 0.95 - 0.055 * gen)
            cands = []
            for b in range(args.batch):
                cid = f"sv2g{gen:02d}_{b}"
                if b == 0:
                    p = mutate_p(elites[0]["p"], rng, scale=scale * 0.65, p_mut=0.16)
                else:
                    if rng.random() < 0.55 and len(elites) >= 2:
                        p = cross_p(elites[0]["p"], rng.choice(elites[1:min(5, len(elites))])["p"], rng, scale=scale)
                    else:
                        p = mutate_p(rng.choice(elites[:min(4, len(elites))])["p"], rng, scale=scale, p_mut=0.25)
                cands.append((cid, p))
            jobs = [(p, c, 101) for _, p in cands for c in CM2.HOUR1]
            t0 = time.time()
            outs = pool.map(_run_one, jobs)
            wall_g = round(time.time() - t0, 1)
            for j, (cid, p) in enumerate(cands):
                s, ok = score(outs[j * 3:(j + 1) * 3])
                rec = dict(id=cid, stage=f"g{gen:02d}", ok=ok, p=p, summary=s, wall=wall_g)
                history.append(rec)
                with log_path.open("a") as f:
                    f.write(json.dumps(rec) + "\n")
                print(f"[G{gen:02d}] {cid} ({p['cfm']:6s} {p['lat_align_mc']:9s} ig={p['ignore']:.2f}/{p['ignore_junc']:.2f}): pass={s['n_pass']:2d}/31 j31={s['j31']:.3f} obj={s['obj']:.3f} ov={s['chong_h']} tele={s['xoa_h']} ({wall_g}s) worst={s['worst'][:3]}", flush=True)
            best_now = min([h for h in history if h["ok"]], key=lambda h: h["summary"]["obj"])
            best_path.write_text(json.dumps(best_now, indent=1))
            print(f"  -> Best SUMO v2: {best_now['id']} pass={best_now['summary']['n_pass']}/31 j31={best_now['summary']['j31']:.4f} obj={best_now['summary']['obj']:.4f} ov={best_now['summary']['chong_h']} tele={best_now['summary']['xoa_h']}", flush=True)

        print("\n=== STAGE 3 (SUMO v2): Confirming top 4 (+ s9_center_on_v2 if absent) on NEW Hour 1 seeds 101..104 ===", flush=True)
        top = sorted([h for h in history if h["ok"]], key=lambda h: h["summary"]["obj"])[:4]
        best_center = [h for h in history if h["ok"] and h["p"]["lat_align_mc"] == "center"]
        if best_center:
            bc = min(best_center, key=lambda h: h["summary"]["obj"])
            if bc["id"] not in {t["id"] for t in top}:
                top.append(bc)
        conf_out = []
        for h in top:
            jobs = [(h["p"], c, s) for s in (101, 102, 103, 104) for c in CM2.HOUR1]
            outs = pool.map(_run_one, jobs)
            s, ok = score(outs)
            print(f"[CONF 101-104] {h['id']:18s}: pass={s['n_pass']:2d}/31 j31={s['j31']:.4f} max_r={s['max_r']:.3f} obj={s['obj']:.4f} ov={s['chong_h']} tele={s['xoa_h']} failed={s['failed']}", flush=True)
            if ok:
                for (_, c_name, s_val), r_out in zip(jobs, outs):
                    CM2.save_json_gz(args.out / "confirm_h1" / f"{h['id']}_{c_name}_{s_val}.tho.json.gz", r_out["raw"])
            conf_out.append(dict(id=h["id"], p=h["p"], ok=ok, summary=s))
        (args.out / "confirm_h1.json").write_text(json.dumps(conf_out, indent=1))


if __name__ == "__main__":
    main()
