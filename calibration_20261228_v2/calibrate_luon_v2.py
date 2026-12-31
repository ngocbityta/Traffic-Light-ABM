"""Hour-1 calibration of luon.c (with NEW Table 2 logit LGT) on the updated
Output LeVanLuong dataset (pickup trucks corrected HV -> CAR) -> Z6!

Strict rules:
- Calibrates ONLY on NEW Hour 1 ('12h30_12h50', '12h50_13h10', '13h10_13h30').
- Hour 2 is NEVER touched during calibration or winner selection!
- Freezes NEW Table 2 logit (LGT), DB0=0, KGR=1, UCAR=0.65, RHW/RHI/RHJ/TAW,
  directly measured video constants, and safety/solver limits (BMAX=JUP=JDN=6, XOA=120, KHOA=40).
- Hard constraint: locks == 0 and removed == 0.
"""
import argparse
import ctypes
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
import mo_phong as MP  # noqa: E402

SPACE = {
    "DTP": (0.20, 0.34, 0.015),
    "BC": (1.40, 3.20, 0.20),
    "AM0": (1.20, 2.00, 0.10),
    "AM1": (0.95, 2.00, 0.12),
    "V0": (7.20, 9.80, 0.25),
    "V1": (6.60, 9.20, 0.25),
    "VSD": (0.12, 0.30, 0.025),
    "AL0": (1.40, 2.80, 0.15),
    "AL1": (1.10, 2.20, 0.12),
    "VAP": (0.75, 1.05, 0.04),
    "VFL0": (0.58, 0.98, 0.05),
    "VFL1": (0.60, 1.10, 0.06),
    "DEN": (0.15, 0.65, 0.06),
    "VRA": (8.00, 20.0, 1.50),
    "VFU": (0.75, 1.05, 0.04),
    "FHDT": (0.70, 0.98, 0.04),
    "S00": (0.25, 0.65, 0.05),
    "TF0": (0.20, 0.55, 0.04),
    "TF1": (0.30, 0.80, 0.05),
    "SX0": (0.15, 0.60, 0.06),
    "TXT": (0.40, 1.80, 0.18),
    "TXL": (0.02, 0.60, 0.08),
    "TXLC": (0.20, 2.20, 0.25),
    "CP0": (0.08, 0.26, 0.025),
    "CS0": (0.18, 0.44, 0.035),
    "CV": (0.005, 0.075, 0.010),
    "CD": (0.70, 2.20, 0.18),
    "CDV": (3.00, 9.00, 0.80),
    "CRL": (0.10, 0.70, 0.08),
    "GAIN": (0.25, 0.95, 0.08),
    "CXA": (0.30, 1.00, 0.09),
    "PTT": (0.80, 3.00, 0.28),
    "PTL": (1.50, 6.50, 0.60),
    "CHEO": (0.30, 1.30, 0.12),
    "LA1": (0.90, 1.80, 0.12),
    "KR0": (1.60, 3.20, 0.22),
    "QMV": (0.25, 0.85, 0.08),
    "BY": (2.20, 4.20, 0.25),
    "LAGM": (-0.10, 0.80, 0.12),
    "LAGS": (0.35, 1.15, 0.10),
    "TRQ0": (0.18, 0.55, 0.05),
    "VAOD": (2.00, 5.50, 0.45),
    "HYS": (0.20, 0.85, 0.08),
    "DONV": (0.0, 1.0, 0.20),
    "LGIU": (4.0, 9.5, 0.80),
    "TGIU": (0.20, 0.80, 0.08),
}


def apply_derived(ts):
    ts = dict(ts)
    ts["AM2"] = 0.8 * ts["AM1"]
    ts["V2"] = 0.89 * ts["V1"]
    ts["AL2"] = 0.8 * ts["AL1"]
    ts["TF2"] = ts["TF1"] + 0.2
    ts["CP1"] = ts["CP0"] + 0.1
    ts["CP2"] = ts["CP0"] + 0.2
    ts["CS1"] = ts["CS0"] + 0.1
    ts["CS2"] = ts["CS0"] + 0.2
    ts["TRQ1"] = ts["TRQ0"] + 0.2
    ts["TRQ2"] = ts["TRQ0"] + 0.4
    return ts


_LIB = _TV = _KB = None


def _init(lib_path):
    global _LIB, _TV, _KB
    _LIB = ctypes.CDLL(str(lib_path))
    _LIB.ten_tham_so.restype = ctypes.c_char_p
    _LIB.chay.restype = ctypes.c_int
    _LIB.ten = _LIB.ten_tham_so().decode().split()
    _TV = MP.duong_mau()
    _KB = {}


def _run_one(args):
    ts, clip, seed = args
    key = (clip, seed)
    if key not in _KB:
        _KB[key] = CM2.kich_ban_v2(clip, seed)
    kb = _KB[key]
    t0 = time.time()
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, _LIB)
    st = [float(z) for z in st]
    if rc != 0:
        return dict(clip=clip, seed=seed, rc=rc, removed=st[3], wall=round(time.time() - t0, 1), raw=None)
    raw = CM2.measure_luon(out, bx, kb)
    raw["phu"] = dict(
        L=float(kb["dai"]), t_ket=None,
        audit=dict(
            contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0],
            cham=st[1], manh=st[2], lau=st[6],
            dungtb=st[5] / max(1.0, float(kb["tend"])),
        ),
        vong=st[13], phut=float(kb["tend"]) / 60.0,
    )
    return dict(clip=clip, seed=seed, rc=rc, removed=st[3], wall=round(time.time() - t0, 1), raw=raw)


def eval_cand(pool, ts, clips, seeds):
    jobs = [(ts, c, s) for s in seeds for c in clips]
    results = pool.map(_run_one, jobs)
    locks = sum(1 for r in results if r["rc"] != 0)
    removed = sum(float(r["removed"]) for r in results)
    if locks > 0:
        return dict(locks=locks, removed=removed, summary=dict(n_pass=0, n_total=31, j31=9.0, max_r=3.0, obj=25.0 + 5.0 * locks, failed=["LOCK"], worst=[]), raw_list=[], jobs=jobs, results=results)
    raw_list = [r["raw"] for r in results]
    _, _, summary = CM2.evaluate(raw_list, hour=1)
    if removed > 0:
        summary["obj"] = round(summary["obj"] + 3.0 + 1.0 * removed, 5)
    return dict(locks=locks, removed=removed, summary=summary, raw_list=raw_list, jobs=jobs, results=results)


def mutate(parent, rng, scale=1.0):
    child = dict(parent)
    keys = list(SPACE.keys())
    p_mut = rng.choice([0.12, 0.22, 0.34])
    chosen = [k for k in keys if rng.random() < p_mut] or [rng.choice(keys)]
    for k in chosen:
        lo, hi, sig = SPACE[k]
        child[k] = min(hi, max(lo, float(child[k]) + rng.gauss(0.0, sig * scale)))
    return apply_derived(child)


def crossover(p1, p2, rng, scale=0.8):
    child = dict(p1)
    for k, (lo, hi, sig) in SPACE.items():
        if rng.random() < 0.5:
            child[k] = float(p2[k])
        elif rng.random() < 0.25:
            a = rng.uniform(0.2, 0.8)
            child[k] = a * float(p1[k]) + (1.0 - a) * float(p2[k])
        if rng.random() < 0.14:
            child[k] = min(hi, max(lo, float(child[k]) + rng.gauss(0.0, sig * scale)))
    return apply_derived(child)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--batch", type=int, default=2)
    ap.add_argument("--generations", type=int, default=14)
    ap.add_argument("--out", type=Path, default=WORK / "runs_luon_v2")
    ap.add_argument("--seed", type=int, default=20261228)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    log_path = args.out / "history.jsonl"
    best_path = args.out / "best.json"
    rng = random.Random(args.seed)

    z4_ts = apply_derived(json.loads((CM2.BASE / "run/khoa_Z4.json").read_text())["tham_so"])
    z5_ts = apply_derived(json.loads((OLD_WORK / "locked_Z5_h1.json").read_text())["ts"])
    lib_path = WORK / "bin/luon_v2.dylib"

    history = []
    if log_path.exists():
        history = [json.loads(l) for l in log_path.read_text().splitlines() if l.strip()]
    seen = {h["id"] for h in history}

    init_list = [
        ("Z4_on_v2", z4_ts),
        ("Z5_on_v2", z5_ts),
        ("Z5_real_am1", apply_derived(dict(z5_ts, AM1=1.25, V1=7.55, BC=2.65, TXT=0.95))),
        ("Z5_crisp", apply_derived(dict(z5_ts, BC=2.75, AM0=1.72, TXT=0.88, TXL=0.28, HYS=0.30, VFL0=0.86, DEN=0.38))),
        ("Z5_tight_gap", apply_derived(dict(z5_ts, BC=2.60, V0=8.10, VFL0=0.85, DEN=0.39, CS0=0.33, CP0=0.14, TF0=0.30, LAGM=0.20, LAGS=0.75))),
        ("Z5_donv03", apply_derived(dict(z5_ts, DONV=0.30, BC=2.60, TXT=0.92, HYS=0.30, VFL0=0.86))),
    ]

    print(f"Starting luon_v2 Hour-1 calibration (NEW data + NEW LGT): workers={args.workers}, batch={args.batch}, gens={args.generations}", flush=True)
    with mp.get_context("fork").Pool(args.workers, initializer=_init, initargs=(lib_path,), maxtasksperchild=4) as pool:
        for cid, ts in init_list:
            if cid in seen:
                continue
            t0 = time.time()
            res = eval_cand(pool, ts, CM2.HOUR1, (101,))
            rec = dict(id=cid, stage="init", ts=ts, locks=res["locks"], removed=res["removed"], summary=res["summary"], wall=round(time.time() - t0, 1))
            history.append(rec)
            with log_path.open("a") as f:
                f.write(json.dumps(rec) + "\n")
            s = res["summary"]
            print(f"[INIT] {cid:14s}: pass={s['n_pass']:2d}/31 j31={s['j31']:.4f} max_r={s['max_r']:.3f} obj={s['obj']:.4f} locks={res['locks']} rem={res['removed']} ({rec['wall']}s) worst={s['worst'][:4]}", flush=True)

        gen_start = sum(1 for h in history if h["stage"].startswith("g")) // args.batch
        for gen in range(gen_start, args.generations):
            elites = sorted([h for h in history if h["locks"] == 0 and h["removed"] == 0], key=lambda h: h["summary"]["obj"])[:8]
            scale = max(0.28, 0.90 - 0.048 * gen)
            cands = []
            for b in range(args.batch):
                cid = f"v2g{gen:02d}_{b}"
                if b == 0:
                    ts = mutate(elites[0]["ts"], rng, scale=scale * 0.65)
                else:
                    if rng.random() < 0.55 and len(elites) >= 2:
                        ts = crossover(elites[0]["ts"], rng.choice(elites[1:min(5, len(elites))])["ts"], rng, scale=scale)
                    else:
                        ts = mutate(rng.choice(elites[:min(4, len(elites))])["ts"], rng, scale=scale)
                cands.append((cid, ts))
            jobs = [(ts, c, 101) for _, ts in cands for c in CM2.HOUR1]
            t0 = time.time()
            outs = pool.map(_run_one, jobs)
            wall_g = round(time.time() - t0, 1)
            for j, (cid, ts) in enumerate(cands):
                sub = outs[j * 3:(j + 1) * 3]
                locks = sum(1 for r in sub if r["rc"] != 0)
                rem = sum(float(r["removed"]) for r in sub)
                if locks > 0:
                    s = dict(n_pass=0, n_total=31, j31=9.0, max_r=3.0, obj=25.0 + 5.0 * locks, failed=["LOCK"], worst=[])
                else:
                    _, _, s = CM2.evaluate([r["raw"] for r in sub], hour=1)
                    if rem > 0:
                        s["obj"] = round(s["obj"] + 3.0 + rem, 5)
                rec = dict(id=cid, stage=f"g{gen:02d}", ts=ts, locks=locks, removed=rem, summary=s, wall=wall_g)
                history.append(rec)
                with log_path.open("a") as f:
                    f.write(json.dumps(rec) + "\n")
                print(f"[G{gen:02d}] {cid}: pass={s['n_pass']:2d}/31 j31={s['j31']:.4f} max_r={s['max_r']:.3f} obj={s['obj']:.4f} locks={locks} rem={rem} ({wall_g}s) worst={s['worst'][:3]}", flush=True)
            best_now = min([h for h in history if h["locks"] == 0 and h["removed"] == 0], key=lambda h: h["summary"]["obj"])
            best_path.write_text(json.dumps(best_now, indent=1))
            print(f"  -> Best v2: {best_now['id']} pass={best_now['summary']['n_pass']}/31 j31={best_now['summary']['j31']:.4f} max_r={best_now['summary']['max_r']:.3f} obj={best_now['summary']['obj']:.4f}", flush=True)

        # Stage 3: Confirm Z4_on_v2, Z5_on_v2, and top 4 on seeds 101..104
        print("\n=== STAGE 3 (luon_v2): Confirming Z4, Z5, and top 4 on NEW Hour 1 seeds 101..104 ===", flush=True)
        top = sorted([h for h in history if h["locks"] == 0 and h["removed"] == 0 and h["id"] not in ("Z4_on_v2", "Z5_on_v2")], key=lambda h: h["summary"]["obj"])[:4]
        conf_list = [next(h for h in history if h["id"] == "Z4_on_v2"), next(h for h in history if h["id"] == "Z5_on_v2")] + top
        conf_out = []
        for h in conf_list:
            res = eval_cand(pool, h["ts"], CM2.HOUR1, (101, 102, 103, 104))
            s = res["summary"]
            print(f"[CONF 101-104] {h['id']:14s}: pass={s['n_pass']:2d}/31 j31={s['j31']:.4f} max_r={s['max_r']:.3f} obj={s['obj']:.4f} locks={res['locks']} rem={res['removed']} failed={s['failed']}", flush=True)
            for (ts_arg, c_name, s_val), r_out in zip(res["jobs"], res["results"]):
                if r_out["raw"] is not None:
                    CM2.save_json_gz(args.out / "confirm_h1" / f"{h['id']}_{c_name}_{s_val}.tho.json.gz", r_out["raw"])
            conf_out.append(dict(id=h["id"], ts=h["ts"], locks=res["locks"], removed=res["removed"], summary=s))
        (args.out / "confirm_h1.json").write_text(json.dumps(conf_out, indent=1))

        # Stage 4: Fresh unseen Hour-1 confirmation (seeds 201..204) for Z5_on_v2 + top 3!
        print("\n=== STAGE 4 (luon_v2): Confirming Z5 and top 3 on FRESH Hour 1 seeds 201..204 ===", flush=True)
        top_conf = sorted([c for c in conf_out if c["locks"] == 0 and c["removed"] == 0 and c["id"] != "Z4_on_v2"], key=lambda c: c["summary"]["obj"])[:3]
        pick_fresh = [next(c for c in conf_out if c["id"] == "Z5_on_v2")] + [c for c in top_conf if c["id"] != "Z5_on_v2"]
        fresh_out = []
        for h in pick_fresh:
            res = eval_cand(pool, h["ts"], CM2.HOUR1, (201, 202, 203, 204))
            s2 = res["summary"]
            for (ts_arg, c_name, s_val), r_out in zip(res["jobs"], res["results"]):
                if r_out["raw"] is not None:
                    CM2.save_json_gz(args.out / "confirm_h1_fresh" / f"{h['id']}_{c_name}_{s_val}.tho.json.gz", r_out["raw"])
            r1 = [CM2.load_json_gz(args.out / "confirm_h1" / f"{h['id']}_{c}_{s}.tho.json.gz") for s in (101, 102, 103, 104) for c in CM2.HOUR1]
            _, _, s8 = CM2.evaluate(r1 + res["raw_list"], hour=1)
            print(f"[FRESH 201-204] {h['id']:14s}: pass={s2['n_pass']:2d}/31 j31={s2['j31']:.4f} max_r={s2['max_r']:.3f} obj={s2['obj']:.4f} locks={res['locks']} rem={res['removed']} failed={s2['failed']}", flush=True)
            print(f"[ALL8  101-204] {h['id']:14s}: pass={s8['n_pass']:2d}/31 j31={s8['j31']:.4f} max_r={s8['max_r']:.3f} obj={s8['obj']:.4f} worst={s8['worst'][:4]}", flush=True)
            fresh_out.append(dict(id=h["id"], ts=h["ts"], locks_fresh=res["locks"], removed_fresh=res["removed"], fresh=s2, all8=s8))
        (args.out / "confirm_h1_fresh.json").write_text(json.dumps(fresh_out, indent=1))


if __name__ == "__main__":
    main()
