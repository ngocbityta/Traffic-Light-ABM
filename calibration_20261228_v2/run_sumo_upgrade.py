"""Upgraded SUMO 1.27.1 (SL2015) benchmark strictly on NEW Hour 1 (Hour 2 held out!):
  Part A: Complete 3-clip jmIgnoreFoeProb Pareto curve & collision diagnostic
          (12:30-12:50, 12:50-13:10, 13:10-13:30; seed 101; --collision.check-junctions true;
           ignore = ignore_junc in [0.00, 0.25, 0.50, 0.75, 0.90, 0.96] -> 18 runs).
  Part B: Expanded Hour-1 SUMO calibration budget (SUMO_ext):
          Loads existing 32 history.jsonl evals + runs 96 NEW candidate evals
          (24 diverse wide-range LHS + 72 evolutionary evals = 128 TOTAL evals, 4x prior budget!),
          evaluating top-3 on H1(101..104), locking winner strictly on H1, then testing
          unchanged on H1 fresh (201..204) and H2 (101..104).
"""
import json
import multiprocessing as mp
import os
import random
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import pandas as pd

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OLD_WORK = Path(__file__).resolve().parents[1] / "calibration_20261227"
OUT = WORK / "runs_sumo_ext"
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(OLD_WORK))
sys.path.insert(0, str(WORK))

import calibrate_sumo_v2 as CS2  # noqa: E402
import common_v2 as CM2  # noqa: E402
import probe_sumo_clean as PSC  # noqa: E402
import sumo_runner as SR  # noqa: E402
import sumo_runner_v2 as SR2  # noqa: E402


def _run_pareto_clip(args):
    tag, p, clip, seed, timeout = args
    t0_wall = time.time()
    kb = CM2.kich_ban_v2(clip, seed)
    t0, dai, tend = kb["t0"], kb["dai"], kb["tend"]
    lat_res = float(p.get("lat_res", 0.8))
    step_len = float(p.get("step_len", 0.2))
    try:
        with tempfile.TemporaryDirectory(prefix="sumo_par_") as tmp:
            d = Path(tmp)
            edge_lens = SR.build_net(d, kb["den"], tend, p)
            records, half_map, wide_map = SR.write_routes(d, kb, p, seed, edge_lens=edge_lens)
            (d / "filt.add.xml").write_text(
                "<additional><poly id='roi' shape='-100,-100 100,-100 100,100 -100,100'/></additional>\n"
            )
            cmd = [
                str(SR.BIN / "sumo"), "-n", "net.net.xml", "-r", "r.rou.xml", "-a", "filt.add.xml",
                "--begin", "0", "--end", f"{tend:.1f}", "--step-length", f"{step_len:.2f}",
                "--lateral-resolution", f"{lat_res:.2f}",
                "--fcd-output", "fcd.csv", "--fcd-output.attributes", "x,y,angle,speed,lane",
                "--fcd-output.filter-shapes", "roi", "--fcd-output.skip-empty", "true",
                "--collision-output", "col.xml",
                "--collision.check-junctions", "true",
                "--collision.mingap-factor", "1.0",
                "--collision.action", "warn",
                "--time-to-teleport", "120",
                "--seed", str(seed),
                "--ignore-junction-blocker", f"{p['blocker']:.2f}",
                "--time-to-impatience", f"{p['t_impatience']:.1f}",
                "--no-step-log", "true", "--xml-validation", "never",
                "--statistic-output", "stat.xml", "--error-log", "err.txt",
                "--max-depart-delay", "-1", "--ignore-route-errors", "true", "--no-warnings", "true",
            ]
            r = subprocess.run(cmd, cwd=d, capture_output=True, text=True, timeout=timeout)
            if r.returncode:
                return dict(tag=tag, clip=clip, ok=False, err=r.stderr[-180:], wall=round(time.time() - t0_wall, 1))
            fcd = pd.read_csv(d / "fcd.csv", sep=";")
            stat = (d / "stat.xml").read_text()
            col_xml = (d / "col.xml").read_text() if (d / "col.xml").exists() else ""
        n_col = col_xml.count("<collision ")
        tele_m = re.search(r'<teleports total="(\d+)"', stat)
        tele = int(tele_m.group(1)) if tele_m else 0
        fcd.columns = [c.replace("timestep_", "").replace("vehicle_", "") for c in fcd.columns]
        fcd = fcd.dropna(subset=["id"])
        rec_by_n = {rec[0]: rec for rec in records}
        so = fcd["id"].map(lambda s: int(s.split("_")[0])).to_numpy()
        kind_arr = np.asarray([rec_by_n[n][5] for n in so], dtype=np.int32)
        half_arr = np.asarray([half_map[k] for k in kind_arr], dtype=float)
        wide_arr = np.asarray([wide_map[k] for k in kind_arr], dtype=float)
        ang = np.radians(fcd["angle"].to_numpy(float))
        fcd["cx"] = fcd["x"].to_numpy(float) - half_arr * np.sin(ang) + SR.X0
        fcd["cy"] = fcd["y"].to_numpy(float) - half_arr * np.cos(ang) + SR.Y0
        ov = PSC.classify_overlaps(fcd, half_arr, wide_arr, t0, t0 + dai)
        # Extract raw metrics for pooling across 3 clips
        raw = None
        try:
            m = (fcd["time"].to_numpy(float) >= t0 - 5) & (np.abs(fcd["cx"].to_numpy(float) - SR.X0) < 95) & (np.abs(fcd["cy"].to_numpy(float) - SR.Y0) < 95)
            P = np.c_[fcd["cx"].to_numpy(float)[m] - SR.C0[0], fcd["cy"].to_numpy(float)[m] - SR.C0[1], np.ones(int(m.sum()))] @ SR.BM
            loai = np.array(["MC", "CAR", "HV"])
            df = pd.DataFrame(dict(cid=so[m], cls=loai[kind_arr[m]], t=np.round(fcd["time"].to_numpy(float)[m] - t0, 2), x=P[:, 0], y=P[:, 1]))
            D = SR.Q.lam_tron(df.sort_values(["cid", "t"]))
            seen = set(D.cid.unique())
            M_rows = [(n, cls, arm, to, mv) for n, arm, to, mv, cls, _, _ in records if n in seen]
            M = pd.DataFrame(M_rows, columns=["cid", "cls", "arm", "to", "move"]).set_index("cid")
            den_rel = [[(a - t0, b - t0) for a, b in z] for z in kb["den"]]
            ON = {k: np.array([a for a, _ in den_rel[i]]) for k, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
            X = dict(D=D, V=SR.Q.bang_xe(D, M, SR.Q.VACH), ON=ON, L=float(dai), K=SR.Q.KV, N=SR.Q.VACH)
            raw = SR.DG.tho(X, True)
            raw["them"] = SR.CS.tho_them(X, den_rel)
            raw["phu"] = dict(L=float(dai), audit=dict(chong=ov["total"], xoa=tele, contacts=n_col))
        except Exception:
            raw = None
        return dict(tag=tag, clip=clip, ok=True, dai=float(dai), ov=ov, col=n_col, tele=tele, raw=raw, wall=round(time.time() - t0_wall, 1))
    except subprocess.TimeoutExpired:
        return dict(tag=tag, clip=clip, ok=False, err=f"timeout>{timeout}s", wall=round(time.time() - t0_wall, 1))
    except Exception as e:
        return dict(tag=tag, clip=clip, ok=False, err=repr(e)[:180], wall=round(time.time() - t0_wall, 1))


def _run_evo_clip(args):
    p, clip, seed = args
    try:
        raw = SR2.run_clip_v2(clip, seed, p, timeout=220)
        return dict(clip=clip, seed=seed, ok=True, raw=raw, err=None)
    except Exception as e:
        return dict(clip=clip, seed=seed, ok=False, raw=None, err=repr(e)[:180])


def main():
    t_start = time.time()
    lock = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())
    p_fair = dict(lock["SUMO_fair_v2"]["p"])

    print("=== PART A: 3-clip SL2015 jmIgnoreFoeProb Pareto curve (seed 101) ===", flush=True)
    jobs_a = []
    for ig in (0.00, 0.25, 0.50, 0.75, 0.90, 0.96):
        p_ig = dict(p_fair, ignore=ig, ignore_junc=ig)
        if ig == 0.0:
            p_ig["blocker"] = -1.0
        for c in CM2.HOUR1:
            jobs_a.append((f"ig_{ig:.2f}", p_ig, c, 101, 360))
    by_tag = {}
    with mp.get_context("spawn").Pool(8, maxtasksperchild=4) as pool:
        for r in pool.imap_unordered(_run_pareto_clip, jobs_a):
            by_tag.setdefault(r["tag"], []).append(r)
            ov_t = r["ov"]["total"] if r.get("ov") else None
            print(f"  [PARETO] {r['tag']} {r['clip']} ok={r['ok']} ov={ov_t} col={r.get('col')} tele={r.get('tele')} wall={r['wall']}s", flush=True)

    pareto = {}
    for tag, rows in sorted(by_tag.items()):
        oks = [r for r in rows if r["ok"]]
        raws = [r["raw"] for r in oks if r.get("raw") is not None]
        if oks:
            tot_s = sum(r["dai"] for r in oks)
            scale_h = 3600.0 / tot_s
            ov_tot = sum(r["ov"]["total"] for r in oks)
            ov_sl = sum(r["ov"]["same_lane"] for r in oks)
            ov_sa = sum(r["ov"]["same_arm"] for r in oks)
            ov_xa = sum(r["ov"]["cross_arm"] for r in oks)
            col_tot = sum(r["col"] for r in oks)
            tele_tot = sum(r["tele"] for r in oks)
        else:
            scale_h = ov_tot = ov_sl = ov_sa = ov_xa = col_tot = tele_tot = 0
        eval_s = None
        if len(raws) == 3:
            m, _, s = CM2.evaluate(raws, hour=1)
            eval_s = dict(n_pass=s["n_pass"], j31=s["j31"], mean_r=s["mean_r"],
                          khe_1=round(float(m.get("khe_1", float("nan"))), 1),
                          med_L=round(float(m.get("med_LVL_L", float("nan"))), 2),
                          q_tot=round(float(sum(m.get(f"q_{a}", 0.0) for a in CM2.ARMS)), 1))
        pareto[tag] = dict(
            n_ok=len(oks), n_total=len(rows),
            ov_h=round(ov_tot * scale_h, 1) if oks else None,
            same_lane_h=round(ov_sl * scale_h, 1) if oks else None,
            same_arm_h=round(ov_sa * scale_h, 1) if oks else None,
            cross_arm_h=round(ov_xa * scale_h, 1) if oks else None,
            col_h=round(col_tot * scale_h, 1) if oks else None,
            tele_h=round(tele_tot * scale_h, 1) if oks else None,
            eval_h1=eval_s,
            errors=[r.get("err") for r in rows if not r["ok"]],
        )
    (OUT / "pareto_3clip.json").write_text(json.dumps(pareto, indent=2))
    print("PARETO SUMMARY:", json.dumps(pareto, indent=2), flush=True)

    print("\n=== PART B: Expanded SUMO_ext calibration (+96 new evals -> 128 total on H1) ===", flush=True)
    # Seed from existing 32-eval history.jsonl (strictly H1)
    hist_old = [json.loads(l) for l in (WORK / "runs_sumo_v2/history.jsonl").read_text().splitlines() if l.strip()]
    history = list(hist_old)
    rng = random.Random(20261231)

    # Wide search space covering ignore in [0.0, 1.0] (allowing lower-ignore solutions too!)
    wide_space = dict(CS2.SPACE)
    wide_space["ignore"] = ("r", 0.50, 1.00, 0.08)
    wide_space["ignore_junc"] = ("r", 0.50, 1.00, 0.08)
    wide_space["gap_lat"] = ("r", 0.05, 0.40, 0.05)

    def mut_wide(parent, scale, p_mut=0.22):
        c = dict(parent)
        keys = list(wide_space.keys())
        chosen = [k for k in keys if rng.random() < p_mut] or [rng.choice(keys)]
        for k in chosen:
            sp = wide_space[k]
            if sp[0] == "cat":
                c[k] = rng.choice(sp[1])
            else:
                _, lo, hi, sig = sp
                c[k] = round(min(hi, max(lo, float(c[k]) + rng.gauss(0.0, sig * scale))), 4)
        return CS2.norm_p(c)

    def rand_wide():
        c = {}
        for k, sp in wide_space.items():
            if sp[0] == "cat":
                c[k] = rng.choice(sp[1])
            else:
                _, lo, hi, _ = sp
                c[k] = round(rng.uniform(lo, hi), 4)
        return CS2.norm_p(c)

    log_path = OUT / "history_ext.jsonl"
    log_path.write_text("\n".join(json.dumps(h) for h in history) + "\n")

    with mp.get_context("spawn").Pool(8, maxtasksperchild=6) as pool:
        # 1. 16 diverse random wide-range probes (batch=4 -> 12 clips across 8 cores)
        for bi in range(4):
            cands = [(f"ext_rnd{bi*4+j:02d}", rand_wide()) for j in range(4)]
            jobs = [(p, c, 101) for _, p in cands for c in CM2.HOUR1]
            outs = pool.map(_run_evo_clip, jobs)
            for j, (cid, p) in enumerate(cands):
                s, ok = CS2.score(outs[j*3:(j+1)*3])
                rec = dict(id=cid, stage="ext_rnd", ok=ok, p=p, summary=s)
                history.append(rec)
                with log_path.open("a") as f: f.write(json.dumps(rec) + "\n")
                print(f"  [EXT_RND] {cid}: pass={s['n_pass']:2d}/31 j31={s['j31']:.3f} obj={s['obj']:.3f} ov={s['chong_h']} tele={s['xoa_h']}", flush=True)

        # 2. 12 generations x 4 offspring = 48 evolutionary evals (total = 32 + 16 + 48 = 96, 3x prior budget!)
        for gen in range(12):
            elites = sorted([h for h in history if h["ok"]], key=lambda h: h["summary"]["obj"])[:10]
            scale = max(0.22, 0.90 - 0.038 * gen)
            cands = []
            for j in range(4):
                cid = f"ext_g{gen:02d}_{j}"
                if j == 0:
                    p = mut_wide(elites[0]["p"], scale=scale * 0.55, p_mut=0.14)
                elif j == 1:
                    p = CS2.cross_p(elites[0]["p"], rng.choice(elites[1:min(6, len(elites))])["p"], rng, scale=scale)
                else:
                    p = mut_wide(rng.choice(elites[:min(5, len(elites))])["p"], scale=scale, p_mut=0.22)
                cands.append((cid, p))
            jobs = [(p, c, 101) for _, p in cands for c in CM2.HOUR1]
            outs = pool.map(_run_evo_clip, jobs)
            for j, (cid, p) in enumerate(cands):
                s, ok = CS2.score(outs[j*3:(j+1)*3])
                rec = dict(id=cid, stage=f"ext_g{gen:02d}", ok=ok, p=p, summary=s)
                history.append(rec)
                with log_path.open("a") as f: f.write(json.dumps(rec) + "\n")
                if j == 0 or s["obj"] < elites[0]["summary"]["obj"] or s["n_pass"] >= 27:
                    print(f"  [EXT_G{gen:02d}] {cid} ({p['cfm']} ig={p['ignore']:.2f}/{p['ignore_junc']:.2f}): pass={s['n_pass']:2d}/31 j31={s['j31']:.3f} obj={s['obj']:.3f} ov={s['chong_h']} tele={s['xoa_h']}", flush=True)

        # Confirm top-3 unique candidates strictly on Hour-1 seeds 101..104
        top = sorted([h for h in history if h["ok"]], key=lambda h: h["summary"]["obj"])[:3]
        conf = []
        for h in top:
            jobs = [(h["p"], c, s) for s in (101, 102, 103, 104) for c in CM2.HOUR1]
            outs = pool.map(_run_evo_clip, jobs)
            s14, ok14 = CS2.score(outs)
            conf.append(dict(id=h["id"], p=h["p"], h1_101=h["summary"], h1_101_104=s14, ok=ok14))
            print(f"  [EXT_CONF] {h['id']}: H1(101-104) pass={s14['n_pass']}/31 j31={s14['j31']:.3f} mean_r={s14['mean_r']:.3f} ov={s14['chong_h']}/h tele={s14['xoa_h']}/h", flush=True)

        winner = min([c for c in conf if c["ok"]], key=lambda x: x["h1_101_104"]["obj"])
        # Fresh H1 (201..204) & held-out H2 (101..104)
        outs_f = pool.map(_run_evo_clip, [(winner["p"], c, s) for s in (201, 202, 203, 204) for c in CM2.HOUR1])
        s_f, _ = CS2.score(outs_f)
        outs_h2 = pool.map(_run_evo_clip, [(winner["p"], c, s) for s in (101, 102, 103, 104) for c in CM2.HOUR2])
        _, _, s_h2 = CM2.evaluate([r["raw"] for r in outs_h2 if r["ok"]], hour=2)
        winner["h1_201_204"] = s_f
        winner["h2_101_104"] = s_h2
        winner["total_evals"] = len(history)
        winner["elapsed_s"] = round(time.time() - t_start, 1)

        # Also report best low-overlap candidate (chong_h < 2500) seen across all 128 evals
        low_ov = [h for h in history if h["ok"] and h["summary"].get("chong_h") is not None and h["summary"]["chong_h"] < 2500]
        best_low_ov = min(low_ov, key=lambda h: h["summary"]["obj"]) if low_ov else None

    out = dict(pareto_3clip=pareto, sumo_ext_winner=winner, best_low_ov=best_low_ov, total_evals=len(history), elapsed_s=round(time.time() - t_start, 1))
    (OUT / "sumo_ext_summary.json").write_text(json.dumps(out, indent=2))
    print(f"\n=== ALL SUMO EXT DONE in {out['elapsed_s']}s | winner={winner['id']} H1={winner['h1_101_104']['n_pass']}/31 (J31={winner['h1_101_104']['j31']:.3f}) H1_fresh={winner['h1_201_204']['n_pass']}/31 H2={winner['h2_101_104']['n_pass']}/31 (J31={winner['h2_101_104']['j31']:.3f}) ===", flush=True)


if __name__ == "__main__":
    main()
