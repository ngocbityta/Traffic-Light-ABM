"""Re-run the SL2015 structural impossibility diagnostic (clean/no-overlap/no-collision/weaving)
directly on the NEW Output LeVanLuong dataset (12h50_13h10, seed 101), using SUMO_fair_v2
(sv2g10_0) and SUMO_center_v2 (sv2g07_0) as references.
"""
import json
import multiprocessing as mp
import os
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
sys.path.insert(0, str(OLD_WORK))
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import probe_sumo_clean as PSC  # noqa: E402
import sumo_runner as SR  # noqa: E402


def run_probe_v2(args):
    name, p, extra_flags, timeout = args
    clip, seed = "12h50_13h10", 101
    t0_wall = time.time()
    kb = CM2.kich_ban_v2(clip, seed)
    t0, dai, tend = kb["t0"], kb["dai"], kb["tend"]
    lat_res = float(p.get("lat_res", 0.4))
    step_len = float(p.get("step_len", 0.1))
    try:
        with tempfile.TemporaryDirectory(prefix="sumo_clean_v2_") as tmp:
            d = Path(tmp)
            edge_lens = SR.build_net(d, kb["den"], tend, p)
            records, half_map, wide_map = SR.write_routes(d, kb, p, seed, edge_lens=edge_lens)
            if p.get("overtake_right_attr"):
                rxml = (d / "r.rou.xml").read_text().replace(
                    "laneChangeModel='SL2015'",
                    "lcLaneDiscipline='0' lcOvertakeRight='1.0' lcCooperative='1.0' lcSpeedGainLookahead='5.0' laneChangeModel='SL2015'",
                )
                (d / "r.rou.xml").write_text(rxml)
            (d / "filt.add.xml").write_text(
                "<additional><poly id='roi' shape='-100,-100 100,-100 100,100 -100,100'/></additional>\n"
            )
            cmd = [
                str(SR.BIN / "sumo"), "-n", "net.net.xml", "-r", "r.rou.xml", "-a", "filt.add.xml",
                "--begin", "0", "--end", f"{tend:.1f}", "--step-length", f"{step_len:.2f}",
                "--lateral-resolution", f"{lat_res:.2f}",
                "--fcd-output", "fcd.csv", "--fcd-output.attributes", "x,y,angle,speed,lane",
                "--fcd-output.filter-shapes", "roi", "--fcd-output.skip-empty", "true",
                "--collision-output", "col.xml", "--lanechange-output", "lc.xml",
                "--seed", str(seed),
                "--ignore-junction-blocker", f"{p['blocker']:.2f}",
                "--time-to-impatience", f"{p['t_impatience']:.1f}",
                "--no-step-log", "true", "--xml-validation", "never",
                "--statistic-output", "stat.xml", "--error-log", "err.txt",
                "--max-depart-delay", "-1", "--ignore-route-errors", "true", "--no-warnings", "true",
            ] + extra_flags
            r = subprocess.run(cmd, cwd=d, capture_output=True, text=True, timeout=timeout)
            if r.returncode:
                return dict(name=name, ok=False, err=r.stderr[-250:], wall=round(time.time() - t0_wall, 1))
            fcd = pd.read_csv(d / "fcd.csv", sep=";")
            stat = (d / "stat.xml").read_text()
            col_xml = (d / "col.xml").read_text() if (d / "col.xml").exists() else ""
            lc_xml = (d / "lc.xml").read_text() if (d / "lc.xml").exists() else ""
        n_col_total = col_xml.count("<collision ")
        n_col_junc = len(re.findall(r'lane=":C', col_xml))
        n_lc_sub = len(re.findall(r'reason="sublane', lc_xml))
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
        # Try evaluate (guard against deadlocked empty arrays)
        n_pass = None
        tb_L = None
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
            mm, _, ss = CM2.evaluate([raw], hour=1)
            n_pass = ss["n_pass"]
            tb_L = round(float(mm["tb_LVL_L"]), 1)
        except Exception:
            pass
        return dict(name=name, ok=True, n_pass=n_pass, tb_L=tb_L, ov=ov, col_total=n_col_total,
                    col_junc=n_col_junc, teleports=tele, lc_sublane=n_lc_sub, wall=round(time.time() - t0_wall, 1))
    except subprocess.TimeoutExpired:
        return dict(name=name, ok=False, err=f"timeout>{timeout}s", wall=round(time.time() - t0_wall, 1))
    except Exception as e:
        return dict(name=name, ok=False, err=repr(e)[:200], wall=round(time.time() - t0_wall, 1))


def main():
    lock = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())
    p_fair = dict(lock["SUMO_fair_v2"]["p"])
    p_center = dict(lock["SUMO_center_v2"]["p"])

    p_c0 = dict(p_fair, ignore=0.0, ignore_junc=0.0, blocker=-1.0, keep_clear=0, pushy=0.0, gap_lat=0.30, lat_res=0.8, step_len=0.2)
    p_c4 = dict(p_fair, ignore=0.0, ignore_junc=0.0, blocker=-1.0, keep_clear=0, pushy=0.0, assertive=1.0, gap_lat=0.35, lat_res=0.4, step_len=0.2, overtake_right_attr=True)
    p_c1_dt02 = dict(p_c4, gap_lat=0.40)
    p_c5 = dict(p_fair, pushy=0.0, gap_lat=0.35, lat_res=0.4, step_len=0.1, overtake_right_attr=True)
    p_c1_dt01 = dict(p_c4, step_len=0.1, gap_lat=0.35)
    p_fair_chk = dict(p_fair, lat_res=0.8, step_len=0.2)

    chk = ["--collision.check-junctions", "true", "--collision.mingap-factor", "1.0"]
    jobs = [
        ("V2_fair_chkjunc", p_fair_chk, chk + ["--collision.action", "warn", "--time-to-teleport", "120"], 240),
        ("V2_C0_respect_chkjunc", p_c0, chk + ["--collision.action", "warn", "--time-to-teleport", "120"], 240),
        ("V2_C4_col_teleport", p_c4, chk + ["--collision.action", "teleport", "--time-to-teleport", "-1", "--lanechange.overtake-right", "true"], 240),
        ("V2_C1_dt02_tele_col", p_c1_dt02, chk + ["--collision.action", "teleport", "--time-to-teleport", "-1", "--lanechange.overtake-right", "true"], 240),
        ("V2_C5_fair_heavy_weave", p_c5, chk + ["--collision.action", "warn", "--time-to-teleport", "120", "--lanechange.overtake-right", "true"], 300),
        ("V2_C1_dt01_safe_weave", p_c1_dt01, chk + ["--collision.action", "teleport", "--time-to-teleport", "-1", "--lanechange.overtake-right", "true"], 240),
    ]
    out_dir = WORK / "sumo_clean_probe_v2"
    out_dir.mkdir(parents=True, exist_ok=True)
    with mp.get_context("spawn").Pool(4) as pool:
        results = pool.map(run_probe_v2, jobs)
    (out_dir / "results.json").write_text(json.dumps(results, indent=2))
    for r in results:
        print(r, flush=True)


if __name__ == "__main__":
    main()
