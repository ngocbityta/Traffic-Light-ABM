"""Diagnostic probe: Push SUMO 1.27.1 (SL2015) as hard as possible toward:
- ZERO overlapping / pushing through (no-ignore, no-pushy, strict keep-clear, gap_lat >= 0.30, --collision.check-junctions true)
- ZERO collisions
- ACTIVE weaving/filtering (lat_res 0.35-0.4, high lcSpeedGain/lcSublane, overtake-right, high maxSpeedLat)

Tests on 12h50_13h10 (Hour 1, seed 101) AND breaks down exact overlap types:
- same_link (same internal lane)
- same_arm (same origin arm, e.g. parallel filtering)
- cross_arm (crossing/conflicting arms inside :C)
"""
import json
import multiprocessing as mp
import os
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import pandas as pd

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path("/Users/mac/Documents/GAMA/calibration_20261227")
sys.path.insert(0, str(WORK))
import common as CM  # noqa: E402
import sumo_runner as SR  # noqa: E402


def classify_overlaps(fcd, half_arr, wide_arr, t0, t1):
    inside = (fcd["lane"].astype(str).str.startswith(":C") & (fcd["time"] >= t0) & (fcd["time"] < t1)).to_numpy()
    b = fcd[inside]
    h = half_arr[inside]
    w = wide_arr[inside]
    ang = np.radians(b["angle"].to_numpy())
    data = np.column_stack([b["time"].to_numpy(), b["cx"].to_numpy(), b["cy"].to_numpy(), np.sin(ang), np.cos(ang), h, w])
    names = b["id"].to_numpy()
    lanes = b["lane"].astype(str).to_numpy()
    order = np.argsort(data[:, 0], kind="stable")
    data, names, lanes = data[order], names[order], lanes[order]
    cuts = np.flatnonzero(np.diff(data[:, 0])) + 1
    same_lane, same_arm, cross_arm = set(), set(), set()
    for rows, ids, lns in zip(np.split(data, cuts), np.split(names, cuts), np.split(lanes, cuts)):
        if len(rows) < 2:
            continue
        i, j = np.triu_indices(len(rows), 1)
        dx, dy = rows[j, 1] - rows[i, 1], rows[j, 2] - rows[i, 2]
        near = dx * dx + dy * dy < (rows[i, 5] + rows[j, 5] + 2.0) ** 2
        i, j, dx, dy = i[near], j[near], dx[near], dy[near]
        if not len(i):
            continue
        si, ci, li, wi = rows[i, 3], rows[i, 4], rows[i, 5], rows[i, 6]
        sj, cj, lj, wj = rows[j, 3], rows[j, 4], rows[j, 5], rows[j, 6]
        c, k = np.abs(si * sj + ci * cj), np.abs(si * cj - ci * sj)
        room = np.min([
            li + lj * c + wj * k - np.abs(dx * si + dy * ci),
            wi + lj * k + wj * c - np.abs(dx * ci - dy * si),
            lj + li * c + wi * k - np.abs(dx * sj + dy * cj),
            wj + li * k + wi * c - np.abs(dx * cj - dy * sj),
        ], axis=0)
        hit = room > 0.0
        for a, bb in zip(i[hit], j[hit]):
            pair = tuple(sorted((ids[a], ids[bb])))
            if lns[a] == lns[bb]:
                same_lane.add(pair)
            elif ids[a].split("_")[1] == ids[bb].split("_")[1]:
                same_arm.add(pair)
            else:
                cross_arm.add(pair)
    all_ov = same_lane | same_arm | cross_arm
    return dict(total=len(all_ov), same_lane=len(same_lane), same_arm=len(same_arm), cross_arm=len(cross_arm))


def run_probe(args):
    name, p, extra_flags, timeout = args
    clip, seed = "12h50_13h10", 101
    t0_wall = time.time()
    kb = CM.MP.kich_ban(clip, seed)
    t0, dai, tend = kb["t0"], kb["dai"], kb["tend"]
    lat_res = float(p.get("lat_res", 0.4))
    step_len = float(p.get("step_len", 0.1))
    try:
        with tempfile.TemporaryDirectory(prefix="sumo_clean_") as tmp:
            d = Path(tmp)
            edge_lens = SR.build_net(d, kb["den"], tend, p)
            records, half_map, wide_map = SR.write_routes(d, kb, p, seed, edge_lens=edge_lens)
            # Patch vType attributes for extra SL2015 weaving flags if requested
            if p.get("overtake_right_attr"):
                rxml = (d / "r.rou.xml").read_text()
                rxml = rxml.replace(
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
                "--collision-output", "col.xml",
                "--lanechange-output", "lc.xml",
                "--seed", str(seed),
                "--ignore-junction-blocker", f"{p['blocker']:.2f}",
                "--time-to-impatience", f"{p['t_impatience']:.1f}",
                "--no-step-log", "true", "--xml-validation", "never",
                "--statistic-output", "stat.xml", "--error-log", "err.txt",
                "--max-depart-delay", "-1", "--ignore-route-errors", "true",
                "--no-warnings", "true",
            ] + extra_flags
            r = subprocess.run(cmd, cwd=d, capture_output=True, text=True, timeout=timeout)
            if r.returncode:
                return dict(name=name, ok=False, err=r.stderr[-250:], wall=round(time.time() - t0_wall, 1))
            fcd = pd.read_csv(d / "fcd.csv", sep=";")
            stat = (d / "stat.xml").read_text()
            col_xml = (d / "col.xml").read_text() if (d / "col.xml").exists() else ""
            lc_xml = (d / "lc.xml").read_text() if (d / "lc.xml").exists() else ""

        # Parse collisions
        n_col_total = col_xml.count("<collision ")
        n_col_junc = len(re.findall(r'lane=":C', col_xml))
        n_lc = lc_xml.count("<change ")
        n_lc_sub = len(re.findall(r'reason="sublane', lc_xml))
        n_lc_spd = len(re.findall(r'reason="speedGain', lc_xml))
        tele_m = re.search(r'<teleports total="(\d+)"', stat)
        tele = int(tele_m.group(1)) if tele_m else 0
        ins_m = re.search(r'loaded="(\d+)" inserted="(\d+)" running="(\d+)" waiting="(\d+)"', stat)
        veh_stat = ins_m.group(0) if ins_m else ""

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
        ov = classify_overlaps(fcd, half_arr, wide_arr, t0, t0 + dai)

        # Quick flow/travel time measure using sumo_runner transform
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
        raw["phu"] = dict(L=float(dai), audit=dict(teleports=tele, overlaps=[ov["total"], 0], collisions=n_col_total))
        mm, cc, ss = CM.evaluate([raw], hour=1)
        return dict(
            name=name, ok=True, wall=round(time.time() - t0_wall, 1),
            pass31=ss["n_pass"], j31=ss["j31"],
            ov=ov, col_total=n_col_total, col_junc=n_col_junc, tele=tele,
            lc_total=n_lc, lc_sub=n_lc_sub, lc_spd=n_lc_spd,
            q_NE=round(mm["q_NE"]), q_SW=round(mm["q_SW"]), q_NW=round(mm["q_NW"]), q_SE=round(mm["q_SE"]),
            tb_L=round(mm["tb_LVL_L"], 1), tb_T=round(mm["tb_LVL_T"], 1),
            khe1=round(mm["khe_1"], 1), khe50=round(mm["khe50"], 2),
            veh_stat=veh_stat,
            failed=ss["failed"],
        )
    except Exception as e:
        return dict(name=name, ok=False, err=repr(e)[:220], wall=round(time.time() - t0_wall, 1))


def main():
    sf = json.loads((WORK / "locked_SUMO_fair_h1.json").read_text())["p"]
    sr = json.loads((WORK / "locked_SUMO_respect_h1.json").read_text())["p"]

    def clean(overrides):
        p = dict(sf)
        p.update(overrides)
        return p

    base_flags = ["--time-to-teleport", "120", "--collision.action", "warn", "--collision.check-junctions", "true"]
    configs = [
        ("C0_respect_chkjunc", dict(sr), base_flags, 240),
        ("C1_strict_safe_weave", clean(dict(
            ignore=0.0, ignore_junc=0.0, ignore_speed=0.0, blocker=-1.0, keep_clear=0,
            impatience=0.0, t_impatience=-1.0, drive_yellow=0.0,
            gap_minor=1.0, crossing_gap=6.0, gap_lat=0.35, gap_mc=0.50, gap_car=1.20,
            pushy=0.0, assertive=1.0, lc_imp=0.0, lc_speed=5.0, lc_sublane=4.0,
            v_lat_mc=2.0, v_lat_car=0.8, lat_align_mc="compact",
            lat_res=0.35, step_len=0.1, overtake_right_attr=True,
        )), base_flags + ["--lanechange.overtake-right", "true"], 300),
        ("C2_gentle_weave", clean(dict(
            ignore=0.0, ignore_junc=0.0, ignore_speed=0.0, blocker=5.0, keep_clear=-1,
            impatience=0.3, t_impatience=30.0, drive_yellow=0.0,
            gap_minor=0.4, crossing_gap=3.0, gap_lat=0.30, gap_mc=0.45, gap_car=1.0,
            pushy=0.0, assertive=1.0, lc_imp=0.0, lc_speed=6.0, lc_sublane=4.0,
            v_lat_mc=2.2, v_lat_car=0.8, lat_align_mc="arbitrary",
            lat_res=0.4, step_len=0.2, overtake_right_attr=True,
        )), base_flags + ["--lanechange.overtake-right", "true"], 240),
        ("C3_textbook_safe", clean(dict(
            ignore=0.0, ignore_junc=0.0, ignore_speed=0.0, blocker=-1.0, keep_clear=0,
            impatience=0.0, t_impatience=-1.0, drive_yellow=0.0,
            gap_minor=1.5, crossing_gap=8.0, gap_lat=0.40, gap_mc=0.60, gap_car=1.50,
            T_mc=0.8, T_car=1.2, pushy=0.0, assertive=1.0, lc_imp=0.0,
            lc_speed=5.0, lc_sublane=4.0, v_lat_mc=2.0, v_lat_car=0.8,
            lat_align_mc="compact", lat_res=0.35, step_len=0.1, overtake_right_attr=True,
        )), base_flags + ["--lanechange.overtake-right", "true"], 300),
        ("C4_C2_col_teleport", clean(dict(
            ignore=0.0, ignore_junc=0.0, ignore_speed=0.0, blocker=5.0, keep_clear=-1,
            impatience=0.3, t_impatience=30.0, drive_yellow=0.0,
            gap_minor=0.4, crossing_gap=3.0, gap_lat=0.30, gap_mc=0.45, gap_car=1.0,
            pushy=0.0, assertive=1.0, lc_imp=0.0, lc_speed=6.0, lc_sublane=4.0,
            v_lat_mc=2.2, v_lat_car=0.8, lat_align_mc="arbitrary",
            lat_res=0.4, step_len=0.2, overtake_right_attr=True,
        )), ["--time-to-teleport", "120", "--collision.action", "teleport", "--collision.check-junctions", "true", "--lanechange.overtake-right", "true"], 240),
        ("C5_fair_heavy_weave", clean(dict(
            pushy=0.0, assertive=1.0, gap_lat=0.35, lc_imp=0.0, lc_speed=8.0, lc_sublane=5.0,
            v_lat_mc=2.5, v_lat_car=0.9, lat_align_mc="arbitrary",
            lat_res=0.35, step_len=0.1, overtake_right_attr=True,
        )), base_flags + ["--lanechange.overtake-right", "true"], 300),
        ("C6_center_safe", clean(dict(
            ignore=0.0, ignore_junc=0.0, ignore_speed=0.0, blocker=-1.0, keep_clear=0,
            impatience=0.0, t_impatience=-1.0, drive_yellow=0.0,
            gap_minor=1.0, crossing_gap=6.0, gap_lat=0.35, gap_mc=0.50, gap_car=1.20,
            pushy=0.0, assertive=1.0, lc_imp=0.0, lc_speed=5.0, lc_sublane=4.0,
            v_lat_mc=2.0, v_lat_car=0.8, lat_align_mc="center",
            lat_res=0.35, step_len=0.1, overtake_right_attr=True,
        )), base_flags + ["--lanechange.overtake-right", "true"], 300),
        ("C7_C1_no_teleport", clean(dict(
            ignore=0.0, ignore_junc=0.0, ignore_speed=0.0, blocker=-1.0, keep_clear=0,
            impatience=0.0, t_impatience=-1.0, drive_yellow=0.0,
            gap_minor=1.0, crossing_gap=6.0, gap_lat=0.35, gap_mc=0.50, gap_car=1.20,
            pushy=0.0, assertive=1.0, lc_imp=0.0, lc_speed=5.0, lc_sublane=4.0,
            v_lat_mc=2.0, v_lat_car=0.8, lat_align_mc="compact",
            lat_res=0.35, step_len=0.1, overtake_right_attr=True,
        )), ["--time-to-teleport", "-1", "--collision.action", "warn", "--collision.check-junctions", "true", "--lanechange.overtake-right", "true"], 300),
    ]

    with mp.get_context("spawn").Pool(8) as pool:
        res = pool.map(run_probe, configs)

    out_dir = WORK / "sumo_clean_probe"
    out_dir.mkdir(exist_ok=True)
    (out_dir / "results.json").write_text(json.dumps(res, indent=1))
    print("\n=== SUMO CLEAN / NO-COLLISION / WEAVING PROBE (12h50_13h10, seed 101) ===")
    for r in res:
        if not r["ok"]:
            print(f"{r['name']:22s}: FAILED ({r['wall']}s) {r['err']}")
            continue
        ov = r["ov"]
        print(
            f"{r['name']:22s}: pass={r['pass31']:2d}/31 J31={r['j31']:.2f} | "
            f"ov={ov['total']:4d} (sameL={ov['same_lane']}, sameA={ov['same_arm']}, crossA={ov['cross_arm']}) | "
            f"col={r['col_total']:4d} (junc={r['col_junc']:4d}) tele={r['tele']:3d} | "
            f"lc={r['lc_total']:5d} (sub={r['lc_sub']}, spd={r['lc_spd']}) | "
            f"tbL={r['tb_L']:5.1f}s tbT={r['tb_T']:4.1f}s khe1={r['khe1']:4.1f}% khe50={r['khe50']:.2f}s | "
            f"q=[{r['q_NE']},{r['q_SW']},{r['q_NW']},{r['q_SE']}] ({r['wall']}s) {r['veh_stat']}"
        )


if __name__ == "__main__":
    main()
