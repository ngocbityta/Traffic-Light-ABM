"""Generate compressed SUMO_fair_v2 (sv2g10_0, seed 101) UI playback tracks on the
NEW Output LeVanLuong dataset and store them in calibration_20261228_v2/ui_sumo_tracks/.
Exact arm-string mapping UI_MP.NH.index(arm_str) prevents SW/NW/SE swaps.
"""
import gzip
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
UI_ROOT = Path(__file__).resolve().parents[1] / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/mo_phong"
OUT_DIR = WORK / "ui_sumo_tracks"

sys.path.insert(0, str(OLD_WORK))
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import sumo_runner as SR  # noqa: E402
sys.path.insert(0, str(UI_ROOT))
import mo_phong as UI_MP  # noqa: E402


def build_sumo_track(args):
    doan, p, seed, sumo_id = args
    t_wall = time.time()
    kb = CM2.kich_ban_v2(doan, seed, 1.0)
    t0, dai, tend = kb["t0"], kb["dai"], kb["tend"]
    lat_res = float(p.get("lat_res", 0.8))
    step_len = float(p.get("step_len", 0.2))
    with tempfile.TemporaryDirectory(prefix="sumo_ui_v2_") as tmp:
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
            "--seed", str(seed), "--time-to-teleport", "120",
            "--collision.action", "warn",
            "--ignore-junction-blocker", f"{p['blocker']:.2f}",
            "--time-to-impatience", f"{p['t_impatience']:.1f}",
            "--no-step-log", "true", "--xml-validation", "never",
            "--statistic-output", "stat.xml", "--error-log", "err.txt",
            "--max-depart-delay", "-1", "--ignore-route-errors", "true",
            "--no-warnings", "true",
        ]
        r = subprocess.run(cmd, cwd=d, capture_output=True, text=True, timeout=300)
        if r.returncode:
            raise RuntimeError(r.stderr[-1200:])
        fcd = pd.read_csv(d / "fcd.csv", sep=";")
        stat = (d / "stat.xml").read_text()

    fcd.columns = [c.replace("timestep_", "").replace("vehicle_", "") for c in fcd.columns]
    fcd = fcd.dropna(subset=["id"])
    rec_by_n = {rec[0]: rec for rec in records}
    so = fcd["id"].map(lambda s: int(s.split("_")[0])).to_numpy()
    kind_arr = np.asarray([rec_by_n[n][5] for n in so], dtype=np.int32)
    mv_map = {"L": 0, "T": 1, "R": 2, "U": 3}
    half_arr = np.asarray([half_map[k] for k in kind_arr], dtype=float)
    wide_arr = np.asarray([wide_map[k] for k in kind_arr], dtype=float)
    ang = np.radians(fcd["angle"].to_numpy(float))
    x = fcd["x"].to_numpy(float) - half_arr * np.sin(ang) + SR.X0
    y = fcd["y"].to_numpy(float) - half_arr * np.cos(ang) + SR.Y0
    t = fcd["time"].to_numpy(float)
    fcd["cx"] = x
    fcd["cy"] = y
    lap = SR.overlaps(fcd, half_arr, wide_arr, t0, t0 + dai)
    tele_m = re.search(r'<teleports total="(\d+)"', stat)
    tele = int(tele_m.group(1)) if tele_m else 0
    coll_m = re.search(r'collisions="(\d+)"', stat)
    coll = int(coll_m.group(1)) if coll_m else 0

    m = (t >= t0 - 2.0) & (t <= t0 + dai + 2.0) & (np.abs(x - SR.X0) < 95) & (np.abs(y - SR.Y0) < 95)
    P = np.c_[x[m] - SR.C0[0], y[m] - SR.C0[1], np.ones(int(m.sum()))] @ SR.BM
    H = np.c_[np.sin(ang[m]), np.cos(ang[m])] @ SR.BM[:2]
    hdg = np.arctan2(H[:, 1], H[:, 0])

    orig_ids = so[m]
    uniq_ids, inv_ids = np.unique(orig_ids, return_inverse=True)
    da = np.asarray([UI_MP.NH.index(rec_by_n[int(nid)][1]) for nid in uniq_ids], dtype=np.int32)
    dc = np.asarray([rec_by_n[int(nid)][5] for nid in uniq_ids], dtype=np.int32)
    dm = np.asarray([mv_map[rec_by_n[int(nid)][3]] for nid in uniq_ids], dtype=np.int32)

    out = np.column_stack([t[m], inv_ids.astype(float), P[:, 0], P[:, 1], hdg])
    bx = dict(arm=da, cls=dc, mv=dm)
    track = UI_MP.doi_trang(out, bx, kb, buoc=0.5)
    meta = dict(id=sumo_id, overlaps=int(lap[0]), overlaps_30cm=int(lap[1]), teleports=tele, collisions=coll)
    return doan, track, meta, round(time.time() - t_wall, 1)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    lock_sf = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())["SUMO_fair_v2"]
    sumo_id, p = lock_sf["id"], lock_sf["p"]
    jobs = [(d, p, 101, sumo_id) for d in UI_MP.DOAN]
    with mp.get_context("spawn").Pool(7) as pool:
        results = pool.map(build_sumo_track, jobs)
    for doan, track, meta, wall in results:
        out_path = OUT_DIR / f"{doan}.json.gz"
        with gzip.open(out_path, "wt", compresslevel=5) as f:
            json.dump(dict(sumo=track, sumo_meta=meta), f, separators=(",", ":"))
        print(f"Saved {out_path.name}: n={track['n']} ov={meta['overlaps']} ov30={meta['overlaps_30cm']} tele={meta['teleports']} ({wall}s)", flush=True)


if __name__ == "__main__":
    main()
