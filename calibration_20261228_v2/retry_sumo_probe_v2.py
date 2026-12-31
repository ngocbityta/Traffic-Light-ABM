import json
import multiprocessing as mp
import os
import sys
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
sys.path.insert(0, str(WORK))
import probe_sumo_clean_v2 as P2  # noqa: E402


def main():
    lock = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())
    pf = dict(lock["SUMO_fair_v2"]["p"])
    chk = ["--collision.check-junctions", "true", "--collision.mingap-factor", "1.0"]
    p_c0 = dict(pf, ignore=0.0, ignore_junc=0.0, blocker=-1.0, keep_clear=0, pushy=0.0, gap_lat=0.30, lat_res=0.8, step_len=0.2)
    p_c4 = dict(pf, ignore=0.0, ignore_junc=0.0, blocker=-1.0, keep_clear=0, pushy=0.0, assertive=1.0, gap_lat=0.35, lat_res=0.4, step_len=0.2, overtake_right_attr=True)
    p_c1 = dict(p_c4, gap_lat=0.40)
    jobs = [
        ("V2_C0_respect_chkjunc", p_c0, chk + ["--collision.action", "warn", "--time-to-teleport", "120"], 600),
        ("V2_C4_col_teleport", p_c4, chk + ["--collision.action", "teleport", "--time-to-teleport", "-1", "--lanechange.overtake-right", "true"], 600),
        ("V2_C1_dt02_tele_col", p_c1, chk + ["--collision.action", "teleport", "--time-to-teleport", "-1", "--lanechange.overtake-right", "true"], 600),
    ]
    with mp.get_context("spawn").Pool(3) as pool:
        rs = pool.map(P2.run_probe_v2, jobs)
    (WORK / "sumo_clean_probe_v2" / "retry_dt02.json").write_text(json.dumps(rs, indent=2))
    for r in rs:
        print(r, flush=True)


if __name__ == "__main__":
    main()
