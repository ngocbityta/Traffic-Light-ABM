"""Paired movement-rule experiment for the manuscript (run from any directory)."""
import argparse
import csv
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "python-simulation" / "simulation"))
from python_simulation.demand import generate_demand
from python_simulation.python_sim import DT, LeVanLuongSimulator

WARMUP = 900
OBSERVE = 2700
LOADS = [(1800, range(101, 109)), (3000, range(201, 209))]
AXIS = {"NE": "LVL", "SW": "LVL", "SE": "HDT", "NW": "HDT"}


def run_pair(job):
    flow, seed = job
    rows = []
    with tempfile.TemporaryDirectory() as staging:
        schedule = Path(staging) / "demand.csv"
        digest = generate_demand(schedule, seed, WARMUP + OBSERVE,
                                 flow_per_approach=flow, motorbike_ratio=0.85,
                                 heavy_ratio=0.015, p_left=0.2, p_right=0.2,
                                 p_uturn=0.2 / 3)
        for claiming in (False, True):
            sim = LeVanLuongSimulator(seed=seed, demand_file=str(schedule),
                                      green_lvl=43, green_hdt=47, yellow=4, all_red=0,
                                      uturn_creep=True, uturn_creep_claim=claiming)
            start = sim.step(WARMUP)
            u_green = u_inside = left_inside = 0
            for _ in range(OBSERVE):
                sim.step()
                for v in sim.vehicles:
                    if v.speed >= 1 / 3.6:
                        continue
                    if v.maneuver == "uturn":
                        if v.road == v.conn_road:
                            u_inside += 1
                        elif (v.road == v.in_road and sim.phase == AXIS[v.arm]
                              and 0 <= v.approach_end - v.position <= 15):
                            u_green += 1
                    elif v.maneuver == "left" and v.road == v.conn_road:
                        left_inside += 1
            end = sim.snapshot()
            change = {key: end[key] - start[key] for key in
                      ("created", "passed", "jam_removed", "queue_time_integral")}
            if start["active"] + change["created"] != (
                    change["passed"] + change["jam_removed"] + end["active"]):
                raise ValueError(f"Vehicle balance failed for {job}, claim={claiming}")
            rows.append(dict(flow=flow, seed=seed, rule="zone" if claiming else "reference",
                             demand_sha256=digest, active_start=start["active"],
                             arrivals=change["created"], exits=change["passed"],
                             removals=change["jam_removed"], active_end=end["active"],
                             u_green_s=round(DT * u_green, 1), u_box_s=round(DT * u_inside, 1),
                             left_box_s=round(DT * left_inside, 1),
                             all_stopped_s=round(change["queue_time_integral"], 1)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--output", type=Path, default=HERE / "paired_runs.csv")
    args = parser.parse_args()
    jobs = [(flow, seed) for flow, seeds in LOADS for seed in seeds]
    if args.workers == 1:
        results = [run_pair(job) for job in jobs]
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            results = list(pool.map(run_pair, jobs))
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0][0]))
        writer.writeheader()
        for pair in results:
            writer.writerows(pair)


if __name__ == "__main__":
    main()
