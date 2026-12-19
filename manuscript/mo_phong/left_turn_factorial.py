"""Complete the two missing cells of the left-turn factorial design."""
import argparse
import csv
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from run_experiments import DEFAULT_UTURN_RATIO, DT, HERE, PLAN, VARIANTS
from run_experiments import LeVanLuongSimulator, generate_demand


def run_block(job):
    flow, seed = job
    warmup, observe = 900, 2700
    rows = []
    with tempfile.TemporaryDirectory() as stage:
        demand = Path(stage) / "demand.csv"
        digest = generate_demand(demand, seed, warmup + observe, flow_per_approach=flow,
                                 motorbike_ratio=0.85, heavy_ratio=0.015, p_left=0.2,
                                 p_right=0.2, p_uturn=DEFAULT_UTURN_RATIO)
        for group, clear in ((True, False), (False, True)):
            options = dict(VARIANTS["full"], group_claim=group, left_keep_clear=clear)
            sim = LeVanLuongSimulator(seed=seed, demand_file=str(demand), **PLAN, **options)
            start = sim.step(warmup)
            count = 0
            for _ in range(observe):
                sim.step()
                count += sum(v.maneuver == "left" and v.road == v.conn_road and v.speed < 1 / 3.6
                             for v in sim.vehicles)
            end = sim.snapshot()
            arrivals = end["created"] - start["created"]
            exits = end["passed"] - start["passed"]
            removals = end["jam_removed"] - start["jam_removed"]
            if start["active"] + arrivals != exits + removals + end["active"]:
                raise ValueError(f"Unbalanced stock in {job}, {group}, {clear}")
            rows.append(dict(flow=flow, seed=seed, group_claim=int(group), keep_clear=int(clear),
                             demand_sha256=digest, left_box_s=round(count * DT, 1),
                             active_start=start["active"], arrivals=arrivals, exits=exits,
                             removals=removals, active_end=end["active"]))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    jobs = [(q, seed) for q, low in ((1800, 101), (3000, 201)) for seed in range(low, low + 8)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        blocks = list(pool.map(run_block, jobs))
    with (HERE / "left_turn_factorial.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=blocks[0][0].keys())
        writer.writeheader()
        for block in blocks:
            writer.writerows(block)
    print("Completed 32 additional runs on the 16 original schedules.")


if __name__ == "__main__":
    main()
