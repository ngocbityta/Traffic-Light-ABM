"""Paired high-demand check over twelve observed cycles on four new seeds."""
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

from run_experiments import DEFAULT_UTURN_RATIO, DT, HERE, PLAN, VARIANTS
from run_experiments import LeVanLuongSimulator, generate_demand


def run_pair(seed, plan=PLAN, observed_cycles=12):
    warmup_ticks = 900
    cycle_ticks = round(90 / DT)
    schedule_cycles = 12
    rows = []
    with TemporaryDirectory() as tmp:
        schedule = Path(tmp) / "arrivals.csv"
        digest = generate_demand(
            schedule, seed, warmup_ticks + schedule_cycles * cycle_ticks,
            flow_per_approach=3000, motorbike_ratio=0.85, heavy_ratio=0.015,
            p_left=0.2, p_right=0.2, p_uturn=DEFAULT_UTURN_RATIO,
        )
        for variant in ("no_claim", "full"):
            sim = LeVanLuongSimulator(seed=seed, demand_file=str(schedule),
                                      **plan, **VARIANTS[variant])
            start = sim.step(warmup_ticks)
            for cycle in range(1, observed_cycles + 1):
                moves = sim.body_guard_moves
                unresolved = sim.body_guard_unresolved
                left = through = 0
                for _ in range(cycle_ticks):
                    sim.step()
                    for vehicle in sim.vehicles:
                        if vehicle.road == vehicle.conn_road and vehicle.speed < 1 / 3.6:
                            left += vehicle.maneuver == "left"
                            through += vehicle.maneuver == "through"
                end = sim.snapshot()
                arrivals = end["created"] - start["created"]
                exits = end["passed"] - start["passed"]
                removals = end["jam_removed"] - start["jam_removed"]
                if start["active"] + arrivals != end["active"] + exits + removals:
                    raise ValueError(f"Vehicle balance failed for {seed}/{variant}/{cycle}")
                rows.append(dict(seed=seed, variant=variant, cycle=cycle,
                                 demand_sha256=digest, active_start=start["active"],
                                 arrivals=arrivals, exits=exits, removals=removals,
                                 active_end=end["active"], left_box_s=round(left * DT, 1),
                                 through_box_s=round(through * DT, 1),
                                 body_guard_moves=sim.body_guard_moves - moves,
                                 body_guard_unresolved=sim.body_guard_unresolved - unresolved))
                start = end
    return rows


if __name__ == "__main__":
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = [row for pair in pool.map(run_pair, range(401, 405)) for row in pair]
    with (HERE / "horizon_check.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
