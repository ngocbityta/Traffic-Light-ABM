"""Replay named archived blocks on the paper simulator; ignore wall-clock timings."""
import csv
from concurrent.futures import ProcessPoolExecutor

import behavioral_stress
import horizon_check
import left_turn_factorial
import run_experiments as exp


def check(job):
    name, seed = job
    flow = 1800 if seed == 101 else 3000
    if name == "primary":
        exp._init_worker(exp.ensure_conflict_points())
        rows = exp._run_ablation_pair((flow, seed), {k: exp.VARIANTS[k] for k in ("full", "no_claim")})
        file, keys = "exp2_ablation_paired.csv", ("seed", "variant")
    elif name == "factorial":
        rows = left_turn_factorial.run_block((flow, seed))
        file, keys = "left_turn_factorial.csv", ("seed", "group_claim", "keep_clear")
    elif name == "stress":
        exp._init_worker(exp.ensure_conflict_points())
        rows = behavioral_stress.run_pair(seed)
        file, keys = "behavioral_stress.csv", ("seed", "variant")
    elif name == "sensitivity":
        exp._init_worker(exp.ensure_conflict_points())
        rows = [exp._run_sens_job(("uturn_share", seed, 0.0, 0.0, 0.015, True))]
        file = "exp3_sensitivity.csv"
        keys = ("case", "seed", "imbalance", "p_uturn", "heavy_ratio", "rule")
    else:
        rows = horizon_check.run_pair(seed)
        file, keys = "horizon_check.csv", ("seed", "variant", "cycle")
    def key(row):
        return tuple(str(row[k]) for k in keys)
    with (exp.HERE / file).open() as stream:
        archived = {key(r): r for r in csv.DictReader(stream)}
    for row in rows:
        old = archived[key(row)]
        for col, val in row.items():
            if col == "wall_s":
                continue
            matches = old[col] == str(val) if isinstance(val, str) else float(old[col]) == val
            if not matches:
                raise ValueError(f"{file} {key(row)} {col}: archived {old[col]}, replay {val}")
    return f"{file}: seed {seed}, {len(rows)} matching rows"


if __name__ == "__main__":
    jobs = [("primary", 101), ("primary", 201), ("factorial", 201),
            ("stress", 201), ("horizon", 401), ("sensitivity", 301)]
    with ProcessPoolExecutor(max_workers=5) as pool:
        for result in pool.map(check, jobs):
            print(result, flush=True)
