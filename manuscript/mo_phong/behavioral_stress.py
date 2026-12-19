"""Joint parameter stress test using the primary high-demand recorder and seeds."""
import csv
from concurrent.futures import ProcessPoolExecutor

from run_experiments import HERE, VARIANTS, _init_worker, _run_ablation_pair, ensure_conflict_points
from python_simulation.junction_negotiation import NegotiationParams


def run_pair(seed):
    # Raising the conditional 50% gap by one second requires intercept - slope.
    params = NegotiationParams()
    coefficients = {}
    for key in ("logit_moto", "logit_car"):
        vector = getattr(params, key)
        coefficients[key] = (*vector[:-1], vector[-1] - vector[0])
    variants = {
        name: dict(VARIANTS[name], negotiation_params=coefficients,
                   vehicle_params={"motorbike": {"decel": 2.0}})
        for name in ("no_claim", "full")
    }
    return _run_ablation_pair((3000, seed), variants)


if __name__ == "__main__":
    with ProcessPoolExecutor(max_workers=4, initializer=_init_worker,
                             initargs=(ensure_conflict_points(),)) as pool:
        rows = [row for pair in pool.map(run_pair, range(201, 205)) for row in pair]
    with (HERE / "behavioral_stress.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
