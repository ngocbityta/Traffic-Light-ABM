"""Change only the phase split and reuse the first six cycles of the horizon experiment."""
import csv
from concurrent.futures import ProcessPoolExecutor

from horizon_check import HERE, PLAN, run_pair


def alternate_pair(seed):
    return run_pair(seed, dict(PLAN, green_lvl=53, green_hdt=37), observed_cycles=6)


if __name__ == "__main__":
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = [row for pair in pool.map(alternate_pair, range(401, 405)) for row in pair]
    with (HERE / "signal_split.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
