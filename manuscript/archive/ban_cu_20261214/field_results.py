"""Summarize held-out video blocks. See FIELD_RESULTS.txt for input definitions."""
import argparse
import csv
from collections import defaultdict
import math
from pathlib import Path
import random
from tempfile import NamedTemporaryFile

HERE = Path(__file__).resolve().parent
# Key, printed name, unit, scale per unit of exposure, binary-event numerator.
METRICS = {
    "left_stopped": ("Left-turn stopped time", "veh-min/cycle", 1, False),
    "through_stopped": ("Through stopped time", "veh-min/cycle", 1, False),
    "short_pet": ("PET below 1 s", "per 100 pairs", 100, True),
    "evasion": ("Evasive manoeuvres", r"\% of vehicles", 100, True),
    "traversal": ("Mean traversal time", "s/vehicle", 1, False),
    "riders_per_gap": ("Left turners per eligible gap", "vehicles/gap", 1, False),
    "yielding": ("Opposing drivers yielding", r"\% of opportunities", 100, True),
    "yield_brier": ("Yielding prediction (Brier score)", "per opportunity", 1, False),
    "trajectory_mae": ("Matched-track position error", "m/track", 1, False),
}
COLUMNS = "session,block,metric,observed_total,observed_n,model_total,model_n,baseline_total,baseline_n".split(",")


def ratio_data(row, prefix, bounded):
    a, b = row[prefix + "_total"].strip(), row[prefix + "_n"].strip()
    if not (a or b):
        return None
    if not (a and b):
        raise ValueError(f"both {prefix}_total and {prefix}_n are required")
    total, n = float(a), float(b)
    if not all(math.isfinite(x) for x in (total, n)) or min(total, n) < 0:
        raise ValueError("totals and exposures must be finite and nonnegative")
    if n == 0 and total != 0 or bounded and total > n:
        raise ValueError(f"invalid {prefix} numerator for its exposure")
    if prefix == "observed" and (not n.is_integer() or bounded and not total.is_integer()):
        raise ValueError("observed counts must be integers")
    return total, n


SCORED = {"trajectory_mae", "yield_brier"}


def summarize(path):
    groups = defaultdict(dict)
    seen = set()
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != COLUMNS:
            raise ValueError("header differs from field_blocks.csv")
        for line, row in enumerate(reader, 2):
            try:
                if None in row or None in row.values():
                    raise ValueError("wrong number of columns")
                if not any(row[k].strip() for k in COLUMNS if k != "metric"):
                    continue
                session, block, metric = [row[k].strip() for k in COLUMNS[:3]]
                if not session or not block or metric not in METRICS:
                    raise ValueError("session, block and a listed metric are required")
                key = session, block, metric
                if key in seen:
                    raise ValueError("duplicate session/block/metric")
                seen.add(key)
                obs, model, base = [ratio_data(row, p, METRICS[metric][3])
                                    for p in ("observed", "model", "baseline")]
                if model is None or (obs is None) != (metric in SCORED):
                    raise ValueError("require model and observations; direct prediction-error metrics use model fields alone")
                if metric == "yield_brier" and any(pair and pair[0] > pair[1] for pair in (model, base)):
                    raise ValueError("Brier scores range from zero to one")
                if metric in SCORED and base and base[1] != model[1]:
                    raise ValueError("compare the same evaluation units in both models")
                if metric in ("left_stopped", "through_stopped") and any(
                        pair and pair[1] != obs[1] for pair in (model, base)):
                    raise ValueError("use identical observed cycles for all models")
                groups[metric][session, block] = obs, model, base
            except ValueError as exc:
                raise ValueError(f"line {line}: {exc}") from exc
    return groups


def estimate(totals, idx, scale):
    a, n = totals[2*idx:2*idx+2]
    return scale * a / n if n > 0 else None


def render(groups):
    lines = []
    for metric, (name, unit, scale, _) in METRICS.items():
        blocks = groups.get(metric)
        if not blocks:
            continue
        baseline = [b[2] is not None for b in blocks.values()]
        if any(baseline) and not all(baseline):
            raise ValueError(f"{metric}: baseline must cover the same blocks")
        sessions = defaultdict(lambda: [0.] * 6)
        for (session, _), values in blocks.items():
            for k, pair in enumerate(values):
                if pair:
                    sessions[session][2*k] += pair[0]
                    sessions[session][2*k+1] += pair[1]
        clusters = [sessions[k] for k in sorted(sessions)]
        totals = list(map(sum, zip(*clusters)))
        obs, model, base = [estimate(totals, i, scale) for i in range(3)]
        matched = metric in SCORED
        if model is None or (not matched and obs is None) or (all(baseline) and base is None):
            raise ValueError(f"{metric}: pooled exposure is zero")
        delta = model if matched else model - obs
        effect = f"{delta:.2f}" if matched else f"{delta:+.2f}"
        model_gap = f"{model-base:+.3f}" if matched and base is not None else "---"
        if len(clusters) >= 2:
            rng = random.Random(20261211)
            boot = []
            score_diffs = []
            for _ in range(5000):
                draws = rng.choices(clusters, k=len(clusters))
                sample = list(map(sum, zip(*draws)))
                a, b = estimate(sample, 0, scale), estimate(sample, 1, scale)
                if b is not None and (matched or a is not None):
                    boot.append(b if matched else b-a)
                    baseline_value = estimate(sample, 2, scale)
                    if matched and baseline_value is not None:
                        score_diffs.append(b - baseline_value)
            if len(boot) == 5000:
                boot.sort()
                effect += f" [{boot[124]:.2f}, {boot[4874]:.2f}]"
            if len(score_diffs) == 5000:
                score_diffs.sort()
                model_gap += f" [{score_diffs[124]:.3f}, {score_diffs[4874]:.3f}]"
        def fmt(x):
            return "---" if x is None else f"{x:.2f}"
        lines.append(" & ".join([name,unit,f"{len(clusters)}/{len(blocks)}",fmt(obs),
                                 fmt(model),fmt(base),effect,model_gap]) + r"\\")
    if not lines:
        return ""
    return "\n".join([
        r"\begin{table}[tbp]\centering\small",
        r"\caption{Held-out Hanoi observations and simulator estimates. Error is the group model minus observation, or the direct score for matched positions and yielding probabilities. For direct scores, the final column compares group and individual models on the same targets. Percentage differences are percentage points. Brackets give 95\% paired session-bootstrap intervals where estimable.}",
        r"\label{tab:hanoi_field}\resizebox{\textwidth}{!}{\begin{tabular}{llrrrrll}\toprule",
        r"Observable & Unit & Sessions/blocks & Observed & Group model & Individual baseline & Error & Score difference\\\midrule",
        *lines,r"\bottomrule\end{tabular}}\end{table}", ""])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=HERE / "field_blocks.csv")
    parser.add_argument("--output", type=Path, default=HERE / "local_validation.tex")
    args = parser.parse_args()
    content = render(summarize(args.input))
    if content:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=args.output.parent, delete=False) as tmp:
            tmp.write(content)
        Path(tmp.name).replace(args.output)
    elif args.output.exists():
        raise SystemExit("No held-out rows: an older results file exists. Check it before compiling.")
    else:
        print("No held-out observations entered; the manuscript will print the analysis protocol.")
