"""Rebuild all manuscript vector figures, automated data checks, and LaTeX tables."""
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import mean, stdev

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
from scipy.stats import t

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
GEO = REPO / "python-simulation" / "simulation" / "python_simulation" / "includes"

# Okabe-Ito high-contrast editorial palette
BLUE = "#165980"      # Deep slate blue (Full / Primary)
ORANGE = "#b34700"    # Burnt vermilion (Reference / Ablated / Webster)
TEAL = "#007a5a"      # Emerald green (Through / Mixed / Heavy)
PURPLE = "#7a3b7a"    # Muted plum (Spreading / Factorial)
SLATE = "#4a5860"     # Neutral slate (Opposing / Context)
INK = "#1f2b33"       # Dark charcoal ink

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8.0,
    "axes.titlesize": 9.0,
    "axes.labelsize": 8.0,
    "xtick.labelsize": 7.5,
    "ytick.labelsize": 7.5,
    "legend.fontsize": 7.3,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.labelcolor": INK,
    "text.color": INK,
    "axes.edgecolor": "#445058",
    "axes.linewidth": 0.75,
})

FLOWS = (1800, 3000)
LABEL = {"no_claim": "Left-turn rules", "ref_uturn": "U-turn rule", "no_spread": "Spreading"}
DWELL = [
    ("no_claim", "left_box_s", "Left turn, inside (veh-min)", 60.0),
    ("no_claim", "through_box_s", "Through, inside (veh-min)", 60.0),
    ("no_claim", "all_stopped_s", "All movements (veh-min)", 60.0),
    ("ref_uturn", "u_green_s", "U-turn, approach (veh-min)", 60.0),
    ("ref_uturn", "u_box_s", "U-turn, inside (veh-min)", 60.0),
    ("ref_uturn", "left_box_s", "Left turn, inside (veh-min)", 60.0),
    ("ref_uturn", "exits", "Completed trips (veh)", 1.0),
    ("no_spread", "all_stopped_s", "All movements (veh-min)", 60.0),
    ("no_spread", "exits", "Completed trips (veh)", 1.0),
]
RATES = [
    ("pet_lt_1_0", "pet_events", 100.0, r"PET $< 1.0$ s / 100 eligible pairs"),
    ("pet_le_0", "pet_events", 100.0, r"PET $\le 0.0$ s / 100 eligible pairs"),
    ("mttc_lt_1_5", "rear_end_samples", 1000.0, r"MTTC $< 1.5$ s / 1,000 samples"),
]


def read_csv(name):
    with (HERE / name).open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def runs_by_seed():
    blocks = defaultdict(dict)
    for row in read_csv("exp2_ablation_paired.csv"):
        key = int(row["flow"]), int(row["seed"])
        name = row["variant"]
        if name in blocks[key]:
            raise ValueError(f"Duplicate result: {key}, {name}")
        blocks[key][name] = row
        if (int(row["active_start"]) + int(row["arrivals"]) !=
                int(row["exits"]) + int(row["removals"]) + int(row["active_end"])):
            raise ValueError(f"Vehicle balance failed: {key}, {name}")
        if int(row["removals"]) or sum(int(row["exits_" + m])
                for m in ("left", "right", "uturn", "through")) != int(row["exits"]):
            raise ValueError(f"Movement exit accounting failed: {key}, {name}")
        if int(row["sat_junc_overlaps"]) != 0:
            raise ValueError(f"Nonzero junction SAT overlap detected: {key}, {name}")

    expected = {(q, s) for q, start in zip(FLOWS, (101, 201)) for s in range(start, start + 8)}
    if set(blocks) != expected:
        raise ValueError("Incomplete seed design in exp2_ablation_paired.csv")
    for key, block in blocks.items():
        if set(block) != {"full", *LABEL} or len({r["demand_sha256"] for r in block.values()}) != 1:
            raise ValueError(f"Unmatched configurations or demand hash mismatch in {key}")

    independent = read_csv("paired_runs.csv")
    expected_subset = {(q, s, name) for q, s in expected for name in ("zone", "reference")}
    if len(independent) != 32 or {(int(r["flow"]), int(r["seed"]), r["rule"]) for r in independent} != expected_subset:
        raise ValueError("Incomplete independent U-turn check in paired_runs.csv")
    for row in independent:
        other = blocks[int(row["flow"]), int(row["seed"])][{"zone": "full", "reference": "ref_uturn"}[row["rule"]]]
        for k in row.keys() - {"rule"}:
            equal = (row[k] == other[k]) if k == "demand_sha256" else (float(row[k]) == float(other[k]))
            if not equal:
                raise ValueError(f"Independent run mismatch: {row['seed']}, {k}")
    return {q: [v for (f, _), v in sorted(blocks.items()) if f == q] for q in FLOWS}


def estimate(values):
    m = mean(values)
    sd = stdev(values)
    half = t.ppf(0.975, len(values) - 1) * sd / math.sqrt(len(values))
    return m, m - half, m + half


def paired(blocks, comparison, measure):
    reference = [measure(b[comparison]) for b in blocks]
    full = [measure(b["full"]) for b in blocks]
    return reference, full, [a - b for a, b in zip(full, reference)]


def effect_text(values, digits=2):
    m, lo, hi = estimate(values)
    return f"${m:+.{digits}f}\\;[{lo:+.{digits}f},\\,{hi:+.{digits}f}]$"


def write_table(name, layout, header, rows):
    txt = [r"\begin{tabular}{" + layout + "}", r"\toprule", header + r"\\", r"\midrule"]
    txt.extend(rows)
    txt.extend((r"\bottomrule", r"\end{tabular}"))
    (HERE / name).write_text("\n".join(txt) + "\n", encoding="utf-8")


def load_factorial(groups):
    cells = defaultdict(dict)
    for r in read_csv("left_turn_factorial.csv"):
        key = (int(r["flow"]), int(r["seed"]))
        cell = (int(r["group_claim"]), int(r["keep_clear"]))
        if cell in cells[key] or cell not in {(1, 0), (0, 1)}:
            raise ValueError(f"Invalid factorial cell: {key}, {cell}")
        if int(r["active_start"]) + int(r["arrivals"]) != int(r["active_end"]) + int(r["exits"]) + int(r["removals"]):
            raise ValueError(f"Unbalanced factorial cell: {key}, {cell}")
        if int(r["removals"]) != 0:
            raise ValueError(f"Unexpected removal in factorial cell: {key}, {cell}")
        cells[key][cell] = r
    expected = {(q, int(b["full"]["seed"])) for q, blocks in groups.items() for b in blocks}
    if set(cells) != expected:
        raise ValueError("Factorial schedules differ from the main experiment")

    out = {q: defaultdict(list) for q in groups}
    for q, blocks in groups.items():
        for block in blocks:
            key = q, int(block["full"]["seed"])
            extra = cells[key]
            if set(extra) != {(1, 0), (0, 1)} or any(
                    r["demand_sha256"] != block["full"]["demand_sha256"] for r in extra.values()):
                raise ValueError(f"Incomplete or unmatched factorial block: {key}")
            for metric, divisor in (("left_box", 60.0), ("exits", 1.0)):
                col = "left_box_s" if metric == "left_box" else "exits"
                y00 = float(block["no_claim"][col]) / divisor
                y10 = float(extra[1, 0][col]) / divisor
                y01 = float(extra[0, 1][col]) / divisor
                y11 = float(block["full"][col]) / divisor
                for cname, val in (
                    ("Group claim alone (1,0)-(0,0)", y10 - y00),
                    ("Keep-clear alone (0,1)-(0,0)", y01 - y00),
                    ("Add group claim to keep-clear (1,1)-(0,1)", y11 - y01),
                    ("Add keep-clear to group claim (1,1)-(1,0)", y11 - y10),
                    ("Combined effect (1,1)-(0,0)", y11 - y00),
                    ("Interaction (1,1)-(1,0)-(0,1)+(0,0)", (y11 - y01) - (y10 - y00)),
                ):
                    out[q][(metric, cname)].append(val)
    return out


def tables(groups, fact):
    # Table: Experiment 1 saturation discharge verification
    t1 = json.loads((HERE / "exp1_theory.json").read_text())
    t1_rows = []
    for arm, axis in (("NE", "LVL"), ("SW", "LVL"), ("SE", "HDT"), ("NW", "HDT")):
        co = t1["car_only"][arm]
        hm = t1["hanoi_mix"][arm]
        t1_rows.append(
            f"{arm} ({axis}) & {co['num_sublanes']} ({co['approach_width_m']:.2f}) & "
            f"{co['exit_width_m']:.2f} & {co['car_columns']} & "
            f"${co['saturation_flow']:.0f} \\pm {co['saturation_flow_sd']:.0f}$ & ${co['saturation_flow_per_m']:.1f}$ & "
            f"${hm['saturation_flow']:.0f} \\pm {hm['saturation_flow_sd']:.0f}$ & ${hm['saturation_flow_per_m']:.1f}$ & "
            f"${hm['first_10s']:.1f}$ \\\\"
        )
    write_table(
        "table_theory.tex",
        "@{}lrrrrrrrr@{}" if False else "@{}lcccrrrrr@{}",
        r"Arm (Axis) & $n_{\text{sub}}$ ($W$, m) & $W_{\text{exit}}$ (m) & Cols & Car-only $S$ (veh/h) & $S/W$ & Mixed $S$ (veh/h) & $S/W$ & First 10\,s",
        t1_rows,
    )

    # Table: Primary CRN paired behavioral ablation (efficiency)
    dwell = []
    for q, blocks in groups.items():
        for comp, key, lab, divisor in DWELL:
            ref, full, diff = paired(blocks, comp, lambda r: float(r[key]) / divisor)
            d = 1 if divisor == 1.0 else 2
            dwell.append(f"{q:,} & {LABEL[comp]} & {lab} & {mean(ref):.{d}f} & {mean(full):.{d}f} & "
                         + effect_text(diff, digits=d) + r"\\")
        if q != FLOWS[-1]:
            dwell.append(r"\midrule")
    header_eff = r"$q$ (veh/h/arm) & Rule varied & Outcome & Ref. & Full & Difference [95\% CI]"
    write_table("table_ablation.tex", "@{}rllrrl@{}", header_eff, dwell)

    # Table: Normalized SSMs across all three behavioral groups
    rates = []
    for q, blocks in groups.items():
        for num, den, units, label in RATES:
            for comp in LABEL:
                ref, full, diff = paired(blocks, comp, lambda r: units * int(r[num]) / int(r[den]))
                rates.append(f"{q:,} & {LABEL[comp]} & {label} & {mean(ref):.2f} & {mean(full):.2f} & "
                             + effect_text(diff) + r"\\")
        if q != FLOWS[-1]:
            rates.append(r"\midrule")
    header_ssm = r"$q$ (veh/h/arm) & Rule varied & Exposure-normalized SSM & Ref. & Full & Difference [95\% CI]"
    write_table("table_ssm.tex", "@{}rllrrl@{}", header_ssm, rates)

    # Denominator and PET threshold checks for the primary left-turn contrast.
    checks = []
    for q, blocks in groups.items():
        for threshold, numerator, exposure, denominator in (
                ("1.0", "pet_lt_1_0", "pairs", "pet_events"),
                ("1.5", "pet_lt_1_5", "pairs", "pet_events"),
                ("1.0", "pet_lt_1_0", "exits", "exits")):
            counts = []
            for variant in ("no_claim", "full"):
                events = sum(int(b[variant][numerator]) for b in blocks)
                total = sum(int(b[variant][denominator]) for b in blocks)
                counts.append(f"{events:,}/{total:,}")
            _, _, differences = paired(
                blocks, "no_claim", lambda r: 100 * int(r[numerator]) / int(r[denominator]))
            checks.append(" & ".join([f"{q:,}", threshold, exposure, *counts,
                                      effect_text(differences),
                                      f"{sum(d > 0 for d in differences)}/{len(blocks)}"]) + r"\\")
    write_table("table_pet_checks.tex", "@{}rllrrlr@{}",
                r"$q$ & PET $<$ (s) & Exposure & Both off & Both on & $\Delta$ per 100 [95\% CI] & Positive seeds",
                checks)

    # Table: 2x2 factorial decomposition of left-turn rules (box dwell + completed trips)
    contrast_names = [
        "Group claim alone (1,0)-(0,0)",
        "Keep-clear alone (0,1)-(0,0)",
        "Add group claim to keep-clear (1,1)-(0,1)",
        "Add keep-clear to group claim (1,1)-(1,0)",
        "Combined effect (1,1)-(0,0)",
        "Interaction (1,1)-(1,0)-(0,1)+(0,0)",
    ]
    pretty_names = {
        "Group claim alone (1,0)-(0,0)": r"Group claim alone $(1,0)-(0,0)$",
        "Keep-clear alone (0,1)-(0,0)": r"Keep-clear alone $(0,1)-(0,0)$",
        "Add group claim to keep-clear (1,1)-(0,1)": r"Add group claim to keep-clear $(1,1)-(0,1)$",
        "Add keep-clear to group claim (1,1)-(1,0)": r"Add keep-clear to group claim $(1,1)-(1,0)$",
        "Combined effect (1,1)-(0,0)": r"Combined policy $(1,1)-(0,0)$",
        "Interaction (1,1)-(1,0)-(0,1)+(0,0)": r"Interaction $(1,1)-(1,0)-(0,1)+(0,0)$",
    }
    f_rows = []
    for cname in contrast_names:
        f_rows.append(
            f"{pretty_names[cname]} & "
            f"{effect_text(fact[1800][('left_box', cname)], 2)} & "
            f"{effect_text(fact[3000][('left_box', cname)], 2)} & "
            f"{effect_text(fact[1800][('exits', cname)], 1)} & "
            f"{effect_text(fact[3000][('exits', cname)], 1)}\\\\"
        )
    write_table(
        "table_factorial.tex",
        "@{}lcccc@{}",
        r"Paired contrast (group claim, keep-clear) & \multicolumn{2}{c}{Left-turn inside (veh-min)} & \multicolumn{2}{c}{Completed trips (veh)} \\ \cmidrule(lr){2-3}\cmidrule(lr){4-5} & $1,800$ & $3,000$ & $1,800$ & $3,000$",
        f_rows,
    )


def stress_tables(groups):
    metrics = [
        ("Left-turn stopped time (veh-min)", lambda r: float(r["left_box_s"]) / 60),
        ("Through stopped time (veh-min)", lambda r: float(r["through_box_s"]) / 60),
        ("Short PET per 100 pairs", lambda r: 100 * int(r["pet_lt_1_0"]) / int(r["pet_events"])),
        ("Completed trips", lambda r: int(r["exits"])),
    ]
    baseline = {int(b["full"]["seed"]): b for b in groups[3000]}
    changed = defaultdict(dict)
    for r in read_csv("behavioral_stress.csv"):
        seed, name = int(r["seed"]), r["variant"]
        if name in changed[seed] or r["demand_sha256"] != baseline[seed][name]["demand_sha256"]:
            raise ValueError("Duplicate or unmatched parameter-stress run")
        changed[seed][name] = r
    if set(changed) != set(range(201, 205)) or any(set(b) != {"full", "no_claim"} for b in changed.values()):
        raise ValueError("Incomplete parameter-stress design")
    rows = []
    for label, measure in metrics:
        original = paired([baseline[k] for k in sorted(changed)], "no_claim", measure)[2]
        stress = paired([changed[k] for k in sorted(changed)], "no_claim", measure)[2]
        shift = [new - old for new, old in zip(stress, original)]
        rows.append(" & ".join([label, effect_text(original), effect_text(stress),
                                effect_text(shift)]) + r"\\")
    write_table("table_behavioral_stress.tex", "@{}llll@{}",
                r"Outcome & Default & Perturbed & Change in contrast", rows)

    windows = defaultdict(list)
    for r in read_csv("horizon_check.csv"):
        windows[int(r["seed"]), r["variant"]].append(r)
    expected = {(seed, name) for seed in range(401, 405) for name in ("full", "no_claim")}
    if set(windows) != expected:
        raise ValueError("Incomplete horizon design")
    for (seed, name), records in windows.items():
        if sorted(int(r["cycle"]) for r in records) != list(range(1, 13)):
            raise ValueError("Missing or duplicate observation cycle")
        digests = {r["demand_sha256"] for n in ("full", "no_claim") for r in windows[seed, n]}
        if len(digests) != 1:
            raise ValueError("Horizon schedules differ within seed")
    rows = []
    for label, key, divisor in (
        ("Left-turn stopped time (veh-min/cycle)", "left_box_s", 60),
        ("Through stopped time (veh-min/cycle)", "through_box_s", 60),
        ("Departures (veh/cycle)", "exits", 1),
        ("Body-guard corrections (vehicle-ticks/cycle)", "body_guard_moves", 1),
    ):
        cells = [label]
        for first, last in ((1, 6), (7, 12), (1, 12)):
            differences = []
            for seed in range(401, 405):
                values = [sum(float(r[key]) for r in windows[seed, name]
                              if first <= int(r["cycle"]) <= last)
                          for name in ("full", "no_claim")]
                differences.append((values[0] - values[1]) / (divisor * (last - first + 1)))
            cells.append(effect_text(differences))
        rows.append(" & ".join(cells) + r"\\")
    write_table("table_horizon.tex", "@{}llll@{}", "Outcome & Cycles 1--6 & Cycles 7--12 & Cycles 1--12", rows)


def signal_split_table():
    """Compare rule effects on identical schedules across two signal plans."""
    experiments = []
    expected = {(seed, variant, cycle) for seed in range(401, 405)
                for variant in ("no_claim", "full") for cycle in range(1, 7)}
    for source in ("horizon_check.csv", "signal_split.csv"):
        data = {}
        for r in read_csv(source):
            key = int(r["seed"]), r["variant"], int(r["cycle"])
            if source == "horizon_check.csv" and key[2] > 6:
                continue
            if key in data:
                raise ValueError(f"{source}: duplicate {key}")
            if int(r["active_start"]) + int(r["arrivals"]) != (
                    int(r["exits"]) + int(r["removals"]) + int(r["active_end"])):
                raise ValueError(f"{source}: vehicle imbalance at {key}")
            data[key] = r
        if set(data) != expected:
            raise ValueError(f"{source}: incomplete cycle records")
        experiments.append(data)
    for seed in range(401, 405):
        hashes = {r["demand_sha256"] for data in experiments
                  for key, r in data.items() if key[0] == seed}
        if len(hashes) != 1:
            raise ValueError(f"Signal split: unmatched demand for seed {seed}")
    rows = []
    for label, metric, scale in (("Left-turn stopped time (veh-min/cycle)", "left_box_s", 60),
                                 ("Through stopped time (veh-min/cycle)", "through_box_s", 60),
                                 ("Departures (veh/cycle)", "exits", 1)):
        contrasts = []
        for data in experiments:
            contrasts.append([sum(float(data[seed, "full", c][metric])
                                  - float(data[seed, "no_claim", c][metric])
                                  for c in range(1, 7)) / (6 * scale) for seed in range(401, 405)])
        shifts = [alt - ref for alt, ref in zip(contrasts[1], contrasts[0])]
        rows.append(" & ".join([label, effect_text(contrasts[0]), effect_text(contrasts[1]),
                                effect_text(shifts)]) + r"\\")
    write_table("table_signal_split.tex", "@{}llll@{}", "Outcome & 43/47 s & 53/37 s & Change in rule effect", rows)


def robustness_summary_table(groups):
    """Build a single high-signal high-demand robustness table across horizon, priors, and split."""
    # Panel A: Seeds 401-404 (per-cycle mean differences Full - No-Claim)
    windows = defaultdict(list)
    for r in read_csv("horizon_check.csv"):
        windows[int(r["seed"]), r["variant"]].append(r)
    split_data = {(int(r["seed"]), r["variant"], int(r["cycle"])): r
                  for r in read_csv("signal_split.csv")}

    def horizon_diffs(metric, scale, first, last):
        out = []
        for seed in range(401, 405):
            vals = [sum(float(r[metric]) for r in windows[seed, v]
                        if first <= int(r["cycle"]) <= last)
                    for v in ("full", "no_claim")]
            out.append((vals[0] - vals[1]) / (scale * (last - first + 1)))
        return out

    def split_diffs(metric, scale):
        return [sum(float(split_data[seed, "full", c][metric])
                    - float(split_data[seed, "no_claim", c][metric])
                    for c in range(1, 7)) / (6 * scale)
                for seed in range(401, 405)]

    rows = [r"\multicolumn{4}{@{}l}{\emph{Panel A: 12-cycle horizon and alternate 53/37\,s split (seeds 401--404, mean per cycle; units: veh-min/cycle, veh/cycle)}}\\",
            r"\midrule"]
    h_1_6 = (horizon_diffs("left_box_s", 60, 1, 6), horizon_diffs("through_box_s", 60, 1, 6), horizon_diffs("exits", 1, 1, 6))
    h_7_12 = (horizon_diffs("left_box_s", 60, 7, 12), horizon_diffs("through_box_s", 60, 7, 12), horizon_diffs("exits", 1, 7, 12))
    h_all = (horizon_diffs("left_box_s", 60, 1, 12), horizon_diffs("through_box_s", 60, 1, 12), horizon_diffs("exits", 1, 1, 12))
    sp_alt = (split_diffs("left_box_s", 60), split_diffs("through_box_s", 60), split_diffs("exits", 1))
    sp_shift = tuple([a - b for a, b in zip(sp_alt[i], h_1_6[i])] for i in range(3))

    for label, vals in (
        ("Baseline split 43/47\\,s (Cycles 1--6)", h_1_6),
        ("Extended window (Cycles 7--12)", h_7_12),
        ("Full 12-cycle average (Cycles 1--12)", h_all),
        ("Alternate split 53/37\\,s (Cycles 1--6)", sp_alt),
        ("Split shift (53/37 minus 43/47)", sp_shift),
    ):
        rows.append(f"{label} & {effect_text(vals[0])} & {effect_text(vals[1])} & {effect_text(vals[2])}\\\\")

    # Panel B: Seeds 201-204 (6-cycle total differences under braking/gap perturbation)
    baseline = {int(b["full"]["seed"]): b for b in groups[3000]}
    changed = defaultdict(dict)
    for r in read_csv("behavioral_stress.csv"):
        changed[int(r["seed"])][r["variant"]] = r
    b_metrics = (
        lambda r: float(r["left_box_s"]) / 60,
        lambda r: float(r["through_box_s"]) / 60,
        lambda r: 100 * int(r["pet_lt_1_0"]) / int(r["pet_events"]),
    )
    def_vals = [paired([baseline[k] for k in sorted(changed)], "no_claim", fn)[2] for fn in b_metrics]
    str_vals = [paired([changed[k] for k in sorted(changed)], "no_claim", fn)[2] for fn in b_metrics]
    shf_vals = [[n - o for n, o in zip(str_vals[i], def_vals[i])] for i in range(3)]

    rows.extend([
        r"\midrule",
        r"\multicolumn{4}{@{}l}{\emph{Panel B: Joint braking ($-1\text{ m/s}^2$) and critical-gap ($+1\text{ s}$) stress (seeds 201--204, 6-cycle totals; last col: Short PET/100 pairs)}}\\",
        r"\midrule",
        f"Default behavioral priors & {effect_text(def_vals[0])} & {effect_text(def_vals[1])} & {effect_text(def_vals[2])}\\\\",
        f"Perturbed cautious priors & {effect_text(str_vals[0])} & {effect_text(str_vals[1])} & {effect_text(str_vals[2])}\\\\",
        f"Perturbation shift (Perturbed minus Default) & {effect_text(shf_vals[0])} & {effect_text(shf_vals[1])} & {effect_text(shf_vals[2])}\\\\",
    ])
    write_table("table_robustness.tex", "@{}llll@{}",
                "Robustness scenario ($q=3,000$, \\texttt{Full} minus \\texttt{No-Claim}) & Left-turn stopped & Through stopped & Departures / Short PET",
                rows)


def external_table():
    directory = REPO / "validation" / "results"
    with (directory / "amit_field_key_metrics.csv").open(encoding="utf-8", newline="") as stream:
        field = next(r for r in csv.DictReader(stream) if r["site"] == "A01")
    with (directory / "layer3_comparison.csv").open(encoding="utf-8", newline="") as stream:
        distributions = {r["metric"]: r for r in csv.DictReader(stream)}
    sim = json.loads((directory / "sim_amit_like_summary.json").read_text())
    rows = []
    for metric, label in (
        ("moto_v_stop_free", "Unstopped motorcycle stop-line speed (m/s)"),
        ("moto_alon_min", r"Minimum longitudinal acceleration per motorcycle (m/s$^2$)"),
        ("gap_tc_all", r"Two-phase left-turn 50\% acceptance gap (s)"),
        ("dis_sat_flow_per_m", "Discharge rate per metre of approach width (veh/h/m)"),
    ):
        if metric == "gap_tc_all":
            a, b = float(field[metric]), sim["gaps"]["all"]["critical_gap"]
        else:
            row = distributions[metric]
            a, b = [float(row[k].split("/")[1]) for k in ("field_match", "sim_amit_like")]
        rows.append(label + f" & ${a:.2f}$ & ${b:.2f}$" + r"\\")
    write_table("table_external.tex", "@{}lrr@{}", "Observable (like-for-like definition) & A01 field & A01-like simulation", rows)


def _draw_geo(ax, xlim, ylim, scale_len, scale_pos, annotate_arms=False):
    roads = json.loads((GEO / "roads.geojson").read_text())["features"]
    areas = json.loads((GEO / "areas.geojson").read_text())["features"]
    stoplines = [a for a in areas if a["properties"]["kind"] == "stopline"]
    origin = np.mean([np.mean(a["geometry"]["coordinates"], axis=0) for a in stoplines], axis=0)
    for a in areas:
        kind = a["properties"]["kind"]
        if kind in ("asphalt", "median"):
            pts = np.array(a["geometry"]["coordinates"][0]) - origin
            ax.fill(*pts.T, color="#dfe5e7" if kind == "asphalt" else "#9ba6ac",
                    linewidth=0, zorder=0 if kind == "asphalt" else 1)
    for a in stoplines:
        pts = np.array(a["geometry"]["coordinates"]) - origin
        ax.plot(*pts.T, color=INK, linewidth=1.15, zorder=2)
    paths = {r["properties"]["id"]: r["geometry"]["coordinates"] for r in roads}
    if annotate_arms:
        for r in roads:
            rid = r["properties"]["id"]
            if rid.endswith("_in") or rid.endswith("_out"):
                pts = np.array(r["geometry"]["coordinates"]) - origin
                col = BLUE if rid.endswith("_in") else SLATE
                ax.plot(*pts.T, color=col, lw=0.9, ls="-" if rid.endswith("_in") else ":", alpha=0.65, zorder=1.5)
        arm_labels = {
            "NW": (-75, 58, "NW (11 sub, 11.55 m)"),
            "NE": (70, 58, "NE (12 sub, 12.60 m)"),
            "SW": (-70, -64, "SW (12 sub, 12.60 m)"),
            "SE": (72, -60, "SE (12 sub, 12.60 m)"),
        }
        for _, (x, y, txt) in arm_labels.items():
            ax.text(x, y, txt, fontsize=6.6, fontweight="bold", ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#c5ced4", alpha=0.92), zorder=5)
        ax.annotate("", xy=(xlim[0] + 16, ylim[1] - 10), xytext=(xlim[0] + 16, ylim[1] - 32),
                    arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1.1}, zorder=5)
        ax.text(xlim[0] + 16, ylim[1] - 7, "N", ha="center", va="bottom", fontsize=7.5, fontweight="bold")
    else:
        for key, color, style in (("NW_SE", SLATE, ":"), ("SE_SW", ORANGE, "--"), ("SE_SE_k4", BLUE, "-")):
            pts = np.array(paths[key]) - origin
            ax.plot(*pts.T, color=color, linestyle=style, linewidth=1.8, zorder=3)
            k = len(pts) // 2
            p, q = pts[max(0, k - 1)], pts[k]
            vec = q - p
            if np.linalg.norm(vec):
                ax.annotate("", xy=q + 1.8 * vec / np.linalg.norm(vec), xytext=p,
                            arrowprops={"arrowstyle": "-|>", "color": color, "lw": 1.1, "mutation_scale": 9}, zorder=4)
        for name, (x, y) in {"NW": (-44, 37), "NE": (45, 34), "SW": (-46, -32), "SE": (45, -34)}.items():
            ax.text(x, y, name, fontweight="bold", fontsize=7.8, ha="center", va="center", zorder=5)
    sx, sy = scale_pos
    ax.plot([sx, sx + scale_len], [sy, sy], color=INK, lw=1.6, zorder=5)
    ax.text(sx + scale_len / 2, sy + 2.5, f"{scale_len} m", ha="center", va="bottom", fontsize=7.0, zorder=5)
    ax.set(xlim=xlim, ylim=ylim, aspect="equal")
    ax.axis("off")


def fig1_site_geometry():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.50, 3.05))
    fig.subplots_adjust(left=0.01, right=0.99, top=0.90, bottom=0.14, wspace=0.05)
    _draw_geo(ax1, (-135, 135), (-115, 115), 40, (-122, -104), annotate_arms=True)
    ax1.set_title("(a) Full GeoJSON corridor network & approach widths", fontsize=8.6, pad=4)
    # Dashed rectangle indicating central zoom extent on panel (a)
    rect_x = [-58, 58, 58, -58, -58]
    rect_y = [-48, -48, 48, 48, -48]
    ax1.plot(rect_x, rect_y, color=ORANGE, ls="--", lw=0.95, zorder=4)

    _draw_geo(ax2, (-58, 58), (-48, 48), 20, (-51, -43), annotate_arms=False)
    ax2.set_title("(b) Central junction conflict box & sample connectors", fontsize=8.6, pad=4)
    handles = [
        Line2D([0], [0], color=BLUE, ls="-", lw=1.5, label="Inbound leg / U-turn"),
        Line2D([0], [0], color=ORANGE, ls="--", lw=1.5, label="Left turn / zoom extent"),
        Line2D([0], [0], color=SLATE, ls=":", lw=1.5, label="Exit leg / opposing through"),
        Patch(facecolor="#dfe5e7", edgecolor="none", label="Asphalt envelope"),
        Patch(facecolor="#9ba6ac", edgecolor="none", label="Raised median"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False,
               handlelength=1.5, columnspacing=1.0, fontsize=7.0)
    fig.savefig(HERE / "fig1_site_geometry.pdf")
    plt.close(fig)


def fig2_kinematics_mechanics():
    d = json.loads((HERE / "exp4_diagnostics.json").read_text())
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(6.60, 2.40))
    fig.subplots_adjust(left=0.075, right=0.99, top=0.86, bottom=0.21, wspace=0.40)

    # (a) Logit gap-acceptance functions (Vu & Shimizu 2010 in junction_negotiation.py)
    tg = np.linspace(0.5, 6.5, 240)
    def logit_p(b_tg, b_ewt, b_mc, b_v1, const, gap, ewt=0.0, mc=0.0, v1=0.0):
        z = np.clip(b_tg * gap + b_ewt * ewt + b_mc * mc + b_v1 * v1 + const, -60, 60)
        return 1.0 / (1.0 + np.exp(-z))
    ax1.plot(tg, logit_p(2.449, -0.045, 0.198, 0.0, -2.257, tg, ewt=0.0, mc=1),
             color=BLUE, lw=1.6, label="Moto, $EWT=0$ s")
    ax1.plot(tg, logit_p(2.449, -0.045, 0.198, 0.0, -2.257, tg, ewt=10.0, mc=1),
             color=TEAL, lw=1.4, ls="--", label="Moto, $EWT=10$ s")
    ax1.plot(tg, logit_p(2.887, 0.127, 0.0, 0.165, -4.225, tg, ewt=0.0, v1=4.0),
             color=ORANGE, lw=1.5, ls="-.", label="Car, $v_i=4$ m/s")
    ax1.axhline(0.5, color="0.65", lw=0.7, ls=":")
    ax1.set(title="(a) Logit gap acceptance", xlabel="Total gap $T_g$ (s)",
            ylabel="Acceptance probability", xlim=(0.5, 6.5), ylim=(-0.03, 1.05))
    ax1.legend(loc="lower right", frameon=False, fontsize=6.2, handlelength=1.4)
    ax1.grid(axis="y", color="0.9", lw=0.5)

    # (b) C^2 quintic smoothstep lateral trajectory w(u)/d and normalized curvature bound
    u = np.linspace(0, 1, 200)
    w = 10 * u**3 - 15 * u**4 + 6 * u**5
    wp = 30 * u**2 * (1 - u)**2
    wpp = 60 * u * (1 - u) * (1 - 2 * u)
    ax2.plot(u, w, color=BLUE, lw=1.7, label=r"$S(u)$")
    ax2.plot(u, wp / 1.875, color=TEAL, lw=1.4, ls="--", label=r"$S'(u)/(15/8)$")
    ax2.plot(u, wpp / 6.0, color=ORANGE, lw=1.3, ls="-.", label=r"$S''(u)/6$")
    ax2.axhline(0, color="0.6", lw=0.6)
    ax2.set(title=r"(b) $C^2$ quintic transition", xlabel="Normalized progress $u$",
            ylabel="Normalized magnitude", xlim=(0, 1), ylim=(-1.05, 1.15))
    ax2.legend(loc="lower left", frameon=False, fontsize=6.1, handlelength=1.3)
    ax2.grid(axis="y", color="0.9", lw=0.5)

    # (c) Two-axle rigid heavy-vehicle tractrix off-tracking from live run
    trace = d["heavy_trace"]["frames"]
    origin = np.array(trace[0]["front"])
    for frame in trace[::5]:
        body = np.array(frame["body"]) - origin
        ax3.fill(*body.T, color="#d7dfe0", edgecolor="#7a898c", lw=0.45, alpha=0.65)
    for key, style, col, lab in (("front", "-", BLUE, "Front axle"), ("rear", "--", ORANGE, "Rear axle")):
        pts = np.array([r[key] for r in trace]) - origin
        ax3.plot(*pts.T, ls=style, color=col, label=lab, lw=1.6)
    ax3.set(title="(c) Rigid 9.0 m off-tracking", xlabel="Easting offset (m)",
            ylabel="Northing offset (m)", aspect="equal", ylim=(-7.5, 6.2))
    ax3.legend(loc="lower center", frameon=False, fontsize=6.3, handlelength=1.4, ncol=1)
    fig.savefig(HERE / "fig2_kinematics_mechanics.pdf")
    plt.close(fig)


def fig3_theory_verification():
    data = json.loads((HERE / "exp1_theory.json").read_text())
    fig = plt.figure(figsize=(6.60, 2.55))
    gs = fig.add_gridspec(1, 3, left=0.08, right=0.99, top=0.84, bottom=0.25, wspace=0.42)
    ax1 = fig.add_subplot(gs[0, 0])
    # Place (b) and (c) closer to each other and well clear of (a)
    gs_bc = gs[0, 1:].subgridspec(1, 2, wspace=0.14)
    ax2 = fig.add_subplot(gs_bc[0, 0])
    ax3 = fig.add_subplot(gs_bc[0, 1], sharey=ax2)

    # (a) Saturated discharge rate per metre of approach width
    arms = ["NE", "SE", "SW", "NW"]
    x = np.arange(len(arms))
    bw = 0.34
    co_m = [data["car_only"][a]["saturation_flow_per_m"] for a in arms]
    co_sd = [data["car_only"][a]["saturation_flow_sd"] / data["car_only"][a]["approach_width_m"] for a in arms]
    hm_m = [data["hanoi_mix"][a]["saturation_flow_per_m"] for a in arms]
    hm_sd = [data["hanoi_mix"][a]["saturation_flow_sd"] / data["hanoi_mix"][a]["approach_width_m"] for a in arms]
    ax1.bar(x - bw/2, co_m, bw, yerr=co_sd, capsize=2.2, color=BLUE, label="Car-only")
    ax1.bar(x + bw/2, hm_m, bw, yerr=hm_sd, capsize=2.2, color=TEAL, label="Hanoi mix (85% 2W)")
    hcm_per_m = 1900.0 / 3.375
    ax1.axhline(hcm_per_m, color=ORANGE, ls="--", lw=1.1, label="HCM (563/m)")
    ax1.set(title="(a) Saturated discharge", xticks=x, xticklabels=arms,
            ylabel="Discharge (veh/h/m)", xlabel="Approach arm", ylim=(0, 1340))
    ax1.legend(loc="upper left", frameon=False, fontsize=6.0, ncol=1, handlelength=1.2)
    ax1.grid(axis="y", color="0.9", lw=0.5)

    # (b) & (c) Excess travel time vs Webster delay
    curve = data["delay_curve"]
    flows = [r["flow"] for r in curve]
    for ax, axis, title in ((ax2, "LVL", "(b) Le Van Luong delay"),
                            (ax3, "HDT", "(c) Cross street delay")):
        sim_ex = [r[axis]["excess_delay_sim"] for r in curve]
        sim_sd = [r[axis]["sd_tt_no_right"] for r in curve]
        web_ex = [r[axis]["webster_excess"] for r in curve]
        ax.errorbar(flows, sim_ex, yerr=sim_sd, fmt="o-", color=BLUE, lw=1.5, capsize=2.4,
                    markersize=3.6, label=r"Sim ($\pm 1$ SD)")
        ax.plot(flows, web_ex, "s--", color=ORANGE, lw=1.5, markersize=3.4, label="Webster model")
        ax.axhline(0, color="0.7", lw=0.6)
        ax.set(title=title, xticks=[300, 1200, 2400], xlabel="Demand (veh/h/arm)", ylim=(-3.6, 11.5))
        ax.grid(axis="y", color="0.9", lw=0.5)
    ax2.set_ylabel("Excess time vs. 300 veh/h (s)")
    ax3.tick_params(labelleft=False)
    handles, labels = ax2.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.68, 0.01), ncol=2, frameon=False, fontsize=7.4)
    fig.savefig(HERE / "fig3_theory_verification.pdf")
    plt.close(fig)


def points(ax, values, y, color, marker):
    m, lo, hi = estimate(values)
    ax.scatter(values, y + np.linspace(-0.14, 0.14, len(values)), s=13, facecolors="white",
               edgecolors=color, linewidth=0.75, marker=marker, zorder=3)
    ax.errorbar(m, y + 0.25, xerr=[[m - lo], [hi - m]], color=color, capsize=2.5,
                linewidth=1.35, marker=marker, markersize=4.1, zorder=4)


def fig4_ablation_efficiency(groups, fact):
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(6.80, 3.05))
    fig.subplots_adjust(left=0.13, right=0.985, top=0.86, bottom=0.25, wspace=0.56)

    # (a) 2x2 factorial left-turn box relief
    f_items = [
        ("Interaction", "Interaction (1,1)-(1,0)-(0,1)+(0,0)"),
        ("Combined", "Combined effect (1,1)-(0,0)"),
        ("Keep-clear", "Keep-clear alone (0,1)-(0,0)"),
        ("Claim only", "Group claim alone (1,0)-(0,0)"),
    ]
    ax1.set_title("(a) Left-turn factorial\ninside box", fontsize=8.2)
    for idx, (_, cname) in enumerate(f_items):
        points(ax1, fact[1800][("left_box", cname)], idx + 0.13, BLUE, "o")
        points(ax1, fact[3000][("left_box", cname)], idx - 0.13, ORANGE, "s")
    ax1.axvline(0, color="0.5", lw=0.75, ls="--")
    ax1.set_yticks(range(len(f_items)))
    ax1.set_yticklabels([lab for lab, _ in f_items], fontsize=7.1)
    ax1.set_xlabel(r"$\Delta$ Left inside (veh-min)", fontsize=7.4)
    ax1.set_ylim(-0.55, 3.65)
    ax1.grid(axis="x", color="0.9", lw=0.5)

    # (b) U-turn rule differences
    u_items = [
        ("Left box", "ref_uturn", lambda r: float(r["left_box_s"]) / 60.0),
        ("U-turn box", "ref_uturn", lambda r: float(r["u_box_s"]) / 60.0),
        ("U-turn green", "ref_uturn", lambda r: float(r["u_green_s"]) / 60.0),
    ]
    ax2.set_title("(b) U-turn rule\n(Full - Ref-UTurn)", fontsize=8.2)
    for idx, (_, comp, fn) in enumerate(u_items):
        for dy, q, col, mk in ((0.13, 1800, BLUE, "o"), (-0.13, 3000, ORANGE, "s")):
            _, _, diffs = paired(groups[q], comp, fn)
            points(ax2, diffs, idx + dy, col, mk)
    ax2.axvline(0, color="0.5", lw=0.75, ls="--")
    ax2.set_yticks(range(len(u_items)))
    ax2.set_yticklabels([lab for lab, _, _ in u_items], fontsize=7.1)
    ax2.set_xlabel(r"$\Delta$ Stopped (veh-min)", fontsize=7.4)
    ax2.set_ylim(-0.55, 2.65)
    ax2.grid(axis="x", color="0.9", lw=0.5)

    # (c) Total stopped time across ALL three rule groups
    s_items = [
        ("Spreading", "no_spread"),
        ("U-turn", "ref_uturn"),
        ("Left-turn", "no_claim"),
    ]
    ax3.set_title("(c) All movements\nstopped time (Full - Ref)", fontsize=8.2)
    for idx, (_, comp) in enumerate(s_items):
        for dy, q, col, mk in ((0.13, 1800, BLUE, "o"), (-0.13, 3000, ORANGE, "s")):
            _, _, diffs = paired(groups[q], comp, lambda r: float(r["all_stopped_s"]) / 60.0)
            points(ax3, diffs, idx + dy, col, mk)
    ax3.axvline(0, color="0.5", lw=0.75, ls="--")
    ax3.set_yticks(range(len(s_items)))
    ax3.set_yticklabels([lab for lab, _ in s_items], fontsize=7.1)
    ax3.set_xlabel(r"$\Delta$ Total stopped (veh-min)", fontsize=7.4)
    ax3.set_ylim(-0.55, 2.65)
    ax3.grid(axis="x", color="0.9", lw=0.5)

    handles = [
        Line2D([0], [0], color=BLUE, marker="o", lw=1.4, markersize=4.3, label="1,800 veh/h/arm (n=8, 95% CI)"),
        Line2D([0], [0], color=ORANGE, marker="s", lw=1.4, markersize=4.3, label="3,000 veh/h/arm (n=8, 95% CI)"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=2, frameon=False, fontsize=7.4)
    fig.savefig(HERE / "fig4_ablation_efficiency.pdf")
    plt.close(fig)


def fig5_ssm_safety_tradeoff(groups):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.60, 3.05), sharey=True)
    fig.subplots_adjust(left=0.205, right=0.985, top=0.88, bottom=0.255, wspace=0.14)

    rows = [
        ("Spreading\n(Full - No-Spread)", "no_spread"),
        ("U-turn rule\n(Full - Ref-UTurn)", "ref_uturn"),
        ("Left-turn rules\n(Full - No-Claim)", "no_claim"),
    ]
    measures = [
        (ax1, "(a) Crossing conflict rate difference", r"$\Delta$ (PET < 1.0 s per 100 eligible pairs)",
         lambda r: 100.0 * int(r["pet_lt_1_0"]) / int(r["pet_events"])),
        (ax2, "(b) Rear-end conflict rate difference", r"$\Delta$ (MTTC < 1.5 s per 1,000 samples)",
         lambda r: 1000.0 * int(r["mttc_lt_1_5"]) / int(r["rear_end_samples"])),
    ]
    for ax, title, xlabel, fn in measures:
        ax.set_title(title, fontsize=8.5)
        for idx, (_, comp) in enumerate(rows):
            for dy, q, col, mk in ((0.14, 1800, BLUE, "o"), (-0.14, 3000, ORANGE, "s")):
                _, _, diffs = paired(groups[q], comp, fn)
                points(ax, diffs, idx + dy, col, mk)
            if idx < len(rows) - 1:
                ax.axhline(idx + 0.5, color="0.88", lw=0.6)
        ax.axvline(0, color="0.5", lw=0.75, ls="--")
        ax.set_xlabel(xlabel, fontsize=7.5)
        ax.grid(axis="x", color="0.9", lw=0.5)
    ax1.set_yticks(range(len(rows)))
    ax1.set_yticklabels([lab for lab, _ in rows], fontsize=7.3)
    ax1.set_ylim(-0.55, 2.65)
    handles = [
        Line2D([0], [0], color=BLUE, marker="o", lw=1.4, markersize=4.3, label="1,800 veh/h/arm (mean ± 95% CI)"),
        Line2D([0], [0], color=ORANGE, marker="s", lw=1.4, markersize=4.3, label="3,000 veh/h/arm (mean ± 95% CI)"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=2, frameon=False, fontsize=7.4)
    fig.savefig(HERE / "fig5_ssm_safety_tradeoff.pdf")
    plt.close(fig)


def _plot_snapshot_panel(ax, snap, title, origin):
    areas = json.loads((GEO / "areas.geojson").read_text())["features"]
    for a in areas:
        kind = a["properties"]["kind"]
        if kind in ("asphalt", "median"):
            pts = np.array(a["geometry"]["coordinates"][0]) - origin
            ax.fill(*pts.T, color="#e8edef" if kind == "asphalt" else "#aeb7bd", lw=0, zorder=0 if kind == "asphalt" else 1)
    for a in areas:
        if a["properties"]["kind"] == "stopline":
            pts = np.array(a["geometry"]["coordinates"]) - origin
            ax.plot(*pts.T, color=INK, lw=1.0, zorder=1.5)
    m_colors = {"through": BLUE, "left": ORANGE, "right": SLATE, "uturn": TEAL}
    for v in snap["vehicles"]:
        col = m_colors.get(v["maneuver"], INK)
        is_stopped = v["speed"] < (1.0 / 3.6)
        alpha = 0.88 if is_stopped else 0.45
        ec = "#111111" if is_stopped else col
        for poly in v["polys"]:
            pts = np.array(poly) - origin
            ax.fill(*pts.T, facecolor=col, edgecolor=ec, lw=0.45, alpha=alpha, zorder=3 if is_stopped else 2)
    ax.set(xlim=(-50, 50), ylim=(-40, 40), aspect="equal", title=title)
    ax.axis("off")


def fig6_mechanism_snapshots(groups):
    d = json.loads((HERE / "exp4_diagnostics.json").read_text())
    areas = json.loads((GEO / "areas.geojson").read_text())["features"]
    stoplines = [a for a in areas if a["properties"]["kind"] == "stopline"]
    origin = np.mean([np.mean(a["geometry"]["coordinates"], axis=0) for a in stoplines], axis=0)

    fig = plt.figure(figsize=(6.60, 4.95))
    gs_top = fig.add_gridspec(1, 2, left=0.03, right=0.98, top=0.94, bottom=0.58, wspace=0.06)
    gs_bot = fig.add_gridspec(1, 2, left=0.09, right=0.98, top=0.42, bottom=0.14, wspace=0.22)
    ax1 = fig.add_subplot(gs_top[0, 0])
    ax2 = fig.add_subplot(gs_top[0, 1])
    ax3 = fig.add_subplot(gs_bot[0, 0])
    ax4 = fig.add_subplot(gs_bot[0, 1])

    _plot_snapshot_panel(ax1, d["seed202_box"]["full"],
                         r"(a) Full at $t=398.4$ s (23 inside, 2 stopped)", origin)
    _plot_snapshot_panel(ax2, d["seed202_box"]["no_claim"],
                         r"(b) No-Claim at $t=398.4$ s (53 inside, 26 stopped)", origin)
    snap_handles = [
        Patch(facecolor=BLUE, edgecolor=INK, lw=0.4, label="Through"),
        Patch(facecolor=ORANGE, edgecolor=INK, lw=0.4, label="Left turn"),
        Patch(facecolor=TEAL, edgecolor=INK, lw=0.4, label="U-turn"),
        Patch(facecolor=SLATE, edgecolor=INK, lw=0.4, label="Right (solid edge = stopped)"),
    ]
    fig.legend(handles=snap_handles, loc="center", bbox_to_anchor=(0.51, 0.51), ncol=4,
               frameon=False, fontsize=6.9, handlelength=1.2, columnspacing=1.0)

    seed = next(b for b in groups[3000] if int(b["full"]["seed"]) == 202)
    for ax, field, raw, title in (
        (ax3, "left_box_min", "left_box_s", "(c) Seed 202 left-turn connector dwell"),
        (ax4, "u_box_min", "u_box_s", "(d) Seed 202 U-turn connector dwell"),
    ):
        for variant, color, style, label in (
            ("full", BLUE, "-", "Full (per-zone U-turn)"),
            ("ref_uturn", ORANGE, "--", "Reference U-turn"),
        ):
            series = d["seed202_trace"][variant]
            if abs(series[-1][field] - float(seed[variant][raw]) / 60.0) > 0.0006:
                raise ValueError(f"Trajectory integral differs from main run: {variant}, {field}")
            ax.plot([0] + [r["t"] / 60.0 for r in series], [0] + [r[field] for r in series],
                    color=color, ls=style, lw=1.6, label=label)
        ax.set(title=title, xlabel="Observation time (min)", xticks=[0, 3, 6, 9], xlim=(0, 9))
        ax.grid(axis="y", color="0.9", lw=0.5)
    ax3.set_ylabel("Cumulative stopped (veh-min)")
    t_handles, t_labels = ax3.get_legend_handles_labels()
    fig.legend(t_handles, t_labels, loc="lower center", ncol=2, frameon=False, fontsize=7.4)
    fig.savefig(HERE / "fig6_mechanism_snapshots.pdf")
    plt.close(fig)


def fig7_sensitivity_scaling():
    rows = read_csv("exp3_sensitivity.csv")
    selected = defaultdict(dict)
    for r in rows:
        key = (r["case"], float(r["p_uturn"]), float(r["heavy_ratio"]), int(r["seed"]))
        if r["rule"] in selected[key]:
            raise ValueError(f"Duplicate sensitivity result: {key}")
        selected[key][r["rule"]] = r
    if len(rows) != 44 or any(len({r["demand_sha256"] for r in block.values()}) != 1 for block in selected.values()):
        raise ValueError("Invalid sensitivity design in exp3_sensitivity.csv")

    scaling = json.loads((HERE / "exp3_scaling.json").read_text())

    fig = plt.figure(figsize=(6.80, 2.50))
    gs_left = fig.add_gridspec(1, 2, left=0.16, right=0.61, top=0.84, bottom=0.22, wspace=0.50)
    gs_right = fig.add_gridspec(1, 1, left=0.76, right=0.985, top=0.84, bottom=0.22)
    ax1 = fig.add_subplot(gs_left[0, 0])
    ax2 = fig.add_subplot(gs_left[0, 1])
    ax3 = fig.add_subplot(gs_right[0, 0])

    # (a) U-turn share and axis imbalance (Zone claim minus Reference U-turn)
    scenarios = [
        ("axis_imbalance", 0.0667, "+20% HDT,\n6.67% U-turn"),
        ("uturn_share", 0.10, "10.0% U-turns"),
        ("uturn_share", 0.0667, "6.67% U-turns"),
        ("uturn_share", 0.0333, "3.33% U-turns"),
    ]
    for y, (case, share, lab) in enumerate(scenarios):
        diffs = [(float(selected[case, share, 0.015, s]["zone"]["u_green_s"]) -
                  float(selected[case, share, 0.015, s]["reference"]["u_green_s"])) / 60.0
                 for s in range(301, 305)]
        points(ax1, diffs, y, BLUE, "o")
    ax1.axvline(0, color="0.5", ls="--", lw=0.75)
    ax1.set(yticks=range(4), yticklabels=[s[2] for s in scenarios],
            xlabel=r"$\Delta$ Green U-turn (veh-min)",
            title="(a) U-turn & axis sweep")
    ax1.grid(axis="x", color="0.9", lw=0.5)

    # (b) Heavy-vehicle share impact at 2,400 veh/h/arm (n=4, mean +- 1 SD)
    hr_vals = [0.0, 0.015, 0.03]
    all_stop_m, all_stop_sd, lb_m, lb_sd = [], [], [], []
    for hr in hr_vals:
        sub = [selected[case, 0.0667, hr, s]["zone"]
               for case in ("uturn_share", "heavy_share")
               for s in range(301, 305)
               if (case, 0.0667, hr, s) in selected]
        all_stop_m.append(mean(float(r["all_stopped_s"]) / 60.0 for r in sub))
        all_stop_sd.append(stdev(float(r["all_stopped_s"]) / 60.0 for r in sub))
        lb_m.append(mean(float(r["left_box_s"]) / 60.0 for r in sub))
        lb_sd.append(stdev(float(r["left_box_s"]) / 60.0 for r in sub))
    x_hr = np.array([0.0, 1.5, 3.0])
    l1 = ax2.errorbar(x_hr, all_stop_m, yerr=all_stop_sd, fmt="o-", color=BLUE, lw=1.5, capsize=2.5,
                      markersize=3.8, label="All stopped")
    ax2_t = ax2.twinx()
    ax2_t.spines["top"].set_visible(False)
    l2 = ax2_t.errorbar(x_hr, lb_m, yerr=lb_sd, fmt="s--", color=ORANGE, lw=1.4, capsize=2.5,
                        markersize=3.6, label="Left-turn box")
    ax2.set(title="(b) Heavy-vehicle share", xlabel="Heavy share (%)",
            ylabel="Total stopped (veh-min)", xticks=x_hr, xlim=(-0.4, 3.4), ylim=(158, 255))
    ax2_t.set(ylabel="Left-turn box (veh-min)", ylim=(3.2, 11.2))
    ax2_t.yaxis.label.set_color(ORANGE)
    ax2_t.tick_params(axis="y", colors=ORANGE)
    ax2.legend([l1, l2], ["All stopped", "Left-turn box"], loc="upper left", frameon=False, fontsize=6.1, handlelength=1.4)
    ax2.grid(axis="y", color="0.9", lw=0.5)

    # (c) Matched Cython vs Pure Python step runtime
    nat = scaling["native"]
    pur = scaling["pure_python"]
    f_sc = [r["flow"] for r in nat]
    ax3.plot(f_sc, [r["ms_per_tick"] for r in pur], "s--", color=ORANGE, lw=1.5, markersize=3.8, label="Pure Python")
    ax3.plot(f_sc, [r["ms_per_tick"] for r in nat], "o-", color=BLUE, lw=1.5, markersize=4.0, label="Cython 3.3.1")
    ax3.set(title="(c) Step runtime scaling", xlabel="Demand (veh/h/arm)",
            ylabel="Runtime (ms/tick)", xticks=[600, 1800, 3000], ylim=(0, 38))
    ax3.legend(loc="upper left", frameon=False, fontsize=6.3, handlelength=1.4)
    ax3.grid(axis="y", color="0.9", lw=0.5)

    fig.savefig(HERE / "fig7_sensitivity_scaling.pdf")
    plt.close(fig)


def main():
    groups = runs_by_seed()
    fact = load_factorial(groups)
    tables(groups, fact)
    stress_tables(groups)
    signal_split_table()
    robustness_summary_table(groups)
    external_table()
    fig1_site_geometry()
    fig2_kinematics_mechanics()
    fig3_theory_verification()
    fig4_ablation_efficiency(groups, fact)
    fig5_ssm_safety_tradeoff(groups)
    fig6_mechanism_snapshots(groups)
    fig7_sensitivity_scaling()
    print("Checked 64 primary, 32 factorial, 32 paired_runs, and 44 sensitivity records; rebuilt 10 tables and 7 figures.")


if __name__ == "__main__":
    main()
