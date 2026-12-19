"""Turn the filled Hanoi video template into LaTeX macros and tables for manuscript.tex.

Usage (from manuscript/elsevier):
    python3 field_to_tex.py --field field.xlsx
    python3 field_to_tex.py --field field.xlsx --sim sim_calibrated.xlsx \
        --sim-uncal sim_uncalibrated.xlsx --calibration calibration.json

``field.xlsx`` is the template filled by the video team. ``sim_*.xlsx`` are the
same template filled by the simulator for the same hours (same definitions,
same lines). Hours listed in --cal-hours are used for calibration; the others
are held out and scored. Outputs (overwritten every run):
    values_field.tex      \\setval macros used in the text
    tab_field_summary.tex observed demand, composition and turning by arm
    tab_field_signal.tex  observed signal plan by hour
    tab_validation.tex    held-out comparison (only with --sim)
    fig_field.pdf         hourly flows and gap acceptance (if matplotlib exists)
Cells left empty in the template stay placeholders in the manuscript.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from openpyxl import load_workbook

HERE = Path(__file__).resolve().parent
ARMS = ("NE", "SW", "SE", "NW")
MOVES = {"Rẽ trái": "L", "Đi thẳng": "T", "Rẽ phải": "R", "Quay đầu": "U"}
CLASSES = {"Xe máy (kể cả xe đạp)": "MC", "Ô tô con": "CAR", "Xe nặng (buýt + tải)": "HV",
           "Tất cả loại xe": "ALL"}
PCU = {"MC": 0.3, "BIC": 0.3, "CAR": 1.0, "HV": 3.0}
BIN_MID = {"0–1": 0.5, "1–2": 1.5, "2–3": 2.5, "3–4": 3.5, "4–5": 4.5, "5–6": 5.5,
           "6–7": 6.5, "7–8": 7.5, "≥ 8": 8.5}
Z95 = 1.959964


# ----------------------------------------------------------------- reading
def num(v):
    if v is None or (isinstance(v, str) and not v.strip()):
        return None
    if isinstance(v, (int, float)):
        return float(v)
    try:
        return float(str(v).replace(",", "."))
    except ValueError:
        return None


def header_row(ws, first_header, start=1):
    for r in range(start, ws.max_row + 1):
        if str(ws.cell(r, 1).value or "").strip() == first_header:
            return r
    raise ValueError(f"{ws.title}: header '{first_header}' not found")


def rows_after(ws, hrow, ncol):
    r = hrow + 1
    while r <= ws.max_row:
        vals = [ws.cell(r, c).value for c in range(1, ncol + 1)]
        if vals[0] is None or str(vals[0]).startswith("Bảng"):
            break
        yield vals
        r += 1


def read_template(path):
    wb = load_workbook(path, data_only=True)
    d = {}
    ti = wb["thong_tin"]
    d["date"] = ti["B5"].value
    d["start"], d["end"] = ti["B6"].value, ti["B7"].value
    d["duration"], d["cycles"] = num(ti["B8"].value), num(ti["B9"].value)
    d["widths"] = {a: num(ti[f"B{10 + i}"].value) for i, a in enumerate(ARMS)}

    dn = wb["den"]
    h = header_row(dn, "Giờ số")
    d["signal"] = [dict(hour=int(v[0]), side=v[1], green=num(v[2]), yellow=num(v[3]),
                        red=num(v[4]), allred=num(v[5]), ncycles=num(v[8]), countdown=v[9])
                   for v in rows_after(dn, h, 10)]

    ll = wb["luu_luong"]
    h = header_row(ll, "Giờ số")
    d["flow"] = []
    for v in rows_after(ll, h, 9):
        counts = dict(MC=num(v[5]), BIC=num(v[6]), CAR=num(v[7]), HV=num(v[8]))
        if all(x is None for x in counts.values()):
            continue
        d["flow"].append(dict(hour=int(v[0]), block=int(v[1]), arm=v[3], minutes=num(v[4]) or 15.0,
                              **{k: (x or 0.0) for k, x in counts.items()}))

    hr = wb["huong_re"]
    h = header_row(hr, "Giờ số")
    d["turn"] = []
    for v in rows_after(hr, h, 13):
        c = [num(x) for x in v[3:7]]
        if all(x is None for x in c):
            continue
        d["turn"].append(dict(hour=int(v[0]), arm=v[1], cls=CLASSES.get(v[2], v[2]),
                              L=c[0] or 0, T=c[1] or 0, R=c[2] or 0, U=c[3] or 0,
                              unknown=num(v[12]) or 0))

    qn = wb["qua_nut"]
    h = header_row(qn, "Giờ số")
    d["trav"] = []
    for v in rows_after(qn, h, 9):
        n, mean = num(v[4]), num(v[5])
        if not n or mean is None:
            continue
        d["trav"].append(dict(hour=int(v[0]), arm=v[1], move=MOVES.get(v[2], v[2]),
                              cls=CLASSES.get(v[3], v[3]), n=n, mean=mean, median=num(v[6]),
                              p85=num(v[7]), max=num(v[8])))

    ck = wb["theo_chu_ky"]
    h = header_row(ck, "Chu kỳ số")
    d["cycle"] = []
    for v in rows_after(ck, h, 11):
        vals = [num(x) for x in v[4:11]]
        if all(x is None for x in vals) or v[1] is None:
            continue
        keys = ("green_in", "first10", "red_in", "left_trapped", "box_left", "box_through", "queue")
        d["cycle"].append(dict(cycle=int(v[0]), hour=int(num(v[1])), arm=v[3], **dict(zip(keys, vals))))

    rt = wb["re_trai"]
    h = header_row(rt, "Giờ số")
    d["gap"] = []
    for v in rows_after(rt, h, 6):
        n = num(v[3])
        if not n:
            continue
        d["gap"].append(dict(hour=int(v[0]), arm=v[1], bin=v[2], n=n, acc=num(v[4]) or 0,
                             riders=num(v[5]) or 0))
    h = header_row(rt, "Giờ số", start=h + 1)
    d["yield"] = []
    for v in rows_after(rt, h, 6):
        enc = num(v[3])
        if not enc:
            continue
        d["yield"].append(dict(hour=int(v[0]), arm=v[1], cycles=num(v[2]) or 0, enc=enc,
                               yld=num(v[4]) or 0, blk=num(v[5]) or 0))
    return d


# ----------------------------------------------------------------- statistics
def logit_t50(rows):
    """Binomial logit of acceptance on bin mid-point; T50 = -b0/b1 with delta-method CI."""
    x = np.array([BIN_MID[r["bin"]] for r in rows], float)
    n = np.array([r["n"] for r in rows], float)
    y = np.array([r["acc"] for r in rows], float)
    if len(rows) < 3 or y.sum() == 0 or y.sum() == n.sum():
        return None
    X = np.column_stack([np.ones_like(x), x])
    b = np.zeros(2)
    for _ in range(100):
        p = 1 / (1 + np.exp(-(X @ b)))
        W = n * p * (1 - p)
        H = X.T @ (X * W[:, None])
        step = np.linalg.solve(H, X.T @ (y - n * p))
        b += step
        if np.max(np.abs(step)) < 1e-10:
            break
    cov = np.linalg.inv(H)
    if b[1] <= 0:
        return None
    t50 = -b[0] / b[1]
    g = np.array([-1 / b[1], b[0] / b[1] ** 2])
    se = math.sqrt(g @ cov @ g)
    return t50, t50 - Z95 * se, t50 + Z95 * se, b


def subset(rows, hours):
    return [r for r in rows if hours is None or r["hour"] in hours]


def summary(d, hours=None):
    s = {}
    fl = subset(d["flow"], hours)
    for a in ARMS:
        rr = [r for r in fl if r["arm"] == a]
        mins = sum(r["minutes"] for r in rr)
        tot = sum(r["MC"] + r["BIC"] + r["CAR"] + r["HV"] for r in rr)
        pcu = sum(sum(r[k] * PCU[k] for k in PCU) for r in rr)
        s[f"flow_{a}"] = tot * 60 / mins if mins else None
        s[f"pcu_{a}"] = pcu * 60 / mins if mins else None
        s[f"n_{a}"] = tot
        for k in ("MC", "CAR", "HV"):
            v = sum(r[k] + (r["BIC"] if k == "MC" else 0) for r in rr)
            s[f"{k}_{a}"] = v / tot if tot else None
    flows = [s[f"flow_{a}"] for a in ARMS if s[f"flow_{a}"]]
    s["flow_mean"] = sum(flows) / len(flows) if flows else None
    pcus = [s[f"pcu_{a}"] for a in ARMS if s[f"pcu_{a}"]]
    s["pcu_mean"] = sum(pcus) / len(pcus) if pcus else None
    tot = sum(s[f"n_{a}"] for a in ARMS)
    for k in ("MC", "CAR", "HV"):
        s[f"{k}_all"] = (sum((s[f"{k}_{a}"] or 0) * s[f"n_{a}"] for a in ARMS) / tot) if tot else None
    # hourly intersection flow
    for hr in sorted({r["hour"] for r in fl}):
        rr = [r for r in fl if r["hour"] == hr]
        per_arm = []
        for a in ARMS:
            ra = [r for r in rr if r["arm"] == a]
            m = sum(r["minutes"] for r in ra)
            if m:
                per_arm.append(sum(r["MC"] + r["BIC"] + r["CAR"] + r["HV"] for r in ra) * 60 / m)
        s[f"hourflow_{hr}"] = sum(per_arm) if per_arm else None
    # turning
    tr = subset(d["turn"], hours)
    for a in list(ARMS) + ["all"]:
        rr = [r for r in tr if a == "all" or r["arm"] == a]
        t = sum(r[m] for r in rr for m in "LTRU")
        for m in "LTRU":
            s[f"p{m}_{a}"] = sum(r[m] for r in rr) / t if t else None
    unk = sum(r["unknown"] for r in tr)
    tt = sum(r[m] for r in tr for m in "LTRU")
    s["unknown_share"] = unk / (unk + tt) if (unk + tt) else None
    # traversal (all classes), n-weighted
    tv = [r for r in subset(d["trav"], hours) if r["cls"] == "ALL"]
    for m in "LTRU":
        rr = [r for r in tv if r["move"] == m]
        n = sum(r["n"] for r in rr)
        s[f"trav_{m}"] = sum(r["n"] * r["mean"] for r in rr) / n if n else None
        p = [r for r in rr if r["p85"] is not None]
        np_ = sum(r["n"] for r in p)
        s[f"trav85_{m}"] = sum(r["n"] * r["p85"] for r in p) / np_ if np_ else None
        mx = [r["max"] for r in rr if r["max"] is not None]
        s[f"travmax_{m}"] = max(mx) if mx else None
        for a in ARMS:
            ra = [r for r in rr if r["arm"] == a]
            n = sum(r["n"] for r in ra)
            s[f"trav_{m}_{a}"] = sum(r["n"] * r["mean"] for r in ra) / n if n else None
            s[f"travn_{m}_{a}"] = n
    # per cycle
    cy = subset(d["cycle"], hours)
    for key in ("green_in", "first10", "red_in", "left_trapped", "box_left", "box_through", "queue"):
        v = [r[key] for r in cy if r[key] is not None]
        s[f"cyc_{key}"] = sum(v) / len(v) if v else None
        for a in ARMS:
            va = [r[key] for r in cy if r["arm"] == a and r[key] is not None]
            s[f"cyc_{key}_{a}"] = sum(va) / len(va) if va else None
    s["n_cycles_obs"] = len({(r["cycle"]) for r in cy})
    ent = sum(r["green_in"] or 0 for r in cy) + sum(r["red_in"] or 0 for r in cy)
    s["red_share"] = (sum(r["red_in"] or 0 for r in cy) / ent) if ent else None
    # gaps
    gp = subset(d["gap"], hours)
    pooled = {}
    for r in gp:
        q = pooled.setdefault(r["bin"], dict(bin=r["bin"], n=0, acc=0, riders=0))
        for k in ("n", "acc", "riders"):
            q[k] += r[k]
    rows = [pooled[b] for b in BIN_MID if b in pooled]
    s["gap_bins"] = rows
    s["n_gaps"] = sum(r["n"] for r in rows)
    s["n_acc"] = sum(r["acc"] for r in rows)
    s["riders_per_gap"] = (sum(r["riders"] for r in rows) / s["n_acc"]) if s["n_acc"] else None
    fit = logit_t50(rows)
    s["t50"], s["t50_lo"], s["t50_hi"] = fit[:3] if fit else (None, None, None)
    s["logit_b"] = fit[3] if fit else None
    yl = subset(d["yield"], hours)
    enc = sum(r["enc"] for r in yl)
    s["n_enc"], s["n_sample_cycles"] = enc, sum(r["cycles"] for r in yl)
    s["yield_rate"] = sum(r["yld"] for r in yl) / enc if enc else None
    s["block_rate"] = sum(r["blk"] for r in yl) / enc if enc else None
    return s


# ----------------------------------------------------------------- output
def f(x, nd=1, pct=False, sign=False):
    if x is None:
        return None
    if pct:
        x *= 100
    s = f"{x:+,.{nd}f}" if sign else f"{x:,.{nd}f}"
    return s.replace("-", "$-$") if not sign else s.replace("-", "$-$").replace("+", "$+$")


def macro_lines(prefix, s):
    m = {
        "FlowMean": f(s["flow_mean"], 0), "PcuMean": f(s["pcu_mean"], 0),
        "McShare": f(s["MC_all"], 1, True), "CarShare": f(s["CAR_all"], 1, True),
        "HvShare": f(s["HV_all"], 1, True),
        "pLeft": f(s["pL_all"], 1, True), "pThrough": f(s["pT_all"], 1, True),
        "pRight": f(s["pR_all"], 1, True), "pUturn": f(s["pU_all"], 1, True),
        "UnknownShare": f(s["unknown_share"], 1, True),
        "TravLeft": f(s["trav_L"], 1), "TravLeftPeightyfive": f(s["trav85_L"], 1),
        "TravLeftMax": f(s["travmax_L"], 1), "TravThrough": f(s["trav_T"], 1),
        "TravRight": f(s["trav_R"], 1), "TravUturn": f(s["trav_U"], 1),
        "BoxLeft": f(s["cyc_box_left"], 2), "BoxThrough": f(s["cyc_box_through"], 2),
        "DischTen": f(s["cyc_first10"], 1), "DischGreen": f(s["cyc_green_in"], 1),
        "RedShare": f(s["red_share"], 2, True), "LeftTrapped": f(s["cyc_left_trapped"], 2),
        "Queue": f(s["cyc_queue"], 1), "NcyclesObs": f(s["n_cycles_obs"], 0),
        "Ngaps": f(s["n_gaps"], 0), "Naccepted": f(s["n_acc"], 0),
        "Tfifty": f(s["t50"], 2), "TfiftyLo": f(s["t50_lo"], 2), "TfiftyHi": f(s["t50_hi"], 2),
        "RidersPerGap": f(s["riders_per_gap"], 2), "Nencounters": f(s["n_enc"], 0),
        "NsampleCycles": f(s["n_sample_cycles"], 0),
        "YieldRate": f(s["yield_rate"], 1, True), "BlockRate": f(s["block_rate"], 1, True),
    }
    for a in ARMS:
        m[f"Flow{a}"] = f(s[f"flow_{a}"], 0)
    out = []
    for k, v in m.items():
        if v is not None:
            out.append(f"\\setval{{{prefix}{k}}}{{{v}}}")
    return out


def table_summary(s):
    rows = []
    for a in ARMS:
        cells = [f(s[f"flow_{a}"], 0), f(s[f"pcu_{a}"], 0), f(s[f"MC_{a}"], 1, True),
                 f(s[f"CAR_{a}"], 1, True), f(s[f"HV_{a}"], 1, True), f(s[f"pL_{a}"], 1, True),
                 f(s[f"pT_{a}"], 1, True), f(s[f"pR_{a}"], 1, True), f(s[f"pU_{a}"], 1, True)]
        rows.append(f"{a} & " + " & ".join(c or "--" for c in cells) + r"\\")
    return "\n".join([
        r"\begin{tabular}{@{}lrrrrrrrrr@{}}", r"\toprule",
        r"Arm & Flow (veh/h) & Flow (PCU/h) & MC (\%) & Car (\%) & HV (\%) & Left (\%) & Through (\%) & Right (\%) & U-turn (\%)\\",
        r"\midrule", *rows, r"\bottomrule", r"\end{tabular}", ""])


def table_signal(d):
    rows = []
    for r in d["signal"]:
        if r["green"] is None:
            continue
        cyc = sum(x for x in (r["green"], r["yellow"], r["red"]) if x is not None)
        rows.append(f"{r['hour']} & {'Le Van Luong' if 'Lương' in r['side'] else 'Hoang Dao Thuy'} & "
                    f"{f(r['green'],1)} & {f(r['yellow'],1) or '--'} & {f(r['red'],1) or '--'} & "
                    f"{f(r['allred'],1) or '--'} & {f(cyc,1)} & {f((r['green'] or 0)+(r['yellow'] or 0),1)}\\\\")
    if not rows:
        return ""
    return "\n".join([
        r"\begin{tabular}{@{}rlrrrrrr@{}}", r"\toprule",
        r"Hour & Axis & Green (s) & Yellow (s) & Red (s) & All-red (s) & Cycle (s) & Model input (s)\\",
        r"\midrule", *rows, r"\bottomrule", r"\end{tabular}", ""])


CRITERIA = [
    # key, label, unit, kind, threshold, nd
    ("trav_L", "Mean traversal time, left turns", "s", "rel", 0.15, 1),
    ("trav_T", "Mean traversal time, through", "s", "rel", 0.15, 1),
    ("trav_R", "Mean traversal time, right turns", "s", "rel", 0.15, 1),
    ("cyc_first10", "Vehicles entering in first 10 s of green", "veh/cycle/arm", "rel", 0.10, 1),
    ("cyc_green_in", "Vehicles entering per green", "veh/cycle/arm", "rel", 0.10, 1),
    ("cyc_box_left", "Box occupancy, left turns", "veh-min/cycle/arm", "rel", 0.20, 2),
    ("cyc_box_through", "Box occupancy, through", "veh-min/cycle/arm", "rel", 0.20, 2),
    ("cyc_left_trapped", "Left turners in box at conflicting green", "veh/cycle/arm", "abs", 1.0, 2),
    ("t50", "Critical gap of left-turn leaders ($T_{50}$)", "s", "abs", 0.5, 2),
    ("riders_per_gap", "Left turners per accepted gap", "veh/gap", "rel", 0.15, 2),
    ("yield_rate", "Opposing drivers yielding", r"\%", "abspct", 0.10, 1),
    ("block_rate", "Opposing drivers blocking the left path", r"\%", "abspct", 0.10, 1),
]


def table_validation(fs, ss, us=None):
    lines, npass, ncrit = [], 0, 0
    for key, label, unit, kind, thr, nd in CRITERIA:
        o, m = fs.get(key), ss.get(key)
        u = us.get(key) if us else None
        pct = kind == "abspct"
        fo, fm = f(o, nd, pct), f(m, nd, pct)
        fu = f(u, nd, pct) if us else None
        if o is None or m is None:
            err, crit, ok = "--", "--", "--"
        else:
            if kind == "rel":
                e = (m - o) / o if o else None
                err = f(e, 1, True, sign=True) + r"\%" if e is not None else "--"
                crit = rf"$\le {thr*100:.0f}\%$"
                passed = e is not None and abs(e) <= thr
            else:
                e = m - o
                err = f(e, nd, pct, sign=True)
                crit = rf"$\le {thr*100:.0f}$ pp" if pct else rf"$\le {thr:g}$ {unit}"
                passed = abs(e) <= thr
            ok = "Yes" if passed else "No"
            npass += passed
            ncrit += 1
        cells = [label, unit, fo or "--"] + ([fu or "--"] if us else []) + [fm or "--", err, crit, ok]
        lines.append(" & ".join(cells) + r"\\")
    head = ["Observable", "Unit", "Observed"] + (["Uncalibrated"] if us else []) + \
           ["Calibrated", "Error", "Criterion", "Met"]
    spec = "@{}ll" + "r" * (len(head) - 2) + "@{}"
    tex = "\n".join([rf"\begin{{tabular}}{{{spec}}}", r"\toprule", " & ".join(head) + r"\\",
                     r"\midrule", *lines, r"\bottomrule", r"\end{tabular}", ""])
    return tex, npass, ncrit


def figure(d, fs, ss, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 2.8))
    hours = sorted({r["hour"] for r in d["flow"]})
    for a, mk in zip(ARMS, "osD^"):
        y = []
        for h in hours:
            rr = [r for r in d["flow"] if r["arm"] == a and r["hour"] == h]
            m = sum(r["minutes"] for r in rr)
            y.append(sum(r["MC"] + r["BIC"] + r["CAR"] + r["HV"] for r in rr) * 60 / m if m else np.nan)
        a1.plot(hours, y, marker=mk, label=a, lw=1.2)
    a1.set_xlabel("Hour of recording")
    a1.set_ylabel("Entering flow (veh/h)")
    a1.set_xticks(hours)
    a1.legend(fontsize=7, frameon=False, ncol=2)
    a1.set_title("(a) Hourly demand by arm", fontsize=8)
    for s, lab, col in ((fs, "Observed", "#165980"), (ss, "Calibrated model", "#B34700")):
        if not s or not s.get("gap_bins"):
            continue
        x = [BIN_MID[r["bin"]] for r in s["gap_bins"]]
        p = [r["acc"] / r["n"] for r in s["gap_bins"]]
        a2.scatter(x, p, s=[8 + r["n"] / 3 for r in s["gap_bins"]], color=col, alpha=0.7, label=lab)
        if s.get("logit_b") is not None:
            xx = np.linspace(0, 9, 200)
            b = s["logit_b"]
            a2.plot(xx, 1 / (1 + np.exp(-(b[0] + b[1] * xx))), color=col, lw=1.2)
    a2.axhline(0.5, color="grey", lw=0.6, ls=":")
    a2.set_xlabel("Gap in opposing through stream (s)")
    a2.set_ylabel("Share accepted")
    a2.set_ylim(-0.02, 1.02)
    a2.legend(fontsize=7, frameon=False)
    a2.set_title("(b) Left-turn gap acceptance", fontsize=8)
    for ax in (a1, a2):
        ax.tick_params(labelsize=7)
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--field", type=Path, required=True)
    ap.add_argument("--sim", type=Path)
    ap.add_argument("--sim-uncal", type=Path)
    ap.add_argument("--calibration", type=Path)
    ap.add_argument("--cal-hours", default="1,3")
    ap.add_argument("--out", type=Path, default=HERE)
    a = ap.parse_args()
    cal = {int(x) for x in a.cal_hours.split(",")}
    fd = read_template(a.field)
    allh = {r["hour"] for r in fd["flow"]} or {1, 2, 3, 4}
    val = sorted(allh - cal)
    fs = summary(fd)
    lines = ["% Generated by field_to_tex.py. Do not edit by hand."]
    lines += macro_lines("F", fs)
    lines.append(rf"\setval{{FcalHours}}{{{' and '.join(map(str, sorted(cal)))}}}")
    lines.append(rf"\setval{{FvalHours}}{{{' and '.join(map(str, val))}}}")
    for key, name in (("date", "Date"), ("start", "Start"), ("end", "End")):
        if fd[key]:
            v = fd[key].strftime("%d %B %Y") if hasattr(fd[key], "strftime") and key == "date" else \
                (fd[key].strftime("%H:%M") if hasattr(fd[key], "strftime") else str(fd[key]))
            lines.append(rf"\setval{{F{name}}}{{{v}}}")
    if fd["duration"]:
        lines.append(rf"\setval{{FDuration}}{{{f(fd['duration'], 0)}}}")
    if fd["cycles"]:
        lines.append(rf"\setval{{FCycles}}{{{f(fd['cycles'], 0)}}}")
    peak = max(((h, fs.get(f"hourflow_{h}")) for h in allh if fs.get(f"hourflow_{h}")),
               key=lambda t: t[1], default=None)
    if peak:
        lines.append(rf"\setval{{FPeakHour}}{{{peak[0]}}}")
        lines.append(rf"\setval{{FPeakFlow}}{{{f(peak[1], 0)}}}")
    sig = [r for r in fd["signal"] if r["green"] is not None]
    if sig:
        h1 = [r for r in sig if r["hour"] == min(r["hour"] for r in sig)]
        lv = next((r for r in h1 if "Lương" in r["side"]), None)
        hd = next((r for r in h1 if "Thúy" in r["side"]), None)
        if lv and hd:
            lines.append(rf"\setval{{FGreenLVL}}{{{f(lv['green'] + (lv['yellow'] or 0), 0)}}}")
            lines.append(rf"\setval{{FGreenHDT}}{{{f(hd['green'] + (hd['yellow'] or 0), 0)}}}")
            lines.append(rf"\setval{{FYellow}}{{{f(lv['yellow'], 0)}}}")
            lines.append(rf"\setval{{FAllRed}}{{{f(lv['allred'] or 0, 0)}}}")
            lines.append(rf"\setval{{FCycle}}{{{f(lv['green'] + (lv['yellow'] or 0) + (lv['red'] or 0), 0)}}}")
        plans = {(r["side"], r["green"], r["yellow"], r["red"]) for r in sig}
        same = len(plans) <= 2
        lines.append(r"\setval{FSignalStable}{" +
                     ("remained unchanged over the four hours" if same else
                      "changed between hours, so each hour is simulated with its own plan") + "}")
    out = a.out
    (out / "tab_field_summary.tex").write_text(table_summary(fs), encoding="utf-8")
    ts = table_signal(fd)
    if ts:
        (out / "tab_field_signal.tex").write_text(ts, encoding="utf-8")
    ss = us = None
    if a.sim:
        fsv = summary(fd, set(val))
        ss = summary(read_template(a.sim), set(val))
        us = summary(read_template(a.sim_uncal), set(val)) if a.sim_uncal else None
        tex, npass, ncrit = table_validation(fsv, ss, us)
        (out / "tab_validation.tex").write_text(tex, encoding="utf-8")
        lines.append(rf"\setval{{VnPass}}{{{npass}}}")
        lines.append(rf"\setval{{VnCriteria}}{{{ncrit}}}")
        lines += macro_lines("Vsim", ss)
        lines += macro_lines("Vobs", fsv)
        if fsv["t50"] is not None and ss["t50"] is not None:
            lines.append(rf"\setval{{VTfiftyDiff}}{{{f(ss['t50'] - fsv['t50'], 2, sign=True)}}}")
    if a.calibration and a.calibration.exists():
        c = json.loads(a.calibration.read_text(encoding="utf-8"))
        for k, name, nd in (("delta_gap_s", "CdeltaGap", 2), ("mc_accel", "CmcAccel", 2),
                            ("mc_headway", "CmcHeadway", 2), ("n_candidates", "Ncandidates", 0),
                            ("loss_before", "ClossBefore", 3), ("loss_after", "ClossAfter", 3),
                            ("n_seeds", "CnSeeds", 0)):
            if c.get(k) is not None:
                lines.append(rf"\setval{{{name}}}{{{f(float(c[k]), nd, sign=(k == 'delta_gap_s'))}}}")
    if figure(fd, fs, summary(read_template(a.sim)) if a.sim else None, out / "fig_field.pdf"):
        lines.append(r"\setval{FfigReady}{1}")
    (out / "values_field.tex").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Wrote values_field.tex ({len(lines) - 1} macros); calibration hours {sorted(cal)}, held-out {val}.")


if __name__ == "__main__":
    main()
