"""Tables of the article from the files in results/ (no video or trajectories needed).

    python analysis/reproduce.py            all of them
    python analysis/reproduce.py rule       Table 2: who goes first
    python analysis/reproduce.py check      Table 4: calibrated model and SUMO against the video
    python analysis/reproduce.py strict     Section 7.2 and Table 5: strict priority and the other variants
    python analysis/reproduce.py series     Section 7.3: shifted constant; Section 7.4: more left turners; Section 7.6: robustness
    python analysis/reproduce.py variants   Table S7: criteria met by the variants of the model
    python analysis/reproduce.py cycles     Section 6.6: differences between the signal cycles of hour 2
    python analysis/reproduce.py never_met  Section 4.2: lead for even chances of vehicles that met and of pairs that never met
"""
import glob, gzip, json, re, sys
from pathlib import Path
H = Path(__file__).resolve().parent; sys.path.insert(0, str(H)); RA = H.parent / "results"
import numpy as np, pandas as pd
from scipy import stats
import danh_gia as DG, chi_so_nhin as CS, bai_so_lieu as BL, luat_thu_tu as LT

HOUR = {1: ("12h30_12h50", "12h50_13h10", "13h10_13h30"), 2: ("13h30_13h50", "13h50_14h00", "14h00_14h20", "14h20_14h30")}
ARMS = ("NE", "SW", "NW", "SE")


def load(p):
    with (gzip.open(p, "rt") if str(p).endswith(".gz") else open(p)) as g: return json.load(g)


def runs(folder, name, clips):
    """{(clip, seed): result} of the runs that did not lock, and the number of runs that did"""
    o, lock = {}, 0
    for v in clips:
        for p in sorted(glob.glob(str(RA / folder / f"{name}_{v}_*"))):
            s = re.search(r"_(\d+)\.(npz|ket)", p).group(1)
            if ".ket.json" in p: lock += 1
            else: o[(v, s)] = load(p)
    return o, lock


def pool(R):
    """measures of one hour from the runs R"""
    R = list(R); full = all(r.get("cap_dt") for r in R); m = DG.gop(R if full else [{k: x for k, x in r.items() if k != "cap_dt"} for r in R]); m["vao"] = sum(m["q_" + a] for a in ARMS)
    if all("them" in r for r in R): m.update(CS.gop_them(R))
    if all("phu" in r and r["phu"].get("audit") for r in R):
        T = sum(r["phu"]["L"] for r in R) / 3600; a = [r["phu"]["audit"] for r in R]; n = lambda x: x[0] if isinstance(x, list) else x or 0
        m["chong"] = sum(n(x.get("overlaps", x.get("contacts"))) for x in a) / T; m["xoa"] = sum(x.get("teleports", x.get("removed")) or 0 for x in a) / T
    return m


def rule():
    print("\nTable 2. Logit model of the order of crossing (standard errors clustered by signal cycle)")
    name = dict(lead="lead_s", gm="group_turning", gf="group_through"); D = {}
    for col, f in (("LVL, hour 1", "left_LVL_hour1"), ("HDT, hour 1", "left_HDT_hour1"), ("U-turns, hour 1", "uturn_LVL_hour1"), ("LVL, hour 2", "left_LVL_hour2")):
        d = pd.read_csv(RA / "encounters" / f"encounters_{f}.csv.gz"); F = pd.DataFrame(dict(lead=d.lead_s, cm=(d.class_turning != "MC") * 1., cf=(d.class_through != "MC") * 1., sm=(d.speed_turning_mps < 1) * 1., sf=(d.speed_through_mps < 1) * 1., gm=d.group_turning, gf=d.group_through, y=d.turning_first * 1., ck=d["clip"].astype("category").cat.codes.astype(int) * 1000 + d.cycle)); D[col] = F
    first = None; rows = {}
    for col, G in D.items():
        F = G[G[LT.COT].notna().all(axis=1)]
        if len(F) > 5000: b, _, acc = LT.khop(F); se = LT.se_cum(F, b)
        else: b, se, acc = BL.khop_rieng(G)      # terms with too few cases are left out
        first = b if first is None else first; l, _, one = LT.khop(F, ["lead"]); p, y = LT.doan(F, first)
        rows[col] = [f"{x:.2f} ({e:.2f})" if np.isfinite(x) else "--" for x, e in zip(b, se)] + [len(F), f"{-l[0] / l[1]:.2f}", f"{100 * (1 - F.y.mean()):.1f}", f"{100 * ((F.lead > 0) == (F.y > .5)).mean():.1f}", f"{100 * one:.1f}", f"{100 * acc:.1f}", f"{100 * ((p > .5) == (y > .5)).mean():.1f}"]
    print(pd.DataFrame(rows, index=["constant", "lead (1/s)", "turning is a car", "through is a car", "turning < 1 m/s", "through < 1 m/s", "another turning ahead", "another through ahead", "encounters", "lead for even chances (s)", "correct (%): through first", "  whoever would arrive first", "  lead only", "  all terms", "  coefficients of column 1"]).to_string())


def check():
    print("\nTable 4. Values and criteria (* = criterion missed)")
    for h, clips in HOUR.items():
        vid = pool(load(RA / "video" / f"video_{v}.json.gz") for v in clips); K = {n: pool(runs(f, n, clips)[0].values()) for f, n in (("calibrated", "full"), ("sumo", "sumo"))}; out = {}
        for n, m in K.items(): c = BL.cham_gio(m, vid); c.update(CS.cham_them(m, vid)); m.update(CS.so_them(m, vid)); out[n] = c
        keys = [(k, t) for k, t, *_ in BL.HANG] + [("med", "mean error of the medians (%)"), ("tb", "  of the means (%)"), ("p85", "  of the 85th percentiles (%)")] + [(k, t) for k, t, *_ in CS.HANG_MOI]
        def cell(n, k):
            x = out[n][k][1] if k in ("med", "tb", "p85") else K[n].get(k); return "--" if x is None else f"{x:.2f}" + ("" if k not in out[n] or out[n][k][0] else " *")
        print(f"\nhour {h}: " + ", ".join(f"{n} meets {sum(bool(v[0]) for v in c.values())} of {len(c)}" for n, c in out.items()))
        print(pd.DataFrame({"video": [("" if vid.get(k) is None else f"{vid[k]:.2f}") for k, _ in keys], **{n: [cell(n, k) for k, _ in keys] for n in K}}, index=[re.sub(r"[\\$~]|quad", "", t) for _, t in keys]).to_string())


def pairs(name, clips, folder="experiment"):
    a, _ = runs("calibrated", "full", clips); b, lock = runs(folder, name, clips); return [(k, pool([a[k]]), pool([b[k]])) for k in b if k in a], lock


def interval(z): z = np.asarray(z, float); return z.mean(), stats.t.ppf(.975, len(z) - 1) * z.std(ddof=1) / len(z) ** .5


def strict():
    print("\nTable 5. Mean paired differences to the calibrated model, hour 1 (95 % intervals over runs)"); o = {}
    for n in ("strict", "nogroup", "nokeep", "noclear", "nowave"):
        P, lock = pairs(n, HOUR[1]); o[n] = ["{:+.2f} ± {:.2f}".format(*interval([b[k] - a[k] for _, a, b in P])) for k in ("trai_dung_s", "med_LVL_L", "p85_LVL_L", "med_LVL_T", "p85_LVL_T", "tb_LVL_T", "vao", "ton", "phanh_3", "khe_1")] + [f"{lock} of {lock + len(P)}"]
    print(pd.DataFrame(o, index=["standing per left turner (s)", "median time, left (s)", "  85th percentile (s)", "median time, through (s)", "  85th percentile (s)", "  mean (s)", "entering the box (veh/h)", "left in the box at next green", "yielding with > 3 m/s2 (%)", "left turners passing within 1 s (%)", "runs that locked"]).to_string())
    P, lock = pairs("strict", HOUR[1] + HOUR[2]); d = pd.DataFrame([dict(v=k[0], a=a["trai_dung_s"], b=b["trai_dung_s"], T=b["med_LVL_T"] - a["med_LVL_T"], L=b["med_LVL_L"] - a["med_LVL_L"], M=b["tb_LVL_T"] - a["tb_LVL_T"]) for k, a, b in P]).groupby("v").mean()
    print("\nStrict priority, seven clips as units: standing {:.1f} -> {:.1f} s".format(d.a.mean(), d.b.mean()), "; differences:", ", ".join(f"{t} " + "{:+.1f} ± {:.1f} s".format(*interval(z)) for t, z in (("standing", d.b - d.a), ("median left", d["L"]), ("median through", d["T"]), ("mean through", d["M"]))), f"; ratio per clip {(d.b / d.a).min():.1f}-{(d.b / d.a).max():.1f}; locked {lock}")
    n, lock = runs("experiment", "noweave", HOUR[1]); print("Without weaving", lock, "of", lock + len(n), "runs lock")


def series():
    print("\nSection 7.3. Priority of the opposing stream (hour 1, seeds 101 and 102)"); o = []
    for n in ("um05", "u00", "full", "u15", "u25", "strict"):
        R = [r for (v, s), r in runs("calibrated" if n == "full" else "experiment", n, HOUR[1])[0].items() if s in ("101", "102")]; F = pd.DataFrame(np.concatenate([np.array(r["mau"], float).reshape(-1, 8) for r in R]), columns=LT.COT + ["y"]); b, _, _ = LT.khop(F, ["lead"]); m = [pool([r]) for r in R]
        o.append({"variant": n, "lead for even chances (s)": round(-b[0] / b[1], 2), **{t: round(float(np.mean([x[k] for x in m])), 2) for k, t in (("trai_dung_s", "standing (s)"), ("med_LVL_T", "median through (s)"), ("med_LVL_L", "median left (s)"), ("ton", "left in the box"))}})
    print(pd.DataFrame(o).to_string(index=False)); print("\nSection 7.4. More left turners from LVL (hour 1, seeds 101 and 102; means of the runs that did not lock)"); o = []
    for rule_ in ("full", "strict"):
        for f in (1., 1.5, 2., 2.5):
            R, lock = (runs("calibrated" if rule_ == "full" else "experiment", rule_, HOUR[1]) if f == 1 else runs("capacity", f"{rule_}x{int(10 * f)}", HOUR[1])); R = [r for (v, s), r in R.items() if s in ("101", "102")]
            if f == 1: lock = 0
            if not R: o.append(dict(rule=rule_, factor=f, locked=lock)); continue
            m = pool(R); T = sum(r["L"] for r in R) / 3600; o.append(dict(rule=rule_, factor=f, locked=lock, left_turns=round(m["n_LVL_L"] / T), through=round(m["n_LVL_T"] / T), entering_NW=round(m["q_NW"]), standing_s=round(m["trai_dung_s"], 1)))
    print(pd.DataFrame(o).to_string(index=False)); print("\nSection 7.6. Random parameter sets (hour 1, seed 101): strict priority minus order of arrival"); o = []
    for i in range(20):
        a, ka = runs("robustness", f"n{i:02d}full", HOUR[1]); b, kb = runs("robustness", f"n{i:02d}strict", HOUR[1]); c = [k for k in a if k in b]
        if len(a) + ka < 3 or len(b) + kb < 3: continue
        A, B = pool([a[k] for k in c]), pool([b[k] for k in c]); o.append(dict(set=i, locked_order=ka, locked_strict=kb, **{t: round(B[k] - A[k], 2) for k, t in (("trai_dung_s", "standing_s"), ("med_LVL_L", "median_left_s"), ("med_LVL_T", "median_through_s"))}))
    print(pd.DataFrame(o).to_string(index=False)); print("\nSection 7.6. Reverse order of moving and steps of 0.05 s: standing time per left turner (s), run by run"); o = []
    for n in ("full", "strict"):
        base = runs("calibrated" if n == "full" else "experiment", n, HOUR[1])[0]
        for t in ("reverse", "halfstep"):
            R, lock = runs("checks", n + t, HOUR[1])
            for k in sorted(R): o.append(dict(rule=n, check=t, clip=k[0], seed=k[1], article=round(pool([base[k]])["trai_dung_s"], 1) if k in base else "lock", changed=round(pool([R[k]])["trai_dung_s"], 1)))
            if lock: o.append(dict(rule=n, check=t, clip=f"{lock} runs locked"))
    print(pd.DataFrame(o).fillna("").to_string(index=False))


LIMIT = {**{k: g[1] for k, _, _, g in BL.HANG if g}, **{k: g[1] for k, _, _, g in CS.HANG_MOI if g}, "med": 15, "tb": 15, "p85": 25}


def variants():
    print("\nTable S7. Criteria met (of 31) and mean error in units of the limit"); vid = {h: pool(load(RA / "video" / f"video_{v}.json.gz") for v in c) for h, c in HOUR.items()}; o = []
    def score(m, h): c = BL.cham_gio(m, vid[h]); c.update(CS.cham_them(m, vid[h])); return f"{sum(bool(v[0]) for v in c.values())} ({np.mean([abs(v[1]) / LIMIT[k] for k, v in c.items()]):.2f})"
    for f, n, t in (("calibrated", "full", "calibrated model"), ("experiment", "u00", "without the constant"), ("experiment", "strict", "strict priority"), ("experiment", "nogroup", "no group"), ("experiment", "nokeep", "no keeping clear"), ("experiment", "noclear", "no clearing first"), ("experiment", "nowave", "independent draws"), ("sumo", "sumo", "SUMO, calibrated")):
        R = {h: list(runs(f, n, c)[0].values()) for h, c in HOUR.items()}; o.append({"": t, **{f"hour {h}": score(pool(R[h]), h) if R[h] else "--" for h in HOUR}})
    o.append({"": "observed values of hour 1", "hour 1": "--", "hour 2": score(vid[1], 2)}); print(pd.DataFrame(o).to_string(index=False))


def cycles():
    print("\nSection 6.6. Hour 2, signal cycle by signal cycle (seed 101): correlation with the video, mean absolute error, and this error in % of that of the guess 'as in hour 1'"); d = pd.read_csv(RA / "cycles" / "cycles.csv"); a, b = d[d.hour == 1], d[d.hour == 2]; o = []
    for k in ("vehicles_in_box", "left_turners_in_box", "left_in_box_when_NW_gets_green", "mean_time_left_s", "mean_time_through_s", "standing_per_left_turner_s"):
        v = b[k + "_video"]; guess = (v - a[k + "_video"].mean()).abs().mean(); o.append({"measure": k, "guess": round(guess, 2), **{f"{n} {t}": x for n in ("model", "sumo") for t, x in (("r", round(v.corr(b[f"{k}_{n}"]), 2)), ("error", round((b[f"{k}_{n}"] - v).abs().mean(), 2)), ("%", round(100 * (b[f"{k}_{n}"] - v).abs().mean() / guess)))}})
    print(len(b), "cycles"); print(pd.DataFrame(o).to_string(index=False))


def never_met():
    print("\nSection 4.2. Lead for even chances (s), hour 1, left turns on LVL"); d = pd.read_csv(RA / "encounters" / "pairs_met_and_never_met.csv.gz").rename(columns=dict(lead_s="lead", turning_first="y")); e = pd.read_csv(RA / "encounters" / "encounters_left_LVL_hour1.csv.gz")[["lead_s", "turning_first"]].dropna(); e.columns = ["lead", "y"]; d = pd.concat([d, e.assign(source="video", met=1)]); o = []
    def even(F): b, _, _ = LT.khop(F.astype(dict(lead=float, y=float)), ["lead"]); return -b[0] / b[1]
    for s, g in d.groupby("source"): m, n = even(g[g.met == 1]), even(g[g.met == 0]); o.append({"": s, "met": round(m, 2), "never met": round(n, 2), "difference": round(m - n, 2), "pairs met": int((g.met == 1).sum()), "pairs never met": int((g.met == 0).sum())})
    print(pd.DataFrame(o).to_string(index=False))


if __name__ == "__main__":
    parts = dict(rule=rule, check=check, strict=strict, series=series, variants=variants, cycles=cycles, never_met=never_met)
    for n in sys.argv[1:] or parts: parts[n]()
