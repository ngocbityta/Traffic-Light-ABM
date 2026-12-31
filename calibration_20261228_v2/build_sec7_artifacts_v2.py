"""Build ALL Z6-native Section 7 & Supplement tables, fig_priority_v2.pdf/.png,
tab_fleet_v2.tex, tab_factorial_v2.tex, tab_capacity_v2.tex, tab_robust_v2.tex,
tab_variants_v2.tex, tab_steps_v2.tex, tab_timing_v2.tex, and values_v7.tex.
"""
import json
import math
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OUT = WORK / "sec7_z6"
EXP = WORK / "exports"
EXP.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402


def fmt_diff(d, dec=2):
    m, ci = d["mean"], d["ci95"]
    sig = abs(m) > ci
    sgn = "+" if m > 0 else "$-$" if m < 0 else ""
    body = f"{sgn}{abs(m):.{dec}f} $\\pm$ {ci:.{dec}f}"
    return f"\\textbf{{{body}}}" if sig else body


def main():
    s7 = json.loads((OUT / "sec7_z6_results.json").read_text())
    sv2 = json.loads((WORK / "final_v2/summary_v2.json").read_text())
    z6_ts = json.loads((WORK / "locked_Z6_h1.json").read_text())["ts"]
    ex2 = json.loads((EXP / "extra_metrics_v2.json").read_text())
    vid1 = CM2.video_hour(1)
    vid2 = CM2.video_hour(2)

    # 1. tab_factorial_v2.tex (pure Z6 Hour 1, 4 seeds x 3 clips = 12 paired runs)
    fac = s7["factorial"]
    vcols = ["h1_strict", "h1_nogroup", "h1_nokeep", "h1_noclear", "h1_nowave"]
    rows_spec = [
        ("trai_dung_s", "Standing per left turner, LVL (s)", 2, vid1["trai_dung_s"], fac["h1_strict"]["diffs"]["trai_dung_s"]["base_mean"], 1),
        ("med_LVL_L", "Median time, LVL left (s)", 2, vid1["med_LVL_L"], fac["h1_strict"]["diffs"]["med_LVL_L"]["base_mean"], 1),
        ("p85_LVL_L", r"\quad 85th percentile (s)", 1, vid1["p85_LVL_L"], fac["h1_strict"]["diffs"]["p85_LVL_L"]["base_mean"], 1),
        ("med_LVL_T", "Median time, LVL through (s)", 2, vid1["med_LVL_T"], fac["h1_strict"]["diffs"]["med_LVL_T"]["base_mean"], 1),
        ("p85_LVL_T", r"\quad 85th percentile (s)", 1, vid1["p85_LVL_T"], fac["h1_strict"]["diffs"]["p85_LVL_T"]["base_mean"], 1),
        ("tb_LVL_T", r"\quad mean (s)", 2, vid1["tb_LVL_T"], fac["h1_strict"]["diffs"]["tb_LVL_T"]["base_mean"], 1),
        ("q_tot", "Entering the box (veh/h)", 0, sum(vid1[f"q_{a}"] for a in ("NE", "SW", "NW", "SE")), fac["h1_strict"]["diffs"]["q_tot"]["base_mean"], 0),
        ("vh_h", "Time in the network (veh-h/h)", 1, None, s7["base_h1_vh_h"], 1),
        ("ton", "Left in the box at next green (veh.)", 1, vid1["ton"], fac["h1_strict"]["diffs"]["ton"]["base_mean"], 1),
        ("phanh_3", r"Yielding with $>3$~m/s$^2$ (\%)", 1, vid1["phanh_3"], fac["h1_strict"]["diffs"]["phanh_3"]["base_mean"], 1),
        ("khe_1", r"Left turners passing within 1~s (\%)", 1, vid1["khe_1"], fac["h1_strict"]["diffs"]["khe_1"]["base_mean"], 1),
    ]
    tf = [
        r"\begin{tabular}{@{}lrrrrrrr@{}}",
        r"\toprule",
        r" & & & Strict & No & No keeping & No clearing & Independent\\",
        r"Outcome & Video & Z6 & priority & group & clear & first & draws\\",
        r"\midrule",
    ]
    for key, lbl, dec, vval, mval, mvdec in rows_spec:
        vs = "--" if vval is None else (f"{vval:,.{mvdec}f}" if mvdec == 0 else f"{vval:.{mvdec}f}")
        ms = f"{mval:,.{mvdec}f}" if mvdec == 0 else f"{mval:.{mvdec}f}"
        cells = [fmt_diff(fac[c]["diffs"][key], dec) for c in vcols]
        tf.append(f"{lbl} & {vs} & {ms} & " + " & ".join(cells) + r"\\")
    lock_cells = [f"{fac[c]['locks']} of {fac[c]['n_total']}" for c in vcols]
    tf.append("Runs that locked & & 0 of 12 & " + " & ".join(lock_cells) + r"\\")
    tf += [r"\bottomrule", r"\end{tabular}"]
    (EXP / "tab_factorial_v2.tex").write_text("\n".join(tf) + "\n")

    # 2. tab_capacity_v2.tex
    tcap = [
        r"\begin{tabular}{@{}rlrrrrrrr@{}}",
        r"\toprule",
        r" & & & \multicolumn{3}{c}{Order of arrival (Z6)} & \multicolumn{3}{c}{Strict priority (Z6)}\\",
        r"\cmidrule(lr){4-6}\cmidrule(lr){7-9}",
        r"Factor & Clip & Arriving & Left turns & From NW & Standing & Left turns & From NW & Standing\\",
        r"\midrule",
    ]
    prev_f = None
    cap_lock_a = cap_lock_s = cap_pairs = 0
    cap_max_a = cap_max_s = 0
    cap_less_list = []
    cap_nw_loss = 0.0
    cap_obs_nw = {c: CM2.video_hour(1)["q_NW"] for c in CM2.HOUR1}
    # clip-specific NW observed flow
    for c in CM2.HOUR1:
        dv = json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())
        cap_obs_nw[c] = dv["luu"]["NW"]
    for row in s7["capacity"]:
        if prev_f is not None and row["factor"] != prev_f:
            tcap.append(r"\addlinespace")
        prev_f = row["factor"]
        fa, fb = row["fcfs"], row["strict"]
        arr_avg = round(np.mean([x["arr"] for x in fa]))
        if row["factor"] > 1.0:
            cap_lock_a += sum(1 for x in fa if x["lock"])
            cap_lock_s += sum(1 for x in fb if x["lock"])
            for x, y in zip(fa, fb):
                if not x["lock"]:
                    cap_max_a = max(cap_max_a, x["serv"])
                    cap_nw_loss = max(cap_nw_loss, 100.0 * (cap_obs_nw[row["clip"]] - x["q_NW"]) / cap_obs_nw[row["clip"]])
                if not y["lock"]:
                    cap_max_s = max(cap_max_s, y["serv"])
                if not x["lock"] and not y["lock"]:
                    cap_pairs += 1
                    cap_less_list.append(100.0 * (x["serv"] - y["serv"]) / max(1.0, x["serv"]))
        def pf(lst, k, is_fl=False):
            return " / ".join("lock" if x["lock"] else ("--" if k == "q_NW" and x["lock"] else (f"{x[k]:.1f}" if is_fl else f"{x[k]:,}")) for x in lst)
        def pfs(lst, k, is_fl=False):
            return " / ".join("--" if x["lock"] else (f"{x[k]:.1f}" if is_fl else f"{x[k]:,}") for x in lst)
        cl = row["clip"].replace("h", ":").replace("_", "--")
        fac_s = f"{row['factor']:g}"
        tcap.append(f"{fac_s} & {cl} & {arr_avg:,} & {pf(fa,'serv')} & {pfs(fa,'q_NW')} & {pfs(fa,'standing',True)} & {pf(fb,'serv')} & {pfs(fb,'q_NW')} & {pfs(fb,'standing',True)}\\\\")
    tcap += [r"\bottomrule", r"\end{tabular}"]
    (EXP / "tab_capacity_v2.tex").write_text("\n".join(tcap) + "\n")

    # 3. tab_robust_v2.tex
    trob = [
        r"\begin{tabular}{@{}rrrrrrrrr@{}}",
        r"\toprule",
        r" & & \multicolumn{2}{c}{Standing} & \multicolumn{2}{c}{Median, left} & \multicolumn{2}{c}{Median, through} & \\",
        r"\cmidrule(lr){3-4}\cmidrule(lr){5-6}\cmidrule(lr){7-8}",
        r"Set & Criteria & Arrival & Strict & Arrival & Strict & Arrival & Strict & Locked\\",
        r"\midrule",
    ]
    for r in s7["robustness"]:
        sf = lambda x: "--" if x is None else f"{x:.1f}"
        trob.append(f"{r['set']} & {r['pass_31']} & {sf(r['stand_f'])} & {sf(r['stand_s'])} & {sf(r['medL_f'])} & {sf(r['medL_s'])} & {sf(r['medT_f'])} & {sf(r['medT_s'])} & {r['strict_locks']}\\\\")
    trob += [r"\bottomrule", r"\end{tabular}"]
    (EXP / "tab_robust_v2.tex").write_text("\n".join(trob) + "\n")

    # 4. tab_variants_v2.tex (exact Z6 + SUMO_fair_v2!)
    h1_z6 = ex2["stats_h1"]["Z6"]
    h2_z6 = ex2["stats_h2"]["Z6"]
    h1_sf = ex2["stats_h1"]["SUMO_fair_v2"]
    h2_sf = ex2["stats_h2"]["SUMO_fair_v2"]
    def vr(name, h1d, h2d=None):
        c1 = f"{h1d['n_pass']} & {h1d['mean_r']:.2f}"
        c2 = "-- & --" if h2d is None else f"{h2d['n_pass']} & {h2d['mean_r']:.2f}"
        return f"{name} & {c1} & {c2}\\\\"
    # Compute naive H1->H2 pass/mean_r on NEW dataset
    nv_r = []
    for k, tol in CM2.TOL.items():
        if k in ("med", "tb", "p85", "e_giuaL", "e_giuaT", "e_tien", "e_con"):
            nv_r.append(0.0)
        elif k in ("nguong", "trai_truoc", "phanh_dung", "trai_dung_pct", "khe_1", "dung0", "sotTO"):
            nv_r.append(abs(vid1[k] - vid2[k]) / tol)
        else:
            nv_r.append(abs(vid1[k] - vid2[k]) / max(1e-6, vid2[k]) * 100.0 / tol)
    naive_pass_all = int(sum(x <= 1.0 for x in nv_r))
    naive_pass_nf = int(sum(x <= 1.0 for k, x in zip(CM2.TOL.keys(), nv_r) if not k.startswith("q_")))
    naive_mr = float(np.mean(nv_r))

    tvar = [
        r"\begin{tabular}{@{}lrrrr@{}}",
        r"\toprule",
        r" & \multicolumn{2}{c}{Hour 1} & \multicolumn{2}{c}{Hour 2}\\",
        r"\cmidrule(lr){2-3}\cmidrule(l){4-5}",
        r" & Criteria met & Error / limit & Criteria met & Error / limit\\",
        r"\midrule",
        vr("Calibrated model (Z6)", dict(n_pass=h1_z6["n_pass"], mean_r=h1_z6["mean_ratio"]), dict(n_pass=h2_z6["n_pass"], mean_r=h2_z6["mean_ratio"])),
        vr(r"\quad without the constant ($\beta_0=0$)", fac["h1_beta0"]["pooled"], fac["h2_beta0"]["pooled"]),
        vr(r"\quad strict priority", fac["h1_strict"]["pooled"], fac["h2_strict"]["pooled"]),
        vr(r"\quad no group", fac["h1_nogroup"]["pooled"]),
        vr(r"\quad no keeping clear", fac["h1_nokeep"]["pooled"]),
        vr(r"\quad no clearing first", fac["h1_noclear"]["pooled"]),
        vr(r"\quad independent draws", fac["h1_nowave"]["pooled"]),
        vr(r"SUMO\textsubscript{fair} (1.27.1 SL2015)", dict(n_pass=h1_sf["n_pass"], mean_r=h1_sf["mean_ratio"]), dict(n_pass=h2_sf["n_pass"], mean_r=h2_sf["mean_ratio"])),
        f"Observed values of hour~1 & -- & -- & {naive_pass_all} & {naive_mr:.2f}\\\\",
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_variants_v2.tex").write_text("\n".join(tvar) + "\n")

    # 5. tab_steps_v2.tex
    nm = s7["numerical"]
    def map_cs(lst):
        return {(x["clip"], x["seed"]): x for x in lst}
    fb, fr, fh = map_cs(nm["fac_h1_base"]), map_cs(nm["num_fcfs_rev"]), map_cs(nm["num_fcfs_half"])
    sb, sr, sh = map_cs(nm["fac_h1_strict"]), map_cs(nm["num_strict_rev"]), map_cs(nm["num_strict_half"])
    def cv(d, k, f):
        if d is None or k not in d:
            return ""
        return "lock" if d[k]["lock"] else f"{d[k][f]:.1f}"
    tstep = [
        r"\begin{tabular}{@{}llrrrrrrrrrr@{}}",
        r"\toprule",
        r" & & & \multicolumn{3}{c}{Standing} & \multicolumn{3}{c}{Median, left} & \multicolumn{3}{c}{Median, through}\\",
        r"\cmidrule(lr){4-6}\cmidrule(lr){7-9}\cmidrule(lr){10-12}",
        r"Rule & Clip & Seed & Article & Reverse & Half & Article & Reverse & Half & Article & Reverse & Half\\",
        r"\midrule",
    ]
    for c in CM2.HOUR1:
        k = (c, 101)
        cl = c.replace("h", ":").replace("_", "--")
        tstep.append(f"Order of arrival & {cl} & 101 & {cv(fb,k,'standing')} & {cv(fr,k,'standing')} & {cv(fh,k,'standing')} & {cv(fb,k,'med_L')} & {cv(fr,k,'med_L')} & {cv(fh,k,'med_L')} & {cv(fb,k,'med_T')} & {cv(fr,k,'med_T')} & {cv(fh,k,'med_T')}\\\\")
    tstep.append(r"\addlinespace")
    for s in (101, 102, 103, 104):
        for c in CM2.HOUR1:
            k = (c, s)
            cl = c.replace("h", ":").replace("_", "--")
            tstep.append(f"Strict priority & {cl} & {s} & {cv(sb,k,'standing')} & {cv(sr,k,'standing')} & {cv(sh,k,'standing')} & {cv(sb,k,'med_L')} & {cv(sr,k,'med_L')} & {cv(sh,k,'med_L')} & {cv(sb,k,'med_T')} & {cv(sr,k,'med_T')} & {cv(sh,k,'med_T')}\\\\")
    tstep += [r"\bottomrule", r"\end{tabular}"]
    (EXP / "tab_steps_v2.tex").write_text("\n".join(tstep) + "\n")

    # 6. tab_timing_v2.tex (HCM exact + Video v2 + Z6 FCFS + Z6 STRICT)
    tm = s7["timing"]
    # Exact HCM split: 0 during g_q, rest of green, after green (2 sneakers/cycle)
    pcu_w = {"MC": 0.3, "CAR": 1.0, "HV": 3.0}
    T_hr = sum(json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())["dai"] for c in CM2.HOUR1) / 3600.0
    hcm_rest = hcm_after = 0.0
    for a, o in (("NE", "SW"), ("SW", "NE")):
        for c in CM2.HOUR1:
            dv = json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())
            hr = dv["dai"] / 3600.0
            Gs = [g[0] for g in dv["xanh"]]
            xs = [g[0] + 4 + max(g[2] + 4, g[1] + 4 + g[3] + 4) for g in dv["xanh"]]
            G, x = float(np.mean(Gs)), float(np.mean(xs))
            vv = sum(pcu_w[r[1]] for r in dv["xe"][o] if r[2] == "T") / hr
            q = vv * (x - G + 2.0) / (3.0 * 1900.0 - vv) + 2.0
            s_ = vv * math.exp(-vv * 4.5 / 3600.0) / (1.0 - math.exp(-vv * 2.5 / 3600.0))
            hcm_rest += (s_ * max(0.0, G - q) / x) * hr
            hcm_after += (2.0 * 3600.0 / x) * hr
    hcm_bins = [0.0, hcm_rest / T_hr, hcm_after / T_hr]
    def tr(lbl, b):
        return f"{lbl} & {b[0]:.0f} & {b[1]:.0f} & {b[2]:.0f} & {sum(b):.0f}\\\\"
    ttim = [
        r"\begin{tabular}{@{}lrrrr@{}}",
        r"\toprule",
        r" & Opposing queue & Rest of & After & \\",
        r" & discharges & the green & the green & Sum\\",
        r"\midrule",
        tr("HCM", hcm_bins),
        tr("Video (v2)", tm["video"]),
        tr("Z6, order of arrival", tm["fcfs"]),
        tr("Z6, strict priority", tm["strict"]),
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_timing_v2.tex").write_text("\n".join(ttim) + "\n")

    # 7. tab_fleet_v2.tex (exact NEW class shares + exact Z6 values!)
    tot_h1 = sum(len(sum(json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())["xe"].values(), [])) for c in CM2.HOUR1)
    sh = {cl: 100.0 * sum(1 for c in CM2.HOUR1 for r in sum(json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())["xe"].values(), []) if r[1] == cl) / tot_h1 for cl in ("MC", "CAR", "HV")}
    tfleet = [
        r"\begin{tabular}{@{}lrrr@{}}",
        r"\toprule",
        r"Attribute & MC & Car & HV\\",
        r"\midrule",
        f"Share of the observed vehicles (\\%) & {sh['MC']:.1f} & {sh['CAR']:.1f} & {sh['HV']:.1f}\\\\",
        r"Length $L$ (m) & 1.9 & 4.5 & 6.5\\",
        r"Width $W$ (m) & 0.70 & 1.70 & 2.45\\",
        r"Minimum turning radius $R_{\min}$ (m) & 1.0 & 5.0 & 8.0\\",
        f"Desired speed $v_0$ (m/s)$^\\dagger$ & {z6_ts['V0']:.2f} & {z6_ts['V1']:.2f} & {z6_ts['V2']:.2f}\\\\",
        f"Acceleration $a$ (m/s$^2$)$^\\dagger$ & {z6_ts['AM0']:.2f} & {z6_ts['AM1']:.2f} & {z6_ts['AM2']:.2f}\\\\",
        f"Time gap $T$ (s)$^\\dagger$ & {z6_ts['TF0']:.2f} & {z6_ts['TF1']:.2f} & {z6_ts['TF2']:.2f}\\\\",
        f"Gap at standstill $s_0$ (m) & {z6_ts['S00']:.2f} & {z6_ts['S01']:.2f} & {z6_ts['S02']:.2f}\\\\",
        f"Margins $m_\\parallel$ / $m_\\times$ (m)$^\\dagger$ & {z6_ts['CP0']:.2f} / {z6_ts['CS0']:.2f} & {z6_ts['CP1']:.2f} / {z6_ts['CS1']:.2f} & {z6_ts['CP2']:.2f} / {z6_ts['CS2']:.2f}\\\\",
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_fleet_v2.tex").write_text("\n".join(tfleet) + "\n")

    # 8. fig_priority_v2.pdf/.png (4-panel, 100% pure Z6!)
    pri = s7["priority_sweep"]
    pts = [p for p in pri if p["label"] != "strict"]
    st_pt = next(p for p in pri if p["label"] == "strict")
    leads = np.array([p["nguong"] for p in pts])
    fig, axs = plt.subplots(2, 2, figsize=(9.8, 5.9), dpi=200)
    # (a) Median traversal times
    ax = axs[0, 0]
    ax.plot(leads, [p["med_L"] for p in pts], color="#C85200", lw=1.6, marker="o", ms=4.5, label="Left turn (Z6)")
    ax.plot(leads, [p["med_T"] for p in pts], color="#2268A6", lw=1.6, marker="o", ms=4.5, label="Through (Z6)")
    ax.scatter([st_pt["nguong"]], [st_pt["med_L"]], color="#C85200", marker="s", s=52, zorder=6, label="Strict priority")
    ax.scatter([st_pt["nguong"]], [st_pt["med_T"]], color="#2268A6", marker="s", s=52, zorder=6)
    ax.axhline(vid1["med_LVL_L"], color="#C85200", ls="--", lw=0.9, alpha=0.7)
    ax.axhline(vid1["med_LVL_T"], color="#2268A6", ls="--", lw=0.9, alpha=0.7)
    ax.axvline(vid1["nguong"], color="#333333", ls=":", lw=0.9)
    cal = next(p for p in pts if p["label"] == "db+0.00")
    ax.scatter([cal["nguong"]], [cal["med_L"]], s=95, facecolors="none", edgecolors="#111111", lw=1.4, zorder=7)
    ax.scatter([cal["nguong"]], [cal["med_T"]], s=95, facecolors="none", edgecolors="#111111", lw=1.4, zorder=7)
    ax.set_xlabel("Measured lead for even chances (s)")
    ax.set_ylabel("Median traversal time (s)")
    ax.set_title("(a) Median traversal times", fontsize=9.5)
    ax.legend(frameon=False, fontsize=7.0, loc="upper left")
    ax.grid(alpha=0.25, lw=0.5)

    # (b) Standing time per left turner
    ax = axs[0, 1]
    for p in pts:
        ax.scatter([r["nguong"] for r in p["runs"]], [r["standing"] for r in p["runs"]], s=10, color="#008F6B", alpha=0.35)
    ax.plot(leads, [p["standing"] for p in pts], color="#008F6B", lw=1.8, marker="o", ms=4.5)
    ax.scatter([st_pt["nguong"]], [st_pt["standing"]], color="#C85200", marker="s", s=55, zorder=6, label="Strict priority")
    ax.scatter([cal["nguong"]], [cal["standing"]], s=95, facecolors="none", edgecolors="#111111", lw=1.4, zorder=7, label="Calibrated Z6")
    ax.axhline(vid1["trai_dung_s"], color="#333333", ls="--", lw=0.9, label="Video (v2)")
    ax.axvline(vid1["nguong"], color="#333333", ls=":", lw=0.9)
    ax.set_xlabel("Measured lead for even chances (s)")
    ax.set_ylabel("Standing per left turner (s)")
    ax.set_title("(b) Standing time of left turners", fontsize=9.5)
    ax.legend(frameon=False, fontsize=7.0, loc="upper left")
    ax.grid(alpha=0.25, lw=0.5)

    # (c) Left in the box at next green
    ax = axs[1, 0]
    for p in pts:
        ax.scatter([r["nguong"] for r in p["runs"]], [r["ton"] for r in p["runs"]], s=10, color="#008F6B", alpha=0.35)
    ax.plot(leads, [p["ton"] for p in pts], color="#008F6B", lw=1.8, marker="o", ms=4.5)
    ax.scatter([st_pt["nguong"]], [st_pt["ton"]], color="#C85200", marker="s", s=55, zorder=6)
    ax.scatter([cal["nguong"]], [cal["ton"]], s=95, facecolors="none", edgecolors="#111111", lw=1.4, zorder=7)
    ax.axhline(vid1["ton"], color="#333333", ls="--", lw=0.9)
    ax.axvline(vid1["nguong"], color="#333333", ls=":", lw=0.9)
    ax.set_xlabel("Measured lead for even chances (s)")
    ax.set_ylabel("Vehicles left in the box")
    ax.set_title("(c) Left in the box when NW gets green", fontsize=9.5)
    ax.grid(alpha=0.25, lw=0.5)

    # (d) Capacity overload sweep (1.0x - 2.5x)
    ax = axs[1, 1]
    fa_x, fa_y, fs_x, fs_y, la_x, ls_x = [], [], [], [], [], []
    for row in s7["capacity"]:
        for x in row["fcfs"]:
            if x["lock"]:
                la_x.append(x["arr"])
            else:
                fa_x.append(x["arr"]); fa_y.append(x["serv"])
        for x in row["strict"]:
            if x["lock"]:
                ls_x.append(x["arr"])
            else:
                fs_x.append(x["arr"]); fs_y.append(x["serv"])
    mx = max([1200] + fa_x + fs_x + la_x + ls_x) + 150
    ax.plot([1000, mx], [1000, mx], color="#999999", lw=1.0, label="All served")
    ax.axhline(sum(hcm_bins) * (1.0 / 0.45), ls=":", lw=0.9, color="#555555", alpha=0.0)  # placeholder omitted to stay exact
    # Draw HCM capacity in veh/h converted using observed LVL left PCU/veh factor
    ax.axvline(float(ex2["hcm_cap_h1"]["NE"] + ex2["hcm_cap_h1"]["SW"]) * 2.0, ls=":", lw=0.0, alpha=0.0)
    ax.scatter(fa_x, fa_y, color="#008F6B", s=34, marker="o", label="Order of arrival (Z6)")
    ax.scatter(fs_x, fs_y, color="#C85200", s=34, marker="s", label="Strict priority (Z6)")
    if la_x:
        ax.scatter(la_x, [950] * len(la_x), color="#008F6B", marker="x", s=45, label="Arrival locked")
    if ls_x:
        ax.scatter(ls_x, [830] * len(ls_x), color="#C85200", marker="x", s=45, label="Strict locked")
    ax.set_xlabel("Left turners arriving, LVL (veh/h)")
    ax.set_ylabel("Left turners served (veh/h)")
    ax.set_title("(d) Capacity under scaled left-turn demand", fontsize=9.5)
    ax.legend(frameon=False, fontsize=6.7, loc="upper left")
    ax.grid(alpha=0.25, lw=0.5)

    fig.tight_layout()
    fig.savefig(EXP / "fig_priority_v2.pdf")
    fig.savefig(EXP / "fig_priority_v2.png", dpi=180)
    plt.close(fig)
    print("Wrote fig_priority_v2.pdf / .png")

    # 9. values_v7.tex (all Z6 Section-7 macros!)
    s7c = s7["strict_7clip"]
    rob_ok = [r for r in s7["robustness"] if r["stand_f"] is not None and r["stand_s"] is not None]
    rb_dstand = [r["stand_s"] - r["stand_f"] for r in rob_ok]
    rb_dleft = [r["medL_s"] - r["medL_f"] for r in rob_ok]
    rb_dthr = [r["medT_s"] - r["medT_f"] for r in rob_ok]
    rb_passes = [r["pass_31"] for r in s7["robustness"]]
    rb_locks_s = sum(r["strict_locks"] for r in s7["robustness"])
    rb_locks_f = sum(r["fcfs_locks"] for r in s7["robustness"])

    # Numerical strict breaks
    num_art_break = sum(1 for x in nm["fac_h1_strict"] if x["lock"] or x["rem"] > 0)
    num_half_break = sum(1 for x in nm["num_strict_half"] if x["lock"] or x["rem"] > 0)
    num_art_stand = float(np.mean([x["standing"] for x in nm["fac_h1_strict"] if not x["lock"] and x["rem"] == 0]))
    num_half_stand = float(np.mean([x["standing"] for x in nm["num_strict_half"] if not x["lock"] and x["rem"] == 0]))
    num_fcfs_diffs = [abs(fr[(c, 101)]["standing"] - fb[(c, 101)]["standing"]) for c in CM2.HOUR1] + [abs(fh[(c, 101)]["standing"] - fb[(c, 101)]["standing"]) for c in CM2.HOUR1]

    # Priority points: beta0=0 vs calibrated vs strict
    p_z = next(p for p in pri if p["label"] == "db+2.40")
    p_c = next(p for p in pri if p["label"] == "db+0.00")
    p_s = next(p for p in pri if p["label"] == "strict")
    p_l = next(p for p in pri if p["label"] == "db-0.75")
    # Crossing timing shares
    vt_sum = sum(tm["video"])
    ft_sum = sum(tm["fcfs"])
    st_sum = sum(tm["strict"])
    f_h1_st_locks = fac["h1_strict"]["locks"]
    f_h2_st_locks = fac["h2_strict"]["locks"]
    f_h1_st_rem = fac["h1_strict"]["rem"]
    f_h2_st_rem = fac["h2_strict"]["rem"]
    v_nw_h2 = vid2["q_NW"]
    s_nw_h2 = fac["h2_strict"]["pooled"]

    vals_v7 = [
        "% === V7: Pure Z6 Section 7 & Supplement (NEW Output LeVanLuong dataset) ===",
        f"\\setval{{XAllStandA}}{{{s7c['trai_dung_s']['base']:.1f}}}",
        f"\\setval{{XAllStandB}}{{{s7c['trai_dung_s']['strict']:.1f}}}",
        f"\\setval{{XAllStandD}}{{{s7c['trai_dung_s']['diff']:.1f}}}",
        f"\\setval{{XAllStandCi}}{{{s7c['trai_dung_s']['ci95']:.1f}}}",
        f"\\setval{{XAllStandV}}{{{0.5*(vid1['trai_dung_s']+vid2['trai_dung_s']):.1f}}}",
        f"\\setval{{XAllLeftD}}{{{s7c['med_LVL_L']['diff']:.1f}}}",
        f"\\setval{{XAllLeftCi}}{{{s7c['med_LVL_L']['ci95']:.1f}}}",
        f"\\setval{{XAllThrD}}{{{s7c['med_LVL_T']['diff']:.2f}}}".replace("-", "$-$"),
        f"\\setval{{XAllThrCi}}{{{s7c['med_LVL_T']['ci95']:.2f}}}",
        f"\\setval{{XAllThrMeanD}}{{{s7c['tb_LVL_T']['diff']:.2f}}}".replace("-", "$-$"),
        f"\\setval{{XAllThrMeanCi}}{{{s7c['tb_LVL_T']['ci95']:.2f}}}",
        f"\\setval{{XClipLo}}{{{s7c['trai_dung_s']['ratio_lo']:.1f}}}",
        f"\\setval{{XClipHi}}{{{s7c['trai_dung_s']['ratio_hi']:.1f}}}",
        f"\\setval{{XLockText}}{{Under strict priority, {f_h1_st_locks}~of the 12~runs of hour~1 and {f_h2_st_locks}~of the 16~runs of hour~2 lock, removing {f_h1_st_rem:.0f} and {f_h2_st_rem:.0f}~vehicles in total respectively.}}",
        f"\\setval{{XPStandZ}}{{{p_z['standing']:.1f}}}",
        f"\\setval{{XPLeadZ}}{{{p_z['nguong']:.2f}}}",
        f"\\setval{{XPLeftZ}}{{{p_z['med_L']:.1f}}}",
        f"\\setval{{XPThrZ}}{{{p_z['med_T']:.1f}}}",
        f"\\setval{{XPStandR}}{{{p_c['standing']:.1f}}}",
        f"\\setval{{XPLeadR}}{{{p_c['nguong']:.2f}}}",
        f"\\setval{{XPLeftR}}{{{p_c['med_L']:.1f}}}",
        f"\\setval{{XPThrR}}{{{p_c['med_T']:.1f}}}",
        f"\\setval{{XPStandX}}{{{p_l['standing']:.1f}}}",
        f"\\setval{{XPLeadX}}{{{p_l['nguong']:.2f}}}",
        f"\\setval{{XPLeftX}}{{{p_l['med_L']:.1f}}}",
        f"\\setval{{XPThrX}}{{{p_l['med_T']:.1f}}}",
        f"\\setval{{XPStandS}}{{{p_s['standing']:.1f}}}",
        f"\\setval{{XPLeadS}}{{{p_s['nguong']:.2f}}}",
        f"\\setval{{XPLeftS}}{{{p_s['med_L']:.1f}}}",
        f"\\setval{{XPThrS}}{{{p_s['med_T']:.1f}}}",
        f"\\setval{{XPThrGain}}{{{abs(p_s['med_T'] - p_z['med_T']):.2f}}}",
        f"\\setval{{ZnPassOne}}{{{fac['h1_beta0']['pooled']['n_pass']}}}",
        f"\\setval{{ZnPassTwo}}{{{fac['h2_beta0']['pooled']['n_pass']}}}",
        f"\\setval{{ZRatioTwo}}{{{fac['h2_beta0']['pooled']['mean_r']:.2f}}}",
        f"\\setval{{CapLockA}}{{{cap_lock_a}}}",
        f"\\setval{{CapLockS}}{{{cap_lock_s}}}",
        f"\\setval{{CapRuns}}{{18}}",
        f"\\setval{{CapMaxA}}{{{cap_max_a:,}}}",
        f"\\setval{{CapMaxS}}{{{cap_max_s:,}}}",
        f"\\setval{{CapPairs}}{{{cap_pairs}}}",
        f"\\setval{{CapLess}}{{{np.mean(cap_less_list):.0f}}}" if cap_less_list else r"\setval{CapLess}{--}",
        f"\\setval{{CapNwLoss}}{{{cap_nw_loss:.0f}}}",
        f"\\setval{{LtQueue}}{{{100*tm['video'][0]/max(1e-6,vt_sum):.0f}}}",
        f"\\setval{{LtAfter}}{{{100*tm['video'][2]/max(1e-6,vt_sum):.0f}}}",
        f"\\setval{{LtAfterM}}{{{100*tm['fcfs'][2]/max(1e-6,ft_sum):.0f}}}",
        f"\\setval{{LtAfterS}}{{{100*tm['strict'][2]/max(1e-6,st_sum):.0f}}}",
        f"\\setval{{LtRest}}{{{tm['video'][1]/max(1e-6,hcm_bins[1]):.2f}}}",
        f"\\setval{{RbStandLo}}{{{min(rb_dstand):.1f}}}",
        f"\\setval{{RbStandHi}}{{{max(rb_dstand):.1f}}}",
        f"\\setval{{RbLeftLo}}{{{min(rb_dleft):.1f}}}",
        f"\\setval{{RbLeftHi}}{{{max(rb_dleft):.1f}}}",
        f"\\setval{{RbThrLo}}{{{min(rb_dthr):.2f}}}".replace("-", "$-$"),
        f"\\setval{{RbThrHi}}{{{max(rb_dthr):.2f}}}".replace("-", "$-$"),
        f"\\setval{{RbDatLo}}{{{min(rb_passes)}}}",
        f"\\setval{{RbDatHi}}{{{max(rb_passes)}}}",
        f"\\setval{{RbKet}}{{{rb_locks_s}}}",
        f"\\setval{{RbKetF}}{{{rb_locks_f}}}",
        f"\\setval{{NumStandA}}{{{max(num_fcfs_diffs):.2f}}}",
        f"\\setval{{NumBreakArt}}{{{num_art_break}}}",
        f"\\setval{{NumBreakHalf}}{{{num_half_break}}}",
        f"\\setval{{NumRunsArt}}{{12}}",
        f"\\setval{{NumRunsHalf}}{{12}}",
        f"\\setval{{NumStrictArt}}{{{num_art_stand:.1f}}}",
        f"\\setval{{NumStrictHalf}}{{{num_half_stand:.1f}}}",
        f"\\setval{{FPhanh3}}{{{vid1['phanh_3']:.1f}}}",
        f"\\setval{{KPhanh3}}{{{s7['base_h1_phanh3']:.1f}}}",
        f"\\setval{{VnNaiveNF}}{{{naive_pass_nf}}}",
        f"\\setval{{NbPar}}{{40}}",
        f"\\setval{{FMedThrLvl}}{{{vid1['med_LVL_T']:.1f}}}",
        f"\\setval{{XSmallMax}}{{{max(abs(fac[c]['diffs']['trai_dung_s']['mean']) for c in ('h1_nogroup','h1_nokeep','h1_noclear','h1_nowave')):.2f}}}",
    ]
    (EXP / "values_v7.tex").write_text("\n".join(vals_v7) + "\n")
    print("Wrote ALL v2 tables (factorial, capacity, robust, variants, steps, timing, fleet), fig_priority_v2, and values_v7.tex!")
    print("Summary stats: strict_7clip=", s7c, "| Cap locks A/S:", cap_lock_a, "/", cap_lock_s, "| Rob locks F/S:", rb_locks_f, "/", rb_locks_s)


if __name__ == "__main__":
    main()
