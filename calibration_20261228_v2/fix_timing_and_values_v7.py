"""Compute EXACT 31 m crossing timing (PCU/h, arc-length s0 + 31 m matching
thoi_diem_re_trai.py) for HCM, Video v2, Z6 FCFS (s101), and Z6 STRICT (s101),
and finalize tab_timing_v2.tex, tab_sumo_v2.tex, and values_v7.tex (incl. Ck* and Su*!).
"""
import ctypes
import json
import math
import sys
from pathlib import Path
import numpy as np
import pandas as pd

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
EXP = WORK / "exports"
NEW_TRAJ = Path(__file__).resolve().parents[1] / "Output LeVanLuong"
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import luat_thu_tu as LT  # noqa: E402
import mo_phong as MP  # noqa: E402

PCU = {"MC": 0.3, "CAR": 1.0, "HV": 3.0}


def build_sig(dv):
    xanh, dai = dv["xanh"], float(dv["dai"])
    ck = [g[0] + 4.0 + max(g[2] + 4.0, g[1] + 4.0 + g[3] + 4.0) for g in xanh]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - dv["lvl1"])
    lvl = [(float(s - t0), float(s + g[0] - t0)) for s, g in zip(dau, xanh)]
    return lvl, ck, [g[0] for g in xanh], t0, dai


def bins_from_X(X, lvl, dv, gq_map):
    D = X["D"].sort_values(["cid", "t"])
    V = LT.bang(X)
    L = V[V.arm.isin(["NE", "SW"]) & (V.move == "L") & V.tin.notna() & (V.tin >= 0) & (V.tin < X["L"])]
    G = dict(list(D[D.cid.isin(L.index)].groupby("cid")))
    bins = np.zeros(3)
    for cid, r in L.iterrows():
        q = G.get(cid)
        if q is None:
            continue
        t, s = q.t.values, q.s.values
        s0 = np.interp(r.tin, t, s)
        k = np.searchsorted(s, s0 + 31.0)
        if k >= len(t):
            continue
        t31 = float(t[k])
        j = [i for i, (a, b) in enumerate(lvl) if a - 6.0 <= r.tin]
        if not j:
            continue
        g0, g1 = lvl[j[-1]]
        w = PCU[str(r.cls)]
        dt0 = t31 - g0
        if dt0 < gq_map[str(r.arm)]:
            bins[0] += w
        elif t31 <= g1:
            bins[1] += w
        else:
            bins[2] += w
    return bins


def main():
    z6_ts = json.loads((WORK / "locked_Z6_h1.json").read_text())["ts"]
    strict_ts = dict(z6_ts, STRICT=1.0, VAOD=0.0)
    sf_p = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())["SUMO_fair_v2"]["p"]
    cyc = json.loads((WORK / "sec7_z6/cycle_regression_v2.json").read_text())

    L_lib = ctypes.CDLL(str(WORK / "bin/luon_v2.dylib"))
    L_lib.ten_tham_so.restype = ctypes.c_char_p
    L_lib.chay.restype = ctypes.c_int
    L_lib.ten = L_lib.ten_tham_so().decode().split()
    TV = MP.duong_mau()

    LX = np.array(["MC", "CAR", "HV"])
    NHx = np.array(MP.NH)
    MX = np.array(list(MP.HU))
    TO = MP.RA_NHANH

    T_hr = 0.0
    hcm_b = np.zeros(3)
    vid_b = np.zeros(3)
    fcfs_b = np.zeros(3)
    strict_b = np.zeros(3)
    gq_all = []

    for c in CM2.HOUR1:
        dv = json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())
        lvl, ck, Gs, t0, dai = build_sig(dv)
        hr = dai / 3600.0
        T_hr += hr
        G_m, x_m = float(np.mean(Gs)), float(np.mean(ck))
        ON = {k: np.array([a for a, _ in lvl]) for k in ("LVL",)}
        gq_map = {}
        for a, opp in (("NE", "SW"), ("SW", "NE")):
            vv = sum(PCU[r[1]] for r in dv["xe"][opp] if r[2] == "T") / hr
            q = vv * (x_m - G_m + 2.0) / (3.0 * 1900.0 - vv) + 2.0
            s_ = vv * math.exp(-vv * 4.5 / 3600.0) / (1.0 - math.exp(-vv * 2.5 / 3600.0))
            gq_map[a] = q
            gq_all.append(q)
            hcm_b[1] += s_ * max(0.0, G_m - q) / x_m * hr
            hcm_b[2] += 2.0 * 3600.0 / x_m * hr

        # Video
        d = pd.read_csv(NEW_TRAJ / f"output_trajectories_{c}/trajectories_all.csv").sort_values(["cid", "time_sec"])
        H = Q.phep_chieu(d)
        qdf = pd.DataFrame(dict(cid=d.cid, cls=d.veh_type.map(Q.LOAI), t=d.time_sec, x=d.x_m, y=d.y_m))
        D = Q.lam_tron(qdf, H)
        g = d.groupby("cid")
        M = pd.DataFrame(dict(cls=g.veh_type.first().map(Q.LOAI), arm=g.entry_arm.first(), to=g.exit_arm.first(), move=g.direction.first().map(Q.HUONG)))
        Xv = dict(D=D, V=Q.bang_xe(D, M, Q.VACH), ON=ON, L=dai, K=Q.KV, N=Q.VACH)
        vid_b += bins_from_X(Xv, lvl, dv, gq_map)

        # Z6 FCFS (cached s101 .npz)
        zf = np.load(WORK / f"final_v2/traj/Z6/{c}_101.npz")
        def sim_X(out, bx, t0_):
            ci = out[:, 1].astype(int)
            df = pd.DataFrame(dict(cid=ci, cls=LX[bx["cls"][ci]], t=np.round(out[:, 0] - t0_, 2), x=out[:, 2], y=out[:, 3]))
            Ds = Q.lam_tron(df.sort_values(["cid", "t"]))
            ids = np.unique(Ds.cid.values)
            Ms = pd.DataFrame(dict(cls=LX[bx["cls"][ids]], arm=NHx[bx["arm"][ids]],
                                   to=[TO.get((NHx[bx["arm"][i]], MX[bx["mv"][i]]), NHx[bx["arm"][i]]) for i in ids],
                                   move=MX[bx["mv"][ids]]), index=ids)
            Ms.index.name = "cid"
            return dict(D=Ds, V=Q.bang_xe(Ds, Ms, Q.VACH), ON=ON, L=dai, K=Q.KV, N=Q.VACH)
        fcfs_b += bins_from_X(sim_X(zf["out"].astype(float), {k: zf[k] for k in ("arm", "cls", "mv")}, float(zf["t0"])), lvl, dv, gq_map)

        # Z6 STRICT (s101)
        kb = CM2.kich_ban_v2(c, 101, 1.0)
        out_s, bx_s, st_s, rc_s = MP.chay(kb, TV, strict_ts, 101, L_lib)
        assert rc_s != 3, f"strict locked on {c}"
        strict_b += bins_from_X(sim_X(out_s, bx_s, kb["t0"]), lvl, dv, gq_map)

    hcm_r = hcm_b / T_hr
    vid_r = vid_b / T_hr
    fcfs_r = fcfs_b / T_hr
    strict_r = strict_b / T_hr
    print("HCM   (PCU/h):", np.round(hcm_r, 1), "sum=", round(hcm_r.sum(), 1))
    print("Video (PCU/h):", np.round(vid_r, 1), "sum=", round(vid_r.sum(), 1))
    print("FCFS  (PCU/h):", np.round(fcfs_r, 1), "sum=", round(fcfs_r.sum(), 1))
    print("STRCT (PCU/h):", np.round(strict_r, 1), "sum=", round(strict_r.sum(), 1))
    print("Mean g_q:", round(float(np.mean(gq_all)), 1))

    def tr(lbl, b):
        return f"{lbl} & {b[0]:.0f} & {b[1]:.0f} & {b[2]:.0f} & {b.sum():.0f}\\\\"
    ttim = [
        r"\begin{tabular}{@{}lrrrr@{}}",
        r"\toprule",
        r" & Opposing queue & Rest of & After & \\",
        r" & discharges & the green & the green & Sum\\",
        r"\midrule",
        tr("HCM", hcm_r),
        tr("Video (v2)", vid_r),
        tr("Z6, order of arrival", fcfs_r),
        tr("Z6, strict priority", strict_r),
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_timing_v2.tex").write_text("\n".join(ttim) + "\n")

    # Updated tab_sumo_v2.tex for Supplement (exact sv2g10_0!)
    tsumo = [
        r"\begin{tabular}{@{}llr@{}}",
        r"\toprule",
        r"Setting & Attribute or option & Value\\",
        r"\midrule",
        f"Car-following model & \\texttt{{carFollowModel}} & {sf_p['cfm']}\\\\",
        f"Speed of left turns / U-turns in the box (km/h) & \\texttt{{speed}} of the connection & {sf_p['v_left']:.1f} / {sf_p['v_uturn']:.1f}\\\\",
        f"Speed of through and other movements, LVL / HDT (km/h) & \\texttt{{speed}} of the connection & {sf_p['v_box']:.1f} / {sf_p['v_hdt']:.1f}\\\\",
        f"Speed of left turns on HDT / right turns (km/h) & \\texttt{{speed}} of the connection & {sf_p['v_left_hdt']:.1f} / {sf_p['v_right']:.1f}\\\\",
        f"Probability of ignoring right-of-way foes & \\texttt{{jmIgnoreFoeProb}} & {sf_p['ignore']:.2f}\\\\",
        f"\\quad and foes already crossing & \\texttt{{jmIgnoreJunctionFoeProb}} & {sf_p['ignore_junc']:.2f}\\\\",
        f"Time after which a blocking vehicle is ignored (s) & \\texttt{{-\\hspace{{0pt}}-ignore-junction-blocker}} & {sf_p['blocker']:.2f}\\\\",
        f"Gap for crossing (s) & \\texttt{{jmTimegapMinor}} & {sf_p['gap_minor']:.2f}\\\\",
        f"Time until impatience starts (s) & \\texttt{{-\\hspace{{0pt}}-time-to-impatience}} & {sf_p['t_impatience']:.1f}\\\\",
        f"Acceleration, motorcycles / cars (m/s$^2$) & \\texttt{{accel}} & {sf_p['a_mc']:.2f} / {sf_p['a_car']:.2f}\\\\",
        f"Headway, motorcycles / cars (s) & \\texttt{{tau}} & {sf_p['T_mc']:.2f} / {sf_p['T_car']:.2f}\\\\",
        f"Driver imperfection / startup delay (s) & \\texttt{{sigma}} / \\texttt{{startupDelay}} & {sf_p['sigma']:.2f} / {sf_p['startup']:.2f}\\\\",
        f"Lateral gap (m) / alignment (MC) & \\texttt{{minGapLat}} / \\texttt{{latAlignment}} & {sf_p['gap_lat']:.2f} / {sf_p['lat_align_mc']}\\\\",
        f"Pushiness / assertiveness in lateral moves & \\texttt{{lcPushy}} / \\texttt{{lcAssertive}} & {sf_p['pushy']:.2f} / {sf_p['assertive']:.2f}\\\\",
        r"Time until a stuck vehicle is teleported (s) & \texttt{-\hspace{0pt}-time-to-teleport} & 120\\",
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_sumo_v2.tex").write_text("\n".join(tsumo) + "\n")

    # Patch Lt*, Ck*, Su*, HcmQ inside values_v7.tex
    p7 = EXP / "values_v7.tex"
    txt = p7.read_text()
    import re
    cm = cyc["metrics"]
    updates = {
        "HcmQ": f"{np.mean(gq_all):.0f}",
        "LtQueue": f"{100*vid_r[0]/vid_r.sum():.0f}",
        "LtAfter": f"{100*vid_r[2]/vid_r.sum():.0f}",
        "LtAfterM": f"{100*fcfs_r[2]/fcfs_r.sum():.0f}",
        "LtAfterS": f"{100*strict_r[2]/strict_r.sum():.0f}",
        "LtRest": f"{vid_r[1]/max(1e-6, hcm_r[1]):.2f}",
        "CkN": str(cyc["n_cycles_h2"]),
        "CkBoxR": f"{cm['box']['r_z6']:.2f}",
        "CkLeftR": f"{cm['left']['r_z6']:.2f}",
        "CkTonR": f"{cm['ton']['r_z6']:.2f}",
        "CkBoxE": f"{cm['box']['pct_of_naive_z6']:.0f}",
        "CkLeftE": f"{cm['left']['pct_of_naive_z6']:.0f}",
        "CkTonE": f"{cm['ton']['pct_of_naive_z6']:.0f}",
        "CkBoxS": f"{cm['box']['pct_of_naive_sumo']:.0f}",
        "CkLeftS": f"{cm['left']['pct_of_naive_sumo']:.0f}",
        "CkTonS": f"{cm['ton']['pct_of_naive_sumo']:.0f}",
        "CkTimeLE": f"{cm['ttL']['pct_of_naive_z6']:.0f}",
        "CkTimeTE": f"{cm['ttT']['pct_of_naive_z6']:.0f}",
        "SuVLeft": f"{sf_p['v_left']:.1f}",
        "SuVU": f"{sf_p['v_uturn']:.1f}",
        "SuVBox": f"{sf_p['v_box']:.1f}",
        "SuVHdt": f"{sf_p['v_hdt']:.1f}",
        "SuIgnore": f"{sf_p['ignore']:.2f}",
        "SuBlocker": f"{sf_p['blocker']:.2f}",
        "SuGap": f"{sf_p['gap_minor']:.2f}",
        "SuImp": f"{sf_p['t_impatience']:.1f}",
        "SuAmc": f"{sf_p['a_mc']:.2f}",
        "SuTmc": f"{sf_p['T_mc']:.2f}",
        "SuTcar": f"{sf_p['T_car']:.2f}",
        "SuSigma": f"{sf_p['sigma']:.2f}",
        "SuStart": f"{sf_p['startup']:.2f}",
        "SuLat": f"{sf_p['gap_lat']:.2f}",
        "SuPushy": f"{sf_p['pushy']:.2f}",
        "SuAssert": f"{sf_p['assertive']:.2f}",
    }
    for k, v in updates.items():
        if re.search(rf"\\setval\{{{k}\}}\{{[^}}]*\}}", txt):
            txt = re.sub(rf"\\setval\{{{k}\}}\{{[^}}]*\}}", lambda m, k=k, v=v: f"\\setval{{{k}}}{{{v}}}", txt)
        else:
            txt += f"\\setval{{{k}}}{{{v}}}\n"
    p7.write_text(txt)
    print("Updated tab_timing_v2.tex, tab_sumo_v2.tex, and patched values_v7.tex!")


if __name__ == "__main__":
    main()
