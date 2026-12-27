"""So lieu cho bai bao, tinh tu quy dao (video) va tu ket qua danh_gia.py: ghi values_moi.tex va cac bang tab_*.tex.

Dung trong phien lam viec (can tro_ly, luat_thu_tu, danh_gia) hoac goi tung ham."""
import json, math
from pathlib import Path
import numpy as np, pandas as pd
import do_chi_so_tu_quy_dao as Q
import luat_thu_tu as LT
import danh_gia as DG

PCU = {"MC": .3, "CAR": 1.0, "HV": 3.0}
TEN_NHOM = {"LVL_T": "LVL, through", "LVL_L": "LVL, left", "LVL_U": "LVL, U-turn", "NW_T": "NW, through", "NW_L": "NW, left", "SE_T": "SE, through", "SE_L": "SE, left"}


def f(x, d=0, pt=False):
    if x is None or not np.isfinite(x): return "--"
    x = float(x) * (100 if pt else 1); s = f"{x:,.{d}f}"
    return "0" + s[2:] if False else (s.replace("-", "$-$") if x < 0 and float(f"{x:.{d}f}") != 0 else s.lstrip("-") if float(f"{x:.{d}f}") == 0 else s)


class So(dict):
    def dat(self, **k):
        for a, b in k.items(): self[a] = b if isinstance(b, str) else str(b)
    def ghi(self, tep, dau="% Written by bai_so_lieu.py. Do not edit by hand.\n"):
        Path(tep).write_text(dau + "".join(f"\\setval{{{k}}}{{{v}}}\n" for k, v in self.items()), encoding="utf-8")


def bang_xe(goc, vs):
    return {v: pd.read_pickle(Path(goc) / f".xe2_{v}.pkl") for v in vs}


def den(goc, vs):
    d = pd.read_csv(Path(goc) / "den_LVL_HDT_theo_video.csv", encoding="utf-8-sig"); return d[d.video.isin(vs)]


def nhu_cau(goc, vs, dai, P, so):
    """Luu luong, loai xe, huong di, HCM. dai: {video: giay}."""
    B = bang_xe(goc, vs); V = pd.concat([b.assign(v=v) for v, b in B.items()]); V = V[V.tin.notna()]; T = sum(dai[v] for v in vs) / 3600
    n = len(V); biet = V[V.move.isin(list("LTRU"))]
    so.dat(**{P + "FlowMean": f(n / T / 4), P + "FlowAll": f(n / T), P + "Nin": f(n), P + "McShare": f((V.cls == "MC").mean(), 1, 1), P + "CarShare": f((V.cls == "CAR").mean(), 1, 1),
              P + "HvShare": f((V.cls == "HV").mean(), 1, 1), P + "LvlShare": f(V.arm.isin(["NE", "SW"]).mean(), 0, 1), P + "UnknownShare": f((V.tt.isna() & ~V.muon).mean(), 1, 1), P + "LateShare": f(V.muon.mean(), 1, 1), P + "LateNW": f((V[V.muon].arm == "NW").mean(), 0, 1), P + "LateMc": f((V[V.muon].cls == "MC").mean(), 0, 1), P + "Minutes": f(T * 60, 1)})
    for m, t in zip("LTRU", ("Left", "Through", "Right", "Uturn")): so.dat(**{P + "p" + t: f((biet.move == m).mean(), 1, 1)})
    so.dat(**{P + "pLeftNW": f((biet[biet.arm == "NW"].move == "L").mean(), 1, 1)})
    dong = []
    for a in Q.NHANH:
        x, y = V[V.arm == a], biet[biet.arm == a]; pcu = x.cls.map(PCU).sum() / T
        so.dat(**{P + "Flow" + a: f(len(x) / T)})
        dong.append(f"{a} & " + " & ".join([f(len(x) / T), f(pcu)] + [f((x.cls == c).mean(), 1, 1) for c in ("MC", "CAR", "HV")] + [f((y.move == m).mean(), 1, 1) for m in "LTRU"]) + r"\\")
    bang = "\n".join([r"\begin{tabular}{@{}lrrrrrrrrr@{}}", r"\toprule", r"Arm & Flow (veh/h) & Flow (PCU/h) & MC (\%) & Car (\%) & HV (\%) & Left (\%) & Through (\%) & Right (\%) & U-turn (\%)\\", r"\midrule"] + dong + [r"\bottomrule", r"\end{tabular}", ""])
    d = den(goc, vs); g = pd.to_numeric(d[d.den == "LVL"].xanh_tron5_s, errors="coerce").dropna()
    bat = d[(d.den == "LVL") & d.bat_xanh_s.notna()]; ck = pd.concat([x.bat_xanh_s.astype(float).diff().dropna() for _, x in bat.groupby("video")])
    ti = []
    for a, o in (("NE", "SW"), ("SW", "NE")):
        nang = quan = 0.0
        for v in vs:
            b = B[v]; b = b[b.tin.notna()]; h = dai[v] / 3600
            G = pd.to_numeric(d[(d.video == v) & (d.den == "LVL")].xanh_tron5_s, errors="coerce").dropna().mean()
            x = bat[bat.video == v].bat_xanh_s.astype(float).diff().dropna().mean()
            vv = b[(b.arm == o) & (b.move == "T")].cls.map(PCU).sum() / h
            q = vv * (x - G + 2) / (3 * 1900 - vv) + 2; s = vv * math.exp(-vv * 4.5 / 3600) / (1 - math.exp(-vv * 2.5 / 3600))
            nang += (s * max(0, G - q) / x + 2 * 3600 / x) * h; quan += b[(b.arm == a) & (b.move == "L")].cls.map(PCU).sum()
        so.dat(**{P + "HcmCap" + a: f(nang / T), P + "HcmObs" + a: f(quan / T)}); ti.append(quan / nang)
    so.dat(**{P + "HcmRatio": f(np.mean(ti), 1)})
    return bang, dict(gmin=g.min(), gmax=g.max(), cmin=ck.min(), cmax=ck.max(), nck=int(len(bat)))


def khop_rieng(F):
    """Logit rieng cho mot nhom cap, bo so hang co qua it truong hop (duoi 30). Tra ve he so va sai so du 8 vi tri (nan = bo)."""
    cot = [c for c in LT.COT if c == "lead" or min(F[c].sum(), (1 - F[c]).sum()) >= 30]; q, sq, d = LT.khop(F, cot)
    if sq.max() > 5:                                         # tach hoan toan: bo so hang do, uoc luong lai
        cot = [c for c, x in zip(cot, sq[1:]) if x <= 5]; q, sq, d = LT.khop(F, cot)
    if "ck" in F: sq = LT.se_cum(F, q, cot)
    b, e = np.full(8, np.nan), np.full(8, np.nan)
    for c, x, y in zip(["_"] + cot, q, sq): i = 0 if c == "_" else 1 + LT.COT.index(c); b[i], e[i] = x, y
    return b, e, d


def bang_logit(F, FH, FU, so, F2=None):
    """Bang he so logit (re trai LVL: F, re trai HDT: FH, quay dau LVL: FU; F2: re trai LVL gio 2, chi de so) va do dung trong/ngoai mau. Tra ve (bang, he so LVL, he so quay dau)."""
    b, se, dg = LT.khop(F); b1, s1, d1 = LT.khop(F, ["lead"]); bh, seh, dh = khop_rieng(FH); bu, seu, du = khop_rieng(FU); dung = lambda G: float(((lambda q: (q[0] > .5) == (q[1] > .5))(LT.doan(G, b))).mean()); n = lambda G: int(G[LT.COT].notna().all(axis=1).sum())
    ok = F[LT.COT].notna().all(axis=1); y = F.y[ok]
    so.dat(TnPairs=f(len(F)), TnPairsUse=f(int(ok.sum())), TAcc=f(dg, 1, 1), TAccLead=f(d1, 1, 1), TAccLaw=f(1 - y.mean(), 1, 1), TLeadHalf=f(-b1[0] / b1[1], 2), TCarWorth=f((b[2] - b[3]) / 2 / b[1], 1), FFirst=f(100 * F.y.mean(), 0),
           TGroupLeft=f(b[6] / b[1], 1), TGroupThrough=f(-b[7] / b[1], 1), TLeadHalfRider=f(-b[0] / b[1], 1), TnPairsHdt=f(len(FH)), TnPairsHdtUse=f(n(FH)), TAccHdt=f(dh, 1, 1), TAccLvlOnHdt=f(dung(FH), 1, 1),
           TnPairsU=f(len(FU)), TnPairsUUse=f(n(FU)), TAccU=f(du, 1, 1), TAccLvlOnU=f(dung(FU), 1, 1), TLeadHalfURider=f(-bu[0] / bu[1], 1))
    ng = []
    for k in sorted(F.k.unique()):
        q, _, _ = LT.khop(F[F.k != k]); p, yy = LT.doan(F[F.k == k], q); ng.append(((p > .5) == (yy > .5)).mean())
    so.dat(TAccOutMin=f(min(ng), 1, 1), TAccOutMax=f(max(ng), 1, 1))
    ten = ["Constant $\\beta_0$", "Lead in arrival time $\\beta_t$ (s$^{-1}$)", "Turning vehicle is a car $\\beta_c$", "Through vehicle is a car $\\gamma_c$", "Turning vehicle slower than 1~m/s $\\beta_s$",
           "Through vehicle slower than 1~m/s $\\gamma_s$", "Another turning vehicle just ahead $\\beta_g$", "Another through vehicle just ahead $\\gamma_g$"]
    o = lambda b_, e_, i: f"{f(b_[i], 2)} ({e_[i]:.2f})" if np.isfinite(b_[i]) else "--"
    b2, e2, d2 = LT.khop(F2) if F2 is not None else (np.full(8, np.nan), np.full(8, np.nan), np.nan)
    if "ck" in F: se = LT.se_cum(F, b)                       # sai so chuan gop theo chu ky den
    if F2 is not None and "ck" in F2: e2 = LT.se_cum(F2, b2)
    cot = [("Left turns, LVL", b, se, F, dg, None), ("Left turns, HDT", bh, seh, FH, dh, dung(FH)), ("U-turns, LVL", bu, seu, FU, du, dung(FU))] + ([("Left turns, LVL", b2, e2, F2, d2, dung(F2))] if F2 is not None else [])
    r = [r"\begin{tabular}{@{}l" + "c" * len(cot) + "@{}}", r"\toprule"] + ([r" & \multicolumn{3}{c}{Hour 1} & Hour 2\\", r"\cmidrule(lr){2-4}\cmidrule(lr){5-5}"] if F2 is not None else []) + [" & " + " & ".join(c[0] for c in cot) + r"\\", r"\midrule"]
    for i, t in enumerate(ten): r.append(f"{t} & " + " & ".join(o(c[1], c[2], i) for c in cot) + r"\\")
    r += [r"\midrule", "Encounters used & " + " & ".join(f(n(c[3])) for c in cot) + r"\\", "Predicted correctly (\\%) & " + " & ".join(f(c[4], 1, 1) for c in cot) + r"\\",
          "\\quad with the coefficients of the first column (\\%) & " + " & ".join("" if c[5] is None else f(c[5], 1, 1) for c in cot) + r"\\", r"\bottomrule", r"\end{tabular}", ""]
    return "\n".join(r), b, bu


# ---- bang doi chieu
HANG = [("q_NE", "Entering flow, NE (veh/h)", 0, ("ti", 5)), ("q_SW", "Entering flow, SW (veh/h)", 0, ("ti", 5)), ("q_NW", "Entering flow, NW (veh/h)", 0, ("ti", 5)), ("q_SE", "Entering flow, SE (veh/h)", 0, ("ti", 5))] + \
       [("med_" + k, "Median time, " + t + " (s)", 1, None) for k, t in TEN_NHOM.items()] + \
       [("trai_truoc", r"Left turner first (\% of crossings)", 0, ("hieu", 5)), ("nguong", "Lead for even chances (s)", 2, ("hieu", .3)),
        ("phanh_med", "Braking of those who yield (m/s$^2$)", 2, ("ti", 25)), ("phanh_dung", r"\quad of these, stopped (\%)", 1, ("hieu", 5)), ("vc_med", r"\quad speed at the crossing point (m/s)", 1, ("ti", 25)),
        ("trai_dung_pct", r"Left turners standing for $\ge1$~s (\%)", 0, ("hieu", 10)), ("xe_nut", "Vehicles in the box", 1, ("ti", 15)),
        ("xa10_LVL", "Entering in 10~s of green, LVL arm", 1, ("ti", 15)), ("xa10_NW", r"\quad NW", 1, ("ti", 15)), ("xa10_SE", r"\quad SE", 1, ("ti", 15)),
        ("khe_1", r"Left turners within 1~s of an opposing one (\%)", 0, ("hieu", 10)), ("chong", "Pairs of overlapping bodies per hour", 0, None), ("xoa", "Vehicles removed or teleported per hour", 1, None)]


def lech(a, b, kieu):
    return 100 * (a / b - 1) if kieu == "ti" else a - b


def cham_gio(m, r):
    """Tieu chi: {ten: (dat?, tri so)} cho mot mo hinh ``m`` so voi video ``r``."""
    o = {}
    for k, t, d, tc in HANG:
        if tc: x = lech(m[k], r[k], tc[0]); o[k] = (abs(x) <= tc[1] + 1e-9, x)
    for loai, muc in (("med", 15), ("tb", 15), ("p85", 25)):
        x = np.mean([abs(100 * (m[f"{loai}_{k}"] / r[f"{loai}_{k}"] - 1)) for k in TEN_NHOM if r["n_" + k] >= 100]); o[loai] = (x <= muc, x)
    return o


def bang_doi_chieu(KQ1, KQ2, cot, cot2=None):
    """cot, cot2: [(khoa trong KQ, ten cot)] cho gio 1 va gio 2 (cot2 None: nhu gio 1); so nghieng = ngoai tieu chi."""
    cot2 = cot2 or cot; H = ((1, KQ1, cot), (2, KQ2, cot2)); C = {(h, c): cham_gio(K[c], K["video"]) for h, K, ct in H if K for c, _ in ct if c in K}
    a, b = len(cot) + 1, len(cot2) + 1; r = [r"\begin{tabular}{@{}l" + "r" * a + "@{\\hspace{8pt}}" + "r" * b + "l@{}}", r"\toprule",
                          f" & \\multicolumn{{{a}}}{{c}}{{Hour 1 (calibration)}} & \\multicolumn{{{b}}}{{c}}{{Hour 2 (held out)}} & \\\\", f"\\cmidrule(lr){{2-{a+1}}}\\cmidrule(lr){{{a+2}-{a+b+1}}}",
                          "Measure & " + " & & ".join("Video & " + " & ".join(t for _, t in ct) for _, _, ct in H).replace(" & & ", " & ") + r" & Criterion\\", r"\midrule"]
    def o(h, K, c, k, d):
        if not K or c not in K or K[c].get(k) is None: return "--"
        s = f(K[c][k], d); z = C.get((h, c), {}).get(k); return s if z is None or z[0] else f"\\textit{{{s}}}"
    for k, t, d, tc in HANG:
        if k in ("med_LVL_T", "trai_truoc", "xe_nut"): r.append(r"\addlinespace")
        r.append(t + " & " + " & ".join(o(h, K, c, k, d) for h, K, ct in H for c in ["video"] + [c for c, _ in ct]) + " & " + ("" if not tc else f"$\\pm${tc[1]:g}" + (r"\%" if tc[0] == "ti" else " s" if k == "nguong" else " points")) + r"\\")
        if k == "med_SE_L":
            for loai, ten, muc in (("med", "Mean error of the medians (\\%)", 15), ("tb", "\\quad of the mean times (\\%)", 15), ("p85", "\\quad of the 85th percentiles (\\%)", 25)):
                g = lambda h, c: (lambda z: "--" if z is None else (f(z[1], 0) if z[0] else f"\\textit{{{f(z[1], 0)}}}"))(C.get((h, c), {}).get(loai))
                r.append(ten + "".join(" & & " + " & ".join(g(h, c) for c, _ in ct) for h, _, ct in H) + f" & $\\le${muc}\\%\\\\")
    m_ = lambda h, c: (lambda z: "--" if not z else f"{sum(v[0] for v in z.values())} of {len(z)}")(C.get((h, c)))
    r += [r"\midrule", "Criteria met" + "".join(" & & " + " & ".join(m_(h, c) for c, _ in ct) for h, _, ct in H) + r" & \\", r"\bottomrule", r"\end{tabular}", ""]
    return "\n".join(r), C


# ---- so do them tren video gio 1 (cac cau trong muc "What the trajectories show")
def _vet(X, ids, W):
    D = X["D"]; D = D[D.cid.isin(ids)]; r = {}
    for c, g in D.groupby("cid", sort=False):
        t = g.t.values; m = (t >= W.tin[c] - .2) & (t <= W.tout[c] + .2); r[c] = (t[m][::2], g[["x", "y"]].values[m][::2])
    return r


def cap_gap(X, A, B, cua=6.0, nguong=0.9):
    """Cap (i thuoc A, j thuoc B) di qua cung mot diem trong ``cua`` giay: (ti, tj)."""
    from scipy.spatial import cKDTree
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna()]; A, B = [i for i in A if i in W.index], [j for j in B if j in W.index]; VA, VB = _vet(X, A, W), _vet(X, B, W); r = []
    B = np.array(B); bi, bo = W.tin[B].values if len(B) else np.array([]), W.tout[B].values if len(B) else np.array([])
    for i in A:
        t, P = VA[i]
        if len(t) < 3 or not len(B): continue
        for j in B[(bo > W.tin[i] - cua) & (bi < W.tout[i] + cua)]:
            tq, R = VB[j]
            if len(tq) < 3 or i == j: continue
            d, q = cKDTree(R).query(P, distance_upper_bound=nguong); z = np.flatnonzero(np.isfinite(d))
            if len(z) and abs(t[z[0]] - tq[q[z[0]]]) <= cua: r.append((i, j, t[z[0]], tq[q[z[0]]]))
    return pd.DataFrame(r, columns=["i", "j", "ti", "tj"])


def ton_truoc(X):
    """Xe LVL con trong nut luc NW xanh, va xe SE/LVL tuong tu: ai di truoc khi gap xe cua pha moi (vao trong 15 s dau)."""
    W = LT.bang(X); n = k = 0
    for cu, moi in ((("NE", "SW"), ("NW",)), (("NW",), ("SE",)), (("SE",), ("NE", "SW"))):
        pha = {"NW": "NW", "SE": "SE", "NE": "LVL"}[moi[0]]
        for o in X["ON"][pha]:
            if not 5 < o < X["L"] - 20: continue
            A = W.index[W.arm.isin(cu) & W.move.isin(list("TLU")) & (W.tin <= o) & (W.tout > o)] if cu != ("NW",) else W.index[W.arm.isin(cu) & (W.move == "T") & (W.tin <= o) & (W.tout > o)]
            B = W.index[W.arm.isin(moi) & W.move.isin(list("TL")) & (W.tin >= o - 1) & (W.tin < o + 15)]
            C = cap_gap(X, A, B); n += len(C); k += int((C.ti < C.tj).sum())
    return k, n


def trai_doi(X, hai=("NE", "SW")):
    """Cap xe re trai tu hai nhanh doi dien cung o trong nut; so cap co hai vet cat nhau."""
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna() & (W.move == "L")]; A, B = W[W.arm == hai[0]], W[W.arm == hai[1]]; V = _vet(X, list(A.index) + list(B.index), W); n = k = 0
    for i in A.index:
        for j in B.index[(B.tin.values < A.tout[i]) & (B.tout.values > A.tin[i])]:
            n += 1; P, R = V[i][1], V[j][1]
            if len(P) > 2 and len(R) > 2 and Q._giao(P, R) is not None: k += 1
    return k, n


def truong(Xs, F, FU, so):
    """Cac con so con lai cua muc 5.4."""
    a = [ton_truoc(X) for X in Xs]; k, n = np.sum(a, 0); so.dat(TnLeftover=f(n), TLeftoverShare=f(k / n, 0, 1))
    a = [trai_doi(X) for X in Xs]; k, n = np.sum(a, 0); so.dat(TnCross=f(k), TnOppLeft=f(n))
    Gc = pd.concat([F[F.k == q].assign(wm=lambda z: np.clip(np.minimum(z.ti, z.tj) - 3.5 - z.i.map(LT.bang(X).tin), 0, 30), wf=lambda z: np.clip(np.minimum(z.ti, z.tj) - 3.5 - z.j.map(LT.bang(X).tin), 0, 30)) for q, X in zip(sorted(F.k.unique()), Xs)])
    bw, sw, _ = LT.khop(Gc, LT.COT + ["wm", "wf"]); so.dat(TWaitTen=f(abs(10 * bw[8] / bw[1]), 1), TWaitCoef=f(bw[8], 3), TWaitSe=f(sw[8], 3))
    bu, su, du = LT.khop(FU, ["lead", "cm", "cf"]); b0, _, _ = LT.khop(FU, ["lead"], 0); so.dat(TLeadHalfU=f(-b0[0] / b0[1], 1), TUfirst=f(100 * FU.y.mean(), 0))
    b, _, _ = LT.khop(F); G = F[F[LT.COT].notna().all(axis=1)].copy(); G["p"] = LT.doan(F, b)[0]
    ON = {q: np.asarray(X["ON"]["LVL"]) for q, X in zip(sorted(F.k.unique()), Xs)}; G["g"] = [t - ON[q][max(0, np.searchsorted(ON[q], t) - 1)] for t, q in zip(np.minimum(G.ti, G.tj), G.k)]
    z = G[(G.g >= 0) & (G.g < 70)].groupby((G.g // 10).astype(int)).agg(n=("y", "size"), y=("y", "mean"), p=("p", "mean")); z = z[z.n >= 200]; so.dat(TCalMax=f(100 * (z.y - z.p).abs().max(), 1))
    # xe re trai LVL co nhuong: co luc nao cham hon 1 m/s
    cham = tong = 0
    for q, X in zip(sorted(F.k.unique()), Xs):
        W = LT.bang(X); ids = F[(F.k == q) & (F.y == 0)].i.unique(); D = X["D"]; D = D[D.cid.isin(ids)]; m = (D.t.values >= D.cid.map(W.tin).values) & (D.t.values <= D.cid.map(W.tout).values)
        v = D[m].groupby("cid").v.apply(lambda s: s.abs().min()); cham += int((v < 1).sum()); tong += len(v)
    so.dat(TLeftSlow=f(cham / tong, 0, 1))
    # dong hoc
    tb = {(c, m): [] for c in ("MC", "CAR") for m in "TLU"}
    for X in Xs:
        W = LT.bang(X); W = W[W.tt.notna() & W.arm.isin(["NE", "SW"])]
        for (c, m), l in tb.items(): x = W[(W.cls == c) & (W.move == m)]; l += (x.quang / x.tt).dropna().tolist()
    q85 = lambda c, m: f(np.quantile(tb[c, m], .85), 1); so.dat(TvThr=q85("MC", "T"), TvLeft=q85("MC", "L"), TvU=q85("MC", "U"), TvThrCar=q85("CAR", "T"))
    for c, ten in (("MC", "TaMc"), ("CAR", "TaCar")):
        g = [v for X in Xs for a in ("NE", "SW") for _, v in Q.khoi_dong(X, a, c)[1]]; so.dat(**{ten: f(np.median([v[6] / 3.0 for v in g]), 1), "Tn" + ten[1:]: f(len(g))})
    return z


# ---- bang tham so
def lay(d, *p):
    for k in p:
        if not isinstance(d, dict) or k not in d: return None
        d = d[k]
    return d


THAM = [  # (ky hieu, y nghia, khoa trong KG (tim_kiem3) hoac None, so le, gia tri tren video)
    ("rule", None, None, None, None),
    (r"$h$", "Horizon within which pairs are settled (s)", "tam", 1, None),
    (r"$b_y$", "Braking above which the order is reversed (m/s$^2$)", "b_max", 1, None),
    (r"$\tau_{\text{clear}}$", "Stand in a zone that is still accepted (s)", "thoang", 2, None),
    (r"$\kappa$", "Slope for all other pairs (s$^{-1}$)", "doc", 1, None),
    (r"$\mu$", "Handicap of right turners and U-turners (s)", "phu", 2, None),
    (r"$b_e$", "Early braking of the vehicle that gives way (m/s$^2$)", "som", 2, "TYieldMed"),
    (r"$r_e$", "Lowest speed as a share of the steady speed", "lan", 2, None),
    (r"$t_f$", "Gap after the first vehicle, MC / car (s)", ("theo_mc", "theo_oto"), 2, None),
    (r"$m_z$", "Margin of the conflict zones, MC / car (m)", ("le_mc", "le_oto"), 2, None),
    ("veh", None, None, None, None),
    (r"$a$", "Acceleration, MC / car (m/s$^2$)", ("a_mc", "a_car"), 2, "a"),
    (r"$b$", "Comfortable braking, MC / car (m/s$^2$)", ("b_mc", "b_car"), 2, None),
    (r"$T$", "Time headway, MC / car (s)", ("T_mc", "T_car"), 2, None),
    (r"$a_{\text{lat}}$", "Lateral acceleration on curves, MC / car (m/s$^2$)", ("la_mc", "la_car"), 2, None),
    (r"$v_{\text{box}}$", "Speed limit in the box, LVL / HDT (km/h)", ("v_lvl", "v_hdt"), 1, None),
    (r"", "Smallest gap in a standing / moving queue (m)", ("khe_dung", "khe_lan"), 2, None),
    (r"$t_r,\ \rho$", "Reaction of the front row (s), share of it further back", ("phan_ung", "sau"), 2, "t_r"),
    (r"$t_h$", "Free headway needed for the start (s)", "khe_xa", 2, None)]


def bang_tham_so(g, KG, so, video):
    """g: gen cua bo da khoa ({khoa: gia tri}); KG: bang gen cua tim_kiem3; video: {ten: chuoi}."""
    r = [r"\begin{tabular}{@{}llccc@{}}", r"\toprule", r"Parameter & Meaning & Video & Range & Calibrated\\", r"\midrule"]
    s = lambda x, d: f(x, d)
    for ky, y, k, d, v in THAM:
        if y is None: r.append((r"\midrule" + "\n" if ky == "veh" else "") + r"\multicolumn{5}{@{}l}{\emph{" + ("Order of crossing and giving way" if ky == "rule" else "Motion") + r"}}\\"); continue
        ks = (k,) if isinstance(k, str) else k; pv = [KG[q][2] for q in ks]
        khoang = " / ".join(f"{s(a, 1 if d < 2 else 2)}--{s(b, 1 if d < 2 else 2)}" for a, b in dict.fromkeys(pv)) if len(set(pv)) > 1 else f"{s(pv[0][0], 1 if d < 2 else 2)}--{s(pv[0][1], 1 if d < 2 else 2)}"
        r.append(f"{ky} & {y} & {video.get(v, '') if v else ''} & {khoang} & {' / '.join(s(g[q], d) for q in ks)}" + r"\\")
    return "\n".join(r + [r"\bottomrule", r"\end{tabular}", ""])


def bang_loai_xe(bo, macdinh, ty_le):
    """Bang tham so tung loai xe; dau \\dag: da hieu chinh."""
    r = [r"\begin{tabular}{@{}lccccccccc@{}}", r"\toprule", r"Class & Share (\%) & $L\times W$ (m) & $v_0 \pm \sigma$ (km/h) & $T$ (s) & $s_0$ (m) & $a$ ($\text{m/s}^2$) & $b$ ($\text{m/s}^2$) & $R_{\min}$ (m) & $a_{\text{lat}}$ ($\text{m/s}^2$) \\", r"\midrule"]
    for k, ten, c in (("motorbike", "Motorcycle (MC)", "MC"), ("car", "Passenger car", "CAR"), ("heavy", r"Heavy vehicle (HV)$^{\mathrm{a}}$", "HV")):
        v = dict(macdinh[k], **(bo.get("vehicle", {}).get(k) or {})); ch = bo.get("vehicle", {}).get(k) or {}; d = lambda q, n: f(v[q], n) + (r"$^\dagger$" if q in ch and k != "heavy" else "")
        r.append(f"{ten} & {f(ty_le[c], 1, 1)} & ${v['length']:.2f}\\times {v['width']:.2f}$ & ${v['speed_mean']:.1f}\\pm {v['speed_sd']:.1f}$ & {d('headway', 2)} & {d('gap', 2)} & {d('accel', 2)} & {d('decel', 2)} & {f(v['min_turn_radius'], 1) if v.get('min_turn_radius') else '6.0' if k == 'car' else '--'} & {d('lat_accel', 2)}" + r"\\")
    hv = dict(macdinh["heavy"], **(bo.get("vehicle", {}).get("heavy") or {})); wb = hv["length"] - hv["front_overhang"] - hv["rear_overhang"]
    return "\n".join(r + [r"\bottomrule", r"\end{tabular}", r"\par\smallskip\noindent\raggedright\scriptsize", f"$^{{\\mathrm{{a}}}}$Front overhang {hv['front_overhang']:.2f}\\,m, wheelbase $W_b = {wb:.2f}$\\,m, rear overhang {hv['rear_overhang']:.2f}\\,m.", ""])


# ---- gia tri tu ket qua mo phong
TEN_CHU = {"LVL_T": "through vehicles on LVL", "LVL_L": "left turners on LVL", "LVL_U": "U-turners on LVL", "NW_T": "through vehicles from NW", "NW_L": "left turners from NW", "SE_T": "through vehicles from SE", "SE_L": "left turners from SE"}
CHU_TC = {"q_NE": "the flow from NE", "q_SW": "the flow from SW", "q_NW": "the flow from NW", "q_SE": "the flow from SE", "trai_truoc": "how often the left turner goes first", "nguong": "the lead at which it does so in half of the cases",
          "phanh_med": "the braking of those who give way", "phanh_dung": "the share of those who stop", "vc_med": "their speed at the crossing point", "trai_dung_pct": "the share of left turners that stand", "xe_nut": "the number of vehicles in the box",
          "xa10_LVL": "the start from LVL", "xa10_NW": "the start from NW", "xa10_SE": "the start from SE", "khe_1": "the share of close passes", "med": "the medians", "tb": "the mean traversal times", "p85": "the 85th percentiles"}


def noi(ds):
    return ds[0] if len(ds) == 1 else ", ".join(ds[:-1]) + " and " + ds[-1] if ds else ""


def gia_tri_mo_hinh(so, P, m, r):
    """Dat cac gia tri co tien to P cho mo hinh m so voi video r (cung gio)."""
    C = cham_gio(m, r); e = {k: 100 * (m["med_" + k] / r["med_" + k] - 1) for k in TEN_NHOM if r["n_" + k] >= 100}; k = max(e, key=lambda q: abs(e[q])); q = [100 * (m["q_" + a] / r["q_" + a] - 1) for a in Q.NHANH]
    so.dat(**{P + "FlowMaxAbs": f(max(map(abs, q)), 1), P + "MedMean": f(np.mean(np.abs(list(e.values()))), 0), P + "MedMaxAbs": f(abs(e[k]), 0), P + "MedMaxText": TEN_CHU[k], P + "PMean": f(C["p85"][1], 0), P + "MeanMean": f(C["tb"][1], 0),
              P + "First": f(m["trai_truoc"], 0), P + "Lead": f(m["nguong"], 2), P + "Brake": f(m["phanh_med"], 2), P + "Vcross": f(m["vc_med"], 1), P + "Early": f(m["som_med"], 1), P + "Ton": f(m["ton"], 0), P + "StartNW": f(m["xa10_NW"], 0), P + "Stand": f(m["trai_dung_pct"], 0),
              P + "StandS": f(m["trai_dung_s"], 1), P + "MedLeft": f(m["med_LVL_L"], 1), P + "MedThr": f(m["med_LVL_T"], 1), P + "Close": f(m["khe_1"], 0), P + "Box": f(m["xe_nut"], 0), P + "nPass": f(sum(v[0] for v in C.values())), P + "nCriteria": f(len(C))})
    so[P + "FailText"] = noi([CHU_TC[a] for a, v in C.items() if not v[0]])
    return C


def gia_tri_video(so, P, r):
    so.dat(**{P + "First": f(r["trai_truoc"], 0), P + "Lead": f(r["nguong"], 2), P + "Brake": f(r["phanh_med"], 2), P + "Vcross": f(r["vc_med"], 1), P + "Early": f(r["som_med"], 1), P + "Ton": f(r["ton"], 0), P + "StartNW": f(r["xa10_NW"], 0), P + "Stand": f(r["trai_dung_pct"], 0),
              P + "StandS": f(r["trai_dung_s"], 1), P + "MedLeft": f(r["med_LVL_L"], 1), P + "MedLeftLvl": f(r["med_LVL_L"], 1), P + "MedThr": f(r["med_LVL_T"], 1), P + "Close": f(r["khe_1"], 0), P + "BoxAll": f(r["xe_nut"], 0), P + "BoxStand": f(r["xe_dung"], 1)})


def song(R, b, dt=1.5, lo=.1, hi=.9):
    """Tuong quan cua phan du logit (y - p) giua hai cap gap nhau cach nhau duoi ``dt`` giay: (khong chung xe, co chung mot xe).
    R: danh sach so lieu tho cua danh_gia.tho (mau, mau_ij); b: tam he so logit; chi cac cap co p trong lo..hi."""
    S = np.zeros((2, 2)); n = [0, 0]
    for r in R:
        M, I = np.array(r["mau"], float).reshape(-1, 8), np.array(r["mau_ij"], float).reshape(-1, 4); ok = np.isfinite(M).all(1); M, I = M[ok], I[ok]
        p = 1 / (1 + np.exp(-np.clip(b[0] + M[:, :7] @ np.asarray(b[1:]), -60, 60))); k = (p > lo) & (p < hi); e, I = (M[:, 7] - p)[k], I[k]
        for a in (0, 1):
            m = I[:, 0] == a; o = np.argsort(I[m, 3]); t, i, j, u = I[m, 3][o], I[m, 1][o], I[m, 2][o], e[m][o]; c = np.searchsorted(t, t + dt)
            for x in range(len(t)):
                y = np.arange(x + 1, c[x]); z = (i[y] == i[x]) | (j[y] == j[x])
                for g, w in ((0, ~z), (1, z)): S[g] += [u[x] * u[y[w]].sum(), .5 * (u[x] ** 2 * w.sum() + (u[y[w]] ** 2).sum())]; n[g] += int(w.sum())
    return S[0, 0] / S[0, 1], S[1, 0] / S[1, 1], n


def kiem_toan(teps):
    """Cong cac so kiem toan cua nhieu luot."""
    A = [DG.kho(t)["phu"]["audit"] for t in teps]; g = lambda k: [a.get(k) or 0 for a in A]
    return dict(n=len(A), steps=sum(g("vehicle_steps")), contacts=sum(g("contacts")), removed=sum(g("removed")), guard_hard=sum(g("guard_hard_stops")), move_hard=sum(g("movement_hard_stops")), lock=sum(1 for a in A if a.get("lock_at_s") is not None),
                stand_turn=max(g("longest_stand_turning_s")), stand_through=max(g("longest_stand_through_s")), red=sum(g("front_entries_on_red")) if "front_entries_on_red" in A[0] else None)


# ---- bang thi nghiem
BT = [("strict", "Strict priority"), ("nogroup", "No group"), ("noout", "No waiting outside"), ("noclear", "No clearing first")]


def _ket(m):
    return m.get("ket") is not None and np.isfinite(m["ket"])


def bang_thi_nghiem(ket, muc, so, chi, hien=None):
    """ket: {muc: json cua thi_nghiem.py}; muc: [(khoa, tieu de)]; chi: thi_nghiem.CHI. Dat cac gia tri X<Muc><BienThe><ChiSo>...; hien: cac muc in ra bang (None: tat ca)."""
    cot = [b for b in BT if any(b[0] in ket[m]["hieu"] and max(h["n"] for h in ket[m]["hieu"][b[0]].values()) > 1 for m, _ in muc if not hien or m in hien)]      # bien the ket o moi luot: khong co cot rieng
    dau = [r"\begin{tabular}{@{}lr" + "r" * len(cot) + "@{}}", r"\toprule", "Outcome & Model & " + " & ".join(t for _, t in cot) + r"\\"]
    s = lambda x, d: (("$+$" if x > 0 else "$-$") if float(f"{abs(x):.{d}f}") else "") + f"{abs(x):,.{d}f}"
    than = []
    for m, tieu in muc:
        r = []; K = ket[m]; r.append(r"\midrule" + "\n" + r"\multicolumn{" + str(2 + len(cot)) + r"}{@{}l}{\emph{" + tieu + r"}}\\")
        goc = K["tho"][K["goc"]]
        for k, ten, d in chi:
            o = []
            for b, _ in [c for c in BT if c in cot or c[0] in K["hieu"]]:
                h = K["hieu"].get(b); co = b in [c for c, _ in cot]
                if h is None or h[k]["n"] < 2:
                    if co: o.append("--")
                    continue
                h = h[k]; t = f"{s(h['tb'], d)} $\\pm$ {h['nua']:,.{d}f}"; ro = abs(h["tb"]) > h["nua"]
                if co: o.append(r"\textbf{" + t + "}" if ro else t)
                P = "X" + m + b.capitalize() + k.replace("_", "")
                so.dat(**{P + "Diff": s(h["tb"], d), P + "Abs": f(abs(h["tb"]), d), P + "Ci": f"{s(h['tb'] - h['nua'], d)} to {s(h['tb'] + h['nua'], d)}", P + "Ref": f(h["goc"], d), P + "New": f(h["moi"], d),
                          P + "Pct": f(abs(100 * h["tb"] / h["goc"]), 0) if h["goc"] else "--", P + "PctOfNew": f(abs(100 * h["tb"] / h["moi"]), 0) if h["moi"] else "--", P + "Ratio": f(h["moi"] / h["goc"], 1) if h["goc"] else "--"})
            v = [x[k] for x in goc.values() if x.get(k) is not None and not _ket(x)]; r.append(f"{ten} & {np.mean(v):,.{d}f} & " + " & ".join(o) + r"\\")
        dem = lambda D: f"{sum(map(_ket, D.values()))} of {len(D)}"
        r.append("Runs that locked & " + dem(goc) + " & " + " & ".join(dem(K["tho"][b]) if b in K["tho"] else "--" for b, _ in cot) + r"\\")
        if not hien or m in hien: than += r if not hien or len(hien) > 1 else [r"\midrule"] + r[1:]
    return "\n".join(dau + than + [r"\bottomrule", r"\end{tabular}", ""])
