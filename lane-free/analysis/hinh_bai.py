"""Cac hinh cua bai bao ve tu quy dao va tu ket qua mo phong. Goi trong phien co kernel.py cua sci-core-figure-style da nap (apply_figure_style, panel_letter, ...).
Mau: re trai cam, di thang xanh duong, re phai vang, quay dau xanh la; video den, mo hinh tim, uu tien tuyet doi do gach, SUMO xam (khong trung mau cua huong di)."""
import numpy as np, pandas as pd, matplotlib.pyplot as plt
import do_chi_so_tu_quy_dao as Q, luat_thu_tu as LT

TRAI, THANG, PHAI, QUAY = "#C85200", "#2268A6", "#C9A400", "#2E8B57"
MAU = {"video": "#1A1A1A", "mo_hinh": "#7A3E9D", "tuyet_doi": "#B02A30", "sumo": "#7D7D7D"}
KIEU = {"video": "-", "mo_hinh": (0, (5, 1.5)), "tuyet_doi": (0, (4, 1.2, 1, 1.2)), "sumo": (0, (1.2, 1.2))}
TEN = {"video": "Video", "mo_hinh": "Model", "tuyet_doi": "Strict priority", "sumo": "SUMO"}


def khoi_hang(X, arms=("NE", "SW"), pha="LVL", xa=30.0):
    """Xe dang dung luc bat xanh: (khoang cach tam xe toi vach, giay den luc lan banh)."""
    W = LT.bang(X); D = X["D"]; r = []
    for a in arms:
        ids = W.index[(W.arm == a) & (W.move != "R")]; d = D[D.cid.isin(ids)]
        for o in X["ON"][pha]:
            if o < 3 or o > X["L"] - 25: continue
            g0 = d[(d.t >= o - .3) & (d.t <= o + .3)]; s0 = Q.cuc_bo(g0[["x", "y"]].values, X["K"][a])[:, 0]; dung = g0[(g0.v.abs() < .4) & (s0 > -xa) & (s0 < 1.5)].cid.unique()
            z = d[d.cid.isin(dung) & (d.t >= o - .05) & (d.t <= o + 20)]
            for c, g in z.groupby("cid"):
                v = g.v.abs().values; t = g.t.values; k = np.flatnonzero(v > .7)
                if len(v) < 5: continue
                s = Q.cuc_bo(g[["x", "y"]].values[:1], X["K"][a])[0, 0]
                if len(k): r.append((-s, t[k[0]] - o))
    return pd.DataFrame(r, columns=["d", "t"])


def ty_le_lead(F, moc):
    q = F[F.lead.notna()]; k = np.digitize(q.lead, moc) - 1; r = []
    for i in range(len(moc) - 1):
        y = q.y.values[k == i]
        if len(y) >= 25: p = y.mean(); n = len(y); z = 1.96; m = (p + z * z / 2 / n) / (1 + z * z / n); h = z * np.sqrt(p * (1 - p) / n + z * z / 4 / n / n) / (1 + z * z / n); r.append(((moc[i] + moc[i + 1]) / 2, p, m - h, m + h, n))
    return np.array(r)


def ecdf(ax, x, **k):
    x = np.sort(np.asarray(x, float)); return ax.plot(np.r_[x[0], x], np.r_[0, np.arange(1, len(x) + 1) / len(x)] * 100, **k)[0]


def ve_order(F1, F2, YB, KH, tep, panel_letter):
    """(a) ty le trai di truoc theo lead, gio 1 va 2; (b) phanh khi nhuong; (c) lan banh theo khoang cach. YB, KH: {ten: du lieu}."""
    fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.45), layout="constrained", gridspec_kw=dict(width_ratios=[1.25, 1, 1])); moc = np.arange(-4.25, 4.5, .5)
    b, _, _ = LT.khop(F1); q = F1[F1[LT.COT].notna().all(axis=1)]; p, _ = LT.doan(F1, b); k = np.digitize(q.lead, moc) - 1
    xp = [((moc[i] + moc[i + 1]) / 2, p[k == i].mean()) for i in range(len(moc) - 1) if (k == i).sum() >= 25]; xp = np.array(xp)
    ax[0].plot(xp[:, 0], 100 * xp[:, 1], color=TRAI, lw=1.2, label="Logit (hour 1)")
    for F, fc, ten in ((F1, TRAI, "Hour 1"), (F2, "white", "Hour 2")):
        if F is None: continue
        r = ty_le_lead(F, moc); ax[0].errorbar(r[:, 0], 100 * r[:, 1], yerr=100 * np.abs(r[:, 2:4].T - r[:, 1]), fmt="o" if fc != "white" else "s", ms=4, mfc=fc, mec=TRAI, ecolor=TRAI, elinewidth=.7, lw=0, label=ten)
    ax[0].axvline(0, color="#9A9A9A", lw=.6, zorder=0); ax[0].axhline(0, color="#B02A30", lw=.8, ls=(0, (4, 1.5)), zorder=0); ax[0].text(3.9, 4, "Right of way", color="#B02A30", ha="right", va="bottom", fontsize=7)
    ax[0].set(xlabel="Lead of the left turner (s)", ylabel="Left turner first (%)", xlim=(-4.4, 4.4), ylim=(-4, 104), xticks=range(-4, 5, 2)); ax[0].legend(loc="upper left", handlelength=1.4)
    for t, y in YB.items(): ecdf(ax[1], np.clip(y, 0, 6), color=MAU[t], ls=KIEU[t], lw=1.3, label=TEN[t])
    ax[1].set(xlabel="Hardest braking (m/s²)", ylabel="Yielding vehicles (%)", xlim=(0, 5), ylim=(0, 102)); ax[1].legend(loc="lower right", handlelength=1.8)
    e = np.arange(0, 31, 5)
    for j, (t, d) in enumerate(KH.items()):
        k = np.digitize(d.d, e) - 1; z = [(e[i] + 2.5, *np.quantile(d.t.values[k == i], [.5, .25, .75])) for i in range(len(e) - 1) if (k == i).sum() >= 15]; z = np.array(z)
        ax[2].errorbar(z[:, 0] + (j - .5) * .7, z[:, 1], yerr=np.abs(z[:, 2:].T - z[:, 1]), fmt="o" if t == "video" else "^", ms=4, color=MAU[t], elinewidth=.8, lw=1, label=TEN[t])
    ax[2].set(xlabel="Distance to the stop line (m)", ylabel="Start after onset of green (s)", xlim=(0, 30), ylim=(0, None)); ax[2].legend(loc="upper left", handlelength=1.2)
    for a, l in zip(ax, "abc"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig


def ve_check(TT, XA, FL, tep, panel_letter):
    """TT: {ten: {'L': tt, 'T': tt}}; XA: {ten: (moc giay, xe/5 s/nhanh)}; FL: {ten: F} (bang cap co lead, y)."""
    fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.5), layout="constrained", gridspec_kw=dict(width_ratios=[1.15, 1, 1]))
    for t, d in TT.items():
        for m, c in (("T", THANG), ("L", TRAI)): ecdf(ax[0], np.clip(d[m], 0, 60), color=c, ls=KIEU[t], lw=1.6 if t == "video" else 1.2)
    ax[0].set(xlabel="Traversal time, LVL (s)", ylabel="Vehicles (%)", xlim=(3, 40), ylim=(0, 102))
    from matplotlib.lines import Line2D
    ax[0].legend(handles=[Line2D([], [], color="#444444", lw=1.6 if t == "video" else 1.2, ls=KIEU[t], label=TEN[t]) for t in TT] + [Line2D([], [], color=c, lw=3.5, label=n) for c, n in ((THANG, "Through"), (TRAI, "Left turn"))], loc="lower right", handlelength=2.2, borderaxespad=.2, labelspacing=.3)
    for t, (x, y) in XA.items(): ax[1].plot(x, y, color=MAU[t], ls=KIEU[t], lw=1.3, marker="o" if t == "video" else None, ms=2.8, label=TEN[t])
    ax[1].set(xlabel="Time since onset of green (s)", ylabel="Entering per arm and 5 s", ylim=(0, None)); ax[1].legend(loc="upper right", handlelength=1.8)
    moc = np.arange(-4.5, 5, 1.0)
    for t, F in FL.items():
        r = ty_le_lead(F, moc); ax[2].plot(r[:, 0], 100 * r[:, 1], color=MAU[t], ls=KIEU[t], lw=1.3, marker="o" if t == "video" else None, ms=2.8, label=TEN[t])
    ax[2].set(xlabel="Lead of the left turner (s)", ylabel="Left turner first (%)", xlim=(-4, 4), ylim=(-3, 103))
    for a, l in zip(ax, "abc"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig


def ve_check4(GL, TI, TT, FL, tau, tep, panel_letter):
    """(a) so xe re trai LVL o giua nut theo thoi gian sau xanh; (b) quang duong re trai di duoc sau vach; (c) thoi gian qua nut; (d) ty le re trai di truoc theo lead.
    GL, TI, TT, FL: {ten: du lieu}; tau: cac moc giay cua TI."""
    from matplotlib.lines import Line2D
    fig, ax = plt.subplots(1, 4, figsize=(7.2, 2.25), layout="constrained", gridspec_kw=dict(width_ratios=[1.05, 1, 1.1, 1])); moc = np.arange(5, 65, 5)
    kw = lambda t: dict(color=MAU[t], ls=KIEU[t], lw=1.3, marker="o" if t == "video" else None, ms=2.6)
    for t, y in GL.items(): ax[0].plot(moc, y, label=TEN[t], **kw(t))
    ax[0].set(xlabel="Time since onset of green (s)", ylabel="Left turners in the middle", ylim=(0, None), xticks=(0, 20, 40, 60)); ax[0].legend(loc="upper right", handlelength=1.8, fontsize=7)
    for t, y in TI.items(): ax[1].plot(tau, y, **kw(t))
    ax[1].set(xlabel="Time since stop line (s)", ylabel="Distance covered (m)", ylim=(0, None), xlim=(0, None))
    for t, d in TT.items():
        for m, c in (("T", THANG), ("L", TRAI)): ecdf(ax[2], np.clip(d[m], 0, 60), color=c, ls=KIEU[t], lw=1.5 if t == "video" else 1.2)
    ax[2].set(xlabel="Traversal time, LVL (s)", ylabel="Vehicles (%)", xlim=(3, 35), ylim=(0, 102)); ax[2].legend(handles=[Line2D([], [], color=c, lw=3, label=n) for c, n in ((THANG, "Through"), (TRAI, "Left turn"))], loc="lower right", handlelength=1, fontsize=7)
    mo = np.arange(-4.5, 5, 1.0)
    for t, F in FL.items(): r = ty_le_lead(F, mo); ax[3].plot(r[:, 0], 100 * r[:, 1], **kw(t))
    ax[3].set(xlabel="Lead of the left turner (s)", ylabel="Left turner first (%)", xlim=(-4, 4), ylim=(-3, 103), xticks=(-4, -2, 0, 2, 4))
    for a, l in zip(ax, "abcd"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig


DAI = {"MC": (1.9, .7), "CAR": (4.5, 1.7), "HV": (6.5, 2.45)}
MAU_HUONG = {"L": TRAI, "T": THANG, "R": PHAI, "U": QUAY}


GOC_W = np.radians(Q.XOAY_BEV); GOC_O = np.array(Q.GOC_BEV)


def bac(P):
    """Met BEV (truc y huong xuong) -> met huong dong, huong bac quanh tam nut."""
    d = np.asarray(P, float) - GOC_O; c, w = np.cos(GOC_W), np.sin(GOC_W); return np.c_[d[:, 0] * c + d[:, 1] * w, d[:, 0] * w - d[:, 1] * c]


def nen(ax, features, doi, hop):
    """Nen duong: mat duong, dai phan cach, vach dung (UTM -> met BEV -> dong/bac)."""
    for f in features:
        k = f["properties"]["kind"]
        if k in ("asphalt", "median"):
            p = bac(doi(np.array(f["geometry"]["coordinates"][0], float)[:, :2])); ax.fill(*p.T, color="#EDF1F2" if k == "asphalt" else "#A9B4BA", lw=0, zorder=0 if k == "asphalt" else 1.2)
    for f in features:
        if f["properties"]["kind"] == "stopline":
            p = bac(doi(np.array(f["geometry"]["coordinates"], float)[:, :2])); ax.plot(*p.T, color="#1F2B33", lw=1.1, zorder=1.6, solid_capstyle="butt")
    ax.set(xlim=hop[:2], ylim=hop[2:], aspect="equal"); ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values(): s.set(visible=True, color="#C9D1D5", lw=.6)


def than_xe(ax, X, t, z=3):
    """Ve moi xe tai giay t: hinh chu nhat theo loai, mau theo huong di; xe ngoai nut nhat hon. Tra ve so xe trong nut."""
    W = LT.bang(X); D = X["D"]; q = D[(D.t - t).abs() < .051].drop_duplicates("cid"); n = {"L": 0, "tat_ca": 0}
    for r in q.itertuples():
        if r.cid not in W.index: continue
        w = W.loc[r.cid]; mv = w.move if w.move in MAU_HUONG else None; trong = w.tin <= t and not (w.tout <= t); L, B = DAI[r.cls]; c, s = np.cos(r.h), np.sin(r.h)
        p = bac(np.array([[-L / 2, -B / 2], [L / 2, -B / 2], [L / 2, B / 2], [-L / 2, B / 2]]) @ np.array([[c, s], [-s, c]]) + [r.x, r.y])
        ax.fill(*p.T, facecolor=MAU_HUONG.get(mv, "#777777"), alpha=1.0 if trong else .35, lw=0, zorder=z if trong else 2); n["L"] += int(trong and mv == "L"); n["tat_ca"] += int(trong)
    return n


def ve_site(Xv, tv, Xm, tm, features, doi, tep, panel_letter, k=140, seed=1, hop=(-40, 40, -34, 34)):
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.42)); fig.subplots_adjust(left=.004, right=.996, top=.915, bottom=.085, wspace=.03)
    for a in ax: nen(a, features, doi, hop)
    W = LT.bang(Xv); W = W[W.tt.notna() & (W.tin > 0) & (W.tout < Xv["L"])]; r = np.random.default_rng(seed); D = Xv["D"]
    for mv in "TRLU":
        for arm in Q.NHANH:
            i = W.index[(W.arm == arm) & (W.move == mv)].values
            if not len(i): continue
            i = r.choice(i, min(len(i), k if mv in "TL" else k // 3), replace=False); g = D[D.cid.isin(i)]
            for c, x in g.groupby("cid"):
                m = (x.t.values >= W.tin[c] - 1) & (x.t.values <= W.tout[c] + 1); ax[0].plot(*bac(x[["x", "y"]].values[m]).T, color=MAU_HUONG[mv], lw=.35, alpha=.35, zorder=2, rasterized=True)
    for ten, (x, y) in {"NE": (35, 30), "SW": (-35, -30), "SE": (36, -24), "NW": (-36, 26)}.items(): ax[0].text(x, y, ten, fontweight="bold", ha="center", va="center", zorder=6, fontsize=7.5)
    ax[0].plot([-10, 10], [-31, -31], color="#1F2B33", lw=1.4, solid_capstyle="butt", zorder=6); ax[0].text(0, -30, "20 m", ha="center", va="bottom", fontsize=7, zorder=6)
    ax[0].annotate("", xy=(-3, 32.5), xytext=(-3, 26), zorder=6, arrowprops=dict(arrowstyle="-|>", color="#1F2B33", lw=1, mutation_scale=8, shrinkA=0, shrinkB=0)); ax[0].text(-1, 30.5, "N", va="center", fontsize=7, zorder=6)
    nv, nm = than_xe(ax[1], Xv, tv), than_xe(ax[2], Xm, tm)
    for a, l, t in zip(ax, "abc", ("Observed paths", "Video", "Model at the same moment")): a.set_title(t, fontsize=8, loc="left", pad=3, x=.055); panel_letter(a, l, dx=.0, dy=1.015)
    fig.legend(handles=[Patch(color=TRAI, label="Left turn"), Patch(color=THANG, label="Through"), Patch(color=PHAI, label="Right turn"), Patch(color=QUAY, label="U-turn"), Line2D([], [], color="#1F2B33", lw=1.1, label="Stop line")], loc="lower center", ncol=5, frameon=False, fontsize=7, handlelength=1.3, columnspacing=1.6, borderaxespad=.1)
    fig.savefig(tep, dpi=400); return fig, nv, nm


def ve_thi_nghiem(tho, video, cot, chi, tep, panel_letter):
    """Moi o mot chi so, moi cot mot bien the: cham = mot luot (doan, seed), vach = trung binh, duong mo noi cac luot cung doan va seed; net dut = video.
    tho: {bien the: {(khoa luot): {chi so: gia tri}}}; video: {chi so: gia tri}; cot: [(khoa, ten)]; chi: [(khoa, ten truc)]."""
    fig, ax = plt.subplots(1, len(chi), figsize=(7.2, 2.7), layout="constrained")
    ket = lambda m: m.get("ket") is not None and np.isfinite(m["ket"]); goc_tho = tho           # luot ket: dem, khong ve
    tho = {b: {u: m for u, m in d.items() if not ket(m)} for b, d in tho.items()}
    cot = [(b, ten + (f"\n({sum(map(ket, goc_tho[b].values()))} of {len(goc_tho[b])} runs locked)" if any(map(ket, goc_tho[b].values())) else "")) for b, ten in cot]
    for a, (k, ten) in zip(np.atleast_1d(ax), chi):
        goc = tho[cot[0][0]]; q = sorted(goc); lech = np.linspace(-.22, .22, len(q)) if len(q) > 1 else [0.0]
        for u, dx in zip(q, lech):
            y = [tho[b].get(u, {}).get(k) for b, _ in cot]; x = [i + dx for i, v in enumerate(y) if v is not None]; a.plot(x, [v for v in y if v is not None], color="#B9C3C8", lw=.5, zorder=1)
            for i, v in enumerate(y):
                if v is not None: a.plot(i + dx, v, "o", ms=2.6, color=MAU["mo_hinh"] if i == 0 else MAU["tuyet_doi"] if cot[i][0] == "strict" else "#7A8790", zorder=2)
        for i, (b, _) in enumerate(cot):
            v = [m[k] for m in tho[b].values() if m.get(k) is not None]
            if v: a.plot([i - .32, i + .32], [np.mean(v)] * 2, color="#1A1A1A", lw=1.6, solid_capstyle="butt", zorder=3)
        if video.get(k) is not None: a.axhline(video[k], color="#1A1A1A", lw=.9, ls=(0, (4, 2)), zorder=0)
        a.set_xticks(range(len(cot)), [t for _, t in cot], rotation=38, ha="right", rotation_mode="anchor"); a.set(ylabel=ten, xlim=(-.6, len(cot) - .4)); a.set_ylim(0, None)
    for a, l in zip(np.atleast_1d(ax), "abcdef"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig


def ve_uu_tien(B, video, uoc_luong, tep, panel_letter, S=None):
    """Muc nhuong uu tien: truc hoanh = lead can co de xe re trai di truoc trong mot nua so lan (giay). B: bang co cot lead, luot va cac chi so;
    S: bang cung cot cua cac luot uu tien tuyet doi (khong ket), ve o mep trai."""
    O = [(("med_LVL_L", TRAI, "Left turn"), ("med_LVL_T", THANG, "Through"), "Median time, LVL (s)"), (("trai_dung_s", TRAI, None), None, "Standing per left turner (s)"),
         (("ton", "#4A4A4A", None), None, "Left in box at next green"), (("khe_1", TRAI, None), None, "Left turners within 1 s\nof opposing vehicle (%)")]
    fig, ax = plt.subplots(1, 4, figsize=(7.2, 2.05), layout="constrained"); x0 = B["lead"].max() + 1.1; muc = sorted(B["lead"].unique())
    for a, (u, w, ten) in zip(ax, O):
        for z in (u, w):
            if z is None: continue
            k, mau, nhan = z; g = B.groupby("lead")[k]; a.plot(B["lead"], B[k], "o", ms=2.2, color=mau, alpha=.45, mew=0); a.plot(g.mean().index, g.mean().values, color=mau, lw=1.3, marker="o", ms=3.4, label=nhan)
            if S is not None and len(S): a.plot([x0] * len(S), S[k], "o", ms=2.2, color=mau, alpha=.45, mew=0); a.plot([x0], [S[k].mean()], marker="s", ms=4.2, color=mau, mfc="white", mew=1.2)
            if video.get(k) is not None: a.axhline(video[k], color=mau, lw=.9, ls=(0, (4, 2)), zorder=0)
        a.axvline(uoc_luong, color="#9A9A9A", lw=.8, zorder=0); a.set(ylabel=ten); a.set_ylim(0, None); a.set_xlim(x0 + .45, min(muc) - .3)
        a.set_xticks([x0] + [m for m in range(int(np.ceil(min(muc))), int(max(muc)) + 1)], ["strict"] + [str(m) for m in range(int(np.ceil(min(muc))), int(max(muc)) + 1)])
        if w is not None: a.legend(loc="upper right", handlelength=1.4)
    fig.supxlabel("Lead at which half of the left turners go first (s)", fontsize=plt.rcParams["axes.labelsize"])
    for a, l in zip(ax, "abcd"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig
