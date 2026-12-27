"""Bang, hinh va gia tri cua ban sua 27/12 (sau phan bien): bang quy tac co moc so sanh, bang tieu chi rut gon, bang thi nghiem co cot video,
hinh thu tu (cap that va cap khong he gap nhau), hinh muc uu tien theo lead do duoc va thi nghiem nang luc."""
import glob, json, os, re, sys
import numpy as np, pandas as pd, matplotlib.pyplot as plt
from scipy import stats
from scipy.special import expit
import luat_thu_tu as LT, do_chi_so_tu_quy_dao as Q, danh_gia as DG, chi_so_nhin as CS, bai_so_lieu as BL, gia_tri_v4 as GV, hinh_bai as HB, thi_nghiem as TN
import kiem_pb as PB

COT = LT.COT; f = BL.f; G1, G2 = PB.G1, PB.G2


class SoV5:
    """kho gia tri ghi ra values_v5.tex"""
    def __init__(s): s.d = {}
    def dat(s, **k): s.d.update({a: str(b) for a, b in k.items()})
    def ghi(s, bai):
        with open(bai + '/values_v5.tex', 'w', encoding='utf-8') as g:
            g.write('% Gia tri cua ban sua 27/12, tinh bang bang_v5.py; ghi de len cac tep gia tri truoc.\n' + ''.join(f'\\setval{{{a}}}{{{b}}}\n' for a, b in s.d.items()))


def cham_cap(F, b=None, cot=COT):
    """ty le dung cua cac quy tac tren mot bang cap: uu tien, toi truoc, chi lead (khop rieng), du bien (khop rieng), du bien voi he so b"""
    u = PB.ok(F); bb, _, d = LT.khop(u, phat=0.0 if len(u) > 1000 else 1e-4); bl, _, dl = LT.khop(u, ['lead']); r = dict(n=len(u), luat=100 * (1 - u.y.mean()), toi=100 * ((u.lead > 0) == (u.y > .5)).mean(), lead=100 * dl, du=100 * d, nguong=-bl[0] / bl[1])
    if b is not None: p, y = LT.doan(u, b); r['b'] = PB.dung(p, y)
    return r


def quy_tac(ns, so, bai):
    """Bang 3: he so va ty le dung; F co cot ck de gop sai so chuan theo chu ky."""
    Fa, Fb, FH, FU, X1, X2 = [ns[k] for k in ('Fa', 'Fb', 'FHa', 'FUa', 'X1', 'X2')]; ck = lambda F, X: LT.gan_ck(F, X)
    A, H, U, B = ck(Fa, X1), ck(FH, X1), ck(FU, X1), ck(Fb, X2); D = {}
    for n, F in (('A', A), ('H', H), ('U', U), ('B', B)):                     # cung cach khop nhu bang cu (va nhu he so da dua vao mo phong)
        q = F[F[COT].notna().all(axis=1)]
        if n in 'HU': full, fs, dg = BL.khop_rieng(F)
        else: full, _, dg = LT.khop(q); fs = LT.se_cum(q, full)
        D[n] = (full, fs, q, dg)
    M, cum = [], []
    for k, v in enumerate(G1, 1):
        on = np.asarray(X1[k]['ON']['LVL'], float)
        for t in sorted(glob.glob(f"{ns['C4']}/full_{v}_*.npz.tho.json")):
            r = json.load(open(t)); a = np.array(r['mau'], float).reshape(-1, 8); M.append(a); cum += [f'{t}|{int(c)}' for c in np.searchsorted(on, np.array([z[3] for z in r['mau_ij']], float))]
    FM = pd.DataFrame(np.concatenate(M), columns=COT + ['y']); FM['ck'] = pd.factorize(np.array(cum))[0]; FM = FM[FM.notna().all(axis=1)]; bm, _, dm = LT.khop(FM); D['M'] = (bm, LT.se_cum(FM, bm), FM, dm)
    b1 = D['A'][0]; r_ = {n: dict(cham_cap(D[n][2], b1), du=100 * D[n][3]) for n in D}; so.dat(QBtLo=f(min(D[n][0][1] for n in 'AHUB'), 1), QBtHi=f(max(D[n][0][1] for n in 'AHUB'), 1)); qa, qb = PB.quyet_dinh(Fa), PB.quyet_dinh(Fb); ka, kb_ = cham_cap(qa, b1), cham_cap(qb, b1)
    ten = ["Constant $\\beta_0$", "Lead in arrival time $\\beta_t$ (s$^{-1}$)", "Turning vehicle is a car $\\beta_c$", "Through vehicle is a car $\\gamma_c$", "Turning vehicle slower than 1~m/s $\\beta_s$", "Through vehicle slower than 1~m/s $\\gamma_s$", "Another turning vehicle just ahead $\\beta_g$", "Another through vehicle just ahead $\\gamma_g$"]
    o = lambda z, i: f"{f(z[0][i], 2)} ({z[1][i]:.2f})" if np.isfinite(z[0][i]) else "--"; ds = ['A', 'H', 'U', 'B', 'M']; g = lambda k, bo=(): " & ".join("" if n in bo else f(r_[n][k], 1) for n in ds)
    r = [r"\begin{tabular}{@{}lccccc@{}}", r"\toprule", r" & \multicolumn{3}{c}{Video, hour 1} & Video, hour 2 & Model, hour 1\\", r"\cmidrule(lr){2-4}\cmidrule(lr){5-5}\cmidrule(lr){6-6}", r" & Left turns, LVL & Left turns, HDT & U-turns, LVL & Left turns, LVL & Left turns, LVL\\", r"\midrule"]
    r += [f"{t} & " + " & ".join(o(D[n], i) for n in ds) + r"\\" for i, t in enumerate(ten)]
    r += [r"\midrule", "Encounters used & " + " & ".join(f(r_[n]['n']) for n in ds) + r"\\", "Lead for even chances, lead only (s) & " + " & ".join(f(r_[n]['nguong'], 2) for n in ds) + r"\\", r"\multicolumn{6}{@{}l}{Outcomes predicted correctly (\%)}\\",
          r"\quad the through vehicle always goes first & " + g('luat') + r"\\", r"\quad whoever would arrive first goes first & " + g('toi') + r"\\", r"\quad lead as the only variable & " + g('lead') + r"\\", r"\quad all terms & " + g('du') + r"\\",
          r"\quad all terms, first column's coefficients & " + g('b', ('A', 'M')) + r"\\", r"\bottomrule", r"\end{tabular}", ""]
    NG_VIDEO.update({1: r_['A']['nguong'], 2: r_['B']['nguong']}); open(bai + '/tab_logit.tex', 'w', encoding='utf-8').write("\n".join(r)); w = lambda i: abs(b1[i] / b1[1])
    so.dat(TnPairsUAll=f(len(FU)), QnLeft=f(PB.ok(Fa).groupby('k').i.nunique().sum()), QnThr=f(PB.ok(Fa).groupby('k').j.nunique().sum()), QPureHdt=f(r_['H']['toi'], 1), QFirstHdt=f(100 - r_['H']['luat'], 0), QHalfHdt=f(r_['H']['nguong'], 2), QHalfU=f(r_['U']['nguong'], 2),
           QWorthCarL=f(w(2), 1), QWorthCarT=f(w(3), 1), QWorthSlow=f(w(5), 1), QAdjN=f(ka['n']), QAdjFull=f(ka['b'], 1), QAdjLead=f(ka['lead'], 1), QAdjLaw=f(ka['luat'], 1), HAdjFull=f(kb_['b'], 1), HAdjLaw=f(kb_['luat'], 1))
    return D, r_, ka, kb_


HANG5 = [h for h in BL.HANG if h[0] not in ('med_LVL_U', 'med_NW_T', 'med_NW_L', 'med_SE_T', 'med_SE_L')]
LE = {'dung0': 1, 'giat85': 2, 'e_tien': 1, 'khe_1': 0, 'phanh_med': 2}      # so chu so thap phan cua cac dong sat nguong


NG_VIDEO = {}


def bang_tieu_chi(G, bai, cot=(('full', 'Model'), ('sumo', 'SUMO')), gio=(1, 2)):
    K = G.KQ; C = {(c, h): G.cham(c, h) for h in gio for c, _ in cot}; n = len(cot) + 1
    for h in gio:
        K[f"video{h}"]["nguong"] = NG_VIDEO.get(h, K[f"video{h}"]["nguong"])                    # gia tri chua lam tron (0,625 o gio 2)
        for c, _ in cot: K[f"{c}{h}"].update(CS.so_them(K[f"{c}{h}"], K[f"video{h}"]))
    r = [r"\begin{tabular}{@{}l" + ("r" * n + "@{\\hspace{12pt}}") * len(gio) + "l@{}}", r"\toprule", r" & \multicolumn{3}{c}{Hour 1 (calibration)} & \multicolumn{3}{c}{Hour 2 (test)} & \\", r"\cmidrule(lr){2-4}\cmidrule(lr){5-7}", "Measure & " + " & ".join("Video & " + " & ".join(t for _, t in cot) for _ in gio) + r" & Criterion\\", r"\midrule"]
    def o(c, h, k, d):
        m = K.get(f"{c}{h}")
        if not m or m.get(k) is None: return "--"
        z = C.get((c, h), {}).get(k); t = f(m[k], d); return t if z is None or z[0] else f"\\textit{{{t}}}"
    ng = lambda k, tc: "" if not tc else (f"$\\le${tc[1]:g}" + (r"\%" if k != "e_con" else " veh.")) if tc[0] == "tran" else f"$\\pm${tc[1]:g}" + (r"\%" if tc[0] == "ti" else " s" if k == "nguong" else " veh." if k == "sotTO" else " points")
    doi = {'khe_1': r"Left turners within 1~s of an opposing vehicle (\%)", 'e_con': "Left before the line at the end of green, error (veh.)", 'phanh_med': r"Braking of the through vehicles that yield (m/s$^2$)"}
    for k, t, d, tc in HANG5:
        if k in ("med_LVL_T", "trai_truoc", "xe_nut"): r.append(r"\addlinespace")
        r.append(doi.get(k, t) + " & " + " & ".join(o(c, h, k, LE.get(k, d)) for h in gio for c in ("video",) + tuple(c for c, _ in cot)) + " & " + ng(k, tc) + r"\\")
        if k == "med_LVL_L":
            for loai, ten, muc in (("med", "Mean error of the medians of 7 movements (\\%)", 15), ("tb", "\\quad of their mean times (\\%)", 15), ("p85", "\\quad of their 85th percentiles (\\%)", 25)):
                g = lambda c, h: (lambda z: f(z[1], 0) if z[0] else f"\\textit{{{f(z[1], 0)}}}")(C[(c, h)][loai]); r.append(ten + "".join(" & & " + " & ".join(g(c, h) for c, _ in cot) for h in gio) + f" & $\\le${muc}\\%\\\\")
    r.append(r"\addlinespace")
    for k, t, d, tc in CS.HANG_MOI:
        tr = tc[0] == "tran"; r.append(doi.get(k, t) + "".join(" & " + ("" if tr else o("video", h, k, LE.get(k, d))) + " & " + " & ".join(o(c, h, k, LE.get(k, d)) for c, _ in cot) for h in gio) + " & " + ng(k, tc) + r"\\")
    m_ = lambda c, h: f"{sum(bool(v[0]) for v in C[(c, h)].values())} of {len(C[(c, h)])}"; r += [r"\midrule", "Criteria met" + "".join(" & & " + " & ".join(m_(c, h) for c, _ in cot) for h in gio) + r" & \\", r"\bottomrule", r"\end{tabular}", ""]
    open(bai + '/tab_check.tex', 'w', encoding='utf-8').write("\n".join(r)); return C


CHI5 = [("trai_dung_s", "Standing per left turner, LVL (s)", 1), ("med_LVL_L", "Median time, LVL left (s)", 1), ("p85_LVL_L", r"\quad 85th percentile (s)", 1), ("med_LVL_T", "Median time, LVL through (s)", 1), ("p85_LVL_T", r"\quad 85th percentile (s)", 1), ("tb_LVL_T", r"\quad mean (s)", 1),
        ("vao", "Entering the box (veh/h)", 0), ("vh", "Time in the network (veh-h/h)", 1), ("ton", "Left in the box at next green (veh.)", 1), ("phanh_3", r"Yielding with $>3$~m/s$^2$ (\%)", 1), ("khe_1", r"Left turners passing within 1~s (\%)", 1)]
SO_LE = dict(trai_dung_s=2, med_LVL_L=2, med_LVL_T=2, tb_LVL_T=2, p85_LVL_L=1, p85_LVL_T=1)     # so chu so cua cac chenh lech
BT5 = [("strict", ("Strict", "priority")), ("nogroup", ("No", "group")), ("nokeep", ("No keeping", "clear")), ("noclear", ("No clearing", "first")), ("nowave", ("Independent", "draws"))]


def cap_doi(C4, ten, vs):
    """[(doan, hat, chi so mo hinh day du, chi so bien the)] cho cac luot ca hai deu khong khoa; them so luot khoa"""
    o, ket = [], 0
    for v in vs:
        for t in sorted(glob.glob(f'{C4}/{ten}_{v}_*.json')):
            s = re.search(r'_(\d+)\.(npz|ket)', t).group(1)
            if t.endswith('.ket.json'): ket += 1; continue
            a = f'{C4}/full_{v}_{s}.npz'
            if os.path.exists(a + '.tho.json'): o.append((v, s, TN.mot(a), TN.mot(t.replace('.tho.json', ''))))
    return o, ket


def bang_bien_the(C4, vd, bai, so, mh=None):
    """Bang 6: cot video, mo hinh, va chenh lech theo cap cua tung bien the (gio 1)."""
    P = {b: cap_doi(C4, b, G1) for b, _ in BT5}; goc = [TN.mot(t.replace('.tho.json', '')) for v in G1 for t in sorted(glob.glob(f'{C4}/full_{v}_*.npz.tho.json'))]
    s = lambda x, d: (("$+$" if x > 0 else "$-$") if float(f"{abs(x):.{d}f}") else "") + f"{abs(x):,.{d}f}"; vd = dict(vd, vao=sum(vd['q_' + a] for a in Q.NHANH)); r = [r"\begin{tabular}{@{}lrr" + "r" * len(BT5) + "@{}}", r"\toprule", " & & & " + " & ".join(t[0] for _, t in BT5) + r"\\", "Outcome & Video & Model & " + " & ".join(t[1] for _, t in BT5) + r"\\", r"\midrule"]
    for k, ten, d in CHI5:
        o = []
        for b, _ in BT5:
            z = np.array([q[3][k] - q[2][k] for q in P[b][0]], float); tb, nua = z.mean(), stats.t.ppf(.975, len(z) - 1) * z.std(ddof=1) / len(z) ** .5; dd = SO_LE.get(k, d); t = f"{s(tb, dd)} $\\pm$ {nua:,.{dd}f}"; o.append(r"\textbf{" + t + "}" if abs(tb) > nua else t)
        v = [m[k] for m in goc]; mv = mh[k] if mh is not None and mh.get(k) is not None else np.mean(v); r.append(f"{ten} & {f(vd[k], d) if vd.get(k) is not None else '--'} & {mv:,.{d}f} & " + " & ".join(o) + r"\\")
    r += ["Runs that locked & & 0 of " + str(len(goc)) + " & " + " & ".join(f"{P[b][1]} of {P[b][1] + len(P[b][0])}" for b, _ in BT5) + r"\\", r"\bottomrule", r"\end{tabular}", ""]
    open(bai + '/tab_factorial.tex', 'w', encoding='utf-8').write("\n".join(r)); return P


def theo_doan(P1, P2, ks=('trai_dung_s', 'med_LVL_T', 'med_LVL_L', 'p85_LVL_T', 'tb_LVL_T', 'tb_LVL_L')):
    """Trung binh theo doan video roi lay 7 doan lam don vi: {chi so: (mo hinh, bien the, chenh, nua khoang 95 %)}; ti so lay theo log."""
    d = pd.DataFrame([dict(v=v, **{k + '_a': a[k] for k in ks}, **{k + '_b': b[k] for k in ks}) for v, _, a, b in P1 + P2]).groupby('v').mean(); t = stats.t.ppf(.975, len(d) - 1); o = {}
    for k in ks: z = d[k + '_b'] - d[k + '_a']; o[k] = (d[k + '_a'].mean(), d[k + '_b'].mean(), z.mean(), t * z.std(ddof=1) / len(d) ** .5)
    q = np.log(d['trai_dung_s_b'] / d['trai_dung_s_a']); h = t * q.std(ddof=1) / len(d) ** .5; o['ti_so'] = tuple(np.exp([q.mean(), q.mean() - h, q.mean() + h])); o['tung'] = d; return o


# ---------------------------------------------------------------- hinh
XAM = "#7D7D7D"


def ty_le_ck(F, moc, it=25, B=2000, hat=1):
    """Ty le xe re trai di truoc theo tung khoang cua lead, khoang 95 % bang cach lay mau lai ca chu ky den (cot ck). Tra ve (giua, ty le, duoi, tren) voi duoi/tren la do dai hai nua."""
    q = PB.ok(F); k = np.digitize(q.lead, moc) - 1; n = len(moc) - 1; m = (k >= 0) & (k < n); q, k = q[m], k[m]; c, _ = pd.factorize(q.ck); nc = c.max() + 1
    S = np.zeros((nc, n)); N = np.zeros((nc, n)); np.add.at(S, (c, k), q.y.values); np.add.at(N, (c, k), 1.0); rng = np.random.default_rng(hat); W = rng.multinomial(nc, np.full(nc, 1 / nc), size=B); o = []
    a, b = W @ S, W @ N
    for i in range(n):
        if N[:, i].sum() < it: continue
        p = S[:, i].sum() / N[:, i].sum(); z = a[:, i][b[:, i] > 0] / b[:, i][b[:, i] > 0]; lo, hi = np.quantile(z, [.025, .975]); o.append(((moc[i] + moc[i + 1]) / 2, p, max(0, p - lo), max(0, hi - p)))
    return np.array(o)


def hinh_thu_tu(F1, F2, GIA, FS, C1, tep, panel_letter):
    """(a) ty le trai di truoc theo lead: gio 1, gio 2, logit, cap khong he gap nhau, mo phong uu tien tuyet doi; (b) khoang thoi gian that giua hai xe o diem cat;
    (c) phanh manh nhat cua xe thang nhuong va xe thang khong gap ai."""
    fig, ax = plt.subplots(1, 3, figsize=(7.1, 2.3), layout="constrained", gridspec_kw=dict(width_ratios=[1.35, 1, .9])); moc = np.arange(-4.25, 4.5, .5)
    b, _, _ = LT.khop(F1); q = PB.ok(F1); p, _ = LT.doan(F1, b); k = np.digitize(q.lead, moc) - 1; xp = np.array([((moc[i] + moc[i + 1]) / 2, p[k == i].mean()) for i in range(len(moc) - 1) if (k == i).sum() >= 25]); a = ax[0]
    a.plot(xp[:, 0], 100 * xp[:, 1], color=HB.TRAI, lw=1.2, label="Logit model", zorder=3)
    for F, fc, ten in ((F1, HB.TRAI, "Video, hour 1"), (F2, "white", "Video, hour 2")):
        r = ty_le_ck(F, moc); a.errorbar(r[:, 0], 100 * r[:, 1], yerr=100 * r[:, 2:4].T, fmt="o" if fc != "white" else "s", ms=4, mfc=fc, mec=HB.TRAI, ecolor=HB.TRAI, elinewidth=.7, lw=0, label=ten, zorder=4)
    r = HB.ty_le_lead(GIA, moc); a.plot(r[:, 0], 100 * r[:, 1], color=XAM, lw=1.3, ls=(0, (4, 1.6)), label="Pairs that\nnever met", zorder=2); r = HB.ty_le_lead(FS, moc); a.plot(r[:, 0], 100 * r[:, 1], color=HB.MAU["tuyet_doi"], lw=1.3, ls=(0, (1.2, 1.2)), label="Strict priority\n(simulated)", zorder=2)
    a.axvline(0, color="#C4C4C4", lw=.6, zorder=0); a.set(xlabel="Lead of the left turner (s)", ylabel="Left turner goes first (%)", xlim=(-4.4, 4.4), ylim=(-3, 103), xticks=range(-4, 5, 2)); h, l = a.get_legend_handles_labels(); th = [l.index(x) for x in ("Video, hour 1", "Video, hour 2", "Logit model", "Pairs that\nnever met", "Strict priority\n(simulated)")]; a.legend([h[i] for i in th], [l[i] for i in th], loc="upper left", handlelength=1.5, handletextpad=.5, borderaxespad=0, labelspacing=.22, bbox_to_anchor=(0, 1.03))
    e = np.arange(-4, 4.01, .25); a = ax[1]
    for F, mau, ten, kw in ((F1, HB.TRAI, "Encounters", dict(fill=True, alpha=.35)), (GIA, XAM, "Pairs that\nnever met", dict(fill=False))):
        u = PB.ok(F); d = (u.tj - u.ti).values; n, _ = np.histogram(d, e); y = 100 * n / len(d); a.stairs(y, e, color=mau, lw=1.2, label=ten, **kw)
        if kw.get("fill"): a.stairs(y, e, color=mau, lw=1.1)
    a.set(xlabel="Time between the two at\nthe crossing point (s)", ylabel="Share of pairs (%)", xlim=(-4, 4), ylim=(0, None), xticks=range(-4, 5, 2)); a.set_ylim(0, a.get_ylim()[1] * 1.28); a.legend(loc="upper center", ncols=2, handlelength=1.3, columnspacing=.9, borderaxespad=.1)
    a = ax[2]                                                    # C1 = (phanh manh nhat cua xe nhuong, cua xe khong gap ai)
    for z, ls, ten in ((C1[0], "-", "Let a left\nturner pass"), (C1[1], (0, (4, 1.6)), "Met none")): HB.ecdf(a, np.clip(z, 0, 6), color=HB.THANG, ls=ls, lw=1.3, label=ten)
    a.set(xlabel="Hardest braking (m/s²)", ylabel="Through vehicles (%)", xlim=(0, 4), ylim=(0, 102)); a.legend(loc="lower right", handlelength=1.7)
    for a, l in zip(ax, "abc"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig


def muc_uu_tien(C4, muc=('um05', 'u00', 'full', 'u15', 'u25', 'strict'), hat=('101', '102')):
    """Moi muc uu tien: lead ma mot nua so xe re trai di truoc, do nhu trong video; va cac chi so cua tung luot (gio 1)."""
    o, L = [], {}
    for t in muc:
        M = []
        for v in G1:
            for s in hat:
                p = f'{C4}/{t}_{v}_{s}.npz'
                if not os.path.exists(p + '.tho.json'): continue
                M.append(np.array(json.load(open(p + '.tho.json'))['mau'], float).reshape(-1, 8)); m = TN.mot(p); o.append(dict(muc=t, v=v, s=s, **{k: m[k] for k in ('med_LVL_L', 'med_LVL_T', 'trai_dung_s', 'ton', 'tb_LVL_T', 'tb_LVL_L')}))
        F = pd.DataFrame(np.concatenate(M), columns=COT + ['y']); b, _, _ = LT.khop(F, ['lead']); L[t] = -b[0] / b[1]
    d = pd.DataFrame(o); d['lead'] = d.muc.map(L); return d, L


def nang_luc(Z4, C4, he=(1.0, 1.5, 2.0, 2.5, 3.0)):
    """Xe re trai tu LVL: nhu cau (xe/gio) va so da qua nut moi gio, theo quy tac va he so; f = 1 lay tu cac luot hat 101 da co."""
    o = []
    for t in ('full', 'strict'):
        for h in he:
            r = []; k_ = 0
            for v in G1:
                p = f'{C4}/{t}_{v}_101.npz.tho.json' if h == 1 else f'{Z4}/ct_trai/{t}x{int(h * 10)}_{v}_101.npz.tho.json'
                if os.path.exists(p): x = json.load(open(p)); r.append(x)
                elif os.path.exists(p.replace('.npz.tho.json', '.ket.json')): k_ += 1
            if not r: o.append(dict(quy=t, he=h, n=0, ket=k_)); continue
            m = DG.gop([{k: v for k, v in x.items() if k != 'cap_dt'} for x in r]); L = sum(x['L'] for x in r) / 3600; o.append(dict(quy=t, he=h, n=len(r), ket=k_, trai=m['n_LVL_L'] / L, thang=m['n_LVL_T'] / L, dung=m['trai_dung_s'], ton=m['ton'], NW=m['q_NW'], medT=m['med_LVL_T'], medL=m['med_LVL_L']))
    return pd.DataFrame(o)


def hinh_uu_tien(d, L, vd, nl, hcm, tep, panel_letter, nhu):
    """(a) trung vi thoi gian qua nut, (b) thoi gian dung, (c) xe con trong nut, theo lead co hoi ngang nhau do duoc trong mo phong; (d) xe re trai qua nut theo nhu cau, hai quy tac."""
    fig, ax = plt.subplots(1, 4, figsize=(7.2, 2.15), layout="constrained", gridspec_kw=dict(width_ratios=[1, 1, 1, 1.15])); ks = sorted(L, key=L.get); x = np.array([L[k] for k in ks]); fz = plt.rcParams["legend.fontsize"]
    O = [((("med_LVL_L", HB.TRAI, "Left turn"), ("med_LVL_T", HB.THANG, "Through")), "Median time, LVL (s)"), ((("trai_dung_s", HB.TRAI, None),), "Standing, left turn (s)"), ((("ton", "#4A4A4A", None),), "Left in box (veh)")]
    for a, (zs, ten) in zip(ax, O):
        for k, mau, nhan in zs:
            a.plot(d.lead, d[k], "o", ms=2.1, color=mau, alpha=.45, mew=0); y = [d[k][d.muc == m].mean() for m in ks]; a.plot(x, y, color=mau, lw=1.3)
            for i, m in enumerate(ks): a.plot(x[i], y[i], marker="s" if m == "strict" else "o", ms=4.4 if m in ("strict", "full") else 3.4, color=mau, mfc="white" if m == "strict" else mau, mew=1.1)
            a.axhline(vd[k], color=mau, lw=.9, ls=(0, (4, 2)), zorder=0)
            if nhan: a.text(.36, y[0] + (1.7 if k == "med_LVL_L" else 1.4), nhan, color=mau, fontsize=fz, ha="left", va="bottom")
        a.axvline(vd["nguong"], color="#9A9A9A", lw=.8, zorder=0); a.set(ylabel=ten, xlim=(.2, 1.75), xticks=[.5, 1, 1.5]); a.set_ylim(0, None); a.set_ylim(0, a.get_ylim()[1] * 1.04)
    a = ax[3]; n_ = nl[nl.n > 0]
    for t, mau, ls, mk, ten in (("full", HB.TRAI, "-", "o", "Order of arrival"), ("strict", HB.MAU["tuyet_doi"], (0, (4, 1.6)), "s", "Strict priority")):
        q = n_[n_.quy == t]; a.plot(q.he * nhu, q.trai, color=mau, ls=ls, marker=mk, ms=3.8, mfc="white" if t == "strict" else mau, lw=1.3, label=ten)
    mx = 3.05 * nhu; a.plot([0, mx], [0, mx], color="#C4C4C4", lw=.8, zorder=0); a.axhline(hcm, color="#4A4A4A", lw=.9, ls=(0, (1.2, 1.2)), zorder=0); a.set(xlabel="Left turners arriving (veh/h)", ylabel="Left turns served (veh/h)", xlim=(0, mx * 1.02), ylim=(0, None))
    return fig, ax


def nang_luc_luot(Z4, C4, den, he=(1.0, 1.5, 2.0, 2.5), hat=(101, 102)):
    """Tung luot cua thi nghiem them xe re trai. den: {doan: xe re trai den tu LVL moi gio trong dau vao}. khoa = 1: luot bi ket."""
    o = []
    for t in ('full', 'strict'):
        for h in he:
            for v in G1:
                for s in hat:
                    p = f'{C4}/{t}_{v}_{s}' if h == 1 else f'{Z4}/ct_trai/{t}x{int(h * 10)}_{v}_{s}'; d = dict(quy=t, he=h, v=v, s=s, den=den[v] * h, khoa=0)
                    if os.path.exists(p + '.npz.tho.json'):
                        x = json.load(open(p + '.npz.tho.json')); m = DG.gop([{k: z for k, z in x.items() if k != 'cap_dt'}]); L = x['L'] / 3600; o.append(dict(d, trai=m['n_LVL_L'] / L, thang=m['n_LVL_T'] / L, NW=m['q_NW'], dung=m['trai_dung_s'], xoa=x['phu']['audit']['removed'] / L))
                    elif os.path.exists(p + '.ket.json'): o.append(dict(d, khoa=1))
    return pd.DataFrame(o)


def ve_uu_tien(d, L, vd, nl, hcm, tep, panel_letter):
    """nl: tung luot (nang_luc_luot)"""
    fig, ax = hinh_uu_tien(d, L, vd, pd.DataFrame(dict(quy=[], he=[], n=[], trai=[])), hcm, tep, panel_letter, 1.0); fz = plt.rcParams["legend.fontsize"]
    for a in ax[:3]: a.set_xlabel("Lead for even chances (s)")
    ax[1].set_ylim(0, 1.17 * ax[1].get_ylim()[1]); ax[1].text(.74, .985 * ax[1].get_ylim()[1], "more priority\nfor through $\\rightarrow$", ha="left", va="top", fontsize=fz, color="#6B6B6B")
    a = ax[3]; a.clear(); mx = 1.06 * nl.den.max(); my = 1.42 * nl.trai.max(); a.plot([0, mx], [0, mx], color="#C4C4C4", lw=.8, zorder=0); a.axhline(hcm, color="#4A4A4A", lw=.9, ls=(0, (1.2, 1.2)), zorder=0)
    for t, mau, mk, ten in (("full", HB.TRAI, "o", "Order of arrival"), ("strict", HB.MAU["tuyet_doi"], "s", "Strict priority")):
        q = nl[(nl.quy == t) & (nl.khoa == 0)]; a.plot(q.den, q.trai, mk, ms=3.4, mfc=mau if t == "full" else "white", mec=mau, mew=.9, label=ten, zorder=3 if t == "full" else 4)
    for t, mau, y in (("full", HB.TRAI, .122), ("strict", HB.MAU["tuyet_doi"], .035)):                # luot bi ket: chong cac luot cung nhu cau len nhau de dem duoc
        q = nl[(nl.quy == t) & (nl.khoa == 1)]; a.plot(q.den, (y + .042 * q.groupby("den").cumcount()) * my, "x", ms=3.4, mew=1.0, color=mau)
    a.plot([], [], "x", ms=3.4, mew=1.0, color="#4A4A4A", label="Run that locked"); a.set(xlabel="Left turners arriving (veh/h)", ylabel="Left turns served (veh/h)", xlim=(0, mx), ylim=(0, my)); a.legend(loc="upper left", handlelength=1.0, handletextpad=.4, borderaxespad=0, bbox_to_anchor=(-.01, 1.03), labelspacing=.25)
    a.text(.985 * mx, hcm + .012 * my, "HCM", color="#4A4A4A", fontsize=fz, ha="right", va="bottom"); k = [0, 1000, 2000, 3000]; a.set_xticks([x for x in k if x < mx]); a.set_xticklabels([("0", "1k", "2k", "3k")[k.index(x)] for x in k if x < mx]); a.set_yticks([x for x in k if x < my]); a.set_yticklabels([("0", "1k", "2k", "3k")[k.index(x)] for x in k if x < my])
    for a, l in zip(ax, "abcd"): panel_letter(a, l, dx=-.02, dy=1.03)
    fig.savefig(tep); return fig
