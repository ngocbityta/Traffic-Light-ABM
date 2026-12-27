"""Gia tri cho muc 5, 6, 7 va phu luc truc tuyen cua ban sua 27/12."""
import glob, json, os, re
import numpy as np, pandas as pd
from scipy import stats
import bai_so_lieu as BL, danh_gia as DG, chi_so_nhin as CS, gia_tri_v4 as GV, thi_nghiem as TN, bang_v5 as B5
f = BL.f; G1, G2 = B5.G1, B5.G2
dau = lambda x, d=1: ("$-$" if round(x, d) < 0 else "") + f"{abs(x):.{d}f}"


def gop_nhe(R):
    """gop khong can so lieu tung cap xe (mot so luot chi do nhe)"""
    return DG.gop([{k: v for k, v in r.items() if k != 'cap_dt'} for r in R])


def dat_tay(so):
    """so khong doi: so luong tham so, muc tieu, cach hieu chinh SUMO"""
    so.dat(PYellow='3.0', FMcShareR='81', PnCal='44', PnMea='11', PnDer='10', PnSet='93', PCr='0.15', PNro='12', CnValues='102', CnGroups='20', BnSearch='58', BnSearchRuns='118', BnVary='eight', FMinutes='61.8', QGapM='12', QGapAcc='75.3', QGapLead='81.6', QGapAccH='73.7', QGapLeadH='80.6',
           QFreeBrake='0.37', QFreeEarly='4.9', QFreeVcross='6.6', QYieldLate='1.8', QFreeLate='0.5', XnSeedsText='four', HCalInt='0.00', HCalIntSe='0.11', HCalSlope='0.97', HCalSlopeSe='0.05')


def sumo_bo(so, tep):
    p = json.load(open(tep)); g = lambda k, d: f"{p[k]:.{d}f}"
    so.dat(SuVLeft=g('v_left', 1), SuVU=g('v_uturn', 1), SuVBox=g('v_box', 1), SuVHdt=g('v_hdt', 1), SuIgnore=g('ignore', 2), SuBlocker=g('blocker', 1), SuGap=g('gap_minor', 1), SuImp=g('t_impatience', 0), SuAmc=g('a_mc', 1), SuTmc=g('T_mc', 2), SuTcar=g('T_car', 1),
           SuSigma=g('sigma', 2), SuStart=g('startup', 2), SuLat=g('gap_lat', 2), SuPushy=g('pushy', 1), SuAssert=g('assertive', 1), BIgnore=f"{100 * p['ignore']:.0f}")


def muc6(G, so, NEN):
    """G: V4 da nap ca hai gio va moi hat giong."""
    K = G.KQ; C = {(c, h): G.cham(c, h) for c in ('full', 'sumo') for h in (1, 2)}; NG = NEN['NGUONG']; r = {k: {a: abs(v[1]) / NG[a] for a, v in C[k].items()} for k in C}
    dem = lambda k, z: sum(x <= z + 1e-9 for x in r[k].values()); so.dat(VHalf=dem(('full', 2), .5), BVHalf=dem(('sumo', 2), .5), VWide=dem(('full', 2), 1.25), BVWide=dem(('sumo', 2), 1.25), KHalf=dem(('full', 1), .5), BHalf=dem(('sumo', 1), .5))
    v1, m1, v2, m2 = K['video1'], K['full1'], K['video2'], K['full2']; so.dat(FKhe1=f(v1['khe_1']), KKhe1=f(m1['khe_1']), FPhanh3=f(v1['phanh_3'], 1), KPhanh3=f(m1['phanh_3'], 1), VAdvTwo=f(C[('full', 2)]['e_tien'][1], 2), FMedThrLvl=f(v1['med_LVL_T'], 1),
           XThrBiasLo=f(min(v1['med_LVL_T'] - m1['med_LVL_T'], v2['med_LVL_T'] - m2['med_LVL_T']), 1), XThrBiasHi=f(max(v1['med_LVL_T'] - m1['med_LVL_T'], v2['med_LVL_T'] - m2['med_LVL_T']), 1))
    for ten, P in (('full', 'V'), ('sumo', 'BV')):
        d = []
        for s in (101, 102, 103, 104): g = NEN['cham4'](ten, 2, ss=[s], in_=False); d.append(sum(bool(v[0]) for v in g.cham(ten, 2).values()))
        so.dat(**{P + 'SeedPassLo': min(d), P + 'SeedPassHi': max(d)}); print(ten, 'tung hat, gio 2:', d)
    a = {h: [x for ten in ('full',) for x in G.R[f'{ten}{h}']] for h in (1, 2)}; cat = {h: 100 * sum(x['phu']['audit']['cham'] for x in a[h]) / sum(x['phu']['audit']['vehicle_steps'] for x in a[h]) for h in a}
    vg = {h: sum(x['phu'].get('vong', 0) for x in a[h]) / (sum(x['phu']['L'] for x in a[h]) / 3600) for h in a}; so.dat(KCutShare=f(max(cat.values()), 3), KLoopOne=f(vg[1]), KLoopTwo=f(vg[2])); print('chan cham % buoc', cat, 'vong go moi gio', vg)
    so.dat(KRepairText=f"Loops of waiting vehicles were opened (Section~\\ref{{sec:standing}}) {f(vg[1])}~times per hour in hour~1 and {f(vg[2])}~times in hour~2.")
    return C, r


def muc7(C4, so, vd1, vd2, PB, X1, Fa, KQ):
    """hieu ung cua uu tien tuyet doi, moc tu video va cac muc uu tien"""
    P1, k1 = B5.cap_doi(C4, 'strict', G1); P2, k2 = B5.cap_doi(C4, 'strict', G2); T = B5.theo_doan(P1, P2); L = {h: [json.load(open(t))['phu'] for v in vs for t in glob.glob(f'{C4}/strict_{v}_*.npz.tho.json')] for h, vs in ((1, G1), (2, G2))}
    xoa = {h: sum(x['audit']['removed'] for x in L[h]) / (sum(x['L'] for x in L[h]) / 3600) for h in L}; s = T['trai_dung_s']; t, l = T['med_LVL_T'], T['med_LVL_L']; so_, lo, hi = T['ti_so']; d = T['tung']; r = d['trai_dung_s_b'] / d['trai_dung_s_a']
    vd = []                                                     # video: trung binh 7 doan, cung cach tinh
    for v in G1 + G2: x = json.load(open(f"{os.environ.get('TRAJECTORIES', 'trajectories')}/.tho_{v}.json")); vd.append(DG.gop([x])['trai_dung_s'])
    m_ = T['tb_LVL_T']; so.dat(XAllThrMeanD=f(m_[2], 1), XAllThrMeanCi=f(m_[3], 1)); so.dat(XAllStandA=f(s[0], 1), XAllStandB=f(s[1], 1), XAllStandD=f(s[2], 1), XAllStandCi=f(s[3], 1), XAllStandV=f(np.mean(vd), 1), XAllThrD=dau(t[2], 1), XAllThrCi=f(t[3], 1), XAllLeftD=f(l[2], 1), XAllLeftCi=f(l[3], 1), XClipLo=f(r.min(), 0), XClipHi=f(r.max(), 0), XRatio=f(so_, 1), XRatioLo=f(lo, 1), XRatioHi=f(hi, 1))
    n1, n2 = len(P1) + k1, len(P2) + k2; tu = {1: 'one', 2: 'two', 3: 'three', 0: 'none'}
    so.dat(XLockText=f"{tu[k1].capitalize()} of the {n1}~runs of hour~1 and {tu[k2]} of the {n2}~runs of hour~2 lock, and in the others, {f(xoa[1], 1)} and {f(xoa[2], 1)}~vehicles per hour have to be removed after they have stood for 120~s; both make the waiting look shorter than it is.")
    C = pd.concat([PB.doi_chung(X1[k], Fa, k) for k in X1]); C = C[C.v5 > 2]; W = sum(len(z[z.arm.isin(['NE', 'SW']) & (z.move == 'T') & z.tt.notna() & (z.tin >= 0) & (z.tin < X1[k]['L'])]) for k in X1 for z in [PB.LT.bang(X1[k])])
    ns = 1348                                                      # so xe thang nhuong cua muc 4.3 (TnYield)
    cost = float(so.d['QYieldLate']) - float(so.d['QFreeLate']); so.dat(QYieldCost=f(cost, 1), QYieldShare=f(100 * ns / W), QYieldMean=f(cost * ns / W, 1)); print('xe thang nhuong', ns, 'tren', W, 'gia moi xe', cost * ns / W)
    print('theo doan', {k: tuple(round(z, 2) for z in v) for k, v in T.items() if k != 'tung'}); print(d.round(2).to_string()); print('ket', k1, n1, k2, n2, 'xoa moi gio', xoa); return P1, P2, T, C


def muc_priority(d, L, so):
    g = d.groupby('muc').mean(numeric_only=True)
    for t, n in (('um05', 'M'), ('u00', 'Z'), ('full', 'R'), ('u15', 'H'), ('u25', 'X'), ('strict', 'S')): so.dat(**{'XPLead' + n: f(L[t], 1), 'XPStand' + n: f(g.trai_dung_s[t], 1), 'XPThr' + n: f(g.med_LVL_T[t], 1), 'XPLeft' + n: f(g.med_LVL_L[t], 1)})
    so.dat(XPThrGain=f(g.med_LVL_T['u00'] - g.med_LVL_T['strict'], 1)); return g


def nho_nhat(P, so):
    """bon bien the con lai: thay doi lon nhat cua thoi gian dung va trung vi"""
    o = {}
    for b in ('nogroup', 'nokeep', 'noclear', 'nowave'):
        z = P[b][0]; o[b] = {k: float(np.mean([q[3][k] - q[2][k] for q in z])) for k in ('trai_dung_s', 'med_LVL_L', 'med_LVL_T', 'p85_LVL_L')}
    m = max(abs(v['trai_dung_s']) for v in o.values()); t = max(abs(v[k]) for v in o.values() for k in ('med_LVL_L', 'med_LVL_T')); so.dat(XSmallMax=f(np.ceil(m * 10 - 1e-6) / 10, 1), XSmallMed=f(np.ceil(t * 10 - 1e-6) / 10, 1)); return pd.DataFrame(o).T


def do_ben(thu, C4, so, cham=None):
    """thi nghiem do ben: chenh lech theo cap trong tung bo tham so"""
    o = []
    for i in range(20):
        a, b, k = [], [], 0
        for v in G1:
            p, q = f'{thu}/n{i:02d}full_{v}_101.npz', f'{thu}/n{i:02d}strict_{v}_101.npz'; k += os.path.exists(q.replace('.npz', '.ket.json')); kf = os.path.exists(p.replace('.npz', '.ket.json'))
            if os.path.exists(p + '.tho.json'): a.append((v, json.load(open(p + '.tho.json'))))
            if os.path.exists(q + '.tho.json'): b.append((v, json.load(open(q + '.tho.json'))))
        if len(a) + kf < 3 or len(b) + k < 3: continue
        chung = {v for v, _ in a} & {v for v, _ in b}; ga, gb = [gop_nhe([x for v, x in z if v in chung]) for z in (a, b)]; r = dict(bo=i, ket_full=3 - len(a), ket_strict=k, **{f'{t}_{n}': g[t] for t in ('trai_dung_s', 'med_LVL_T', 'med_LVL_L', 'ton') for n, g in (('a', ga), ('b', gb))})
        if cham is not None and all('them' in x for _, x in a): r.update(cham([x for _, x in a]))
        o.append(r)
    d = pd.DataFrame(o); d['dD'] = d.trai_dung_s_b - d.trai_dung_s_a; d['dT'] = d.med_LVL_T_b - d.med_LVL_T_a; d['dL'] = d.med_LVL_L_b - d.med_LVL_L_a; return d


def so_buoc(thu, C4, hat=(101, 102, 103)):
    """doi thu tu di chuyen va nua buoc thoi gian, tung luot, so voi luot goc cung doan va cung hat"""
    o = []
    for b in ('full', 'strict'):
        for s in hat:
            for v in G1:
                d = dict(luat=b, v=v, s=s)
                for ten, p in (('goc', f'{C4}/{b}_{v}_{s}'), ('nguoc', f'{thu}/{b}nguoc_{v}_{s}'), ('nua', f'{thu}/{b}nua_{v}_{s}')):
                    if os.path.exists(p + '.npz.tho.json'): g = gop_nhe([json.load(open(p + '.npz.tho.json'))]); d.update({f'{k}_{ten}': g[k] for k in ('trai_dung_s', 'med_LVL_L', 'med_LVL_T')}, **{f'xoa_{ten}': json.load(open(p + '.npz.tho.json'))['phu']['audit']['removed']})
                    elif os.path.exists(p + '.ket.json'): d[f'ket_{ten}'] = 1
                if any(f'trai_dung_s_{t}' in d or f'ket_{t}' in d for t in ('nguoc', 'nua')): o.append(d)
    return pd.DataFrame(o)


def sumo_them(so, K, dat_u):
    """SUMO khi khong ai bo qua quyen uu tien (gio 1, mot hat giong) va khi xe quay dau chay dung toc do"""
    R = [json.load(open(f'{K}/sumo9/suI0_{v}_101.npz.tho.json')) for v in G1]; L = sum(r['L'] for r in R) / 3600; t = np.concatenate([r['tt']['LVL_L'] for r in R]); q = sum(r['q']['NW'] for r in R) / L; V = [json.load(open(f'{K}/goc/.tho_{v}.json')) for v in G1]; qv = sum(r['q']['NW'] for r in V) / (sum(r['L'] for r in V) / 3600)
    ch = sum(r['phu']['audit']['overlaps'][0] for r in R) / L; te = sum(r['phu']['audit']['teleports'] for r in R) / L; so.dat(BNoLeft=f(np.median(t)), BNoNW=f(100 * (1 - q / qv)), BNoTele=f(te), BNoOverlap=f(ch), BNoStand=f(np.mean(np.concatenate([r['trai_dung'] for r in R]))), BUOne=dat_u[0], BUTwo=dat_u[1]); return dict(trai=np.median(t), dung=np.mean(np.concatenate([r['trai_dung'] for r in R])), NW=q, NWv=qv, chong=ch, dich=te)


def bang_phu_luc(ra, d, sb, nl):
    """Bang S: do ben (d), so (sb), nang luc (nl: tung luot, bang_v5.nang_luc_luot)"""
    r = [r"\begin{tabular}{@{}rrrrrrrrr@{}}", r"\toprule", r" & & \multicolumn{2}{c}{Standing} & \multicolumn{2}{c}{Median, left} & \multicolumn{2}{c}{Median, through} & \\", r"\cmidrule(lr){3-4}\cmidrule(lr){5-6}\cmidrule(lr){7-8}", r"Set & Criteria & Arrival & Strict & Arrival & Strict & Arrival & Strict & Locked\\", r"\midrule"]
    for n, x in enumerate(d.itertuples(), 1): r.append(f"{n} & {int(x.dat) if x.dat == x.dat else '--'} & {x.trai_dung_s_a:.1f} & {x.trai_dung_s_b:.1f} & {x.med_LVL_L_a:.1f} & {x.med_LVL_L_b:.1f} & {x.med_LVL_T_a:.1f} & {x.med_LVL_T_b:.1f} & {int(x.ket_strict)}\\\\")
    open(ra + '/tab_robust.tex', 'w').write("\n".join(r + [r"\bottomrule", r"\end{tabular}", ""]))
    luat = {'full': 'Order of arrival', 'strict': 'Strict priority'}; r = [r"\begin{tabular}{@{}llrrrrrrrrrr@{}}", r"\toprule", r" & & & \multicolumn{3}{c}{Standing} & \multicolumn{3}{c}{Median, left} & \multicolumn{3}{c}{Median, through}\\", r"\cmidrule(lr){4-6}\cmidrule(lr){7-9}\cmidrule(lr){10-12}", "Rule & Clip & Seed" + r" & Article & Reverse & Half" * 3 + r"\\", r"\midrule"]
    for n, x in sb.iterrows():
        c = lambda k: " & ".join("lock" if x.get(f'ket_{t}') == 1 else "" if pd.isna(x.get(f'{k}_{t}', np.nan)) else f"{x[f'{k}_{t}']:.1f}" for t in ('goc', 'nguoc', 'nua'))
        if n and sb.luat[n] != sb.luat[n - 1]: r.append(r"\addlinespace")
        r.append(f"{luat[x.luat]} & {x.v.replace('_', '--').replace('h', ':')} & {x.s} & {c('trai_dung_s')} & {c('med_LVL_L')} & {c('med_LVL_T')}\\\\")
    open(ra + '/tab_steps.tex', 'w').write("\n".join(r + [r"\bottomrule", r"\end{tabular}", ""]))
    r = [r"\begin{tabular}{@{}rlrrrrrrr@{}}", r"\toprule", r" & & & \multicolumn{3}{c}{Order of arrival} & \multicolumn{3}{c}{Strict priority}\\", r"\cmidrule(lr){4-6}\cmidrule(lr){7-9}", r"Factor & Clip & Arriving" + r" & Left turns & From NW & Standing" * 2 + r"\\", r"\midrule"]
    for h in sorted(nl.he.unique()):
        for v in G1:
            g = nl[(nl.he == h) & (nl.v == v)]; o = []
            for b in ('full', 'strict'):
                x = g[g.quy == b].sort_values('s'); c = lambda k, d: " / ".join(("lock" if k == 'trai' else "--") if z.khoa else f"{getattr(z, k):,.{d}f}" for z in x.itertuples()); o.append(f"{c('trai', 0)} & {c('NW', 0)} & {c('dung', 1)}")
            r.append(f"{h:g} & {v.replace('_', '--').replace('h', ':')} & {g.den.iloc[0]:,.0f} & " + " & ".join(o) + r"\\")
        if h != nl.he.max(): r.append(r"\addlinespace")
    open(ra + '/tab_capacity.tex', 'w').write("\n".join(r + [r"\bottomrule", r"\end{tabular}", ""]))
