"""Cac phep kiem bo sung theo phan bien (27/12): moc so sanh cua luat thu tu, bang chung xe co phan ung, sai lech cua gio du bao,
nhom doi chung cua xe nhuong, hieu ung tinh theo doan video. Chi doc du lieu da co; ket qua ghi ra dict de dua vao bai."""
import json, glob, pickle, os
import numpy as np, pandas as pd
from scipy import stats
from scipy.special import expit
import luat_thu_tu as LT, do_chi_so_tu_quy_dao as Q

COT = LT.COT
G1 = ['12h30_12h50', '12h50_13h10', '13h10_13h30']; G2 = ['13h30_13h50', '13h50_14h00', '14h00_14h20', '14h20_14h30']


def ok(F): return F[F[COT].notna().all(axis=1)].copy()


def nap(K, VS, k0): return {k: pickle.load(open(f'{K}/goc/.X_{v}.pkl', 'rb')) for k, v in enumerate(VS, k0)}


def dung(p, y): return 100 * float(((np.asarray(p) > .5) == (np.asarray(y) > .5)).mean())


def khac_chu_ky(X, buoc=1):
    """Cap gia: xe thang cua chu ky khac (cung giay ke tu luc xanh), nen hai xe khong he gap nhau."""
    W = LT.bang(X); on = np.asarray(X['ON']['LVL'], float); r = []
    for a in ('NE', 'SW'):
        o = Q.DOI[a]; w = W[(W.arm == o) & (W.move == 'T') & W.tin.notna() & W.tout.notna()]; ck = np.searchsorted(on, w.tin.values) - 1; n = len(on); W2 = W.copy(); dd = {}
        for c, q in zip(w.index, ck):
            if q < 0: continue
            q2 = (q + buoc) % n; dd[c] = round(on[q2] - on[q], 1)
        s = W2.index.map(lambda c: dd.get(c, np.nan)); m = (W2.arm == o) & (W2.move == 'T'); W2 = W2[~m | s.notna()].copy(); s = np.array([dd.get(c, 0.0) for c in W2.index])
        for k in ('tin', 'tout', 'vao'):
            if k in W2: W2[k] = W2[k] + s
        D = X['D']; D = D[D.cid.isin(W2.index)].copy(); D['t'] = D.t + D.cid.map(dd).fillna(0.0).values
        P = LT.cap(dict(X, D=D, _W=W2), a)
        r.append(P)
    F = pd.concat(r, ignore_index=True); F['lead'] = F.ej - F.ei; F['cm'] = (F.ci != 'MC') * 1.; F['cf'] = (F.cj != 'MC') * 1.; F['sm'] = (F.vi < 1) * 1.; F['sf'] = (F.vj < 1) * 1.; F['y'] = (F.ti < F.tj) * 1.; return F


def cap_truoc(F):
    """Doan theo cap gan nhat da xong truoc luc xet (3,5 s truoc khi xe dau toi diem cat), cung chieu re."""
    r = []
    for _, g in F.groupby(['k', 'arm']):
        g = g.sort_values('ti'); xong = np.maximum(g.ti, g.tj).values; dau = np.minimum(g.ti, g.tj).values - 3.5; o = np.argsort(xong); xs, ys = xong[o], g.y.values[o]; i = np.searchsorted(xs, dau) - 1
        r.append(pd.DataFrame(dict(dau=dau, doan=np.where(i >= 0, ys[np.maximum(i, 0)], np.nan), y=g.y.values), index=g.index))
    return pd.concat(r).loc[F.index]


def quyet_dinh(F):
    """voi moi xe re: xe thang ngay truoc va ngay sau no o diem cat"""
    A = F.copy(); A['dt'] = A.tj - A.ti; return ok(pd.concat([A[A.dt <= 0].sort_values('dt').groupby(['k', 'i']).tail(1), A[A.dt > 0].sort_values('dt').groupby(['k', 'i']).head(1)]))


def tu_do(X, F_, k, arms=('NE', 'SW')):
    """Sai lech cua gio du bao voi xe khong gap ai: gio that (3,5 s) tru gio du bao toi cho no o 3,5 s sau, lay o vung cat nhau.
    Xe khong gap ai = khong co cap nao trong 6 s voi dong kia (F_ la bang moi cap, ke ca cap khong du bao duoc)."""
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna()]; g = F_[F_.k == k]; r = []; D = X['D']
    s_i, s_j = {}, {}
    for a in arms:
        h = g[g.arm == a]; vung_i = (h.si - h.i.map(dict(zip(W.index, np.zeros(len(W)))))).quantile([.25, .75]).values if len(h) else (0, 0)
        for mv, arm, co, cot in (('L', a, set(h.i), 'si'), ('T', Q.DOI[a], set(h.j), 'sj')):
            c = W.index[(W.arm == arm) & (W.move == mv) & ~W.index.isin(co)]; q = h[cot]
            d = D[D.cid.isin(c)]
            for cid, z in d.groupby('cid', sort=False):
                t, s, v = z.t.values, z.s.values, z.v.abs().values; s_vao = np.interp(W.tin[cid], t, s)
                r.append((k, arm, mv, W.cls[cid], cid, W.tin[cid], s_vao))
    return pd.DataFrame(r, columns='k arm mv cls cid tin s_vao'.split())


def lech_du_bao(X, F_, k, arms=('NE', 'SW'), h=3.5):
    """Nhu tren nhung tra ve sai lech: xe khong gap ai, diem do la cac moc 8..26 m sau vach dung."""
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna()]; g = F_[F_.k == k]; D = X['D']; r = []
    for a in arms:
        q = g[g.arm == a]
        for mv, arm, co in (('L', a, set(q.i)), ('T', Q.DOI[a], set(q.j))):
            c = W.index[(W.arm == arm) & (W.move == mv) & ~W.index.isin(co)]; loai = W.cls
            for cid, z in D[D.cid.isin(c)].groupby('cid', sort=False):
                t, s, v = z.t.values, z.s.values, z.v.abs().values; s0 = np.interp(W.tin[cid], t, s)
                for m in (14., 20., 26.):
                    s1 = s0 + m
                    if s1 >= s[-1]: continue
                    n = int(np.searchsorted(s, s1)); t1 = t[min(n, len(t) - 1)]; i0 = int(np.searchsorted(t, t1 - h))
                    if t1 - h < t[0] or abs(t[i0] - (t1 - h)) > .2: continue
                    e = float(LT.can(s1 - s[i0], v[i0], LT.GIA_TOC[loai[cid]], LT.TOC_DO[mv][loai[cid]])); r.append((mv, loai[cid], cid, m, h - e, v[i0], W.tin[cid]))
    return pd.DataFrame(r, columns='mv cls cid m lech v0 tin'.split())


def doi_chung(X, F_, k, arms=('NE', 'SW')):
    """Xe thang khong gap xe re trai nao (khong co cap trong 6 s) va xe thang nhuong: phanh manh nhat, luc cham nhat va toc do o cung mot khoang cach sau vach, cung cua so 5 s."""
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna()]; D = X['D']; on = np.asarray(X['ON']['LVL'], float); g = F_[F_.k == k]; r = []
    for a in arms:
        h = g[g.arm == a]; arm = Q.DOI[a]; w = W[(W.arm == arm) & (W.move == 'T')]; co = set(h.j); nh = h[(h.tj > h.ti) & (h.tj - h.ti < 3)].sort_values('tj').groupby('j').first()
        d = {c: z for c, z in D[D.cid.isin(w.index)].groupby('cid', sort=False)}; tam = (nh.sj - pd.Series({c: np.interp(W.tin[c], d[c].t.values, d[c].s.values) for c in nh.index})).median()
        for c in w.index:
            if c in co and c not in nh.index: continue
            z = d[c]; t, s, v = z.t.values, z.s.values, z.v.abs().values; s0 = np.interp(W.tin[c], t, s); s1 = nh.sj[c] if c in nh.index else s0 + tam
            n = min(int(np.searchsorted(s, s1)), len(t) - 1); t1 = t[n]; m = (t >= t1 - 5) & (t <= t1)
            if m.sum() < 30: continue
            acc = np.gradient(v, t); q = np.flatnonzero(m); v5 = v[q[0]]; i = q[np.argmin(v[q])]; r.append((c in nh.index, c, float(-acc[q].min()), float(t1 - t[i]), float(v[i]), float(v[n]), float(v5), W.tin[c] - on[max(np.searchsorted(on, W.tin[c]) - 1, 0)]))
    return pd.DataFrame(r, columns='nhuong cid phanh som vmin vc v5 sau_xanh'.split())


def mau_h(X, h, arms=('NE', 'SW')):
    F = pd.concat([LT.cap(X, a, h=h) for a in arms], ignore_index=True); F['lead'] = F.ej - F.ei; F['cm'] = (F.ci != 'MC') * 1.; F['cf'] = (F.cj != 'MC') * 1.; F['sm'] = (F.vi < 1) * 1.; F['sf'] = (F.vj < 1) * 1.; F['y'] = (F.ti < F.tj) * 1.; return F


def khe_hay_lead(Xs, F_, cach=(12., 8., 16.)):
    """Moc khong dung ket qua: luc xe re con cach diem cat `cach` m. Tinh gio du bao cua ca hai xe luc do."""
    r = []
    for k, X in Xs.items():
        g = F_[F_.k == k]; D = X['D']; G = {c: (z.t.values, z.s.values, z.v.abs().values) for c, z in D[D.cid.isin(set(g.i) | set(g.j))].groupby('cid', sort=False)}
        for x in g.itertuples():
            t, s, v = G[x.i]; tq, sq, vq = G[x.j]
            for m in cach:
                n = int(np.searchsorted(s, x.si - m))
                if n >= len(t) or s[n] - (x.si - m) > 1.5 or n == 0: continue
                t0 = t[n]; l = int(np.searchsorted(tq, t0))
                if l >= len(tq) or tq[l] - t0 > .2: continue
                d, dq = x.si - s[n], x.sj - sq[l]
                if dq <= 0 or d <= 0: continue
                r.append((k, m, x.i, x.j, float(LT.can(d, v[n], LT.GIA_TOC[x.ci], LT.TOC_DO['L'][x.ci])), float(LT.can(dq, vq[l], LT.GIA_TOC[x.cj], LT.TOC_DO['T'][x.cj])), v[n], vq[l], x.cm, x.cf, x.gm, x.gf, x.y, x.ti, x.tj))
    P = pd.DataFrame(r, columns='k m i j ei ej vi vj cm cf gm gf y ti tj'.split()); P['lead'] = P.ej - P.ei; P['sm'] = (P.vi < 1) * 1.; P['sf'] = (P.vj < 1) * 1.; return P


def logit(F, cot):
    """he so, log-hop ly, AIC, ty le dung"""
    F = F[F[cot].notna().all(axis=1)]; b, se, dg = LT.khop(F, cot); X = np.c_[np.ones(len(F)), F[cot].values.astype(float)]; z = X @ b; ll = float((F.y.values * z - np.logaddexp(0, z)).sum()); return b, ll, 2 * (len(cot) + 1) - 2 * ll, 100 * dg


def mat_thoi_gian(X, F_, k, arms=('NE', 'SW')):
    """Thoi gian qua nut cua xe thang LVL: co nhuong xe re trai (co cap 0 < tj - ti < 3) hay khong gap ai trong 6 s; kem giay ke tu luc xanh, nhanh, loai xe, dung truoc vach."""
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna() & W.tt.notna()]; on = np.asarray(X['ON']['LVL'], float); g = F_[F_.k == k]; r = []
    for a in arms:
        h = g[g.arm == a]; arm = Q.DOI[a]; w = W[(W.arm == arm) & (W.move == 'T') & (W.tin >= 0) & (W.tin < X['L'])]; co = set(h.j); nh = set(h.j[(h.tj > h.ti) & (h.tj - h.ti < 3)])
        q = np.searchsorted(on, w.tin.values) - 1; sx = w.tin.values - on[np.maximum(q, 0)]
        for c, cl, tt, s in zip(w.index, w.cls, w.tt, sx): r.append((k, arm, cl, c, 'nhuong' if c in nh else 'khac' if c in co else 'khong_gap', float(tt), float(s)))
    return pd.DataFrame(r, columns='k arm cls cid nhom tt sau_xanh'.split())


def so_mat(T, bin_=5.):
    """Chenh lech trung binh trong cung o (doan, nhanh, loai xe, 5 giay cua pha xanh), trong so theo so xe nhuong."""
    T = T[T.sau_xanh.between(-3, 95)].copy(); T['o'] = np.floor(T.sau_xanh / bin_); T['ot'] = (T.cls == 'MC').astype(int); r = []
    for _, g in T.groupby(['k', 'arm', 'ot', 'o']):
        a, b = g.tt[g.nhom == 'nhuong'], g.tt[g.nhom == 'khong_gap']
        if len(a) and len(b): r.append((len(a), a.mean() - b.mean(), a.median() - b.median(), a.var(ddof=1) / len(a) + b.var(ddof=1) / len(b) if min(len(a), len(b)) > 1 else np.nan))
    r = np.array(r); w = r[:, 0] / r[:, 0].sum(); return dict(n=int(r[:, 0].sum()), tb=float((w * r[:, 1]).sum()), trungvi=float((w * r[:, 2]).sum()), se=float(np.sqrt(np.nansum(w ** 2 * r[:, 3]))))


def doi_chung2(X, F_, k, arms=('NE', 'SW')):
    """Nhu doi_chung nhung lay gia toc da loc (cot a) nhu bo do chinh, nen trung vi cua xe nhuong khop voi bai (0,98 m/s2)."""
    W = LT.bang(X); W = W[W.tin.notna() & W.tout.notna()]; D = X['D']; on = np.asarray(X['ON']['LVL'], float); g = F_[F_.k == k]; r = []
    for a in arms:
        h = g[g.arm == a]; arm = Q.DOI[a]; w = W[(W.arm == arm) & (W.move == 'T')]; co = set(h.j); nh = h[(h.tj > h.ti) & (h.tj - h.ti < 3)].sort_values('tj').groupby('j').first()
        d = {c: z for c, z in D[D.cid.isin(w.index)].groupby('cid', sort=False)}; tam = (nh.sj - pd.Series({c: np.interp(W.tin[c], d[c].t.values, d[c].s.values) for c in nh.index})).median()
        for c in w.index:
            if c in co and c not in nh.index: continue
            z = d[c]; t, s, v, ac = z.t.values, z.s.values, z.v.abs().values, z.a.values; s0 = np.interp(W.tin[c], t, s); s1 = nh.sj[c] if c in nh.index else s0 + tam
            n = min(int(np.searchsorted(s, s1)), len(t) - 1); t1 = t[n]; q = np.flatnonzero((t >= t1 - 5) & (t <= t1))
            if len(q) < 30: continue
            i = q[np.argmin(v[q])]; r.append((c in nh.index, c, float(-ac[q].min()), float(t1 - t[i]), float(v[i]), float(v[n]), float(v[q[0]]), W.tin[c] - on[max(np.searchsorted(on, W.tin[c]) - 1, 0)]))
    return pd.DataFrame(r, columns='nhuong cid phanh som vmin vc v5 sau_xanh'.split())


def gia_nhuong(F):
    """Xe thang nhuong (0 < tj - ti < 3, lay lan dau): toi diem cat muon hon gio du bao bao nhieu giay (3,5 s truoc khi xe re qua)."""
    u = ok(F); g = u[(u.tj > u.ti) & (u.tj - u.ti < 3)].sort_values('tj').groupby(['k', 'j']).first(); return (g.tj - (g.ti - 3.5)) - g.ej


def gia_trai(F):
    """Xe re trai nhuong (0 < ti - tj < 3, lan dau)"""
    u = ok(F); g = u[(u.ti > u.tj) & (u.ti - u.tj < 3)].sort_values('ti').groupby(['k', 'i']).first(); return (g.ti - (g.tj - 3.5)) - g.ei
