"""Gia tri cho muc 4 cua ban sua 27/12: cac moc so sanh cua quy tac thu tu, cap khong he gap nhau, nhom doi chung, nhieu vi tri.
Tat ca tinh lai tu quy dao; ghi vao so.dat(...)."""
import numpy as np, pandas as pd
import luat_thu_tu as LT, kiem_pb as PB, bai_so_lieu as BL

f = BL.f


def nguong(q):
    b, _, d = LT.khop(q, ['lead']); return -b[0] / b[1], 100 * d, b[1]


def gan(F, Xs):
    return LT.gan_ck(F, Xs)


def lay_mau_ck(cap, n=400, hat=7):
    """cap: list cac bang (da co cot ck). Lay mau lai ca chu ky den (cung mot bo chu ky cho moi bang); tra ve mang (n, len(cap)) cua nguong."""
    rng = np.random.default_rng(hat); cap = [PB.ok(c) for c in cap]; cks = np.unique(cap[0].ck.values); chi = [{k: g for k, g in c.groupby('ck')} for c in cap]; o = []
    for _ in range(n):
        s = rng.choice(cks, len(cks)); o.append([nguong(pd.concat([d[k] for k in s if k in d]))[0] for d in chi])
    return np.array(o)


def nhieu(F, sd=0.5, sv=0.5, hat=11, re='L'):
    """Them sai so ngau nhien vao vi tri (m, moi xe) va toc do (m/s) luc 3,5 s truoc; tinh lai gio du bao; ty le ma lead doan dung va nguong."""
    rng = np.random.default_rng(hat); q = PB.ok(F); n = len(q); t = {}
    for d, v, c, mv in (('di', 'vi', 'ci', re), ('dj', 'vj', 'cj', 'T')):
        e = np.empty(n); dd = np.maximum(q[d].values + rng.normal(0, sd, n), .05); vv = np.maximum(q[v].values + rng.normal(0, sv, n), 0.)
        for cl in np.unique(q[c].values):
            m = q[c].values == cl; e[m] = LT.can(dd[m], vv[m], LT.GIA_TOC[cl], LT.TOC_DO[mv][cl])
        t[d] = e
    z = q.copy(); z['lead'] = t['dj'] - t['di']; z['sm'] = 0; return nguong(z)


def muc4(ns, so, FS=None, FSg=None, buoc=(1, 2, 3)):
    Fa, Fb, X1 = ns['Fa'], ns['Fb'], ns['X1']; q = PB.ok(Fa); r = {}
    GIA = pd.concat([PB.khac_chu_ky(X1[k], b).assign(k=k) for k in X1 for b in buoc], ignore_index=True); g = PB.ok(GIA); r['GIA'] = GIA
    dt, l = (q.tj - q.ti).abs(), q.lead.abs(); dg = (g.tj - g.ti).abs(); n_, d_, _ = nguong(g)
    gan1 = q[l < 1]; tre = lambda z, w: float((z['t' + w] - (np.minimum(z.ti, z.tj) - 3.5) - z['e' + w]).mean())
    sau = np.concatenate([(gan1.tj - np.minimum(gan1.ti, gan1.tj) + 3.5 - gan1.ej)[gan1.y > .5], (gan1.ti - np.minimum(gan1.ti, gan1.tj) + 3.5 - gan1.ei)[gan1.y < .5]]); truoc = np.concatenate([(3.5 - gan1.ei)[gan1.y > .5], (3.5 - gan1.ej)[gan1.y < .5]])
    so.dat(QPhLead=f(d_, 1), QPhHalf=f(n_, 2), QPhClose=f(100 * (dg < .5).mean(), 1), QPassClose=f(100 * (dt < .5).mean(), 1), QDueClose=f(100 * (l < .5).mean(), 1), QLateSecond=f(sau.mean(), 1), QLateFirst=f(truoc.mean(), 1), QnGia=f(len(g)))
    A = gan(Fa, X1); B = gan(GIA, X1); M = lay_mau_ck([A, B]); hv = np.percentile(M[:, 0] - M[:, 1], [2.5, 97.5]); n1 = nguong(q)[0]; so.dat(QDiff=f(n1 - n_, 2), QDiffLo=f(hv[0], 2), QDiffHi=f(hv[1], 2)); r['mau'] = M
    if FS is not None: a, b = nguong(PB.ok(FS))[0], nguong(PB.ok(FSg))[0]; so.dat(QStrictReal=f(a, 2), QPhHalfStrict=f(b, 2))
    z = [nhieu(Fa, hat=h) for h in range(5)]; so.dat(QNoise=f(np.mean([x[1] for x in z]), 1), QNoiseHalf=f(np.mean([x[0] for x in z]), 2)); r['nhieu'] = z
    return r
