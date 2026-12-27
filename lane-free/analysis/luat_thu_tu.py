"""Ai di truoc o cho hai duong xe cat nhau: dung mau cap va uoc luong logit, cung mot cach cho video va mo phong.

Mot cap = xe re trai (hoac quay dau) tu nhanh a va xe di thang tu nhanh doi dien, di qua cung mot diem (tam hai xe cach
nhau duoi 0,9 m) trong vong 6 s. Dac trung lay tai thoi diem 3,5 s truoc khi xe dau tien toi diem do: tu quang duong con
lai doc theo vet cua chinh no va toc do luc do, moi xe con can bao nhieu giay neu tang toc nhu loai xe cua no toi toc do
thuong dung. lead = (thoi gian cua xe thang) - (thoi gian cua xe re).

Nhom (gm, gf) cung chi dung nhung gi biet duoc tai thoi diem do: gm = 1 neu co xe re trai khac, theo cung cach du bao,
se cat duong cua cung xe thang truoc xe thang va trong 1,5 s truoc xe re dang xet; gf tuong tu cho xe thang khac.
(Truoc 25/12/2026 18:35, gm va gf duoc tinh tu gio qua that, tuc la da lo ket qua.)"""
import numpy as np, pandas as pd
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from scipy.special import expit
import do_chi_so_tu_quy_dao as Q

GIA_TOC = {"MC": 1.3, "CAR": 0.95, "HV": 0.8}
TOC_DO = {"T": {"MC": 8.3, "CAR": 7.0, "HV": 6.0}, "L": {"MC": 6.0, "CAR": 5.0, "HV": 4.5}, "U": {"MC": 3.5, "CAR": 2.8, "HV": 2.5}}
COT = ["lead", "cm", "cf", "sm", "sf", "gm", "gf"]


def bang(X):
    if "_W" not in X:
        X["_W"] = Q.bang_xe(X["D"], X["V"][["cls", "arm", "to", "move"]], Q.vach_dung(X["K"]))
    return X["_W"]


def can(d, v, a, vm):
    """Giay de di het d (m) tu toc do v, tang toc a toi vm (giu v neu da nhanh hon)."""
    vm = np.maximum(vm, v); da = (vm ** 2 - v ** 2) / (2 * a)
    return np.where(d <= da, (np.sqrt(np.maximum(v * v + 2 * a * d, 0)) - v) / a, (vm - v) / a + (d - da) / vm)


def cap(X, a, re="L", nguong=0.9, cua=6.0, h=3.5, nhom=1.5):
    W = bang(X); ok = W.tin.notna() & W.tout.notna()
    U, O = W[ok & (W.arm == a) & (W.move == re)], W[ok & (W.arm == Q.DOI[a]) & (W.move == "T")]
    D = X["D"]; D = D[D.cid.isin(U.index) | D.cid.isin(O.index)]
    G = {c: (g.t.values, g[["x", "y"]].values, g.s.values, g.v.abs().values) for c, g in D.groupby("cid", sort=False)}
    r = []
    for i, u in U.iterrows():
        t, P, s, v = G[i]; idx = np.flatnonzero((t >= u.tin - .2) & (t <= u.tout + .2))[::2]
        if len(idx) < 5: continue
        for j in O.index[(O.tout.values > u.tin - cua) & (O.tin.values < u.tout + cua)]:
            tq, R, sq, vq = G[j]; mq = np.flatnonzero((tq >= O.tin[j] - .2) & (tq <= O.tout[j] + .2))[::2]
            if len(mq) < 5: continue
            d, q = cKDTree(R[mq]).query(P[idx], distance_upper_bound=nguong); z = np.flatnonzero(np.isfinite(d))
            if not len(z): continue
            a0, b0 = idx[z[0]], mq[q[z[0]]]; ti, tj = t[a0], tq[b0]
            if abs(ti - tj) > cua: continue
            w = (tq >= tj - 5) & (tq <= tj)
            r.append((a, i, j, U.cls[i], O.cls[j], ti, tj, s[a0], sq[b0], vq[w].min() if w.any() else np.nan))
    P = pd.DataFrame(r, columns="arm i j ci cj ti tj si sj vmin_j".split())
    if not len(P): return P.assign(di=[], vi=[], dj=[], vj=[], ei=[], ej=[], gm=[], gf=[])

    def luc(c, t0, s1, loai, mv):
        """Xe c luc t0 con cach diem s1 (doc vet cua no) bao xa, nhanh bao nhieu, va con can bao nhieu giay."""
        t, _, s, v = G[c]; k = int(np.searchsorted(t, t0))
        if k >= len(t) or t[k] - t0 > .2: return np.nan, np.nan, np.nan
        d = s1 - s[k]; return d, v[k], float(can(d, v[k], GIA_TOC[loai], TOC_DO[mv][loai])) if d > 0 else 0.0 - (t0 - t[min(len(t) - 1, int(np.searchsorted(s, s1)))])
    r = []; theo_j = {j: g for j, g in P.groupby("j")}; theo_i = {i: g for i, g in P.groupby("i")}
    for x in P.itertuples():
        t0 = min(x.ti, x.tj) - h; di, vi, ei = luc(x.i, t0, x.si, x.ci, re); dj, vj, ej = luc(x.j, t0, x.sj, x.cj, "T"); gm = gf = 0.0
        if np.isfinite(ei) and np.isfinite(ej):
            for p in theo_j[x.j].itertuples():                # xe re khac, du bao cat duong cua xe thang nay truoc no
                if p.i == x.i or abs(p.ti - x.ti) > 6: continue
                e, f = luc(p.i, t0, p.si, p.ci, re)[2], luc(x.j, t0, p.sj, x.cj, "T")[2]
                if e < f and 0 <= ei - e <= nhom: gm = 1.0; break
            for p in theo_i[x.i].itertuples():                # xe thang khac, du bao qua truoc xe re nay
                if p.j == x.j or abs(p.tj - x.tj) > 6: continue
                e, f = luc(p.j, t0, p.sj, p.cj, "T")[2], luc(x.i, t0, p.si, x.ci, re)[2]
                if e < f and 0 <= ej - e <= nhom: gf = 1.0; break
        r.append((di, vi, dj, vj, ei, ej, gm, gf))
    P[["di", "vi", "dj", "vj", "ei", "ej", "gm", "gf"]] = r
    return P


def mau(X, arms=("NE", "SW"), re="L"):
    F = pd.concat([cap(X, a, re) for a in arms], ignore_index=True)
    F["lead"] = F.ej - F.ei; F["cm"] = (F.ci != "MC") * 1.0; F["cf"] = (F.cj != "MC") * 1.0
    F["sm"] = (F.vi < 1) * 1.0; F["sf"] = (F.vj < 1) * 1.0; F["y"] = (F.ti < F.tj) * 1.0
    return F


def khop(F, cot=COT, phat=0.0):
    """Logit P(xe re di truoc); tra ve (he so, sai so chuan, ty le doan dung)."""
    F = F[F[cot].notna().all(axis=1)]; X = np.c_[np.ones(len(F)), F[cot].values.astype(float)]; y = F.y.values
    f = lambda b: (np.logaddexp(0, X @ b) - y * (X @ b)).mean() + phat * (b[1:] ** 2).sum()
    g = lambda b: X.T @ (expit(X @ b) - y) / len(y) + 2 * phat * np.r_[0, b[1:]]
    r = minimize(f, np.zeros(X.shape[1]), jac=g, method="BFGS"); p = expit(X @ r.x)
    H = (X * (p * (1 - p))[:, None]).T @ X
    return r.x, np.sqrt(np.diag(np.linalg.pinv(H))), float(((p > .5) == (y > .5)).mean())


def gan_ck(F, Xs):
    """Them cot ck = chu ky den (LVL bat xanh) chua cap do; Xs: {k: du lieu}. Cac cap trong mot chu ky khong doc lap nhau."""
    F = F.copy(); F["ck"] = 0
    for k, X in Xs.items():
        m = F.k == k; F.loc[m, "ck"] = 1000 * int(k) + np.searchsorted(np.asarray(X["ON"]["LVL"], float), np.minimum(F.ti[m], F.tj[m]).values)
    return F


def se_cum(F, b, cot=COT):
    """Sai so chuan cua he so logit khi cac cap cung chu ky den tuong quan voi nhau (gop theo cot ck)."""
    F = F[F[cot].notna().all(axis=1)]; X = np.c_[np.ones(len(F)), F[cot].values.astype(float)]; b = np.asarray(b); p = expit(X @ b); H = np.linalg.pinv((X * (p * (1 - p))[:, None]).T @ X)
    g = pd.DataFrame(X * (F.y.values - p)[:, None]).groupby(F.ck.values).sum().values; n = len(g)
    return np.sqrt(np.diag(H @ (g.T @ g) @ H) * n / (n - 1))


def doan(F, b, cot=COT):
    F = F[F[cot].notna().all(axis=1)]; return expit(np.c_[np.ones(len(F)), F[cot].values.astype(float)] @ np.asarray(b)), F.y.values


# ---- hai xe cung mot nhanh co duong cat nhau: khong ai co quyen uu tien
CUNG = (("U_CAR", "U", ("CAR", "HV"), ("L", "T"), ("NE", "SW")), ("U_MC", "U", ("MC",), ("L", "T"), ("NE", "SW")), ("L_CAR", "L", ("CAR", "HV"), ("T",), ("NE", "SW")),
        ("L_MC", "L", ("MC",), ("T",), ("NE", "SW")), ("L_HDT", "L", ("MC", "CAR", "HV"), ("T",), ("NW", "SE")))


def cap_cung(X, a, re, loai, doi, nguong=0.9, cua=6.0, h=3.5, lech=0.8):
    """Cap = xe re (hoac quay dau) i va xe j cung nhanh, xuat phat ben trai i (gan dai phan cach hon it nhat ``lech`` m o vach dung) ma i phai cat qua.
    Dac trung giong ``cap``: gio du bao toi diem cat cua moi xe, lay ``h`` giay truoc khi xe dau tien toi do."""
    W = bang(X); ok = W.tin.notna() & W.tout.notna(); U, O = W[ok & (W.arm == a) & (W.move == re) & W.cls.isin(loai)], W[ok & (W.arm == a) & W.move.isin(list(doi))]
    D = X["D"]; D = D[D.cid.isin(U.index) | D.cid.isin(O.index)]; G = {c: (g.t.values, g[["x", "y"]].values, g.s.values, g.v.abs().values) for c, g in D.groupby("cid", sort=False)}; r = []
    for i, u in U.iterrows():
        t, P, s, v = G[i]; idx = np.flatnonzero((t >= u.tin - .2) & (t <= u.tout + .2))[::2]
        if len(idx) < 5: continue
        for j in O.index[(O.tout.values > u.tin - cua) & (O.tin.values < u.tout + cua) & (O.pos.values < u.pos - lech)]:
            tq, R, sq, vq = G[j]; mq = np.flatnonzero((tq >= O.tin[j] - .2) & (tq <= O.tout[j] + .2))[::2]
            if len(mq) < 5: continue
            d, q = cKDTree(R[mq]).query(P[idx], distance_upper_bound=nguong); z = np.flatnonzero(np.isfinite(d))
            if not len(z): continue
            a0, b0 = idx[z[0]], mq[q[z[0]]]; ti, tj = t[a0], tq[b0]
            if abs(ti - tj) > cua: continue
            t0 = min(ti, tj) - h; k, l = int(np.searchsorted(t, t0)), int(np.searchsorted(tq, t0))
            if k >= len(t) or l >= len(tq) or t[k] - t0 > .2 or tq[l] - t0 > .2: continue
            mv = O.move[j]; ei = float(can(max(s[a0] - s[k], 0), v[k], GIA_TOC[u.cls], TOC_DO[re][u.cls])); ej = float(can(max(sq[b0] - sq[l], 0), vq[l], GIA_TOC[O.cls[j]], TOC_DO[mv][O.cls[j]]))
            r.append((a, i, j, u.cls, O.cls[j], mv, ti, tj, ei, ej))
    return pd.DataFrame(r, columns="arm i j ci cj mj ti tj ei ej".split())


def mau_cung(Xs, h=3.5):
    """Moi cap cung nhanh cua nhieu doan. Xs: danh sach du lieu."""
    o = [cap_cung(X, a, re, loai, doi, h=h).assign(k=k, nhom=n) for n, re, loai, doi, arms in CUNG for k, X in enumerate(Xs) for a in arms]
    F = pd.concat([x for x in o if len(x)], ignore_index=True); F["lead"] = F.ej - F.ei; F["y"] = (F.ti < F.tj) * 1.0; return F


def bang_cung(F):
    """{nhom: (so cap, ti le dung cua 'ai toi truoc di truoc', lead de di truoc trong nua so lan, sai so chuan)}."""
    o = {}
    for n, q in F.groupby("nhom", sort=False):
        b, se, _ = khop(q, ["lead"], 1e-4); o[n] = (len(q), float(((q.lead > 0) == (q.y > .5)).mean()), float(-b[0] / b[1]), float(se[0] / b[1]))
    return o
