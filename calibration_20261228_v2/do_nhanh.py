"""Bản nhanh của các hàm đo chậm nhất trong lane-free/analysis (cùng công thức, cùng thứ tự dòng, cùng kết quả).

    import do_nhanh; do_nhanh.cai()

Thay Q.lam_tron, Q.xung_dot và LT.cap bằng bản không truy cập từng ô của pandas. Mã gốc giữ nguyên để đối chiếu:
kiem_do_nhanh.py so hai bản trên cùng một lượt mô phỏng, từng số một."""
import math

import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

import do_chi_so_tu_quy_dao as Q
import luat_thu_tu as LT

GOC = dict(lam_tron=Q.lam_tron, xung_dot=Q.xung_dot, cap=LT.cap)
_PINV = {}


# ---------------------------------------------------------------- làm trơn
def _tron(z, w, d):
    m = w // 2
    if w not in _PINV:
        x = np.arange(-m, m + 1) * Q.B
        _PINV[w] = (x, np.linalg.pinv(np.vander(x, 3, increasing=True)))
    x, P = _PINV[w]
    f = lambda c, u: (c[0] + c[1] * u + c[2] * u**2, c[1] + 2 * c[2] * u, 2 * c[2] + 0 * u)[d]
    out = np.convolve(z, (P[d] * (1, 1, 2)[d])[::-1], mode="same")
    out[:m], out[-m:] = f(P @ z[:w], x[:m]), f(P @ z[-w:], x[-m:])
    return out


def _huong(x, y, tam=0.8):
    lx, ly, moc = x.tolist(), y.tolist(), [0]
    x0, y0 = lx[0], ly[0]
    for i in range(1, len(lx)):
        if math.hypot(lx[i] - x0, ly[i] - y0) > 0.25:
            moc.append(i)
            x0, y0 = lx[i], ly[i]
    if len(moc) < 3:
        return np.full(len(x), np.arctan2(y[-1] - y[0], x[-1] - x[0])), np.zeros(len(x))
    kx, ky = x[moc], y[moc]
    ks = np.r_[0, np.cumsum(np.hypot(np.diff(kx), np.diff(ky)))]
    s = np.interp(np.arange(len(x)), moc, ks)
    a, b = np.clip(s - tam, 0, ks[-1]), np.clip(s + tam, 0, ks[-1])
    return np.arctan2(np.interp(b, ks, ky) - np.interp(a, ks, ky), np.interp(b, ks, kx) - np.interp(a, ks, kx)), s


def lam_tron(df, H=None, cua_so=1.1):
    cid = df.cid.values
    doi = np.flatnonzero(cid[1:] != cid[:-1]) + 1
    if H is not None or len(np.unique(cid)) != len(doi) + 1:          # video, hay dữ liệu chưa xếp theo xe
        return GOC["lam_tron"](df, H, cua_so)
    dau, cuoi = np.r_[0, doi], np.r_[doi, len(cid)]
    T, X, Y, K = df.t.values, df.x.values, df.y.values, np.asarray(df.cls, dtype=object)
    cot, n_, id_, lop = [[] for _ in range(7)], [], [], []
    for p, e in zip(dau.tolist(), cuoi.tolist()):
        if e - p < 8:
            continue
        t = T[p:e]
        g = np.arange(round(t[0], 1), t[-1] + 1e-6, Q.B)
        x, y = np.interp(g, t, X[p:e]), np.interp(g, t, Y[p:e])
        w = min(int(round(cua_so / Q.B)) | 1, len(g) if len(g) % 2 else len(g) - 1)
        if w < 5:
            continue
        sx, sy, ax, ay = _tron(x, w, 0), _tron(y, w, 0), _tron(x, w, 2), _tron(y, w, 2)
        h, s = _huong(sx, sy)
        c, k = np.cos(h), np.sin(h)
        for z, u in zip(cot, (g, sx, sy, h, _tron(x, w, 1) * c + _tron(y, w, 1) * k, ax * c + ay * k, s)):
            z.append(u)
        n_.append(len(g)); id_.append(cid[p]); lop.append(K[p])
    t, x, y, h, v, a, s = (np.concatenate(z) for z in cot)
    return pd.DataFrame(dict(cid=np.repeat(id_, n_), cls=np.repeat(np.array(lop, dtype=object), n_), t=t, x=x, y=y, h=h, v=v, a=a, s=s))


# ---------------------------------------------------------------- quỹ đạo từng xe, cắt sẵn một lần cho mỗi bảng D
def _cat(D):
    k = D.attrs.get("_cat")
    if k is None:
        cid = D.cid.values
        doi = np.flatnonzero(cid[1:] != cid[:-1]) + 1
        dau, cuoi = np.r_[0, doi], np.r_[doi, len(cid)]
        t, P, s, v, a = D.t.values, D[["x", "y"]].values, D.s.values, D.v.values, D.a.values
        k = _Cat({c: (t[p:e], P[p:e], s[p:e], v[p:e], a[p:e]) for c, p, e in zip(cid[dau].tolist(), dau.tolist(), cuoi.tolist())}, len(dau) == len(np.unique(cid)))
        D.attrs["_cat"] = k
    return k


class _Cat:
    """Không cho pandas chép sâu khi nó sao attrs sang bảng con."""
    def __init__(self, xe, gon): self.xe, self.gon, self.nho = xe, gon, []
    def __deepcopy__(self, _): return self
    def __copy__(self): return self
    def __eq__(self, o): return self is o
    __hash__ = object.__hash__


def _giao(P, R, hp, hr):
    if hp[0] > hr[1] + 1e-6 or hr[0] > hp[1] + 1e-6 or hp[2] > hr[3] + 1e-6 or hr[2] > hp[3] + 1e-6:
        return None
    return Q._giao(P, R)


def _hop(P): return (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max()) if len(P) else (1e9, -1e9, 1e9, -1e9)


def xung_dot(X, a, cua=8.0):
    V, C = X["V"], _cat(X["D"])
    if not C.gon:
        return GOC["xung_dot"](X, a, cua)
    V = V[(V.tin >= 0) & (V.tin < X["L"]) & V.tt.notna()]
    L, O = V[(V.arm == a) & (V.move == "L")], V[(V.arm == Q.DOI[a]) & (V.move == "T")]
    khoa = (a, cua, L.index.values, L.tin.values, L.tout.values, O.index.values, O.tin.values, O.tout.values)
    for k, z in C.nho:                                        # đã tính cho đúng bộ xe này
        if k[:2] == khoa[:2] and all(np.array_equal(p, q) for p, q in zip(k[2:], khoa[2:])):
            return z.copy()
    oid, oi, oo = O.index.tolist(), O.tin.values, O.tout.values
    xe = {}
    for q, j in enumerate(oid):
        tq, R, _, v, ac = C.xe[j]
        m = (tq >= oi[q] - .5) & (tq <= oo[q] + .5)
        R3 = R[m][::3]
        xe[q] = None if m.sum() < 9 else (tq, v, ac, R3, tq[m][::3], _hop(R3))
    dong = []
    for i, tin, tout in zip(L.index.tolist(), L.tin.values, L.tout.values):
        t, P, *_ = C.xe[i]
        m = (t >= tin - .5) & (t <= tout + .5)
        t, P = t[m][::3], P[m][::3]
        if len(t) < 3:
            continue
        hp = _hop(P)
        for q in np.flatnonzero((oo > tin - cua) & (oi < tout + cua)).tolist():
            if xe[q] is None:
                continue
            tq, v, ac, R3, t3, hr = xe[q]
            r = _giao(P, R3, hp, hr)
            if r is None:
                continue
            ti, tj = np.interp(r[0], np.arange(len(t)), t), np.interp(r[1], np.arange(len(t3)), t3)
            if abs(tj - ti) <= cua:
                w = (tq >= tj - 5) & (tq <= tj)
                vw = v[w]
                dong.append((i, oid[q], ti, tj, vw[0], vw.min(), ac[w].min(), vw[-1], tj - tq[w][int(np.argmin(vw))]))
    z = pd.DataFrame(dong, columns=["i", "j", "ti", "tj", "v5", "vmin", "amin", "vc", "som"])
    C.nho.append((khoa, z))
    return z.copy()


# ---------------------------------------------------------------- cặp cắt nhau cho quy tắc ai đi trước
def _can(d, v, a, vm):
    """LT.can cho số đơn."""
    vm = max(vm, v)
    da = (vm ** 2 - v ** 2) / (2 * a)
    return (math.sqrt(max(v * v + 2 * a * d, 0)) - v) / a if d <= da else (vm - v) / a + (d - da) / vm


def cap(X, a, re="L", nguong=0.9, cua=6.0, h=3.5, nhom=1.5):
    W, C = LT.bang(X), _cat(X["D"])
    if not C.gon:
        return GOC["cap"](X, a, re, nguong, cua, h, nhom)
    ok = W.tin.notna() & W.tout.notna()
    U, O = W[ok & (W.arm == a) & (W.move == re)], W[ok & (W.arm == Q.DOI[a]) & (W.move == "T")]
    oid, oi, oo, oc = O.index.tolist(), O.tin.values, O.tout.values, O.cls.tolist()
    cay = {}
    for q, j in enumerate(oid):
        tq, R = C.xe[j][:2]
        mq = np.flatnonzero((tq >= oi[q] - .2) & (tq <= oo[q] + .2))[::2]
        cay[q] = None if len(mq) < 5 else (mq, cKDTree(R[mq]), _hop(R[mq]))
    r = []
    for i, tin, tout, ci in zip(U.index.tolist(), U.tin.values, U.tout.values, U.cls.tolist()):
        t, P, s = C.xe[i][:3]
        idx = np.flatnonzero((t >= tin - .2) & (t <= tout + .2))[::2]
        if len(idx) < 5:
            continue
        Pi = P[idx]
        hp = _hop(Pi)
        for q_ in np.flatnonzero((oo > tin - cua) & (oi < tout + cua)).tolist():
            if cay[q_] is None:
                continue
            mq, cayq, hr = cay[q_]
            if hp[0] > hr[1] + 1 or hr[0] > hp[1] + 1 or hp[2] > hr[3] + 1 or hr[2] > hp[3] + 1:
                continue
            d, q = cayq.query(Pi, distance_upper_bound=nguong)
            z = np.flatnonzero(np.isfinite(d))
            if not len(z):
                continue
            tq, _, sq, vq, _ = C.xe[oid[q_]]
            a0, b0 = idx[z[0]], mq[q[z[0]]]
            ti, tj = t[a0], tq[b0]
            if abs(ti - tj) > cua:
                continue
            w = (tq >= tj - 5) & (tq <= tj)
            r.append((a, i, oid[q_], ci, oc[q_], ti, tj, s[a0], sq[b0], np.abs(vq[w]).min() if w.any() else np.nan))
    P = pd.DataFrame(r, columns="arm i j ci cj ti tj si sj vmin_j".split())
    if not len(P):
        return P.assign(di=[], vi=[], dj=[], vj=[], ei=[], ej=[], gm=[], gf=[])
    nan = float("nan")

    def luc(c, t0, s1, loai, mv):
        t, _, s, v, _ = C.xe[c]
        k = int(t.searchsorted(t0))
        if k >= len(t) or t[k] - t0 > .2:
            return nan, nan, nan
        d, vk = float(s1 - s[k]), abs(float(v[k]))
        return d, vk, _can(d, vk, LT.GIA_TOC[loai], LT.TOC_DO[mv][loai]) if d > 0 else 0.0 - (t0 - float(t[min(len(t) - 1, int(s.searchsorted(s1)))]))
    dong = [(i, j, ci, cj, float(ti), float(tj), float(si), float(sj)) for _, i, j, ci, cj, ti, tj, si, sj, _ in r]
    theo_i, theo_j = {}, {}
    for x in dong:
        theo_i.setdefault(x[0], []).append(x)
        theo_j.setdefault(x[1], []).append(x)
    ra = []
    for i, j, ci, cj, ti, tj, si, sj in dong:
        t0 = min(ti, tj) - h
        di, vi, ei = luc(i, t0, si, ci, re)
        dj, vj, ej = luc(j, t0, sj, cj, "T")
        gm = gf = 0.0
        if math.isfinite(ei) and math.isfinite(ej):
            for p in theo_j[j]:
                if p[0] == i or abs(p[4] - ti) > 6:
                    continue
                e = luc(p[0], t0, p[6], p[2], re)[2]
                if 0 <= ei - e <= nhom and e < luc(j, t0, p[7], cj, "T")[2]:
                    gm = 1.0
                    break
            for p in theo_i[i]:
                if p[1] == j or abs(p[5] - tj) > 6:
                    continue
                e = luc(p[1], t0, p[7], p[3], "T")[2]
                if 0 <= ej - e <= nhom and e < luc(i, t0, p[6], ci, re)[2]:
                    gf = 1.0
                    break
        ra.append((di, vi, dj, vj, ei, ej, gm, gf))
    P[["di", "vi", "dj", "vj", "ei", "ej", "gm", "gf"]] = ra
    return P


def cai():
    Q.lam_tron, Q.xung_dot, LT.cap = lam_tron, xung_dot, cap


def go():
    Q.lam_tron, Q.xung_dot, LT.cap = GOC["lam_tron"], GOC["xung_dot"], GOC["cap"]
