"""Đo các chỉ số hành vi từ quỹ đạo, bằng CÙNG một bộ đo cho video và cho mô phỏng.

Dùng
    python3 do_chi_so_tu_quy_dao.py "Output LeVanLuong"                 # ba video giờ 1 -> chi_so_do_lai.csv
    python3 do_chi_so_tu_quy_dao.py "Output LeVanLuong" chay1.npz ...   # thêm cột cho từng lượt mô phỏng
                                                                        # (npz do chay_mo_phong_ghi_quy_dao.py ghi)
Cần numpy, pandas và tệp den_LVL_HDT_theo_video.csv trong thư mục dữ liệu.

Cách đo
- Điểm x_m, y_m trong tệp quỹ đạo là GIỮA CẠNH DƯỚI của khung bao trong ảnh, không phải tâm xe. Ở đây
  nó được đưa về tâm xe trên mặt đường nhờ phép chiếu camera -> mặt đường (khớp lại từ chính dữ liệu).
- Vị trí, vận tốc, gia tốc: Savitzky-Golay bậc 2, cửa sổ 1,1 s, cho cả video và mô phỏng.
- Vạch đếm: đúng các vạch của phần mềm đếm xe trong bảng Excel gốc (đọc từ ảnh aligned_start_preview.jpg).
  Trong mô phỏng, các vạch này được đặt theo khoảng cách tới vạch dừng và dải phân cách của từng nhánh.
  Bốn dòng "_vd" đo thời gian qua nút với vạch đặt tại vạch dừng, như bảng trong thư mục recompute_time.
- Hệ mét: mét BEV của video. Toạ độ mô phỏng được nhân 1,05 cho khớp khoảng cách giữa các vạch dừng, nên tốc độ và
  gia tốc của mô phỏng trong bảng cũng lớn hơn trị số trong mô hình 5 %.
- Chỉ dùng giờ 1. Giờ 2 để dành kiểm định.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

GIO1 = ["12h30_12h50", "12h50_13h10", "13h10_13h30"]
NHANH = ("NE", "SW", "NW", "SE")
DOI = {"NE": "SW", "SW": "NE", "NW": "SE", "SE": "NW"}
PHA = {"NE": "LVL", "SW": "LVL", "NW": "NW", "SE": "SE"}
LOAI = {"xe_may_dap": "MC", "o_to_con": "CAR", "xe_nang": "HV"}
HUONG = {"Đi thẳng": "T", "Rẽ trái": "L", "Rẽ phải": "R", "Quay đầu": "U"}
DAI, RONG = {"MC": 1.9, "CAR": 4.5, "HV": 9.0}, {"MC": 0.7, "CAR": 1.75, "HV": 2.45}
B = 0.1                                      # bước thời gian, s
# Vạch đếm của phần mềm, mét BEV
VACH = {"NE_in": [[81.67, 36.48], [60.25, 47.05], [61.35, 49.66]], "NE_out": [[61.38, 56.90], [42.87, 64.48]],
        "SW_in": [[24.36, 26.53], [46.03, 15.98], [44.02, 12.77]], "SW_out": [[43.78, 14.07], [64.95, 3.55]],
        "NW_in": [[67.79, 5.80], [62.38, 8.82], [71.68, 21.54], [75.39, 18.90]], "NW_out": [[75.39, 18.90], [82.94, 32.78]],
        "SE_in": [[27.56, 44.96], [30.75, 42.49], [39.96, 58.58], [36.24, 62.26]], "SE_out": [[20.43, 30.78], [27.84, 45.35]]}
VACH = {k: np.array(v) for k, v in VACH.items()}
# Khung từng nhánh: mút vạch dừng phía dải phân cách, hướng vào nút (trục y hướng xuống)
_V = {"NE": ([67.18, 51.32], [-0.4415, -0.8973]), "SW": ([38.57, 13.84], [0.4097, 0.9122]),
      "NW": ([75.40, 18.90], [-0.8758, 0.4826]), "SE": ([28.33, 47.93], [0.8313, -0.5558])}
# Cùng khung đó trong mô hình (UTM trừ (583630, 2322945), lật y, nhân 1,05)
TY_LE, GOC_UTM = 1.05, (583630.0, 2322945.0)
_M = {"NE": ([14.463, -16.774], [-0.7996, 0.6006]), "SW": ([-18.521, 17.412], [0.7932, -0.6089]),
      "NW": ([-21.536, -19.999], [0.6929, 0.7210]), "SE": ([19.358, 19.816], [-0.7855, -0.6189])}


def phep_doi(code):
    """Hàm đổi toạ độ UTM của mô hình (hình học 25/12/2026, scripts/build_layout.py) sang mét BEV của video."""
    import importlib.util
    import math
    tep = Path(code) / "python-simulation" / "scripts" / "build_layout.py"
    sp = importlib.util.spec_from_file_location("bl", tep)
    bl = importlib.util.module_from_spec(sp); sp.loader.exec_module(bl)
    if not hasattr(bl, "BRT_LANES"):          # hình học cũ (24/12/2026): giữ toạ độ UTM
        return None
    goc, xoay, A, C = np.array(GOC_BEV), XOAY_BEV, [], []
    for a, v in bl.ARMS.items():
        b = math.radians(v["bearing"] + xoay)
        u = np.array([math.sin(b), -math.cos(b)])
        n = np.array([u[1], -u[0]])
        for s in (0, 10, 25, 60):
            for t in (-15, 0, 15):
                A.append(bl.ll(bl.P(a, s, t))); C.append(goc + s * u + t * n)
    A, C = np.array(A), np.array(C)
    c0 = A.mean(0)
    M, *_ = np.linalg.lstsq(np.c_[A - c0, np.ones(len(A))], C, rcond=None)
    return lambda P: np.c_[np.asarray(P) - c0, np.ones(len(P))] @ M


GOC_BEV, XOAY_BEV = (52.44, 32.19), 101.7    # gốc toạ độ của mô hình trong hệ BEV; phương vị BEV - phương vị thật


def _khung(d):
    return {a: (np.array(g), np.array(u), np.array([-u[1], u[0]])) for a, (g, u) in d.items()}


KV, KM = _khung(_V), _khung(_M)


def cuc_bo(P, k):
    d = np.atleast_2d(P) - k[0]
    return np.c_[d @ k[1], d @ k[2]]         # (dọc trục từ vạch dừng, ngang từ dải phân cách về phía lề)


VACH_M = {n: np.array([KM[n[:2]][0] + s * KM[n[:2]][1] + l * KM[n[:2]][2] for s, l in cuc_bo(P, KV[n[:2]])])
          for n, P in VACH.items()}


def vach_dung(K):
    """Vạch vào và vạch ra đặt gần vạch dừng của mỗi nhánh, như bảng tính lại trong thư mục recompute_time
    (vị trí suy ngược từ quỹ đạo, tái tạo trung vị của bảng đó với sai số trung bình 0,05 s)."""
    vao, ra = dict(NE=1.5, SW=0.5, NW=0.5, SE=0.5), dict(NE=0.5, SW=1.0, NW=0.0, SE=1.5)
    d = lambda a, s, l: K[a][0] + s * K[a][1] + l * K[a][2]
    return {**{a + "_in": np.array([d(a, vao[a], -6), d(a, vao[a], 24)]) for a in NHANH},
            **{a + "_out": np.array([d(a, ra[a], -32), d(a, ra[a], -0.5)]) for a in NHANH}}


# ------------------------------------------------------------------ quỹ đạo
def _h(P, H):
    q = np.c_[P, np.ones(len(P))] @ H.T
    return q[:, :2] / q[:, 2:]


def phep_chieu(d, n=1500):
    """Ma trận 3x3 camera -> mặt đường (m), khớp từ các cặp điểm có sẵn trong tệp."""
    s = d.sample(n, random_state=0)
    a, b = s[["x_cam_ref", "y_cam_ref"]].values, s[["x_m", "y_m"]].values

    def chuan(p):
        c, k = p.mean(0), np.sqrt(2) / np.hypot(*(p - p.mean(0)).T).mean()
        return np.array([[k, 0, -k * c[0]], [0, k, -k * c[1]], [0, 0, 1]])
    Ta, Tb = chuan(a), chuan(b)
    p, q = _h(a, Ta), _h(b, Tb)
    M = []
    for (x, y), (u, v) in zip(p, q):
        M += [[-x, -y, -1, 0, 0, 0, u * x, u * y, u], [0, 0, 0, -x, -y, -1, v * x, v * y, v]]
    H = np.linalg.inv(Tb) @ np.linalg.svd(np.array(M))[2][-1].reshape(3, 3) @ Ta
    return H / H[2, 2]


def ve_tam(r, h, k, H, Hi):
    """Từ giữa cạnh dưới khung bao về tâm thân xe trên mặt đường."""
    L, W = DAI[k], RONG[k]
    u = np.c_[np.cos(h), np.sin(h)]
    n = np.c_[-u[:, 1], u[:, 0]]
    c = r.copy()
    for _ in range(4):
        g = np.array([_h(c + a * L * u + b * W * n, Hi) for a in (.5, -.5) for b in (.5, -.5)])
        day = _h(np.c_[(g[..., 0].min(0) + g[..., 0].max(0)) / 2, g[..., 1].max(0)], H)
        c = c + (r - day)
    return c


def _tron(z, w, d=0):
    """Savitzky-Golay bậc 2, cửa sổ w mẫu, đạo hàm bậc d; hai đầu dùng đa thức của cửa sổ sát mép."""
    m = w // 2
    x = np.arange(-m, m + 1) * B
    P = np.linalg.pinv(np.vander(x, 3, increasing=True))
    f = lambda c, u: (c[0] + c[1] * u + c[2] * u**2, c[1] + 2 * c[2] * u, 2 * c[2] + 0 * u)[d]
    out = np.convolve(z, (P[d] * (1, 1, 2)[d])[::-1], mode="same")
    out[:m], out[-m:] = f(P @ z[:w], x[:m]), f(P @ z[-w:], x[-m:])
    return out


def huong_di(x, y, tam=0.8):
    """Hướng theo quãng đường đã đi (bỏ qua rung khi đứng) và quãng đường tích luỹ."""
    moc = [0]
    for i in range(1, len(x)):
        if np.hypot(x[i] - x[moc[-1]], y[i] - y[moc[-1]]) > 0.25:
            moc.append(i)
    if len(moc) < 3:
        return np.full(len(x), np.arctan2(y[-1] - y[0], x[-1] - x[0])), np.zeros(len(x))
    kx, ky = x[moc], y[moc]
    ks = np.r_[0, np.cumsum(np.hypot(np.diff(kx), np.diff(ky)))]
    s = np.interp(np.arange(len(x)), moc, ks)
    a, b = np.clip(s - tam, 0, ks[-1]), np.clip(s + tam, 0, ks[-1])
    return np.arctan2(np.interp(b, ks, ky) - np.interp(a, ks, ky), np.interp(b, ks, kx) - np.interp(a, ks, kx)), s


def lam_tron(df, H=None, cua_so=1.1):
    """cid, cls, t, x, y -> lưới 0,1 s: thêm h, v, a, s. Có H thì đưa về tâm xe."""
    Hi = None if H is None else np.linalg.inv(H)
    out = []
    for cid, q in df.groupby("cid", sort=False):
        if len(q) < 8:
            continue
        t = q.t.values
        g = np.arange(round(t[0], 1), t[-1] + 1e-6, B)
        x, y = np.interp(g, t, q.x.values), np.interp(g, t, q.y.values)
        w = min(int(round(cua_so / B)) | 1, len(g) if len(g) % 2 else len(g) - 1)
        if w < 5:
            continue
        f = lambda z, d: _tron(z, w, d)
        sx, sy, ax, ay = f(x, 0), f(y, 0), f(x, 2), f(y, 2)
        h, s = huong_di(sx, sy)
        k = q.cls.iloc[0]
        if H is not None:
            c = ve_tam(np.c_[sx, sy], h, k, H, Hi)
            sx, sy = f(c[:, 0], 0), f(c[:, 1], 0)
            vx, vy = np.gradient(sx, B), np.gradient(sy, B)
        else:
            vx, vy = f(x, 1), f(y, 1)
        out.append(pd.DataFrame(dict(cid=cid, cls=k, t=g, x=sx, y=sy, h=h, v=vx * np.cos(h) + vy * np.sin(h),
                                     a=ax * np.cos(h) + ay * np.sin(h), s=s)))
    return pd.concat(out, ignore_index=True)


# ------------------------------------------------------------------ bảng xe
def cat_vach(d, duong):
    c, t, p = d.cid.values, d.t.values, d[["x", "y"]].values
    m = c[1:] == c[:-1]
    a, b, ta, tb, cc = p[:-1][m], p[1:][m], t[:-1][m], t[1:][m], c[1:][m]
    out, da = [], 0.0
    for q, r in zip(duong[:-1], np.diff(duong, axis=0)):
        s, w = b - a, a - q
        den = r[0] * s[:, 1] - r[1] * s[:, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            u, k = (w[:, 0] * s[:, 1] - w[:, 1] * s[:, 0]) / den, (w[:, 0] * r[1] - w[:, 1] * r[0]) / den
        ok = (np.abs(den) > 1e-12) & (u >= 0) & (u < 1) & (k >= 0) & (k < 1)
        out.append(pd.DataFrame(dict(cid=cc[ok], t=ta[ok] + k[ok] * (tb - ta)[ok], pos=da + u[ok] * np.hypot(*r))))
        da += np.hypot(*r)
    return pd.concat(out).sort_values(["cid", "t"])


def vao_muon(D, V, vach, xa=8.0):
    """Lúc vào nút của mọi xe. Khoảng 3 % số xe, phần lớn là xe máy ở NW, chỉ được thấy khi đã qua vạch vào vài mét
    (bị xe khác che lúc xếp hàng): giờ vào của chúng tính lùi từ điểm đầu của quỹ đạo. Không tính xe đã ở trong nút
    lúc video bắt đầu và mảnh nối tiếp của một xe đã qua vạch rồi mất dấu."""
    vao, g = V.tin.copy(), D.groupby("cid", sort=False)
    dau, cuoi = g[["t", "x", "y", "v"]].first(), g[["t", "x", "y", "h", "v"]].last()
    dut = cuoi[cuoi.index.isin(V.index[V.tin.notna() & V.tout.isna()])]
    for a in NHANH:
        q = vach[a + "_in"]
        if len(q) != 2:
            continue
        r = q[1] - q[0]
        dai = np.hypot(*r)
        e = r / dai
        n = np.array([-e[1], e[0]])
        co = cuoi[cuoi.index.isin(V.index[(V.arm == a) & V.tin.notna()])]
        if len(co) and np.median((co[["x", "y"]].values - q[0]) @ n) < 0:
            n = -n
        P = dau[dau.index.isin(V.index[(V.arm == a) & V.tin.isna()])]
        w = P[["x", "y"]].values - q[0]
        s, u = w @ n, w @ e
        for i in np.flatnonzero((s > 0) & (s < xa) & (u > -1) & (u < dai + 1) & (P.t.values > D.t.min() + 1.0)):
            t, x, y, v = P.iloc[i][["t", "x", "y", "v"]]
            z = dut[(dut.t <= t + .3) & (dut.t >= t - 4)]
            if len(z):
                di = np.maximum(z.v, 0) * np.maximum(t - z.t, 0)
                if min(np.hypot(z.x + np.cos(z.h) * di - x, z.y + np.sin(z.h) * di - y).min(),
                       np.hypot(z.x - x, z.y - y).min()) < 2.0:
                    continue
            vao[P.index[i]] = t - s[i] / max(0.75 * v, 1.0)
    return vao


def bang_xe(D, M, vach):
    V = M.copy()
    V["tin"] = V["tout"] = V["pos"] = np.nan
    vao, ra = D.cid.map(M.arm), D.cid.map(M.to)
    for a in NHANH:
        f = cat_vach(D[vao == a], vach[a + "_in"]).groupby("cid").first()
        V.loc[f.index, "tin"], V.loc[f.index, "pos"] = f.t, f.pos
        f = cat_vach(D[ra == a], vach[a + "_out"]).groupby("cid").t.last()
        V.loc[f.index, "tout"] = f
    V.loc[V.tout <= V.tin, "tout"] = np.nan
    V["tt"] = V.tout - V.tin
    t = D.t.values
    q = D[(t >= D.cid.map(V.tin).values) & (t <= D.cid.map(V.tout).values)]
    g = q.groupby("cid")
    V["dung"] = ((q.v < 0.5).groupby(q.cid).sum() * B).reindex(V.index).fillna(0.0)
    V["quang"] = g.s.last() - g.s.first()
    V["vao"] = vao_muon(D, V, vach)
    return V


def doc_video(goc, v):
    """Một video -> dict(D quỹ đạo, V bảng xe, ON giờ bật xanh, L độ dài, K khung, N vạch)."""
    goc = Path(goc)
    d = pd.read_csv(goc / f"output_trajectories_{v}" / "trajectories_all.csv").sort_values(["cid", "time_sec"])
    H = phep_chieu(d)
    q = pd.DataFrame(dict(cid=d.cid, cls=d.veh_type.map(LOAI), t=d.time_sec, x=d.x_m, y=d.y_m))
    D = lam_tron(q, H)
    g = d.groupby("cid")
    M = pd.DataFrame(dict(cls=g.veh_type.first().map(LOAI), arm=g.entry_arm.first(), to=g.exit_arm.first(),
                          move=g.direction.first().map(HUONG)))
    den = pd.read_csv(goc / "den_LVL_HDT_theo_video.csv", encoding="utf-8-sig")
    den = den[den.video == v]
    ON = {p: np.sort(den[den.den == n].bat_xanh_s.dropna().astype(float).values)
          for p, n in (("LVL", "LVL"), ("NW", "NW đi thẳng"), ("SE", "SE"))}
    return dict(D=D, V=bang_xe(D, M, VACH), ON=ON, L=float(den.video_dai_s.iloc[0]), K=KV, N=VACH)


def doc_mo_phong(tep):
    z = np.load(tep, allow_pickle=False)
    t0 = float(z["t_off"])
    loai = np.array([{"motorbike": "MC", "car": "CAR", "heavy": "HV"}[str(k)] for k in z["kinds"]])
    bev = "he" in z.files and str(z["he"]) == "bev"      # hình học mới: cùng hệ mét, cùng vạch với video
    x, y = (z["x"], z["y"]) if bev else ((z["x"] - GOC_UTM[0]) * TY_LE, -(z["y"] - GOC_UTM[1]) * TY_LE)
    d = pd.DataFrame(dict(cid=z["vid"].astype(int), cls=loai[z["kind"].astype(int)], t=np.round(z["t"] - t0, 2), x=x, y=y))
    D = lam_tron(d.sort_values(["cid", "t"]))
    M = pd.DataFrame([json.loads(str(r))[:5] for r in z["records"]], columns=["cid", "arm", "to", "move", "cls"]).set_index("cid")
    M = M[M.index.isin(D.cid.unique())][["cls", "arm", "to", "move"]]
    h = z["heads"]
    bat = lambda c: h[1:, 0][(h[1:, c] == 0) & (h[:-1, c] != 0)] - t0
    return dict(D=D, V=bang_xe(D, M, VACH if bev else VACH_M), ON={"LVL": bat(1), "NW": bat(2), "SE": bat(4)},
                L=float(z["t_end"]) - t0, K=KV if bev else KM, N=VACH if bev else VACH_M)


# ------------------------------------------------------------------ từng nhóm chỉ số
def duong_xa(X, a, den=20.0):
    """Số xe (thẳng, trái, quay đầu) đã qua vạch vào theo giây sau khi bật xanh; mỗi hàng một chu kỳ."""
    V = X["V"]
    luoi = np.arange(-4, den + 0.5, 0.5)
    t = np.sort(V[(V.arm == a) & V.move.isin(["T", "L", "U"]) & V.tin.notna()].tin.values)
    on = [o for o in X["ON"][PHA[a]] if o > 4 and o + den < X["L"]]
    return luoi, np.array([np.searchsorted(t, o + luoi) - np.searchsorted(t, o - 4) for o in on])


def khoi_dong(X, a, loai, den=6.0):
    """Xe đứng >= 2 s, đầu xe trong 8 m sát vạch dừng: quãng đường và tốc độ theo giây từ lúc lăn bánh."""
    V, D = X["V"], X["D"]
    d = D[D.cid.isin(V.index[(V.arm == a) & (V.cls == loai) & V.move.isin(["T", "L"])])]
    d = d.assign(mui=cuc_bo(d[["x", "y"]].values, X["K"][a])[:, 0] + DAI[loai] / 2)
    on, luoi, out = np.asarray(X["ON"][PHA[a]]), np.arange(0, den + 0.05, 0.5), []
    for _, g in d.groupby("cid", sort=False):
        t, v, n = g.t.values, g.v.values, g.mui.values
        i = np.where((v < 0.3) & (n > -8) & (n < 3))[0]
        if len(i) < 20 or t[-1] < t[i[-1]] + den:
            continue
        i = i[-1]
        k = np.searchsorted(on, t[i] + 3) - 1
        if k < 0 or not -3 < t[i] - on[k] < 12:
            continue
        q = np.r_[0, np.cumsum(np.hypot(np.diff(g.x.values[i:]), np.diff(g.y.values[i:])))]
        out.append((np.interp(t[i] + luoi, t[i:], q), np.interp(t[i] + luoi, t, v)))
    return luoi, out


def _giao(P, Q):
    a, r, b, s = P[:-1], np.diff(P, axis=0), Q[:-1], np.diff(Q, axis=0)
    den = r[:, None, 0] * s[None, :, 1] - r[:, None, 1] * s[None, :, 0]
    w = b[None] - a[:, None]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = (w[..., 0] * s[None, :, 1] - w[..., 1] * s[None, :, 0]) / den
        k = (w[..., 0] * r[:, None, 1] - w[..., 1] * r[:, None, 0]) / den
    ok = np.argwhere((np.abs(den) > 1e-9) & (u >= 0) & (u < 1) & (k >= 0) & (k < 1))
    return None if not len(ok) else (ok[0, 0] + u[tuple(ok[0])], ok[0, 1] + k[tuple(ok[0])])


def xung_dot(X, a, cua=8.0):
    """Mọi cặp (xe rẽ trái từ a, xe thẳng ngược chiều): giờ mỗi xe tới giao điểm hai quỹ đạo (ti, tj),
    tốc độ của xe thẳng 5 s trước đó, nhỏ nhất, và gia tốc nhỏ nhất trong 5 s đó; tốc độ lúc tới giao điểm (vc)
    và số giây từ lúc chậm nhất tới giao điểm (som)."""
    V, D = X["V"], X["D"]
    V = V[(V.tin >= 0) & (V.tin < X["L"]) & V.tt.notna()]
    L, O = V[(V.arm == a) & (V.move == "L")], V[(V.arm == DOI[a]) & (V.move == "T")]
    qd = lambda ids: {c: (g.t.values, g[["x", "y"]].values, g.v.values, g.a.values)
                      for c, g in D[D.cid.isin(ids)].groupby("cid", sort=False)}
    ql, qo, dong = qd(L.index), qd(O.index), []
    for i, li in L.iterrows():
        t, P, *_ = ql[i]
        m = (t >= li.tin - .5) & (t <= li.tout + .5)
        t, P = t[m][::3], P[m][::3]
        for j in O.index[(O.tout.values > li.tin - cua) & (O.tin.values < li.tout + cua)]:
            tq, Q, v, ac = qo[j]
            m = (tq >= O.tin[j] - .5) & (tq <= O.tout[j] + .5)
            if m.sum() < 9 or len(t) < 3:
                continue
            r = _giao(P, Q[m][::3])
            if r is None:
                continue
            ti, tj = np.interp(r[0], np.arange(len(t)), t), np.interp(r[1], np.arange(len(tq[m][::3])), tq[m][::3])
            if abs(tj - ti) <= cua:
                w = (tq >= tj - 5) & (tq <= tj)
                dong.append((i, j, ti, tj, v[w][0], v[w].min(), ac[w].min(), v[w][-1], tj - tq[w][int(np.argmin(v[w]))]))
    return pd.DataFrame(dong, columns=["i", "j", "ti", "tj", "v5", "vmin", "amin", "vc", "som"])


def ne_ngang(X, C, a):
    """Độ dạt ngang (m) so với dây cung vào-ra của xe máy đi thẳng: khi có xe trái cắt trước mặt, và khi tự do."""
    V, D = X["V"], X["D"]
    T = V[(V.arm == DOI[a]) & (V.move == "T") & (V.cls == "MC") & V.tt.notna() & (V.tin >= 0) & (V.tin < X["L"])]
    dt = C.tj - C.ti
    gap, co = set(C.j[(dt > -1) & (dt < 3)]), set(C.j[dt.abs() < 5])
    q = D[D.cid.isin(T.index)]
    q = q[(q.t.values >= q.cid.map(T.tin).values) & (q.t.values <= q.cid.map(T.tout).values)]
    r = {"gap": [], "tu_do": []}
    for c, g in q.groupby("cid"):
        p = g[["x", "y"]].values
        e = p[-1] - p[0]
        if np.hypot(*e) < 15:
            continue
        e = e / np.hypot(*e)
        d = np.ptp((p - p[0]) @ np.array([-e[1], e[0]]))
        if c in gap:
            r["gap"].append(d)
        elif c not in co:
            r["tu_do"].append(d)
    return r


def co_nhom(C):
    """Số xe rẽ trái qua liền nhau giữa hai xe thẳng ngược chiều."""
    e = sorted([(t, 0) for t in C.groupby("i").ti.median()] + [(t, 1) for t in C.groupby("j").tj.median()])
    out, n = [], 0
    for _, k in e:
        if k == 0:
            n += 1
        elif n:
            out.append(n); n = 0
    return out + ([n] if n else [])


def hang_dau(X, a):
    """1 s trước khi xanh: số xe máy đứng trước ô tô đầu tiên trong 8 m sát vạch."""
    V, D, out = X["V"], X["D"], []
    d = D[D.cid.isin(V.index[(V.arm == a) & V.move.isin(["T", "L", "U"])])]
    for o in X["ON"][PHA[a]]:
        q = d[(d.t > o - 1.05) & (d.t <= o - .95) & (d.v.abs() < .5)]
        if o < 30 or o > X["L"] - 15 or not len(q):
            continue
        mui = cuc_bo(q[["x", "y"]].values, X["K"][a])[:, 0] + q.cls.map(DAI).values / 2
        mc, gan = (q.cls == "MC").values, (mui > -8) & (mui < 4)
        dau = mui[~mc & gan].max() if (~mc & gan).any() else -8
        out.append((mc & gan & (mui > dau)).sum())
    return out


def phanh_den_do(X, tam=15.0):
    """Xe còn chạy > 4 m/s trong 15 m cuối rồi đứng lại trước vạch: giảm tốc lớn nhất (NE, SW, SE; NW nhìn được quá ngắn)."""
    V, D, out = X["V"], X["D"], []
    for a in ("NE", "SW", "SE"):
        q = D[D.cid.isin(V.index[(V.arm == a) & V.move.isin(["T", "L"])])]
        q = q[q.t.values < q.cid.map(V.tin).values]
        q = q[cuc_bo(q[["x", "y"]].values, X["K"][a])[:, 0] > -tam]
        for _, g in q.groupby("cid"):
            v, ac = g.v.values, g.a.values
            i = np.where(v < 0.3)[0]
            j = np.where(v[:i[0]] > 4)[0] if len(i) else []
            if len(j):
                out.append(-ac[j[0]:i[0] + 1].min())
    return out


def ton_cuoi_pha(X):
    """Khi HĐT (NW) bật xanh: số xe LVL còn trong nút và số giây tới khi chiếc cuối ra khỏi nút."""
    q = X["V"][X["V"].tt.notna() & X["V"].arm.isin(["NE", "SW"]) & (X["V"].move != "R")]
    r = []
    for o in X["ON"]["NW"]:
        if 40 < o < X["L"] - 30:
            g = q[(q.tin < o) & (q.tout > o)]
            r.append((len(g), (g.tout - o).max() if len(g) else 0.0))
    return np.array(r)


def xe_trong_nut(X, den=100):
    q = X["V"][X["V"].tt.notna()]
    a, b, luoi = np.sort(q.tin.values), np.sort(q.tout.values), np.arange(0, den, 1.0)
    return luoi, np.array([np.searchsorted(a, o + luoi) - np.searchsorted(b, o + luoi)
                           for o in X["ON"]["LVL"] if 0 <= o < X["L"] - 100])


# ------------------------------------------------------------------ bảng chỉ số
# khoá: (tên, đơn vị)
TEN = {
    "xa10_LVL": ("Xe qua vạch trong 10 s đầu xanh, mỗi nhánh LVL", "xe"),
    "xa10_NW": ("Xe qua vạch trong 10 s đầu xanh, nhánh NW", "xe"),
    "xa10_SE": ("Xe qua vạch trong 10 s đầu xanh, nhánh SE", "xe"),
    "d4_MC": ("Xe máy hàng đầu đi được sau 4 s lăn bánh", "m"),
    "d4_CAR": ("Ô tô hàng đầu đi được sau 4 s lăn bánh", "m"),
    "mc_truoc": ("Xe máy đứng trước ô tô đầu tiên lúc sắp xanh", "xe"),
    "trai_ngang": ("Bề ngang xe máy đi thẳng LVL dùng khi qua vạch (p10–p90)", "m"),
    "v_T": ("Tốc độ khi đang chạy, xe máy thẳng LVL (trung vị)", "m/s"),
    "v_L": ("Tốc độ khi đang chạy, xe máy trái LVL (trung vị)", "m/s"),
    "a_p5": ("Giảm tốc của xe máy trong nút (5 % mạnh nhất)", "m/s²"),
    "a_p95": ("Tăng tốc của xe máy trong nút (5 % mạnh nhất)", "m/s²"),
    "phanh_do": ("Xe dừng đèn đỏ: giảm tốc lớn nhất trong 15 m cuối (trung vị)", "m/s²"),
    "trai_med": ("Thời gian qua nút theo vạch của bảng gốc, trái LVL: trung vị", "s"),
    "trai_p85": ("Thời gian qua nút theo vạch của bảng gốc, trái LVL: P85", "s"),
    "thang_med": ("Thời gian qua nút theo vạch của bảng gốc, đi thẳng: trung vị", "s"),
    "thang_p85": ("Thời gian qua nút theo vạch của bảng gốc, đi thẳng: P85", "s"),
    "trai_med_vd": ("Thời gian qua nút tính từ vạch dừng, trái LVL: trung vị", "s"),
    "trai_p85_vd": ("Thời gian qua nút tính từ vạch dừng, trái LVL: P85", "s"),
    "thang_med_vd": ("Thời gian qua nút tính từ vạch dừng, đi thẳng: trung vị", "s"),
    "thang_p85_vd": ("Thời gian qua nút tính từ vạch dừng, đi thẳng: P85", "s"),
    "trai_dung_pct": ("Xe trái LVL phải đứng từ 1 s trở lên trong nút", "%"),
    "trai_dung_s": ("Thời gian đứng trong nút của một xe trái LVL", "s"),
    "trai_dung_ck": ("Tổng thời gian đứng của xe trái, mỗi chu kỳ", "xe·phút"),
    "nhom": ("Cỡ nhóm xe trái LVL qua liền nhau", "xe"),
    "khe_med": ("Khoảng cách thời gian nhỏ nhất trái–thẳng tại giao điểm (trung vị)", "s"),
    "khe_1": ("Xe trái LVL có khoảng cách đó dưới 1 s", "%"),
    "trai_truoc": ("Lượt cắt nhau trái–thẳng LVL mà xe trái đi trước", "%"),
    "phanh_med": ("Xe thẳng nhường: giảm tốc lớn nhất (trung vị)", "m/s²"),
    "phanh_3": ("Xe thẳng nhường: phanh gắt hơn 3 m/s²", "%"),
    "phanh_dung": ("Xe thẳng nhường: phải dừng hẳn", "%"),
    "ne": ("Xe máy thẳng dạt ngang khi có xe trái cắt trước", "m"),
    "ton": ("Xe LVL còn trong nút khi HĐT bật xanh", "xe"),
    "ton_s": ("Thời gian dọn hết số xe đó", "s"),
    "nut_15": ("Xe trong nút 15 s sau khi LVL xanh", "xe"),
}


def chi_so(X):
    V, D, m = X["V"], X["D"], {}
    trong = V[(V.tin >= 0) & (V.tin < X["L"])]
    nc = max(1, sum(0 <= o < X["L"] for o in X["ON"]["LVL"]))
    LVL = ["NE", "SW"]
    xa = {a: duong_xa(X, a)[1][:, 28].mean() for a in NHANH}                     # cột 28 = 10 s
    m["xa10_LVL"], m["xa10_NW"], m["xa10_SE"] = (xa["NE"] + xa["SW"]) / 2, xa["NW"], xa["SE"]
    for c in ("MC", "CAR"):
        o = sum([khoi_dong(X, a, c)[1] for a in NHANH], [])
        m["d4_" + c] = np.median([q[8] for q, _ in o]) if len(o) > 4 else np.nan
    m["mc_truoc"] = np.mean(sum([hang_dau(X, a) for a in NHANH], []))
    r = []
    for a in LVL:
        g, d = trong[(trong.arm == a) & (trong.move == "T") & (trong.cls == "MC")], X["N"][a + "_in"]
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(d, axis=0).T))]
        l = cuc_bo(np.c_[np.interp(g.pos, s, d[:, 0]), np.interp(g.pos, s, d[:, 1])], X["K"][a])[:, 1]
        r.append(np.subtract(*np.quantile(l, [.9, .1])))
    m["trai_ngang"] = np.mean(r)
    q = D[(D.t.values >= D.cid.map(trong.tin).values) & (D.t.values <= D.cid.map(trong.tout).values) & (D.v.values > .5)]
    q = q[q.cls == "MC"]
    arm, mv = q.cid.map(V.arm), q.cid.map(V.move)
    m["v_T"], m["v_L"] = q.v[arm.isin(LVL) & (mv == "T")].median(), q.v[arm.isin(LVL) & (mv == "L")].median()
    m["a_p5"], m["a_p95"] = -q.a.quantile(.05), q.a.quantile(.95)
    m["phanh_do"] = np.median(phanh_den_do(X))
    x = trong[trong.arm.isin(LVL) & (trong.move == "L") & trong.tt.notna()]
    m["trai_med"], m["trai_p85"] = x.tt.median(), x.tt.quantile(.85)
    m["trai_dung_pct"], m["trai_dung_s"] = 100 * (x.dung >= 1).mean(), x.dung.mean()
    y = trong[(trong.move == "T") & trong.tt.notna()]
    m["thang_med"], m["thang_p85"] = y.tt.median(), y.tt.quantile(.85)
    W = bang_xe(D, V[["cls", "arm", "to", "move"]], vach_dung(X["K"]))
    W = W[(W.tin >= 0) & (W.tin < X["L"]) & W.tt.notna()]
    x2, y2 = W.tt[W.arm.isin(LVL) & (W.move == "L")], W.tt[W.move == "T"]
    m["trai_med_vd"], m["trai_p85_vd"] = x2.median(), x2.quantile(.85)
    m["thang_med_vd"], m["thang_p85_vd"] = y2.median(), y2.quantile(.85)
    m["trai_dung_ck"] = trong[(trong.move == "L") & trong.tt.notna()].dung.sum() / 60 / nc
    C = {a: xung_dot(X, a) for a in LVL}
    m["nhom"] = np.mean(co_nhom(C["NE"]) + co_nhom(C["SW"]))
    z = pd.concat([c.assign(i=c.i + k * 10**6, dt=c.tj - c.ti) for k, c in enumerate(C.values())], ignore_index=True)
    k = z.dt.abs().groupby(z.i).min()
    m["trai_truoc"] = 100 * (z.dt[z.dt.abs() <= 6] > 0).mean()
    m["khe_med"], m["khe_1"] = k.median(), 100 * (k < 1).mean()
    f = z[(z.dt > 0) & (z.dt < 3)].sort_values("dt").groupby("j").first()
    f = f[f.v5 > 2]
    m["phanh_med"], m["phanh_3"], m["phanh_dung"] = -f.amin.median(), 100 * (f.amin < -3).mean(), 100 * (f.vmin < .5).mean()
    m["ne"] = np.mean([np.median(ne_ngang(X, C[a], a)["gap"]) for a in LVL])
    t = ton_cuoi_pha(X)
    m["ton"], m["ton_s"] = t.mean(0)
    m["nut_15"] = xe_trong_nut(X)[1][:, 15].mean()
    return {k: float(m[k]) for k in TEN}, C


def main():
    goc = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent
    cot = {v.replace("_", "–"): chi_so(doc_video(goc, v))[0] for v in GIO1}
    b = pd.DataFrame(cot)
    b.insert(0, "don_vi", [TEN[k][1] for k in b.index]); b.insert(0, "chi_so", [TEN[k][0] for k in b.index])
    v3 = b.iloc[:, 2:5]
    b["video_tb"], b["lech_giua_3_video"] = v3.mean(axis=1), v3.std(axis=1, ddof=1)
    for f in sys.argv[2:]:
        b[Path(f).stem] = pd.Series(chi_so(doc_mo_phong(f))[0])
    b.round(3).to_csv(goc / "chi_so_do_lai.csv", index_label="khoa", encoding="utf-8-sig")
    print(b.round(2).to_string())


if __name__ == "__main__":
    main()
