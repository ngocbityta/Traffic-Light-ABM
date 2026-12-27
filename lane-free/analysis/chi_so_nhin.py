"""Chi so 'nhin thay duoc' (them vao 18 tieu chi cu): xe giua nut, xe re trai tien ra xa the nao, dung may lan, nhan khe, do muot, xe con truoc vach luc het xanh.
Cung mot doan ma cho video, mo hinh va SUMO. tho_them(X, den) -> so lieu tho (json); gop_them(R) -> chi so; HANG_MOI: tieu chi them."""
import numpy as np
import do_chi_so_tu_quy_dao as Q, do_them as DT

C0 = np.array([52.44, 32.19]); MOC = np.arange(5, 65, 5); TRAI = ("LVL_L", "NW_L", "SE_L")


def giua(X, dt, R=12.0):
    """So xe LVL trong vong R m quanh tam nut, luc 5, 10, ..., 60 s sau khi LVL bat xanh: (moc, trai, trai dung, thang, thang dung, quay dau)."""
    V, D, L = X["V"], X["D"], X["L"]; g = D[(np.abs(D.x - C0[0]) < R + 1) & (np.abs(D.y - C0[1]) < R + 1)]; g = g[np.hypot(g.x - C0[0], g.y - C0[1]) < R]
    mv = g.cid.map(V.move).values; ar = g.cid.map(V.arm).isin(["NE", "SW"]).values; t = g.t.values; v = g.v.abs().values; G = []
    for o in [o for o in X["ON"]["LVL"] if 0 <= o < L - 62]:
        for m in MOC:
            k = np.abs(t - (o + m)) < .51; nb = max(1, len(np.unique(np.round(t[k], 1))))
            G.append([int(m)] + [round(float(z.sum()) / nb, 3) for z in (k & ar & (mv == "L"), k & ar & (mv == "L") & (v < .5), k & ar & (mv == "T"), k & ar & (mv == "T") & (v < .5), k & ar & (mv == "U"))])
    return G


def xe_lon(X):
    """O to va xe lon tren LVL: thoi gian qua nut (re trai, di thang) va so xe con trong nut luc NW bat xanh."""
    import luat_thu_tu as LT
    V, L = LT.bang(X), X["L"]; W = V[V.arm.isin(["NE", "SW"]) & (V.cls != "MC") & ~(V.vao < 0) & ~(V.vao >= L)]; t = {k: W.tt[(W.move == k) & W.tt.notna()].round(2).tolist() for k in "LT"}; Z = W[W.vao.notna() & (W.move != "R")]; ra = Z.tout.fillna(Z.vao + 15)
    return dict(t, sot=[int(((Z.vao <= o) & (ra > o)).sum()) for o in X["ON"]["NW"] if 5 < o < L - 5])


def tho_them(X, den, dt=None):
    """den: [LVL, NW thang, NW trai, SE], moi phan tu la [(bat xanh, het xanh), ...] theo gio cua X."""
    dt = dt or (Q.B if hasattr(Q, "B") else .1); Y = dict(X, dt=dt); z = DT.con_lai(X, den, X["L"]); m = DT.muot(Y)
    return dict(giua=giua(Y, dt), tien=np.round(DT.tien(Y), 2).tolist(), dung=[int(i) for i in DT.lan_dung(Y)], khe=[round(float(i), 3) for i in DT.khe_nhan(Y)], muot={k: [round(float(i), 4) for i in v] for k, v in m.items()}, con={a: np.round(v, 2).tolist() for a, v in z.items()}, xl=xe_lon(X))


def gop_them(R):
    R = [r["them"] for r in R if "them" in r]; m = {}
    if not R: return m
    G = np.concatenate([np.array(r["giua"]).reshape(-1, 6) for r in R]); m["gL"], m["gT"] = ([float(G[G[:, 0] == k, i].mean()) for k in MOC] for i in (1, 3)); m["gLd"] = [float(G[G[:, 0] == k, 2].mean()) for k in MOC]
    t = np.concatenate([np.array(r["tien"]).reshape(-1, len(DT.TAU)) for r in R]); m["tien"] = t.mean(0).tolist(); d = np.concatenate([r["dung"] for r in R]); m["dung0"], m["dung1"], m["dung2"] = (100 * float((d == 0).mean()), 100 * float((d == 1).mean()), 100 * float((d >= 2).mean()))
    k = np.concatenate([r["khe"] for r in R]); m["khe15"], m["khe50"], m["khe85"] = (float(np.quantile(k, q)) for q in (.15, .5, .85))
    for n in ("doc", "ngang", "giat"): m[n + "50"], m[n + "85"], m[n + "95"] = (float(x) for x in np.mean([r["muot"][n] for r in R], 0))
    for a in Q.NHANH: m["con_" + a] = float(np.concatenate([np.array(r["con"][a]).reshape(-1, 4) for r in R])[:, 0].mean())
    m["con"] = float(np.mean([m["con_" + a] for a in Q.NHANH]))
    if all("xl" in r for r in R):
        for k in "LT": m["tbTO_" + k] = float(np.concatenate([r["xl"][k] for r in R]).mean())
        m["sotTO"] = float(np.concatenate([r["xl"]["sot"] for r in R]).mean())
    return m


def so_them(m, r):
    """Sai so cua cac duong cong so voi video r (phan tram cua trung binh video)."""
    e = lambda k: 100 * float(np.abs(np.array(m[k]) - np.array(r[k])).mean() / np.mean(r[k]))
    return dict(e_giuaL=e("gL"), e_giuaT=e("gT"), e_tien=100 * float(np.abs(np.array(m["tien"]) / np.array(r["tien"]) - 1).mean()), e_con=float(np.mean([abs(m["con_" + a] - r["con_" + a]) for a in Q.NHANH])))


# khoa, ten trong bai, so le, (kieu, nguong): 'ti' % so voi video, 'hieu' hieu so, 'tran' chinh sai so <= nguong
HANG_MOI = [("tb_LVL_L", "Mean time of left turns, LVL (s)", 1, ("ti", 10)), ("tb_NW_L", r"\quad NW", 1, ("ti", 10)), ("tb_SE_L", r"\quad SE", 1, ("ti", 10)),
            ("e_giuaL", r"Left turners in the middle, error (\%)", 0, ("tran", 25)), ("e_giuaT", r"\quad through vehicles, error (\%)", 0, ("tran", 35)), ("e_tien", r"Advance of the left turners, error (\%)", 0, ("tran", 10)),
            ("dung0", r"Left turners that never stop (\%)", 0, ("hieu", 8)), ("khe50", "Gap that left turners pass through (s)", 1, ("ti", 20)), ("e_con", "Left before the line at the end of green, error", 1, ("tran", 3)), ("giat85", r"Jerk, 85th percentile (m/s$^3$)", 1, ("ti", 25)),
            ("tbTO_L", "Cars and HV, LVL: mean time of left turns (s)", 1, ("ti", 15)), ("tbTO_T", r"\quad of through movements (s)", 1, ("ti", 15)), ("sotTO", r"\quad still in the box when NW gets green", 1, ("hieu", 1.5))]


def cham_them(m, r):
    o = {}; m = dict(m, **so_them(m, r))
    for k, _, _, (kieu, ng) in HANG_MOI:
        if kieu != "tran" and (k not in m or k not in r): continue
        x = m[k] if kieu == "tran" else 100 * (m[k] / r[k] - 1) if kieu == "ti" else m[k] - r[k]; o[k] = (abs(x) <= ng + 1e-9, float(x))
    return o
