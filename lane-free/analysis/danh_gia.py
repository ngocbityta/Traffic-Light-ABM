"""Bang doi chieu mo hinh - video tren ca gio, gop nhieu doan va nhieu luot (seed).

    python3 danh_gia.py <goc du lieu> <ra.json> <video1,video2,...> <ten=mau_npz> ...
mau_npz co {v} (ten doan) va {s} (seed), vi du ra/khoa_{v}_{s}.npz. Ghi ra json: {ten: {chi so: gia tri}} va in bang."""
import glob, json, re, sys, warnings
from pathlib import Path
warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np, pandas as pd
import do_chi_so_tu_quy_dao as Q
import luat_thu_tu as LT

DONG = ("LVL_T", "LVL_L", "LVL_U", "NW_T", "NW_L", "SE_T", "SE_L")
NHOM = {k: ((("NE", "SW") if k[:3] == "LVL" else (k[:2],)), k[-1]) for k in DONG}
PHA = {"LVL": ("NE", "SW"), "NW": ("NW",), "SE": ("SE",)}


def tho(X, cap=True):
    """So lieu tho cua mot doan (moi xe, moi cap), de gop."""
    W = LT.bang(X); L = float(X["L"]); D = X["D"]; r = {"L": L}
    T = W[(W.vao >= 0) & (W.vao < L)]                          # ca xe chi thay duoc khi da qua vach (tt trong)
    r["q"] = {a: int((T.arm == a).sum()) for a in Q.NHANH}
    r["tt"] = {k: T.tt[T.arm.isin(a) & (T.move == m) & T.tt.notna()].round(2).tolist() for k, (a, m) in NHOM.items()}
    r["tt_lop"] = {f"{k}_{c}": T.tt[T.arm.isin(a) & (T.move == m) & T.tt.notna() & ((T.cls == "MC") == (c == "MC"))].round(2).tolist() for k, (a, m) in NHOM.items() for c in ("MC", "OTO")}
    r["xa10"] = {p: [int((T.arm.isin(a) & (T.vao >= o) & (T.vao < o + 10)).sum()) / len(a) for o in X["ON"][p] if 0 <= o < L - 10] for p, a in PHA.items()}
    r["xa5"] = [(np.histogram(T.vao[T.arm.isin(["NE", "SW"])] - o, bins=np.arange(0, 66, 5))[0] / 2).tolist() for o in X["ON"]["LVL"] if 0 <= o < L - 66]       # xe vao nut tung 5 s xanh, mot nhanh LVL
    w = W[W.vao.notna()]; ti, to = D.cid.map(w.vao).values, D.cid.map(w.tout).values
    m = (D.t.values >= ti) & (D.t.values <= np.where(np.isfinite(to), to, ti)) & (D.t.values >= 0) & (D.t.values < L)
    r["xe_s"], r["dung_s"] = float(m.sum() * Q.B), float((m & (D.v.abs().values < .5)).sum() * Q.B)
    x = T[T.arm.isin(["NE", "SW"]) & (T.move == "L") & T.tt.notna()]
    r["trai_dung"] = x.dung.round(1).tolist()
    ton = []                                                 # xe LVL con trong nut luc NW bat xanh
    for o in X["ON"]["NW"]:
        if 5 < o < L - 5:
            z = W[W.arm.isin(["NE", "SW"]) & W.vao.notna()]; ton.append(int(((z.vao <= o) & (z.tout.fillna(z.vao + 15) > o)).sum()))
    r["ton"] = ton
    if not cap:
        return r
    X2 = dict(X, V=W); C = [Q.xung_dot(X2, a).assign(a=a) for a in ("NE", "SW")]
    z = pd.concat([c.assign(i=c.i + k * 10 ** 6, dt=c.tj - c.ti) for k, c in enumerate(C)], ignore_index=True)
    if not len(z):                                            # ket ngay tu dau: khong co cap nao gap nhau
        r.update({k: [] for k in ("khe_i", "cap_dt", "phanh", "vmin", "vc", "som", "mau", "mau_ij")}, vung=[[], []]); return r
    r["khe_i"] = z.dt.abs().groupby(z.i).min().round(2).tolist()
    r["cap_dt"] = z.dt[z.dt.abs() <= 6].round(2).tolist()
    f = z[(z.dt > 0) & (z.dt < 3)].sort_values("dt").groupby("j").first(); f = f[f.v5 > 2]
    r["phanh"] = (-f.amin).round(2).tolist(); r["vmin"] = f.vmin.round(2).tolist(); r["vc"] = f.vc.round(2).tolist(); r["som"] = f.som.round(2).tolist()
    F = LT.mau(X); r["mau"] = F[["lead", "cm", "cf", "sm", "sf", "gm", "gf", "y"]].astype(float).round(3).values.tolist()
    ma = {c: n for n, c in enumerate(pd.unique(pd.concat([F.i, F.j])))}
    r["mau_ij"] = [[("NE", "SW").index(a), ma[i], ma[j], round(float(t), 2)] for a, i, j, t in zip(F.arm, F.i, F.j, np.minimum(F.ti, F.tj))]
    r["vung"] = [vung_cat(F[F.arm == a], [o for o in X["ON"]["LVL"] if 5 < o < L - 60]) for a in ("NE", "SW")]
    return r


def vung_cat(F, xanh, lo=20.0, hi=60.0):
    """Trong giay lo..hi cua xanh LVL: ti le thoi gian vung hai dong cat nhau chi co xe re trai / chi co xe thang / co ca hai / trong, moi chu ky.
    Xe o trong vung tu 0,2 s truoc diem cat dau cua no voi dong kia den 0,5 s (xe re) hay 0,3 s (xe thang) sau diem cat cuoi."""
    a, b = F.groupby("i").ti.agg(["min", "max"]).values, F.groupby("j").tj.agg(["min", "max"]).values; o_ = []
    for o in xanh:
        t = np.arange(o + lo, o + hi, .1); l = ((a[:, :1] - .2 <= t) & (a[:, 1:] + .5 >= t)).any(0); h = ((b[:, :1] - .2 <= t) & (b[:, 1:] + .3 >= t)).any(0)
        o_.append([round(float(x.mean()), 4) for x in (l & ~h, ~l & h, l & h, ~l & ~h)])
    return o_


def gop(R):
    """Chi so cua ca gio tu nhieu doan/luot; luu luong va trung binh theo gio cua mot luot."""
    L = sum(r["L"] for r in R); m = {}
    for a in Q.NHANH: m["q_" + a] = 3600 * sum(r["q"][a] for r in R) / L
    for k in DONG:
        t = np.concatenate([r["tt"][k] for r in R]); m["n_" + k] = len(t)
        m["tb_" + k], m["med_" + k], m["p85_" + k] = (float(t.mean()), float(np.median(t)), float(np.quantile(t, .85))) if len(t) > 4 else (np.nan,) * 3
    for p in PHA: m["xa10_" + p] = float(np.mean(sum([r["xa10"][p] for r in R], [])))
    m["xe_nut"], m["xe_dung"] = sum(r["xe_s"] for r in R) / L, sum(r["dung_s"] for r in R) / L
    x = np.concatenate([r["trai_dung"] for r in R]); m["trai_dung_pct"] = 100 * float((x >= 1).mean()); m["trai_dung_s"] = float(x.mean())
    m["ton"] = float(np.mean(sum([r["ton"] for r in R], [])))
    if "cap_dt" in R[0] and sum(len(r["cap_dt"]) for r in R):
        d = np.concatenate([r["cap_dt"] for r in R]); m["n_cap"] = len(d); m["trai_truoc"] = 100 * float((d > 0).mean())
        k = np.concatenate([r["khe_i"] for r in R]); m["khe_1"] = 100 * float((k < 1).mean()); m["khe_med"] = float(np.median(k))
        p = np.concatenate([r["phanh"] for r in R]); v = np.concatenate([r["vmin"] for r in R]); m["n_nhuong"] = len(p)
        m["phanh_med"], m["phanh_3"], m["phanh_dung"], m["vmin_med"] = float(np.median(p)), 100 * float((p > 3).mean()), 100 * float((v < .5).mean()), float(np.median(v))
        m["vc_med"], m["som_med"] = float(np.median(np.concatenate([r["vc"] for r in R]))), float(np.median(np.concatenate([r["som"] for r in R])))
        F = pd.DataFrame(np.concatenate([np.array(r["mau"], float).reshape(-1, 8) for r in R]), columns=["lead", "cm", "cf", "sm", "sf", "gm", "gf", "y"])
        b, se, dg = LT.khop(F, ["lead"], 0); m["nguong"], m["doc"], m["dung_lead"] = -b[0] / b[1], b[1], 100 * dg
        z = np.array([x for r in R for a in r.get("vung", []) for x in a]).reshape(-1, 4)
        if len(z): m["chung"], m["trong"] = 100 * float(z[:, 2].mean()), 100 * float(z[:, 3].mean())
        m["n_mau"] = int(F.lead.notna().sum()); m["trai_truoc_mau"] = 100 * float(F.y[F.lead.notna()].mean())
    return {k: (round(float(v), 4) if np.isfinite(v) else None) for k, v in m.items()}


def kho(tep, X=None, cap=True):
    """Doc so lieu tho, co bo nho dem canh tep npz (con dung duoc khi npz da xoa)."""
    f = Path(str(tep) + ".tho.json")
    if f.is_file() and (not Path(tep).exists() or f.stat().st_mtime >= Path(tep).stat().st_mtime):
        return json.load(open(f))
    r = tho(Q.doc_mo_phong(tep) if X is None else X, cap)
    if X is None:
        z = np.load(tep); r["phu"] = dict(mang=[float(x) for x in z["mang"]] if "mang" in z else None, L=float(z["t_end"]) - float(z["t_off"]),
                                          t_ket=float(z["t_ket"]) if "t_ket" in z else None, audit=json.loads(str(z["audit"])),
                                          vong=json.loads(str(z["thong_ke"])).get("loop", 0) if "thong_ke" in z else None, phut=float(z["t_end"]) / 60)
    json.dump(r, open(f, "w")); return r


def main():
    goc, ra, vs = Path(sys.argv[1]), sys.argv[2], sys.argv[3].split(","); KQ = {}
    R = []
    for v in vs:
        f = goc / f".tho_{v}.json"
        if not f.is_file(): json.dump(tho(Q.doc_video(goc, v)), open(f, "w"))
        R.append(json.load(open(f)))
    KQ["video"] = gop(R)
    for x in sys.argv[4:]:
        ten, mau = x.split("=", 1); R = []
        for v in vs:
            goc_ = mau.replace("{v}", v).replace("{s}", "*")
            for t in sorted({x[:-9] if x.endswith(".tho.json") else x for x in glob.glob(goc_) + glob.glob(goc_ + ".tho.json")}):
                if t.endswith(".npz"): R.append(kho(t))
        if R: KQ[ten] = gop(R); KQ[ten]["n_luot"] = len(R)
    json.dump(KQ, open(ra, "w"), indent=1)
    d = pd.DataFrame(KQ); print(d.to_string())


if __name__ == "__main__":
    main()
