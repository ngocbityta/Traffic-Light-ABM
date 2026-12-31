"""Shared evaluator, scenario builder, and objective for v2 calibration on the
updated Output LeVanLuong dataset (pickup trucks corrected HV -> CAR).

Strict split:
- HOUR1 = ('12h30_12h50', '12h50_13h10', '13h10_13h30') -> CALIBRATION ONLY
- HOUR2 = ('13h30_13h50', '13h50_14h00', '14h00_14h20', '14h20_14h30') -> HELD-OUT TEST ONLY
"""
import gzip
import json
import os
import random
import sys
from pathlib import Path
import numpy as np

GOC_REPO = Path(__file__).resolve().parents[1]
OLD_WORK = Path(__file__).resolve().parents[1] / "calibration_20261227"
BASE = GOC_REPO / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/ma_nguon/kho_ma_nguon_20261227"
if not BASE.is_dir():                      # máy khác: dùng bản trong repo
    BASE = GOC_REPO / "lane-free"
WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
SUMO_HOME = Path(os.environ.get("SUMO_HOME", "/Users/mac/Documents/sumo"))
SUMO_BIN = SUMO_HOME / "bin"

sys.path[:0] = [str(BASE / "simulator"), str(BASE / "analysis")]
import bai_so_lieu as BL  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import danh_gia as DG  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import mo_phong as MP  # noqa: E402
import reproduce as R  # noqa: E402

HOUR1 = R.HOUR[1]
HOUR2 = R.HOUR[2]
ARMS = R.ARMS

TOL = {}
for _k, _, _, _tc in BL.HANG:
    if _tc:
        TOL[_k] = float(_tc[1])
TOL["med"] = 15.0
TOL["tb"] = 15.0
TOL["p85"] = 25.0
for _k, _, _, _tc in CS.HANG_MOI:
    TOL[_k] = float(_tc[1])
assert len(TOL) == 31


def load_json_gz(path):
    p = Path(path)
    with (gzip.open(p, "rt") if p.name.endswith(".gz") else open(p)) as f:
        return json.load(f)


def save_json_gz(path, obj):
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(p, "wt", compresslevel=5) as f:
        json.dump(obj, f, separators=(",", ":"))


_VID_CACHE = {}


def video_hour(hour):
    if hour not in _VID_CACHE:
        clips = HOUR1 if hour == 1 else HOUR2
        _VID_CACHE[hour] = R.pool(load_json_gz(WORK / "video" / f"video_{v}.json.gz") for v in clips)
    return _VID_CACHE[hour]


def kich_ban_v2(doan, seed, nhan=1.0):
    """Exact same logic as mo_phong.kich_ban, reading the NEW dau_vao_*.json files!"""
    d = json.loads((WORK / "du_lieu" / f"dau_vao_{doan}.json").read_text())
    xanh, dai = d["xanh"], d["dai"]
    VANG, TOI, LAN, CHAM, SOM_MC, SOM_OTO, TQ, DEM, TOC = 4.0, 10.0, 2.0, 2.0, 3.0, 6.0, 11.0, 5.0, 3.0
    ck = [g[0] + VANG + max(g[2] + VANG, g[1] + VANG + g[3] + VANG) for g in xanh]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - d["lvl1"])
    tong = t0 + dai + 60
    den = [[], [], [], []]
    for s, g in zip(dau, xanh):
        h = s + g[0] + VANG
        den[0].append((s, s + g[0]))
        den[1].append((h, h + g[1]))
        den[2].append((h, h + g[2]))
        den[3].append((h + g[1] + VANG, h + g[1] + VANG + g[3]))
    ten = ("LVL", "NW_T", "NW_L", "SE")
    het = {n: [b for _, b in den[i]] for i, n in enumerate(ten)}
    bat_ = {n: [a for a, _ in den[i]] for i, n in enumerate(ten)}
    nan = float("nan")
    xe = []
    for nh in MP.NH:
        r = random.Random(f"xe-that:{seed}:{nh}")
        cap = [(a, b) for a, b, _ in d["co_cau"][nh]]
        w = [x for _, _, x in d["co_cau"][nh]]
        ngau = lambda: r.choices(cap, w)[0]
        d_, nhom = [], {}
        for tin, c, m, cham in d["xe"][nh]:
            if m is None:
                q = [(b, x) for (a, b), x in zip(cap, w) if a == c]
                m = r.choices([b for b, _ in q], [x for _, x in q])[0] if q else "T"
            tc = tin + t0
            if m == "R":
                d_.append((tc - TOI - r.random(), c, m, nan))
                continue
            h = "LVL" if nh in ("NE", "SW") else "SE" if nh == "SE" else "NW_T" if m == "T" else "NW_L"
            k = next((i for i, e in enumerate(het[h]) if e >= tc - 4.5), len(het[h]) - 1)
            bat = bat_[h][k]
            if cham is not None and cham >= CHAM and tc > bat + 4.0:
                d_.append((tc - LAN - TOI, c, m, tc - bat))
            elif tc > bat + TQ:
                d_.append((tc - LAN - TOI - (SOM_MC if c == "MC" else SOM_OTO), c, m, tc - bat))
            else:
                nhom.setdefault((h, k), []).append((tc, c, m))
        for (h, k), g in nhom.items():
            tren = bat_[h][k] + 2.0
            duoi = het[h][k - 1] if k else tren - 90
            for may in (True, False):
                h_ = [x for x in g if (x[1] == "MC") == may]
                for (tc, c, m), u in zip(sorted(h_), sorted(duoi + (tren - duoi) * r.random() for _ in h_)):
                    d_.append((min(u, tc) - TOI, c, m, tc - bat_[h][k]))
        luu, t1, t2 = d["luu"][nh] / 3600, t0 - TOI, t0 + dai - TOI
        d_ = [x for x in d_ if x[0] < t2]
        han = {}
        for h in ten:
            k0 = next((i for i, e in enumerate(het[h]) if e >= t0), 0)
            han[h] = t0 if not k0 else het[h][k0 - 1] - DEM if bat_[h][k0] > t0 else min(t0, het[h][k0 - 1] + TOC * (t0 - bat_[h][k0]))
        for _ in range(round(luu * t1)):
            t, (c, m) = r.random() * t1, ngau()
            if m == "R" or t + TOI <= han["LVL" if nh in ("NE", "SW") else "SE" if nh == "SE" else "NW_T" if m == "T" else "NW_L"]:
                d_.append((t, c, m, nan))
        for _ in range(round(luu * max(0.0, tong - t2))):
            d_.append((t2 + r.random() * (tong - t2), *ngau(), nan))
        if nhan > 1.0:
            r2 = random.Random(f"xe-them:{seed}:{nh}")
            d_ += [(max(0.0, t + r2.uniform(-10, 10)), c, m, u) for t, c, m, u in sorted(d_, key=lambda z: z[:3]) if r2.random() < nhan - 1.0]
        xe += [(max(0.1, t), nh, c, m, u) for t, c, m, u in d_ if t < tong]
    xe.sort(key=lambda x: (x[0], x[1]))
    return dict(t0=t0, dai=dai, tend=tong, trec=t0 - 5, den=den, xe=xe)


def pool_metrics(raw_list):
    return R.pool(raw_list)


def evaluate(raw_list, hour=1):
    vid = video_hour(hour)
    m = pool_metrics(raw_list)
    c = BL.cham_gio(m, vid)
    c.update(CS.cham_them(m, vid))
    m.update(CS.so_them(m, vid))
    ratios = {}
    for k, tol in TOL.items():
        if k not in c or c[k][1] is None or not np.isfinite(c[k][1]):
            ratios[k] = 3.0
        else:
            ratios[k] = abs(float(c[k][1])) / tol
    rv = np.array(list(ratios.values()), dtype=float)
    n_pass = int(sum(bool(c[k][0]) for k in TOL if k in c))
    j31 = float(np.mean(np.minimum(rv, 3.0) ** 2))
    max_r = float(np.max(rv))
    margin_pen = float(np.mean(np.maximum(0.0, np.minimum(rv, 3.0) - 0.70) ** 2))
    fail_pen = float(np.sum(np.maximum(0.0, np.minimum(rv, 4.0) - 1.0)))
    obj = j31 + 0.8 * margin_pen + 0.4 * fail_pen + 0.25 * (min(max_r, 3.0) ** 2)
    worst = sorted(ratios.items(), key=lambda kv: -kv[1])[:6]
    summary = {
        "n_pass": n_pass,
        "n_total": len(TOL),
        "j31": round(j31, 5),
        "max_r": round(max_r, 4),
        "mean_r": round(float(np.mean(rv)), 4),
        "obj": round(obj, 5),
        "failed": [k for k in TOL if not (k in c and c[k][0])],
        "worst": [(k, round(r, 3), round(float(c[k][1]), 3) if k in c else None) for k, r in worst],
        "chong_h": round(float(m["chong"]), 1) if m.get("chong") is not None else None,
        "xoa_h": round(float(m["xoa"]), 2) if m.get("xoa") is not None else None,
    }
    return m, c, summary


def measure_luon(out, bx, kb):
    import pandas as pd
    LX = np.array(["MC", "CAR", "HV"])
    NHx = np.array(MP.NH)
    MX = np.array(list(MP.HU))
    TO = MP.RA_NHANH
    c = out[:, 1].astype(int)
    d = pd.DataFrame(dict(
        cid=c, cls=LX[bx["cls"][c]],
        t=np.round(out[:, 0] - kb["t0"], 2),
        x=out[:, 2], y=out[:, 3],
    ))
    D = Q.lam_tron(d.sort_values(["cid", "t"]))
    ids = np.unique(D.cid.values)
    M = pd.DataFrame(dict(
        cls=LX[bx["cls"][ids]],
        arm=NHx[bx["arm"][ids]],
        to=[TO.get((NHx[bx["arm"][i]], MX[bx["mv"][i]]), NHx[bx["arm"][i]]) for i in ids],
        move=MX[bx["mv"][ids]],
    ), index=ids)
    M.index.name = "cid"
    den_rel = [[(a - kb["t0"], b - kb["t0"]) for a, b in z] for z in kb["den"]]
    ON = {k: np.array([a for a, _ in den_rel[i]]) for k, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
    X = dict(D=D, V=Q.bang_xe(D, M, Q.VACH), ON=ON, L=float(kb["dai"]), K=Q.KV, N=Q.VACH)
    res = DG.tho(X, True)
    res["them"] = CS.tho_them(X, den_rel)
    return res
