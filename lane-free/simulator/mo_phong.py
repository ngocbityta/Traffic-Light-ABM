#!/usr/bin/env python3
"""Mô hình chuyển động tự do trong mặt phẳng của nút Lê Văn Lương – Hoàng Đạo Thúy (bản 27/12/2026, bộ tham số Z4).

    python3 mo_phong.py --doan 13h30_13h50 --seed 101 --ra luot.json

Phần tính nằm trong loi/luon.c; tệp này đọc dữ liệu đầu vào, dựng kịch bản (đèn, xe tới) của một đoạn video, gọi mã C và đổi kết quả
sang định dạng của trang xem. Chỉ cần numpy. Cùng một seed cho cùng kết quả trên cùng một máy và cùng một thư viện đã dựng."""
import argparse, base64, ctypes, json, platform, random, sys, time, zlib
from pathlib import Path
import numpy as np

GOC = Path(__file__).resolve().parent
NH, LOAI, HU = ("NE", "SW", "NW", "SE"), ("MC", "CAR", "HV"), "LTRU"
DOAN = ("12h30_12h50", "12h50_13h10", "13h10_13h30", "13h30_13h50", "13h50_14h00", "14h00_14h20", "14h20_14h30")
RA_NHANH = {("NE", "L"): "SE", ("NE", "T"): "SW", ("NE", "R"): "NW", ("SW", "L"): "NW", ("SW", "T"): "NE", ("SW", "R"): "SE", ("NW", "L"): "NE", ("NW", "T"): "SE", ("NW", "R"): "SW", ("SE", "L"): "SW", ("SE", "T"): "NW", ("SE", "R"): "NE"}
# giữa vạch dừng, hướng đi vào và hướng ra lề đường của từng nhánh (m, hệ tọa độ của trajectory)
VACH = {"NE": ((67.18, 51.32), (-0.4415, -0.8973), (0.8973, -0.4415)), "SW": ((38.57, 13.84), (0.4097, 0.9122), (-0.9122, 0.4097)), "NW": ((75.4, 18.9), (-0.8758, 0.4826), (-0.4826, -0.8758)), "SE": ((28.33, 47.93), (0.8313, -0.5558), (0.5558, 0.8313))}
VANG, TOI, LAN, CHAM, SOM_MC, SOM_OTO, TQ, DEM, TOC = 4.0, 10.0, 2.0, 2.0, 3.0, 6.0, 11.0, 5.0, 3.0


def thu_vien_c():
    """Thư viện dựng tại máy (loi/luon_tai_may.*) nếu có, không thì bản dựng sẵn cho máy này."""
    may, he = platform.machine().lower(), sys.platform; duoi = "dylib" if he == "darwin" else "so"
    ten = [f"luon_tai_may.{duoi}", ("luon_mac_arm64.dylib" if may in ("arm64", "aarch64") else "luon_mac_x64.dylib") if he == "darwin" else "luon_linux_x64.so"]
    loi = []
    for t in ten:
        f = GOC / "loi" / t
        if not f.is_file(): continue
        try: L = ctypes.CDLL(str(f)); L.ten_tham_so.restype = ctypes.c_char_p; L.chay.restype = ctypes.c_int; L.ten = L.ten_tham_so().decode().split(); return L, t
        except OSError as e: loi.append(f"{t}: {e}")
    raise SystemExit("Không mở được thư viện C. Hãy dựng tại máy: cc -O3 -march=native -ffast-math -shared -fPIC -o loi/luon_tai_may." + duoi + " loi/luon.c -lm\n" + "\n".join(loi))


def duong_mau():
    """Các đường mẫu lấy từ xe thật của giờ 1 và mặt nạ mặt đường."""
    z = np.load(GOC / "du_lieu" / "thu_vien.npz"); mo = lambda b: (np.cumsum(np.ascontiguousarray(b.T).view(np.uint32).ravel().astype(np.uint64)) & np.uint64(0xFFFFFFFF)).astype(np.uint32).view(np.float32)
    tv = dict(X=mo(z["X"]), Y=mo(z["Y"]), n=z["n"], off=z["off"], iin=z["iin"], iout=z["iout"], tau=z["tau"], mat=(np.ascontiguousarray(z["mat"]), tuple(map(float, z["mat_goc"])), float(z["mat_buoc"])))
    cat = np.r_[0, np.cumsum(z["nhom_dai"])]; tv["nhom"] = {tuple(str(k).split("|")): z["nhom_xe"][a:b] for k, a, b in zip(z["nhom_ten"], cat[:-1], cat[1:])}
    nho, nhn, nhi = [], [], []; rong, trong, rb = (14.9, 13.4, 12.1, 15.6), (12.4, 11.9, 10.1, 11.5), (0.35, 0.85, 1.225); lo, hi = np.full(len(tv["n"]), -99, np.float32), np.full(len(tv["n"]), 99, np.float32)
    for a, A in enumerate(NH):
        for m in HU:
            for c, C in enumerate(LOAI):
                g = tv["nhom"][(A, m, C)]; nho.append(len(nhi)); nhn.append(len(g)); nhi += list(g)
                for i in g:          # tim xe được phép ở đâu trên đường vào: xe đi thẳng, rẽ trái chừa lối bên phải cho xe rẽ phải
                    p = tv["off"][i] + tv["iin"][i]; la = ngang(tv["X"][p], tv["Y"][p], a); lo[i] = min(0, rb[c] + 0.05 - la); hi[i] = max(0, (rong[a] if m == "R" else trong[a] + 0.35) - rb[c] + (0.35 if m == "R" else 0) - la)
    tv.update(nho=np.array(nho, np.int32), nhn=np.array(nhn, np.int32), nhi=np.array(nhi, np.int32), qlo=lo, qhi=hi); return tv


VM_ = np.array([VACH[a][0] for a in NH]); VN_ = np.array([VACH[a][2] for a in NH])
def ngang(x, y, a): return (x - VM_[a][0]) * VN_[a][0] + (y - VM_[a][1]) * VN_[a][1]


def kich_ban(doan, seed, nhan=1.0):
    """Đèn và xe tới của một đoạn: đúng số xe, loại xe, hướng đi trong từng chu kỳ của video; giờ tới của xe chờ đèn đỏ rút ngẫu nhiên."""
    d = json.loads((GOC / "du_lieu" / f"dau_vao_{doan}.json").read_text()); xanh, dai = d["xanh"], d["dai"]
    ck = [g[0] + VANG + max(g[2] + VANG, g[1] + VANG + g[3] + VANG) for g in xanh]; dau = np.r_[0, np.cumsum(ck)]; t0 = float(dau[2] - d["lvl1"]); tong = t0 + dai + 60
    den = [[], [], [], []]          # LVL, NW đi thẳng, NW rẽ trái, SE: (bật xanh, hết xanh)
    for s, g in zip(dau, xanh):
        h = s + g[0] + VANG; den[0].append((s, s + g[0])); den[1].append((h, h + g[1])); den[2].append((h, h + g[2])); den[3].append((h + g[1] + VANG, h + g[1] + VANG + g[3]))
    ten = ("LVL", "NW_T", "NW_L", "SE"); het = {n: [b for _, b in den[i]] for i, n in enumerate(ten)}; bat_ = {n: [a for a, _ in den[i]] for i, n in enumerate(ten)}; nan = float("nan"); xe = []
    for nh in NH:
        r = random.Random(f"xe-that:{seed}:{nh}"); cap = [(a, b) for a, b, _ in d["co_cau"][nh]]; w = [x for _, _, x in d["co_cau"][nh]]; ngau = lambda: r.choices(cap, w)[0]; d_, nhom = [], {}
        for tin, c, m, cham in d["xe"][nh]:
            if m is None:
                q = [(b, x) for (a, b), x in zip(cap, w) if a == c]; m = r.choices([b for b, _ in q], [x for _, x in q])[0] if q else "T"
            tc = tin + t0
            if m == "R": d_.append((tc - TOI - r.random(), c, m, nan)); continue
            h = "LVL" if nh in ("NE", "SW") else "SE" if nh == "SE" else "NW_T" if m == "T" else "NW_L"
            k = next((i for i, e in enumerate(het[h]) if e >= tc - 4.5), len(het[h]) - 1); bat = bat_[h][k]
            if cham is not None and cham >= CHAM and tc > bat + 4.0: d_.append((tc - LAN - TOI, c, m, tc - bat))
            elif tc > bat + TQ: d_.append((tc - LAN - TOI - (SOM_MC if c == "MC" else SOM_OTO), c, m, tc - bat))
            else: nhom.setdefault((h, k), []).append((tc, c, m))
        for (h, k), g in nhom.items():
            tren = bat_[h][k] + 2.0; duoi = het[h][k - 1] if k else tren - 90
            for may in (True, False):
                h_ = [x for x in g if (x[1] == "MC") == may]
                for (tc, c, m), u in zip(sorted(h_), sorted(duoi + (tren - duoi) * r.random() for _ in h_)): d_.append((min(u, tc) - TOI, c, m, tc - bat_[h][k]))
        luu, t1, t2 = d["luu"][nh] / 3600, t0 - TOI, t0 + dai - TOI; d_ = [x for x in d_ if x[0] < t2]
        han = {}          # xe chạy đà chỉ được tới khi còn kịp qua vạch trước xe đầu tiên của video: hàng chờ của lần xanh đầu tiên đã có đủ trong video
        for h in ten:
            k0 = next((i for i, e in enumerate(het[h]) if e >= t0), 0); han[h] = t0 if not k0 else het[h][k0 - 1] - DEM if bat_[h][k0] > t0 else min(t0, het[h][k0 - 1] + TOC * (t0 - bat_[h][k0]))
        for _ in range(round(luu * t1)):
            t, (c, m) = r.random() * t1, ngau()
            if m == "R" or t + TOI <= han["LVL" if nh in ("NE", "SW") else "SE" if nh == "SE" else "NW_T" if m == "T" else "NW_L"]: d_.append((t, c, m, nan))
        for _ in range(round(luu * max(0.0, tong - t2))): d_.append((t2 + r.random() * (tong - t2), *ngau(), nan))
        if nhan > 1.0:
            r2 = random.Random(f"xe-them:{seed}:{nh}"); d_ += [(max(0.0, t + r2.uniform(-10, 10)), c, m, u) for t, c, m, u in sorted(d_, key=lambda z: z[:3]) if r2.random() < nhan - 1.0]
        xe += [(max(0.1, t), nh, c, m, u) for t, c, m, u in d_ if t < tong]
    xe.sort(key=lambda x: (x[0], x[1])); return dict(t0=t0, dai=dai, tend=tong, trec=t0 - 5, den=den, xe=xe)


def chay(kb, tv, ts, seed, L, maxrow=3_000_000):
    """Trả về mảng (giờ, số xe, x, y, hướng, vận tốc, xe đang phải chờ, độ lệch, đường mẫu, quãng tới vạch), bảng xe và thống kê."""
    par = np.array([ts[k] for k in L.ten], float); r = np.random.default_rng([seed, 12345]); xe = kb["xe"]; n = len(xe); t = np.array([x[0] for x in xe], float)
    da, dc, dm = (np.array([ds.index(x[k]) for x in xe], np.int32) for ds, k in ((NH, 1), (LOAI, 2), (HU, 3)))
    sig = np.array([-1 if m == 2 else (0 if a < 2 else (3 if a == 3 else (1 if m == 1 else 2))) for a, m in zip(da, dm)], np.int32); sig = np.where((dm == 3) & (dc == 0) & (np.random.default_rng([seed, 777]).random(n) < ts["PUR"]), -1, sig).astype(np.int32)
    r.random(n); KK = 3; dlk = np.zeros((n, KK), np.int32); u3 = np.random.default_rng([seed, 4242]).random((n, KK)); tg = {}
    for i in range(n):          # ba đường mẫu của những xe thật qua vạch cùng lúc sau khi bật xanh
        key = (NH[da[i]], HU[dm[i]], LOAI[dc[i]])
        if key not in tg:
            li = np.array(tv["nhom"][key]); z = tv["tau"][li]; q = np.isfinite(z); w = np.argsort(z[q], kind="stable"); tg[key] = (li[q][w], z[q][w], li)
        a_, z, al = tg[key]; ta = xe[i][4]
        if ta == ta and len(a_) >= 12: m = min(40, max(12, len(a_) // 5)); j = int(np.searchsorted(z, ta)); j0 = max(0, min(len(a_) - m, j - m // 2)); dlk[i] = a_[j0 + (u3[i] * m).astype(int)]
        else: dlk[i] = al[(u3[i] * len(al)).astype(int)]
    dl = dlk[:, 0].copy(); v0 = np.array([ts["V0"], ts["V1"], ts["V2"]])[dc] * np.clip(1 + ts["VSD"] * r.standard_normal(n), 0.6, 1.5) * np.where(da >= 2, ts["FHDT"], 1.0); am = np.clip(1 + ts["ASD"] * r.standard_normal(n), 0.6, 1.5); lag = ts["LAGM"] + ts["LAGS"] * r.standard_normal(n); z_ = r.standard_normal(n)
    lat = np.array([ngang(tv["X"][tv["off"][i] + tv["iin"][i]], tv["Y"][tv["off"][i] + tv["iin"][i]], a) for i, a in zip(dl, da)]); b_ = np.clip((lat // 3).astype(int), 0, 3)
    so = np.where(dc == 0, np.clip(np.array([-0.1, -0.3, 0.0, 0.6])[b_] + ts["SOM"] + ts["SOS"] * np.array([1.2, 0.5, 0.6, 1.6])[b_] * z_, -1.5, 4.0), np.clip(ts["SOC"] + ts["SOCS"] * z_, -9.0, -0.3)); so = np.where((dm == 3) & (dc == 0), np.minimum(so, 0.5), so)
    gm = max(len(z) for z in kb["den"]); gs = np.zeros((4, gm, 2)); gn = np.array([len(z) for z in kb["den"]], np.int32)
    for i, z in enumerate(kb["den"]): gs[i, :len(z)] = z
    out = np.empty((maxrow, 10), np.float32); no = ctypes.c_long(0); st = np.zeros(32); I, D, F = ctypes.c_int, ctypes.c_double, ctypes.c_float; P = lambda a, ty: a.ctypes.data_as(ctypes.POINTER(ty)); mat, mo, md = tv["mat"]; my, mx = mat.shape
    rc = L.chay(P(par, D), I(len(par)), I(len(tv["n"])), P(dlk, I), I(KK), P(tv["off"], I), P(tv["n"], I), P(tv["iin"], I), P(tv["iout"], I), P(tv["X"], F), P(tv["Y"], F), I(n), P(t, D), P(dl, I), P(dc, I), P(da, I), P(dm, I), P(sig, I), P(v0, D), P(am, D), P(so, D), P(lag, D),
                I(4), P(gn, I), I(gm), P(gs, D), P(tv["nho"], I), P(tv["nhn"], I), P(tv["nhi"], I), P(tv["qlo"], F), P(tv["qhi"], F), P(mat, F), I(mx), I(my), D(mo[0]), D(mo[1]), D(md), D(kb["tend"]), D(kb["trec"]), D(seed), P(out, F), ctypes.c_long(maxrow), ctypes.byref(no), P(st, D))
    return out[:no.value].copy(), dict(arm=da, cls=dc, mv=dm), st, rc


def gio_vach(c, t, x, y, p, q, cuoi):
    """Giờ tâm xe cắt đoạn thẳng p-q lần đầu (cuoi=False) hay lần cuối; dữ liệu xếp theo xe rồi theo giờ. Trả về {số xe: giờ}."""
    m = np.flatnonzero(c[1:] == c[:-1]); ax, ay, sx, sy = x[m], y[m], x[m + 1] - x[m], y[m + 1] - y[m]; rx, ry = q[0] - p[0], q[1] - p[1]; den = rx * sy - ry * sx; wx, wy = ax - p[0], ay - p[1]
    with np.errstate(divide="ignore", invalid="ignore"): u, k = (wx * sy - wy * sx) / den, (wx * ry - wy * rx) / den
    ok = (np.abs(den) > 1e-12) & (u >= 0) & (u < 1) & (k >= 0) & (k < 1); i = m[ok]; g = t[i] + k[ok] * (t[i + 1] - t[i]); kq = {}
    for a, b in zip(c[i].tolist(), g.tolist()):
        if cuoi or a not in kq: kq[a] = b
    return kq


MA = np.array([[-0.207741, 0.97915], [0.978304, 0.207907], [-21.55145, -55.441772]])          # tọa độ trajectory -> tọa độ của trang (bắc lên trên)
def doi_trang(out, bx, kb, buoc=0.5):
    """Quỹ đạo mỗi 0,5 giây, nén, cùng định dạng với dữ liệu video của trang xem."""
    o = np.lexsort((out[:, 0], out[:, 1].astype(int))); out = out[o].astype(float); c = out[:, 1].astype(int); t = np.round(out[:, 0] - kb["t0"], 2); x, y, h = out[:, 2], out[:, 3], out[:, 4]
    P = np.c_[x, y, np.ones(len(x))] @ MA; H = np.c_[np.cos(h), np.sin(h)] @ MA[:2]; goc = np.arctan2(H[:, 1], H[:, 0]); dtt = lambda a, s, l: (VACH[a][0][0] + s * VACH[a][1][0] + l * VACH[a][2][0], VACH[a][0][1] + s * VACH[a][1][1] + l * VACH[a][2][1])
    ids, i0 = np.unique(c, return_index=True); i1 = np.r_[i0[1:], len(c)]; arm = {int(i): NH[bx["arm"][i]] for i in ids}; mv = {int(i): HU[bx["mv"][i]] for i in ids}; to = {i: RA_NHANH.get((arm[i], mv[i]), arm[i]) for i in arm}; tin, tout = {}, {}
    for a in NH:
        s = {"NE": 1.5}.get(a, 0.5); s2 = dict(NE=0.5, SW=1.0, NW=0.0, SE=1.5)[a]; k = np.isin(c, [i for i in arm if arm[i] == a]); tin.update(gio_vach(c[k], t[k], x[k], y[k], dtt(a, s, -6), dtt(a, s, 24), False)); k = np.isin(c, [i for i in to if to[i] == a]); tout.update(gio_vach(c[k], t[k], x[k], y[k], dtt(a, s2, -32), dtt(a, s2, -0.5), True))
    L = kb["dai"]; XE, DX, DY, DG = [], [], [], []
    for i, a, b in zip(ids.tolist(), i0, i1):
        tt = t[a:b]; f = int(np.ceil(max(0.0, tt[0]) / buoc - 1e-6)); e = int(np.floor(min(L, tt[-1]) / buoc + 1e-6)); n = e - f + 1
        if n < 3: continue
        g = (f + np.arange(n)) * buoc; X = np.round(np.interp(g, tt, P[a:b, 0]) / 0.05).astype(np.int64); Y = np.round(np.interp(g, tt, P[a:b, 1]) / 0.05).astype(np.int64); q = np.round(np.interp(g, tt, np.unwrap(goc[a:b])) * 128 / np.pi).astype(np.int64)
        ti, to_ = tin.get(i), tout.get(i); to_ = None if ti is not None and to_ is not None and to_ <= ti else to_; XE.append([int(bx["cls"][i]), mv[i], arm[i], to[i], None if ti is None else round(ti, 1), None if to_ is None else round(to_, 1), f, n, int(X[0]), int(Y[0]), int(q[0] % 256)])
        for z, Z in ((X, DX), (Y, DY)): d1 = np.diff(z); Z.append(np.r_[d1[:1], np.diff(d1)])
        DG.append(np.diff(q))
    dx, dy, dg = np.concatenate(DX), np.concatenate(DY), np.clip(np.concatenate(DG), -127, 127); raw = dx.astype(np.int16).tobytes() + dy.astype(np.int16).tobytes() + dg.astype(np.int8).tobytes()
    return dict(n=len(XE), m=int(len(dx)), xe=XE, b=base64.b64encode(zlib.compress(raw, 9)).decode())


def mot_luot(doan, seed=101, luat="video", xe=1.0):
    """luat: 'video' (ai tới trước đi trước, như đo từ video) hoặc 'uu_tien' (xe rẽ luôn phải nhường dòng đi thẳng ngược chiều)."""
    t = time.time(); L, ten = thu_vien_c(); ts = json.loads((GOC / "du_lieu" / "tham_so.json").read_text())["tham_so"]; ts.update(STRICT=1.0, VAOD=0.0) if luat == "uu_tien" else None; kb = kich_ban(doan, seed, xe); out, bx, st, rc = chay(kb, duong_mau(), ts, seed, L)
    r = dict(doan=doan, seed=seed, luat=luat, xe=xe, len=round(min(kb["dai"], float(out[:, 0].max()) - kb["t0"]), 1), step=0.5, khoa=round(st[10] - kb["t0"], 1) if rc == 3 else None, go=int(st[3]), dung_lau=round(st[6], 1), thu_vien=ten, model=doi_trang(out, bx, kb)); r["giay_may"] = round(time.time() - t, 1); return r


if __name__ == "__main__":
    a = argparse.ArgumentParser(description="Chạy một lượt mô phỏng của một đoạn video."); a.add_argument("--doan", choices=DOAN, default="13h30_13h50"); a.add_argument("--seed", type=int, default=101); a.add_argument("--luat", choices=("video", "uu_tien"), default="video"); a.add_argument("--xe", type=float, default=1.0, help="hệ số nhân lượng xe, 1.0-1.5"); a.add_argument("--ra", default=""); a = a.parse_args()
    r = mot_luot(a.doan, a.seed, a.luat, a.xe)
    if a.ra: Path(a.ra).write_text(json.dumps(r, separators=(",", ":")))
    q = [x for x in r["model"]["xe"] if x[4] is not None and 0 <= x[4] < r["len"]]; print(f"{a.doan}, seed {a.seed}: {len(q)} xe vào nút, tính mất {r['giay_may']} giây" + (f", bị khóa ở giây {r['khoa']}" if r["khoa"] is not None else ""))
    for ten, nh, m in (("LVL rẽ trái", ("NE", "SW"), "L"), ("LVL đi thẳng", ("NE", "SW"), "T"), ("NW rẽ trái", ("NW",), "L"), ("SE rẽ trái", ("SE",), "L")): d = [x[5] - x[4] for x in q if x[2] in nh and x[1] == m and x[5] is not None]; print(f"  {ten}: {len(d)} xe, qua nút trung bình {np.mean(d):.1f} giây" if d else f"  {ten}: không có xe")
