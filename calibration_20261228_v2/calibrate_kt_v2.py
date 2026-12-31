"""Hiệu chỉnh mô hình 2D Kanagaraj & Treiber (bin/kt_2d.c) trên giờ 1, cùng thước đo với các mô hình khác.

    python3 calibrate_kt_v2.py mem1 mem2 cung1 cung2 mem0 cung0 --luot 1000 --tien_trinh 6

Tên biến thể = nhánh + luật:
    mem  : thân xe được chồng lên nhau, xe cắt ngang chỉ xử lý bằng luật nhường (như bài gốc, không có ràng buộc va chạm)
    cung : thân xe không được chạm nhau
    0 không luật; 1 xe rẽ nhường xe thẳng; 2 ai tới trước đi trước, logit (1) của bài
Mỗi ứng viên chạy cả ba clip giờ 1, seed 101. Clip nào khóa nút thì dừng ứng viên đó, điểm phạt nhỏ dần theo thời gian chạy
được trước khi khóa. --luot đếm số lượt clip đã chạy thật, kể cả lượt khóa.
Tìm kiếm: lấy mẫu siêu khối La-tinh rồi tiến hóa không đồng bộ (đột biến và lai vi phân từ nhóm tốt nhất).
Mỗi ứng viên ghi ngay một dòng vào runs_kt_2d/<tên>.jsonl; chạy lại lệnh cũ thì tiếp tục từ chỗ dừng."""
import argparse
import ctypes
import json
import multiprocessing as mp
import random
import subprocess
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
import numpy as np

import common_v2 as C
import do_nhanh
import mo_phong as MP

HERE = Path(__file__).resolve().parent
RA = HERE / "runs_kt_2d"
CLIP = ["12h50_13h10", "12h30_12h50", "13h10_13h30"]
SEED = 101

# giữ cố định: phần vào nút, xóa xe và báo khóa giống luon.c; hệ số xe nặng như bài gốc
CO_DINH = dict(VSD=.21, ASD=.12, LAGM=.36, LAGS=.84, SOM=0, SOS=1, SOC=-3.55, SOCS=2, PUR=.3, XOA=120, KHOA=40, VRA=14.15, V2=6.8,
               VAP=1.01, VFU=.91, AL2=1.17, BY=3, KVAO=3, AM2=.8, BMAX=9, SYB=.25, DB0=0, TGK=3, VLUI=.4, NOZ=0)
# (dưới, trên): bao giá trị công bố của Kanagaraj & Treiber (2018), rộng hơn hai phía
KHOANG = dict(V0=(7, 9.8), V1=(6.2, 9), FHDT=(.75, 1.05), AL0=(1.2, 3.2), AL1=(.8, 2.6), VFL0=(.7, 1.15), VFL1=(.7, 1.15), VFH0=(.7, 1.15), VFH1=(.7, 1.15),
              AM0=(1.0, 4.0), AM1=(.8, 2.8), B0=(1, 5), B1=(1, 5), T0=(.05, .9), T1=(.2, 1.4), S00=(.05, .7), S01=(.2, 2.5), COOL=(0, 1),
              SY=(.03, .35), SYT=(.05, .9), LAM=(.05, 1.4), LDW=(0, .95), TAU=(.25, 1.8), TH0=(.12, .7), TH1=(.06, .45), POL=(0, .6), BB=(.3, 5), KQ=(.01, .8),
              TG=(0, 2), MGC=(0, .5), HYS=(0, 2), TKX=(.3, 6), KEN=(.2, 1), THL=(.3, 1.2), VNH=(0, .7), SHR=(.1, 1), DONG=(0, 1), SOT=(0, 1))
NHI_PHAN = ("DONG", "SOT")
# điểm khởi đầu: giá trị công bố
CONG_BO = dict(V0=8.18, V1=7.64, FHDT=.86, AL0=2.13, AL1=1.46, VFL0=.84, VFL1=1.0, VFH0=.87, VFH1=.81, AM0=2, AM1=1, B0=2, B1=1, T0=.3, T1=.8, S00=.5, S01=2,
               COOL=.99, SY=.15, SYT=.3, LAM=.4, LDW=.7, TAU=1, TH0=.2, TH1=.2, POL=.2, BB=2, KQ=.1, TG=.5, MGC=.2, HYS=.35, TKX=2, KEN=.8, THL=.8, VNH=.35,
               SHR=.5, DONG=1, SOT=1)
_L = _TV = None


def khoa_cua(ten):
    """Tham số có tác dụng trong biến thể này."""
    bo = {"SHR"} if ten[-1] != "0" else {"DONG", "SOT", "HYS"}
    return [k for k in KHOANG if k not in bo]


def dich():
    so = HERE / "bin" / "kt_2d.so"
    subprocess.run(["gcc", "-O3", "-march=native", "-ffast-math", "-shared", "-fPIC", "-o", str(so), str(HERE / "bin" / "kt_2d.c"), "-lm"], check=True)
    return so


class ThieuMau(dict):
    """Chỉ tiêu không có mẫu nào (lượt quá tệ): trả nan, evaluate() tính là trượt với mức phạt trần, thay vì báo KeyError."""

    def __missing__(self, k):
        return float("nan")


_gop = C.pool_metrics


def mo(so):
    global _L, _TV
    do_nhanh.cai(); C.pool_metrics = lambda raws: ThieuMau(_gop(raws))
    _L = ctypes.CDLL(str(so)); _L.ten_tham_so.restype = ctypes.c_char_p; _L.chay.restype = ctypes.c_int; _L.ten = _L.ten_tham_so().decode().split()
    _TV = MP.duong_mau()


def day_du(ten, x):
    ts = {**CONG_BO, **CO_DINH, **x, "LUAT": int(ten[-1]), "CHAM": int(ten.startswith("cung")), "NOB": int(ten.startswith("mem"))}
    for k in NHI_PHAN:
        ts[k] = float(ts[k] >= .5)
    return ts


def mot_clip(ts, clip, seed):
    """Một lượt mô phỏng một clip. raw = None nếu nút khóa."""
    kb = C.kich_ban_v2(clip, seed)
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, _L, maxrow=1_800_000)
    r = dict(clip=clip, seed=seed, rc=int(rc), rem=float(st[3]), cap_chong=float(st[1]), giay=float(kb["dai"]), khoa=round(float(st[10] / kb["tend"]), 3) if rc == 3 else None, raw=None)
    if rc == 0:
        raw = C.measure_luon(out, bx, kb)
        raw["phu"] = dict(L=float(kb["dai"]), t_ket=None, vong=0.0, phut=kb["tend"] / 60,
                          audit=dict(contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0], cham=0, manh=0, lau=st[6], dungtb=st[5] / kb["tend"]))
        r["raw"] = raw
    return r


def cham(a):
    ten, so, x, nguon = a
    ts = day_du(ten, x); t0 = time.time(); rr = []
    for i, c in enumerate(CLIP):
        r = mot_clip(ts, c, SEED); rr.append(r)
        if r["raw"] is None:      # khóa, hay quá nhiều dòng: dừng, điểm 40 → 30 theo phần đã chạy được
            return ten, dict(so=so, nguon=nguon, x=x, luot=i + 1, obj=round(40 - 10 * (i + (r["khoa"] or 0)) / len(CLIP), 4), n=0, j31=9.0, khoa=[c, r["khoa"], r["rc"]], rem=sum(z["rem"] for z in rr), giay=round(time.time() - t0, 1))
    _, _, s = C.evaluate([r["raw"] for r in rr], 1); rem = sum(r["rem"] for r in rr); dai = sum(r["giay"] for r in rr)
    return ten, dict(so=so, nguon=nguon, x=x, luot=len(CLIP), obj=round(s["obj"] + .05 * rem, 5), n=s["n_pass"], j31=s["j31"], khoa=None, rem=rem,
                     chong_h=round(sum(r["cap_chong"] for r in rr) * 3600 / dai, 1), hong=s["failed"], giay=round(time.time() - t0, 1))


def boc(ham, a):
    """Ứng viên làm hỏng phần chấm: ghi lỗi vào kết quả (nhật ký đếm riêng), không làm dừng cả đợt."""
    try:
        return ham(a)
    except Exception as e:
        return a[0], dict(so=a[1], nguon=a[3], x=a[2], luot=len(CLIP), obj=45.0, n=0, j31=9.0, khoa=None, rem=0.0, giay=0.0, loi=repr(e)[:200])


def cham_boc(a):
    return boc(cham, a)


class Tim:
    def __init__(self, ten, luot, n0):
        self.ten, self.luot, self.n0, self.k = ten, luot, n0, khoa_cua(ten)
        self.f = RA / f"{ten}.jsonl"
        self.R = [json.loads(z) for z in self.f.read_text().splitlines()] if self.f.exists() else []
        self.so = max((r["so"] for r in self.R), default=-1) + 1
        g = random.Random(f"kt|{ten}"); ho = {k: g.sample(range(n0), n0) for k in self.k}
        self.lh = [dict(CONG_BO)] + [{k: round(KHOANG[k][0] + (ho[k][i] + g.random()) / n0 * (KHOANG[k][1] - KHOANG[k][0]), 4) for k in self.k} for i in range(n0)]
        self.lh[0] = {k: float(CONG_BO[k]) for k in self.k}
        kd = RA / f"{ten}_khoi_dau.json"          # các bộ tốt nhất của đợt trước khi sửa lỗi engine, chấm lại từ đầu
        if kd.exists():
            self.lh[1:1] = [{k: float(x[k]) for k in self.k} for x in json.loads(kd.read_text())]

    def da(self):
        return sum(r["luot"] for r in self.R)

    def ke(self):
        i = self.so; self.so += 1; g = random.Random(f"kt|{self.ten}|{i}")
        if i < len(self.lh):
            return i, self.lh[i], "cong_bo" if i == 0 else "khoi_dau" if i <= len(self.lh) - 1 - self.n0 else "lh"
        H = sorted(self.R, key=lambda r: r["obj"])[:14]; p = H[min(int(g.expovariate(.35)), len(H) - 1)]["x"]
        if g.random() < .45 and len(H) >= 4:      # lai vi phân
            a, b = (h["x"] for h in g.sample(H, 2)); f = g.uniform(.4, .9); x = {k: p[k] + (f * (a[k] - b[k]) if g.random() < .6 else 0) for k in self.k}; ng = "lai"
        else:
            s = g.choice((.06, .12, .22)); ch = {k for k in self.k if g.random() < .2} or {g.choice(self.k)}
            x = {k: p[k] + (g.gauss(0, s) * (KHOANG[k][1] - KHOANG[k][0]) if k in ch else 0) for k in self.k}; ng = "dot_bien"
            for k in NHI_PHAN:
                if k in ch:
                    x[k] = 1 - round(p[k])
        for k in self.k:                          # ra ngoài biên thì gập lại
            lo, hi = KHOANG[k]; v = x[k]; v = 2 * lo - v if v < lo else 2 * hi - v if v > hi else v; x[k] = round(min(hi, max(lo, v)), 4)
        return i, x, ng

    def nhan(self, r):
        self.R.append(r)
        with self.f.open("a") as h:
            h.write(json.dumps(r, ensure_ascii=False) + "\n")

    def tot(self):
        return min(self.R, key=lambda r: r["obj"])


def main():
    p = argparse.ArgumentParser(); p.add_argument("ten", nargs="+"); p.add_argument("--luot", type=int, default=1000); p.add_argument("--n0", type=int, default=90); p.add_argument("--tien_trinh", type=int, default=6); a = p.parse_args()
    RA.mkdir(exist_ok=True); so = dich(); ctx = mp.get_context("spawn")
    with ctx.Pool(a.tien_trinh, mo, (str(so),), maxtasksperchild=12) as pool:
        for ten in a.ten:
            t = Tim(ten, a.luot, a.n0); cho = []; t0 = tb = time.time()
            while True:
                while len(cho) < a.tien_trinh and t.da() + len(CLIP) * len(cho) < t.luot:
                    i, x, ng = t.ke(); cho.append(pool.apply_async(cham_boc, ((ten, i, x, ng),)))
                if not cho:
                    break
                xong = [z for z in cho if z.ready()]; cho = [z for z in cho if not z.ready()]
                for z in xong:
                    t.nhan(z.get()[1])
                if xong and time.time() - tb > 120:
                    tb = time.time(); b = t.tot(); print(f"{ten} {t.da()}/{t.luot} lượt, {len(t.R)} ứng viên, khóa {sum(r['khoa'] is not None for r in t.R)}, lỗi {sum('loi' in r for r in t.R)}, {(tb - t0) / 60:.0f} phút | tốt nhất #{b['so']} {b['n']}/31 J31 {b['j31']} obj {b['obj']} chồng/h {b.get('chong_h')}", flush=True)
                time.sleep(.3)
            b = t.tot(); bien = [k for k in t.k if k not in NHI_PHAN and min(b["x"][k] - KHOANG[k][0], KHOANG[k][1] - b["x"][k]) < .03 * (KHOANG[k][1] - KHOANG[k][0])]
            print(f"XONG {ten}: {t.da()} lượt, {len(t.R)} ứng viên, {len(t.k)} tham số, lỗi {sum('loi' in r for r in t.R)} | #{b['so']} {b['n']}/31 J31 {b['j31']} obj {b['obj']} | sát biên {bien} | hỏng {b.get('hong')}", flush=True)
            (RA / f"{ten}_tot.json").write_text(json.dumps(dict(ten=ten, luot=t.da(), ung_vien=len(t.R), tham_so=len(t.k), sat_bien=bien, tot=b, day_du=day_du(ten, b["x"])), ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
