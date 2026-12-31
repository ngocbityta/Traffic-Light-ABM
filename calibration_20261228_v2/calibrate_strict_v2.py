"""Hiệu chỉnh lại biến thể ưu tiên tuyệt đối (STRICT=1, VAOD=0) trong chính engine của bài, trên giờ 1.

    python3 calibrate_strict_v2.py --luot 300 --tien_trinh 6

Bài so luật của mình với ưu tiên tuyệt đối khi giữ nguyên bộ tham số Z6, vốn được chọn cho luật của mình. Ở đây biến thể này
được chọn tham số riêng: cùng các tham số như calibrate_luon_v2.py (trừ VAOD, thuộc luật của bài), khoảng tìm nới 50% mỗi phía,
bắt đầu từ Z6. Cách tìm và cách phạt khi khóa nút giống calibrate_kt_v2.py. Kết quả ở runs_strict_v2/.
Engine: bin/luon_v2_dunglai.c = lane-free/simulator/loi/luon.c với hệ số logit v2 (logit_new.json, L và U_sf0)."""
import argparse
import json
import multiprocessing as mp
import subprocess
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
import calibrate_kt_v2 as K
import calibrate_luon_v2 as LV
import common_v2 as C

HERE = Path(__file__).resolve().parent
RA = HERE / "runs_strict_v2"
Z6 = json.loads((HERE / "locked_Z6_h1.json").read_text())["ts"]
DUONG = {"DONV": (0, 1), "CXA": (.05, 1), "GAIN": (.05, 1), "QMV": (.05, 1)}      # tỉ lệ: không ra ngoài đoạn này


def noi(k, lo, hi):
    a, b = DUONG.get(k, (0.0 if k != "LAGM" else -1.0, 1e9)); d = .5 * (hi - lo)
    return max(a, lo - d, .4 * lo) if lo > 0 else (max(a, lo - d) if k == "LAGM" else lo), min(b, hi + d)      # cận dưới không về 0: có tham số nằm ở mẫu số


KHOANG = {k: noi(k, lo, hi) for k, (lo, hi, _) in LV.SPACE.items() if k != "VAOD"}


def dat():
    K.RA, K.KHOANG, K.NHI_PHAN = RA, KHOANG, (); K.khoa_cua = lambda ten: list(KHOANG); K.CONG_BO = {k: float(Z6[k]) for k in KHOANG}


def day_du(x):
    return dict(LV.apply_derived({**Z6, **x}), STRICT=1.0, VAOD=0.0)


def cham(a):
    ten, so, x, nguon = a
    ts = day_du(x); t0 = time.time(); rr = []
    for i, c in enumerate(K.CLIP):
        kb = C.kich_ban_v2(c, K.SEED); out, bx, st, rc = K.MP.chay(kb, K._TV, ts, K.SEED, K._L, maxrow=1_800_000)
        if rc != 0:
            kh = float(st[10] / kb["tend"]) if rc == 3 else 0.0
            return ten, dict(so=so, nguon=nguon, x=x, luot=i + 1, obj=round(40 - 10 * (i + kh) / 3, 4), n=0, j31=9.0, khoa=[c, round(kh, 3), int(rc)], rem=float(st[3]), giay=round(time.time() - t0, 1))
        raw = C.measure_luon(out, bx, kb)
        raw["phu"] = dict(L=float(kb["dai"]), t_ket=None, vong=float(st[13]), phut=kb["tend"] / 60, audit=dict(contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0], cham=st[1], manh=st[2], lau=st[6], dungtb=st[5] / kb["tend"]))
        rr.append((raw, float(st[3])))
    _, _, s = C.evaluate([r for r, _ in rr], 1); rem = sum(z for _, z in rr)
    return ten, dict(so=so, nguon=nguon, x=x, luot=3, obj=round(s["obj"] + .05 * rem, 5), n=s["n_pass"], j31=s["j31"], khoa=None, rem=rem, hong=s["failed"], giay=round(time.time() - t0, 1))


def cham_boc(a):
    return K.boc(cham, a)


def main():
    p = argparse.ArgumentParser(); p.add_argument("--luot", type=int, default=300); p.add_argument("--n0", type=int, default=24); p.add_argument("--tien_trinh", type=int, default=6); a = p.parse_args()
    dat(); RA.mkdir(exist_ok=True); so = HERE / "bin/luon_v2_dunglai.so"
    subprocess.run(["gcc", "-O3", "-march=native", "-ffast-math", "-shared", "-fPIC", "-o", str(so), str(HERE / "bin/luon_v2_dunglai.c"), "-lm"], check=True)
    t = K.Tim("strict", a.luot, a.n0); cho = []; t0 = tb = time.time()
    with mp.get_context("spawn").Pool(a.tien_trinh, K.mo, (str(so),), maxtasksperchild=8) as pool:
        while True:
            while len(cho) < a.tien_trinh and t.da() + 3 * len(cho) < t.luot:
                i, x, ng = t.ke(); cho.append(pool.apply_async(cham_boc, (("strict", i, x, ng),)))
            if not cho:
                break
            xong = [z for z in cho if z.ready()]; cho = [z for z in cho if not z.ready()]
            for z in xong:
                t.nhan(z.get()[1])
            if xong and time.time() - tb > 120:
                tb = time.time(); b = t.tot(); print(f"strict {t.da()}/{t.luot} lượt, {len(t.R)} ứng viên, khóa {sum(r['khoa'] is not None for r in t.R)}, lỗi {sum('loi' in r for r in t.R)}, {(tb - t0) / 60:.0f} phút | tốt nhất #{b['so']} {b['n']}/31 J31 {b['j31']} obj {b['obj']}", flush=True)
            time.sleep(.3)
    b = t.tot(); bien = [k for k in t.k if min(b["x"][k] - KHOANG[k][0], KHOANG[k][1] - b["x"][k]) < .03 * (KHOANG[k][1] - KHOANG[k][0])]
    print(f"XONG strict: {t.da()} lượt, {len(t.R)} ứng viên, {len(t.k)} tham số, lỗi {sum('loi' in r for r in t.R)} | #{b['so']} {b['n']}/31 J31 {b['j31']} obj {b['obj']} khóa {b['khoa']} | sát biên {bien} | hỏng {b.get('hong')}", flush=True)
    (RA / "strict_tot.json").write_text(json.dumps(dict(luot=t.da(), ung_vien=len(t.R), tham_so=len(t.k), sat_bien=bien, tot=b, day_du=day_du(b["x"])), ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
