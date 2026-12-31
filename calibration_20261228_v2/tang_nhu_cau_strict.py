"""Tăng nhu cầu rẽ trái LVL (1,5 / 2 / 2,5 lần, giờ 1, seed 101-102) cho ưu tiên theo luật đã hiệu chỉnh riêng (#95).

    python3 tang_nhu_cau_strict.py --tien_trinh 5

Cùng cách thêm xe và cùng số đo như run_sec7_z6.py. Để so trong cùng một bản engine dựng lại, chạy cả ba biến thể:
chinh = ưu tiên theo luật, tham số riêng; goc = ưu tiên theo luật, tham số của mô hình; den = thứ tự đến (mô hình).
Mỗi lượt là một dòng trong runs_strict_v2/tang_nhu_cau.jsonl; chạy lại thì bỏ qua lượt đã có."""
import argparse
import json
import multiprocessing as mp
import random
import time
import warnings

warnings.filterwarnings("ignore")
import calibrate_kt_v2 as K
import calibrate_luon_v2 as LV
import calibrate_strict_v2 as S
import common_v2 as C

RA = S.RA / "tang_nhu_cau.jsonl"


def them_trai(clip, seed, he_so):      # như them_trai_v2 trong run_sec7_z6.py
    kb = C.kich_ban_v2(clip, seed, 1.0); them = []
    for nh in ("NE", "SW"):
        r = random.Random(f"xe-re-trai-them:{seed}:{nh}")
        for x in [x for x in kb["xe"] if x[1] == nh and x[3] == "L"]:
            n = int(he_so - 1) + (r.random() < (he_so - 1) - int(he_so - 1))
            them += [(min(max(0.1, x[0] + r.uniform(-10., 10.)), kb["tend"] - 1.0), *x[1:]) for _ in range(n)]
    kb["xe"] = sorted(kb["xe"] + them, key=lambda x: (x[0], x[1])); return kb


def mot(a):
    ten, ts, clip, seed, f = a; kb = them_trai(clip, seed, f); t = time.time()
    out, bx, st, rc = K.MP.chay(kb, K._TV, ts, seed, K._L, maxrow=2_600_000)
    r = dict(ten=ten, clip=clip, seed=seed, he_so=f, rc=int(rc), rem=float(st[3]), khoa_luc=round(float(st[10] / kb["tend"]), 3) if rc == 3 else None)
    if rc == 0:
        raw = C.measure_luon(out, bx, kb)
        raw["phu"] = dict(L=float(kb["dai"]), t_ket=None, vong=float(st[13]), phut=kb["tend"] / 60, audit=dict(contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0], cham=st[1], manh=st[2], lau=st[6], dungtb=st[5] / kb["tend"]))
        m = C.evaluate([raw], 1)[0]
        r.update(re_trai_h=round(len(raw["tt"]["LVL_L"]) * 3600 / kb["dai"]), q_NW=round(float(m["q_NW"])), dung=round(float(m["trai_dung_s"]), 2), med_T=round(float(m["med_LVL_T"]), 2))
    r["giay"] = round(time.time() - t, 1); return r


def main():
    p = argparse.ArgumentParser(); p.add_argument("--tien_trinh", type=int, default=5); a = p.parse_args()
    x95 = json.loads((S.RA / "strict_xac_nhan.json").read_text())["x"]; x0 = json.loads((S.RA / "strict.jsonl").read_text().splitlines()[0])["x"]
    B = dict(chinh=S.day_du(x95), goc=S.day_du(x0), den=dict(S.Z6)); co = set()
    if RA.exists():
        co = {(r["ten"], r["clip"], r["seed"], r["he_so"]) for r in map(json.loads, RA.read_text().splitlines())}
    viec = [(n, B[n], c, s, f) for n in ("chinh", "goc", "den") for f in (2.0, 1.5, 2.5) for s in (101, 102) for c in K.CLIP if (n, c, s, f) not in co]
    with mp.get_context("spawn").Pool(a.tien_trinh, K.mo, (str(S.HERE / "bin/luon_v2_dunglai.so"),), maxtasksperchild=8) as pool, open(RA, "a") as h:
        for r in pool.imap_unordered(mot, viec, chunksize=1):
            h.write(json.dumps(r) + "\n"); h.flush(); print(r, flush=True)


if __name__ == "__main__":
    main()
