"""Tách ảnh hưởng của luật phụ (iii) (ô tô/xe lớn đã vào làn ngược chiều được đi trước) khỏi ưu tiên theo luật.

    python3 tach_luat_iii.py --tien_trinh 6

Giờ 1, seed 101-102, nhu cầu quan sát, tham số của mô hình, cùng engine dựng lại. Bốn biến thể:
den = mô hình; goc = ưu tiên theo luật như trong bài (tắt iii); luat_giu3 = ưu tiên theo luật nhưng giữ iii; den_tat3 = thứ tự đến, tắt iii."""
import argparse
import json
import multiprocessing as mp

import calibrate_kt_v2 as K
import calibrate_strict_v2 as S
from tang_nhu_cau_strict import mot

RA = S.RA / "tach_luat_iii.jsonl"


def main():
    p = argparse.ArgumentParser(); p.add_argument("--tien_trinh", type=int, default=6); a = p.parse_args()
    x0 = json.loads((S.RA / "strict.jsonl").read_text().splitlines()[0])["x"]
    z = dict(S.Z6); goc = S.day_du(x0)
    khac = {k: (z.get(k), goc.get(k)) for k in set(z) | set(goc) if z.get(k) != goc.get(k)}; print("goc khac mo hinh:", khac, flush=True)
    B = dict(den=z, goc=goc, luat_giu3={**goc, "VAOD": z["VAOD"]}, den_tat3={**z, "VAOD": 0.0}); co = set()
    if RA.exists():
        co = {(r["ten"], r["clip"], r["seed"]) for r in map(json.loads, RA.read_text().splitlines())}
    viec = [(n, B[n], c, s, 1.0) for s in (101, 102) for n in B for c in K.CLIP if (n, c, s) not in co]
    with mp.get_context("spawn").Pool(a.tien_trinh, K.mo, (str(S.HERE / "bin/luon_v2_dunglai.so"),), maxtasksperchild=8) as pool, open(RA, "a") as h:
        for r in pool.imap_unordered(mot, viec, chunksize=1):
            h.write(json.dumps(r) + "\n"); h.flush(); print(r, flush=True)


if __name__ == "__main__":
    main()
