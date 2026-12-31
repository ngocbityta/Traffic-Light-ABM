"""Kiểm tra các bộ tốt nhất trên giờ 1: seed 101-104 để chọn bộ, seed 201-204 (chưa dùng khi hiệu chỉnh) cho bộ được chọn. Không đụng giờ 2.

    python3 xac_nhan_gio1.py strict --k 3 --tien_trinh 2          (hoặc mem2, mem1, cung2 ...)

Mỗi lượt lưu số liệu thô để gộp; chạy lại thì bỏ qua lượt đã có. Khóa nút được đếm, không bỏ qua im lặng."""
import argparse
import gzip
import json
import multiprocessing as mp
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
import calibrate_kt_v2 as K
import calibrate_strict_v2 as S
import common_v2 as C

HERE = Path(__file__).resolve().parent


def noi_luu(ten):
    return HERE / ("runs_strict_v2" if ten == "strict" else "runs_kt_2d")


def mot(a):
    ten, so, x, clip, seed = a; f = noi_luu(ten) / "xac_nhan" / f"{ten}_{so}_{clip}_{seed}.json.gz"
    if f.exists():
        return json.loads(gzip.open(f, "rt").read())
    ts = S.day_du(x) if ten == "strict" else K.day_du(ten, x)
    r = K.mot_clip(ts, clip, seed); r.update(so=so)
    with gzip.open(f, "wt") as h:
        h.write(json.dumps(r))
    return json.loads(gzip.open(f, "rt").read())


def gop(rr, ten_dem="cap_chong_h"):
    # st[1] là số cặp chồng thân trong kt_2d.c, nhưng là số lần bước đi bị chặn trong luon.c (thân không bao giờ chồng)
    ok = [r for r in rr if r["raw"] is not None]; khoa = [(r["clip"], r["seed"], r["khoa"]) for r in rr if r["raw"] is None]
    if not ok:
        return dict(n=0, j31=9.0, obj=40.0, khoa=khoa, luot=len(rr))
    m, _, s = C.evaluate([r["raw"] for r in ok], 1); dai = sum(r["giay"] for r in ok)
    so = {k: round(float(m[k]), 3) for k in ("med_LVL_L", "med_LVL_T", "trai_dung_s", "trai_truoc", "q_NE", "q_SW", "q_NW", "q_SE", "xe_nut", "phanh_med", "nguong")}
    return dict(n=s["n_pass"], j31=s["j31"], obj=round(s["obj"] + 3 * len(khoa) + .05 * sum(r["rem"] for r in rr), 5), khoa=khoa, luot=len(rr), xoa=sum(r["rem"] for r in rr),
                **{ten_dem: round(sum(r["cap_chong"] for r in ok) * 3600 / dai, 1)}, hong=s["failed"], **so)


def main():
    p = argparse.ArgumentParser(); p.add_argument("ten"); p.add_argument("--k", type=int, default=3); p.add_argument("--tien_trinh", type=int, default=2); a = p.parse_args()
    d = noi_luu(a.ten); (d / "xac_nhan").mkdir(exist_ok=True); R = [json.loads(z) for z in (d / f"{a.ten}.jsonl").read_text().splitlines()]
    top = sorted((r for r in R if r["khoa"] is None and "loi" not in r), key=lambda r: r["obj"])[:a.k]
    lib = HERE / "bin" / ("luon_v2_dunglai.so" if a.ten == "strict" else "kt_2d.so"); kq = dict(ten=a.ten, chon_tu=[r["so"] for r in top]); t0 = time.time(); dem = "buoc_bi_chan_h" if a.ten == "strict" else "cap_chong_h"
    with mp.get_context("spawn").Pool(a.tien_trinh, K.mo, (str(lib),), maxtasksperchild=8) as pool:
        rr = pool.map(mot, [(a.ten, r["so"], r["x"], c, s) for r in top for s in (101, 102, 103, 104) for c in K.CLIP], chunksize=1)
        kq["s101_104"] = {r["so"]: gop([z for z in rr if z["so"] == r["so"]], dem) for r in top}
        for so, g in kq["s101_104"].items():
            print(f"#{so} seed 101-104: {g}", flush=True)
        tot = min(top, key=lambda r: kq["s101_104"][r["so"]]["obj"]); kq["chon"] = tot["so"]; kq["x"] = tot["x"]
        rr = pool.map(mot, [(a.ten, tot["so"], tot["x"], c, s) for s in (201, 202, 203, 204) for c in K.CLIP], chunksize=1)
    kq["s201_204"] = gop(rr, dem); print(f"CHỌN #{tot['so']} | seed mới 201-204: {kq['s201_204']} | {(time.time() - t0) / 60:.0f} phút", flush=True)
    (d / f"{a.ten}_xac_nhan.json").write_text(json.dumps(kq, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
