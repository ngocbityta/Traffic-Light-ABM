"""Chạy MỘT lần trên giờ 2 với bộ tham số đã khóa ở <ten>_xac_nhan.json (chọn chỉ bằng giờ 1). Không chọn lại gì theo kết quả giờ 2.

    python3 chay_gio2.py strict --tien_trinh 2      (hoặc mem2)

In thêm lưu lượng từng nhánh của từng lượt, để thấy nhánh nào bị kẹt. Chạy lại thì bỏ qua lượt đã có."""
import argparse
import json
import multiprocessing as mp
import time
import warnings

warnings.filterwarnings("ignore")
import calibrate_kt_v2 as K
import common_v2 as C
import xac_nhan_gio1 as X1


def gop2(rr, dem):
    ok = [r for r in rr if r["raw"] is not None]; khoa = [(r["clip"], r["seed"], r["khoa"]) for r in rr if r["raw"] is None]
    if not ok:
        return dict(n=0, khoa=khoa, luot=len(rr))
    m, _, s = C.evaluate([r["raw"] for r in ok], 2); dai = sum(r["giay"] for r in ok)
    so = {k: round(float(m[k]), 3) for k in ("med_LVL_L", "med_LVL_T", "trai_dung_s", "trai_truoc", "q_NE", "q_SW", "q_NW", "q_SE", "xe_nut", "phanh_med", "nguong")}
    return dict(n=s["n_pass"], j31=s["j31"], khoa=khoa, luot=len(rr), xoa=sum(r["rem"] for r in rr), giay=round(dai), hong=s["failed"],
                **{dem: round(sum(r["cap_chong"] for r in ok) * 3600 / dai, 1)}, **so)


def main():
    p = argparse.ArgumentParser(); p.add_argument("ten"); p.add_argument("--tien_trinh", type=int, default=2); a = p.parse_args()
    d = X1.noi_luu(a.ten); kq = json.loads((d / f"{a.ten}_xac_nhan.json").read_text()); so, x = kq["chon"], kq["x"]; t0 = time.time()
    lib = X1.HERE / "bin" / ("luon_v2_dunglai.so" if a.ten == "strict" else "kt_2d.so"); dem = "buoc_bi_chan_h" if a.ten == "strict" else "cap_chong_h"
    with mp.get_context("spawn").Pool(a.tien_trinh, K.mo, (str(lib),), maxtasksperchild=8) as pool:
        rr = []
        for r in pool.imap(X1.mot, [(a.ten, so, x, c, s) for s in (101, 102, 103, 104) for c in C.HOUR2], chunksize=1):
            rr.append(r); q = {}
            if r["raw"] is not None:
                m = C.evaluate([r["raw"]], 2)[0]; q = {k: round(float(m[k])) for k in ("q_NE", "q_SW", "q_NW", "q_SE")}
            print(r["clip"], r["seed"], "KHOA" if r["raw"] is None else "", "xoa", r["rem"], q, f"{(time.time() - t0) / 60:.1f} phút", flush=True)
    g = gop2(rr, dem); print(f"#{so} giờ 2: {g}", flush=True)
    (d / f"{a.ten}_gio2.json").write_text(json.dumps(dict(ten=a.ten, chon=so, gio2=g), ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
