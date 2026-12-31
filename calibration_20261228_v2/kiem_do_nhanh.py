"""So bản đo nhanh (do_nhanh.py) với bản gốc trên một lượt mô phỏng đã lưu (pickle của (out, bx, st, rc, kb)).

    python3 kiem_do_nhanh.py luot.pkl [goc.pkl]        goc.pkl: số liệu bản gốc đã tính sẵn, nếu có"""
import json
import pickle
import sys
import time

import common_v2 as C
import do_nhanh as N


def khac(a, b, d=""):
    if isinstance(a, dict):
        return [x for k in sorted(set(a) | set(b)) for x in (khac(a[k], b[k], f"{d}/{k}") if k in a and k in b else [f"{d}/{k}: thiếu"])]
    if isinstance(a, (list, tuple)):
        return [f"{d}: dài {len(a)} và {len(b)}"] if len(a) != len(b) else [x for i, (p, q) in enumerate(zip(a, b)) for x in khac(p, q, f"{d}[{i}]")]
    return [] if a == b or (a != a and b != b) else [f"{d}: {a} và {b}"]


if __name__ == "__main__":
    out, bx, st, rc, kb = pickle.load(open(sys.argv[1], "rb"))
    N.cai(); t = time.time(); nhanh = C.measure_luon(out, bx, kb); t1 = time.time() - t
    if len(sys.argv) > 2:
        goc, t2 = pickle.load(open(sys.argv[2], "rb")), float("nan")
    else:
        N.go(); t = time.time(); goc = C.measure_luon(out, bx, kb); t2 = time.time() - t
    sai = khac(json.loads(json.dumps(goc)), json.loads(json.dumps(nhanh)))
    print(f"nhanh {t1:.1f} s, gốc {t2:.1f} s, khác nhau: {len(sai)}", *sai[:12], sep="\n")
    sys.exit(bool(sai))
