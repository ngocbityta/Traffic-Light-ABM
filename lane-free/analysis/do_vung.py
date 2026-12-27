"""Do vung cua ket luan "uu tien tuyet doi lam xe re trai dung lau hon": nhieu bo tham so ngau nhien quanh bo da hieu chinh.

    python3 do_vung.py tao <bo goc.json> <thu muc ra> [so bo=6] [bien=0.2]      -> v1.json, v1s.json (uu tien tuyet doi), ...
    python3 do_vung.py do <thu muc npz> <so bo>                                 -> ti so va hieu ghep cap cua tung bo

Moi tham so lien tuc duoc nhan voi mot so ngau nhien trong [1 - bien, 1 + bien], chia lop theo luoi Latin (moi tham so di qua moi lop dung mot lan).
Tam he so logit uoc luong tu quy dao thi giu nguyen, vi chung khong duoc hieu chinh."""
import copy, glob, json, os, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np

V, S, N, B = "vehicle", "startup", "negotiation", "behavior"
TS = [  # (duong dan, gia tri khi bo goc khong ghi, can tren)
    ((V, "motorbike", "accel"), 1.4868, None), ((V, "motorbike", "decel"), 1.8, None), ((V, "motorbike", "lat_accel"), 2.0, None), ((V, "motorbike", "headway"), .28, None),
    ((V, "car", "accel"), 1.15, None), ((V, "car", "decel"), 1.8, None), ((V, "car", "lat_accel"), 1.8, None), ((V, "car", "headway"), .9, None), ((V, "heavy", "accel"), .8, None),
    ((S, "discharge_headway"), .3, None), ((S, "reaction_delay"), 2.2, None), ((S, "follow_share"), .15, None), (("junction_speed_kmh",), 33., None), (("junction_speed_hdt_kmh",), 28., None),
    ((N, "yield_early"), 1.1, None), ((N, "yield_roll"), .85, 1.), ((N, "order_slope"), 4.0, None), ((N, "order_minor"), .1, None), ((N, "order_clear"), .5, None), ((N, "order_room"), 1., 1.),
    ((N, "arrival_horizon"), 4.5, None), ((N, "arrival_max_decel"), 2.5, None), ((N, "zone_margin"), .2, None), ((N, "zone_margin_moto"), .2, None), ((N, "follow_gap_moto"), .3, None), ((N, "follow_gap_car"), .5, None),
    ((B, "standstill_clearance"), .7, None), ((B, "rolling_clearance"), .3, None), ((B, "stop_spread"), 1., None)]


def tao(goc, ra, n=6, bien=.2, hat=20261226):
    g = json.load(open(goc)); r = np.random.default_rng(hat); ra = Path(ra); ra.mkdir(parents=True, exist_ok=True)
    U = np.column_stack([(r.permutation(n) + r.random(n)) / n for _ in TS]); o = []
    for i in range(n):
        b = copy.deepcopy(g); h = {}
        for u, (p, md, tran) in zip(U[i], TS):
            d = b
            for k in p[:-1]: d = d.setdefault(k, {})
            x = float(d.get(p[-1], md)) * (1 - bien + 2 * bien * u); x = min(x, tran) if tran else x; d[p[-1]] = round(x, 4); h[".".join(p)] = d[p[-1]]
        json.dump(b, open(ra / f"v{i + 1}.json", "w"), indent=1); s = copy.deepcopy(b); s[N]["order_strict"] = True; json.dump(s, open(ra / f"v{i + 1}s.json", "w"), indent=1); o.append(h)
    return o


def do(thu_muc, n):
    import danh_gia as DG
    o = []
    for i in range(1, n + 1):
        A, S_ = (glob.glob(os.path.join(thu_muc, f"v{i}{h}_*.npz.tho.json")) for h in ("", "s"))
        if not A or not S_: continue
        a, s = (json.load(open(x[0])) for x in (A, S_)); m, k = DG.gop([a]), DG.gop([s]); ket = lambda r: r["phu"]["t_ket"] is not None and np.isfinite(r["phu"]["t_ket"])
        o.append(dict(bo=i, doan=os.path.basename(A[0]).split("_", 1)[1][:11], ket=(ket(a), ket(s)), dung=(m["trai_dung_s"], k["trai_dung_s"]), ti_so=k["trai_dung_s"] / m["trai_dung_s"], trai=(m["med_LVL_L"], k["med_LVL_L"]), thang=(m["med_LVL_T"], k["med_LVL_T"]),
                      truoc=(m["trai_truoc"], k["trai_truoc"]), xoa=(a["phu"]["audit"]["removed"], s["phu"]["audit"]["removed"])))
    return o


if __name__ == "__main__":
    if sys.argv[1] == "tao":
        for i, h in enumerate(tao(sys.argv[2], sys.argv[3], *(f(x) for f, x in zip((int, float), sys.argv[4:]))), 1): print(i, h)
    else:
        for x in do(sys.argv[2], int(sys.argv[3])): print({k: (tuple(round(float(z), 2) for z in v) if isinstance(v, tuple) else (round(v, 2) if isinstance(v, float) else v)) for k, v in x.items()})
