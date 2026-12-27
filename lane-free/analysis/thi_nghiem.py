"""So sanh ghep cap cac bien the (cung doan, cung seed): python3 thi_nghiem.py <ra.json> <v1,v2,..> <s1,s2,..> <ten=mau_npz> ... ; bien the dau tien la mo hinh day du.
mau_npz co {v} (ten doan) va {s} (seed). Moi chi so tinh cho tung luot, hieu = bien the - day du, khoang 95 % theo t."""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from scipy import stats
import danh_gia as DG

# khoa: (ten trong bang, so le, he so)
CHI = [("trai_dung_s", "Standing time per left turner on LVL (s)", 2), ("med_LVL_L", "Median traversal time, LVL left (s)", 1), ("p85_LVL_L", r"\quad 85th percentile (s)", 1),
       ("med_LVL_T", "Median traversal time, LVL through (s)", 1), ("p85_LVL_T", r"\quad 85th percentile (s)", 1), ("vao", "Vehicles entering the box per hour", 0),
       ("vh", "Total time in the network (veh-h per hour)", 1), ("ton", "Vehicles left in the box at the next green", 1), ("phanh_3", r"Through vehicles braking harder than 3~m/s$^2$ (\%)", 1), ("khe_1", r"Left turners within 1~s of an opposing vehicle (\%)", 1)]


def mot(tep):
    r = DG.kho(tep); m = DG.gop([r]); z = r["phu"]; L = z["L"]; a = z["audit"]
    m["vh"] = z["mang"][0] / L; m["ra"] = z["mang"][2] * 3600 / L; m["vao"] = sum(m["q_" + a_] for a_ in ("NE", "SW", "NW", "SE"))
    m["ket"] = z["t_ket"]; m["removed"], m["contacts"] = a.get("removed"), a.get("contacts")
    return m


def chay(mau, vs, ss):
    """mau: {ten: mau_npz}. Tra ve {ten: {(v, s): chi so}}."""
    o = {}
    for ten, p in mau.items():
        o[ten] = {}
        for v in vs:
            for s in ss:
                f = Path(p.replace("{v}", v).replace("{s}", str(s)))
                if f.is_file() or Path(str(f) + ".tho.json").is_file(): o[ten][(v, s)] = mot(str(f))
    return o


def hieu(o, goc, ten, khoa):
    khoa_ = lambda m: m["ket"] is not None and np.isfinite(m["ket"])           # luot bi ket dung som: khong so duoc, chi dem
    k = [q for q in o[goc] if q in o[ten] and not khoa_(o[ten][q]) and not khoa_(o[goc][q])]; d = np.array([o[ten][q][khoa] - o[goc][q][khoa] for q in k], float); d = d[np.isfinite(d)]; n = len(d)
    if not n: return dict(n=0, tb=float("nan"), nua=float("nan"), goc=float("nan"), moi=float("nan"), rieng=[])
    return dict(n=n, tb=float(d.mean()), nua=float(stats.t.ppf(.975, n - 1) * d.std(ddof=1) / n ** .5) if n > 1 else float("nan"), goc=float(np.nanmean([o[goc][q][khoa] for q in k])), moi=float(np.nanmean([o[ten][q][khoa] for q in k])), rieng=[round(float(x), 3) for x in d])


def main():
    ra, vs, ss = sys.argv[1], sys.argv[2].split(","), sys.argv[3].split(","); mau = dict(x.split("=", 1) for x in sys.argv[4:]); o = chay(mau, vs, ss); goc = next(iter(mau))
    K = {t: {k: hieu(o, goc, t, k) for k, _, _ in CHI} for t in mau if t != goc}
    json.dump(dict(goc=goc, hieu=K, tho={t: {f"{v}|{s}": m for (v, s), m in d.items()} for t, d in o.items()}), open(ra, "w"), indent=1)
    for k, ten, d in CHI: print(f"{ten[:52]:52s}", f"{np.nanmean([m[k] for m in o[goc].values()]):9.{d}f}", *(f"{t}: {K[t][k]['tb']:+.{d}f} ± {K[t][k]['nua']:.{d}f}" for t in K))


if __name__ == "__main__":
    main()
