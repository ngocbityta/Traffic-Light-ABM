"""Du lieu va lenh ve nam hinh cua bai bao. Goi trong phien da nap kernel.py cua sci-core-figure-style (apply_figure_style, panel_letter).

H = HinhBai(goc_du_lieu, thu_muc_ket_qua, thu_muc_ma, thu_muc_bai, panel_letter); H.order(...), H.check(), H.factorial(ket), H.priority(...), H.site(...)."""
import glob, json, os
from pathlib import Path
import numpy as np, pandas as pd
import do_chi_so_tu_quy_dao as Q, luat_thu_tu as LT, danh_gia as DG, hinh_bai as HB, thi_nghiem as TN
from gia_tri_bai import GIO

LOAI = {"video": None, "mo_hinh": "full", "tuyet_doi": "strict", "sumo": "sumo"}


class HinhBai:
    def __init__(s, goc, cuoi, ma, bai, panel_letter): s.goc, s.cuoi, s.ma, s.bai, s.pl = Path(goc), Path(cuoi), Path(ma), Path(bai), panel_letter

    def tho(s, ten, h, bo_ket=True):
        """So lieu tho cua video (ten='video') hay cua mot mo hinh trong gio h; bo luot bi ket neu bo_ket."""
        if ten == "video": return [json.load(open(s.goc / f".tho_{v}.json")) for v in GIO[h]]
        R = [json.load(open(t)) for v in GIO[h] for t in sorted(glob.glob(str(s.cuoi / f"{LOAI.get(ten, ten)}_{v}_*.npz.tho.json")))]
        k = lambda r: r["phu"].get("t_ket") is not None and np.isfinite(r["phu"]["t_ket"])
        return [r for r in R if not (bo_ket and k(r))]

    def order(s, F1, F2, Xv, Xm, tep="fig_order.pdf", ten=("video", "mo_hinh", "tuyet_doi")):
        """F1, F2: bang cap gio 1 va gio 2; Xv, Xm: danh sach quy dao gio 1 cua video va cua mo hinh."""
        YB = {t: np.concatenate([r["phanh"] for r in R]) for t in ten for R in [s.tho(t, 1)] if R}
        KH = {"video": pd.concat([HB.khoi_hang(X) for X in Xv]), "mo_hinh": pd.concat([HB.khoi_hang(X) for X in Xm])}
        return HB.ve_order(F1, F2, YB, KH, s.bai / tep, s.pl), YB, KH

    def check(s, h=2, tep="fig_check.pdf", ten=("video", "mo_hinh", "sumo")):
        TT, XA, FL = {}, {}, {}
        for t in ten:
            R = s.tho(t, h)
            if not R: continue
            TT[t] = {m: np.concatenate([r["tt"][f"LVL_{m}"] for r in R]) for m in "TL"}
            x = np.concatenate([np.array(r["xa5"], float).reshape(-1, len(r["xa5"][0])) for r in R if len(r.get("xa5", []))]); XA[t] = (np.arange(x.shape[1]) * 5 + 2.5, np.nanmean(x, 0))
            z = np.concatenate([np.array(r["mau"], float).reshape(-1, 8) for r in R]); FL[t] = pd.DataFrame(dict(lead=z[:, 0], y=z[:, 7]))
        return HB.ve_check(TT, XA, FL, s.bai / tep, s.pl), TT, XA, FL

    def check4(s, h=2, tep="fig_check.pdf", ten=("video", "mo_hinh", "sumo")):
        """Ban 4: giua nut, tien ra xa, thoi gian qua nut, thu tu; so 'them' nam trong tep tho cua mo hinh hoac trong them_<ten>_<doan>[_<seed>].json."""
        import chi_so_nhin as CS, do_them as DT
        GL, TI, TT, FL = {}, {}, {}, {}
        for t in ten:
            R = s.tho(t, h)
            if not R: continue
            T = [r["them"] for r in R if "them" in r] or [json.load(open(f)) for v in GIO[h] for f in sorted(glob.glob(str(s.cuoi / (f"them_video_{v}.json" if t == "video" else f"them_{LOAI.get(t, t)}_{v}_*.json"))))]
            m = CS.gop_them([dict(them=x) for x in T]); GL[t], TI[t] = m["gL"], m["tien"]; TT[t] = {k: np.concatenate([r["tt"][f"LVL_{k}"] for r in R]) for k in "TL"}
            z = np.concatenate([np.array(r["mau"], float).reshape(-1, 8) for r in R]); FL[t] = pd.DataFrame(dict(lead=z[:, 0], y=z[:, 7]))
        return HB.ve_check4(GL, TI, TT, FL, DT.TAU, s.bai / tep, s.pl), GL, TI, TT, FL

    def factorial(s, tho, video, tep="fig_factorial.pdf", cot=(("full", "Calibrated model"), ("strict", "Strict priority"), ("nogroup", "No group"), ("noout", "No waiting outside"), ("noclear", "No clearing first")),
                  chi=(("trai_dung_s", "Standing per left turner (s)"), ("med_LVL_L", "Median time, left (s)"), ("med_LVL_T", "Median time, through (s)"), ("ton", "Left in the box at next green"))):
        cot = [c for c in cot if c[0] in tho]; return HB.ve_thi_nghiem(tho, video, cot, chi, s.bai / tep, s.pl)

    def priority(s, muc, video, uoc_luong, seeds, tep="fig_priority.pdf", h=1, strict="strict"):
        """muc: {ten tep: lead (s)}; strict: ten tep cua cac luot uu tien tuyet doi."""
        def bang(t, l):
            r = []
            for v in GIO[h]:
                for sd in seeds:
                    f = s.cuoi / f"{t}_{v}_{sd}.npz"
                    if not Path(str(f) + ".tho.json").is_file(): continue
                    m = TN.mot(str(f)); r.append(dict(lead=l, luot=f"{v}|{sd}", ket=m["ket"] is not None and np.isfinite(m["ket"]), **{k: m[k] for k in ("med_LVL_L", "med_LVL_T", "trai_dung_s", "khe_1", "ton", "vao", "vh", "q_NW")}))
            return r
        B = pd.DataFrame(sum((bang(t, l) for t, l in muc.items()), [])); S = pd.DataFrame(bang(strict, np.nan)) if strict else pd.DataFrame()
        return HB.ve_uu_tien(B[~B.ket], video, uoc_luong, s.bai / tep, s.pl, S[~S.ket] if len(S) else None), B, S

    def site(s, Xv, tv, Xm, tm, tep="fig_site.pdf", **k):
        inc = s.ma / "python-simulation/simulation/python_simulation/includes"; f = json.load(open(inc / "areas.geojson"))["features"]; return HB.ve_site(Xv, tv, Xm, tm, f, Q.phep_doi(s.ma), s.bai / tep, s.pl, **k)
