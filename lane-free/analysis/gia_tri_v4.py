"""So lieu va bang cho ban 4 (mo hinh chuyen dong tu do trong mat phang): 18 tieu chi cu + 10 tieu chi nhin thay duoc.

G = V4(goc, cuoi4, bai, so_cu); G.nap(); G.mo_hinh(); G.bang(); G.ghi(). Doc cac tep <ten>_<doan>_<seed>.npz.tho.json (co khoa 'them') va them_<ten>_<doan>[_<seed>].json."""
import glob, json, re
from pathlib import Path
import numpy as np, pandas as pd
import do_chi_so_tu_quy_dao as Q, danh_gia as DG, bai_so_lieu as BL, thi_nghiem as TN, chi_so_nhin as CS

f = BL.f
GIO = {1: ("12h30_12h50", "12h50_13h10", "13h10_13h30"), 2: ("13h30_13h50", "13h50_14h00", "14h00_14h20", "14h20_14h30")}
TEN = {"full": "Model", "strict": "Strict", "sumo": "SUMO"}
CHU_MOI = {"tb_LVL_L": "the mean time of the left turns on LVL", "tb_NW_L": "that of the left turns from NW", "tb_SE_L": "that of the left turns from SE", "e_giuaL": "the left turners in the middle of the box", "e_giuaT": "the through vehicles in the middle of the box",
           "e_tien": "the advance of the left turners", "dung0": "the share of left turners that never stop", "khe50": "the gaps that left turners pass through", "e_con": "the vehicles left before the line at the end of green", "giat85": "the jerk", "tbTO_L": "the mean time of cars and heavy vehicles turning left", "tbTO_T": "that of cars and heavy vehicles going straight on", "sotTO": "the cars and heavy vehicles left in the box"}


# bang tham so: (nhom, [(y nghia, ky hieu, cac khoa theo thu tu xe may / o to, so le, gia tri thay trong quy dao)])
THAM = [("Motion", [("Desired speed in the box, motorcycles / cars", r"$v_0$ (m/s)", ("V0", "V1"), 1, "8.3 / 7.0"), ("Share of it on the approach", r"$f_{\text{app}}$", ("VAP",), 2, ""), ("Share of it for left turners facing a stream", r"$f_L$", ("VFL0", "VFL1"), 2, ""), ("\\quad and its loss in a dense opposing stream", r"$d_L$", ("DEN",), 2, ""), ("\\quad share on the crossing road", r"$f_H$", ("VFH0", "VFH1"), 2, ""), ("\\quad share of the curve speed for U-turners", r"$f_U$", ("FU0", "FU1"), 2, ""),
                    ("Acceleration", r"$a$ (m/s$^2$)", ("AM0", "AM1"), 2, "1.3 / 0.95"), ("Lateral acceleration in curves", r"$a_{\text{lat}}$ (m/s$^2$)", ("AL0", "AL1"), 1, ""), ("Reaction to green: mean / standard deviation", "(s)", ("LAGM", "LAGS"), 2, "")]),
        ("Distances", [("Time gap when following", r"$T$ (s)", ("TF0", "TF1"), 2, ""), ("Margin to parallel vehicles", r"$m_\parallel$ (m)", ("CP0", "CP1"), 2, ""), ("Margin to crossing vehicles at rest", r"$m_\times$ (m)", ("CS0", "CS1"), 2, ""), ("\\quad and its increase with speed", r"$m_v$ (s)", ("CV",), 2, ""), ("Time gap behind a crossing vehicle, riders through / left", "(s)", ("TXT", "TXL"), 2, ""), ("\\quad cars and HV turning left", "(s)", ("TXLC",), 1, "")]),
        ("Decision", [("Horizon", r"$H$ (s)", ("DTP",), 1, ""), ("Comfortable braking expected of others", r"$b_c$ (m/s$^2$)", ("BC",), 1, ""), ("Braking accepted, car among opposing lanes", "(m/s$^2$)", ("VAOD",), 1, ""), ("Value of free path ahead", r"$\kappa$", ("CXA",), 2, ""), ("Cost of changing the displacement", r"$c_q$", ("CD",), 2, ""), ("Gain needed to change it", r"$\delta$ (m)", ("GAIN",), 2, "")])]


def bang_tham_so4(ts, kh, bai):
    """ts: tham so da khoa; kh: {khoa: (duoi, tren)} cua vong do cuoi. Ghi tab_params.tex."""
    he = {"DTP": 16.0}; r = [r"\begin{tabular}{@{}llrrr@{}}", r"\toprule", r"Parameter & Symbol & Observed & Range & Value\\"]
    for nhom, ds in THAM:
        r += [r"\midrule", r"\multicolumn{5}{@{}l}{\emph{" + nhom + r"}}\\"]
        for ten, kyhieu, ks, d, ob in ds:
            v = " / ".join(f(ts[k] * he.get(k, 1), d) for k in ks); g = " / ".join(f"{f(kh[k][0] * he.get(k, 1), d)}--{f(kh[k][1] * he.get(k, 1), d)}" if k in kh else "--" for k in ks)
            r.append(f"{ten} & {kyhieu} & {ob or '--'} & {g} & {v}\\\\")
    r += [r"\bottomrule", r"\end{tabular}", ""]; (Path(bai) / "tab_params.tex").write_text(re.sub(r"(?<![-\d])-0\.", "$-$0.", "\n".join(r)), encoding="utf-8")


def bang_xe4(ts, tyle, bai):
    """ts: tham so day du; tyle: {MC, CAR, HV: phan tram so xe}. Ghi tab_fleet.tex."""
    h = [("Share of the observed vehicles (\\%)", lambda c: f(tyle[c], 1), ""), ("Length $L$ (m)", lambda c: {"MC": "1.9", "CAR": "4.5", "HV": "6.5"}[c], ""), ("Width $W$ (m)", lambda c: {"MC": "0.70", "CAR": "1.70", "HV": "2.45"}[c], ""),
         ("Minimum turning radius $R_{\\min}$ (m)", lambda c: f(ts["RM" + str(("MC", "CAR", "HV").index(c))], 1), ""), ("Desired speed $v_0$ (m/s)", lambda c: f(ts["V" + str(("MC", "CAR", "HV").index(c))], 1), r"$^\dagger$"), ("Acceleration $a$ (m/s$^2$)", lambda c: f(ts["AM" + str(("MC", "CAR", "HV").index(c))], 2), r"$^\dagger$"),
         ("Time gap $T$ (s)", lambda c: f(ts["TF" + str(("MC", "CAR", "HV").index(c))], 2), r"$^\dagger$"), ("Gap at standstill $s_0$ (m)", lambda c: f(ts["S0" + str(("MC", "CAR", "HV").index(c))], 1), ""), ("Margins $m_\\parallel$ / $m_\\times$ (m)", lambda c: f"{f(ts['CP' + str(('MC', 'CAR', 'HV').index(c))], 2)} / {f(ts['CS' + str(('MC', 'CAR', 'HV').index(c))], 2)}", r"$^\dagger$")]
    r = [r"\begin{tabular}{@{}lrrr@{}}", r"\toprule", r"Attribute & MC & Car & HV\\", r"\midrule"] + [f"{a}{d} & " + " & ".join(g(c) for c in ("MC", "CAR", "HV")) + r"\\" for a, g, d in h] + [r"\bottomrule", r"\end{tabular}", ""]; (Path(bai) / "tab_fleet.tex").write_text("\n".join(r), encoding="utf-8")


class V4:
    def __init__(s, goc, cuoi, bai, b=None):
        s.goc, s.cuoi, s.bai, s.b = Path(goc), Path(cuoi), Path(bai), b; s.so = BL.So(); s.KQ, s.R = {}, {}

    def luot(s, ten, h): return sorted(t for v in GIO[h] for t in glob.glob(str(s.cuoi / f"{ten}_{v}_*.npz.tho.json")))

    def ket(s, ten, h): return sorted(t for v in GIO[h] for t in glob.glob(str(s.cuoi / f"{ten}_{v}_*.ket.json")))

    def doc(s, ten, h):
        R = []
        for t in s.luot(ten, h):
            r = json.load(open(t)); v, sd = re.search(r"_(\d+h\d+_\d+h\d+)_(\d+)\.npz", t).groups()
            if "them" not in r:
                p = s.cuoi / f"them_{ten}_{v}_{sd}.json"
                if p.is_file(): r["them"] = json.load(open(p))
            r["_"] = (v, sd); R.append(r)
        return R

    def nap(s, gio=(1, 2)):
        for h in gio:
            r = [json.load(open(s.goc / f".tho_{v}.json")) for v in GIO[h]]
            for v, x in zip(GIO[h], r): x["them"] = json.load(open(s.cuoi / f"them_video_{v}.json"))
            s.R[f"video{h}"] = r; s.KQ[f"video{h}"] = dict(DG.gop(r), **CS.gop_them(r))
            for ten in ("full", "strict", "sumo"):
                R = s.doc(ten, h)
                if R:
                    s.R[f"{ten}{h}"] = R; m = s.KQ[f"{ten}{h}"] = dict(DG.gop(R), **CS.gop_them(R)); L = sum(x["phu"]["L"] for x in R) / 3600; a = [x["phu"]["audit"] for x in R]
                    m["chong"] = sum((x["overlaps"][0] if isinstance(x.get("overlaps"), list) else x.get("overlaps") or 0) if ten == "sumo" else x.get("contacts") or 0 for x in a) / L; m["xoa"] = sum(x.get("teleports" if ten == "sumo" else "removed") or 0 for x in a) / L

    def cham(s, ten, h):
        m, r = s.KQ[f"{ten}{h}"], s.KQ[f"video{h}"]; C = BL.cham_gio(m, r)
        if "gL" in m: C.update(CS.cham_them(m, r))
        return C

    def mo_hinh(s):
        so = s.so
        for h, P in ((1, "F"), (2, "W")):
            r = s.KQ.get(f"video{h}")
            if r: so.dat(**{P + "TbL": f(r["tb_LVL_L"], 1), P + "Dung0": f(r["dung0"], 0), P + "Khe": f(r["khe50"], 1), P + "KheLo": f(r["khe15"], 1), P + "KheHi": f(r["khe85"], 1), P + "Giat": f(r["giat85"], 1), P + "Con": f(r["con"], 1), P + "MidPeak": f(max(r["gL"]), 0), P + "MidLate": f(np.mean(r["gL"][5:]), 1)}, **{P + "Con" + a: f(r["con_" + a], 1) for a in Q.NHANH}, **({P + "CarL": f(r["tbTO_L"], 1), P + "CarT": f(r["tbTO_T"], 1), P + "CarLeft": f(r["sotTO"], 1)} if "tbTO_L" in r else {}))
        for ten, h, P in (("full", 1, "K"), ("strict", 1, "P"), ("sumo", 1, "B"), ("full", 2, "V"), ("strict", 2, "S"), ("sumo", 2, "BV")):
            m, r = s.KQ.get(f"{ten}{h}"), s.KQ.get(f"video{h}")
            if m is None or r is None: continue
            BL.gia_tri_mo_hinh(so, P, m, r); C = s.cham(ten, h); so.dat(**{P + "nPass": f(sum(v[0] for v in C.values())), P + "nCriteria": f(len(C)), P + "Runs": f(len(s.R[f"{ten}{h}"])), P + "Lock": f(len(s.ket(ten, h))) if s.ket(ten, h) else "none", P + "Gone": f(m["xoa"], 0 if m["xoa"] >= 3 else 1), P + "nOld": f(sum(v[0] for k, v in C.items() if k not in CHU_MOI)), P + "nNew": f(sum(v[0] for k, v in C.items() if k in CHU_MOI))})
            so[P + "FailText"] = BL.noi([dict(BL.CHU_TC, **CHU_MOI)[a] for a, v in C.items() if not v[0]]) or "none"
            for a in Q.NHANH: so[P + "Err" + a] = f(abs(100 * (m["q_" + a] / r["q_" + a] - 1)), 1)
            e = {k: 100 * (m["tb_" + k] / r["tb_" + k] - 1) for k in BL.TEN_NHOM}; so.dat(**{P + "TbL": f(m["tb_LVL_L"], 1), P + "ErrTbL": f(abs(e["LVL_L"]), 0), P + "ErrTbLSign": f"{e['LVL_L']:+.0f}".replace("-", "$-$").replace("+", "$+$"), P + "ErrTbNW": f(abs(e["NW_L"]), 0), P + "ErrTbSE": f(abs(e["SE_L"]), 0), P + "ErrTbLeftMax": f(max(abs(e[k]) for k in ("LVL_L", "NW_L", "SE_L")), 0), P + "ErrTbMax": f(max(map(abs, e.values())), 0)})
            if "gL" in m:
                z = CS.so_them(m, r); so.dat(**{P + "MidL": f(z["e_giuaL"], 0), P + "MidT": f(z["e_giuaT"], 0), P + "Adv": f(z["e_tien"], 0), P + "ConErr": f(z["e_con"], 1), P + "Dung0": f(m["dung0"], 0), P + "Khe": f(m["khe50"], 1), P + "Giat": f(m["giat85"], 1), P + "Con": f(m["con"], 1), P + "MidPeak": f(max(m["gL"]), 0), P + "MidLate": f(np.mean(m["gL"][5:]), 1)}, **({P + "CarL": f(m["tbTO_L"], 1), P + "CarT": f(m["tbTO_T"], 1), P + "CarLeft": f(m["sotTO"], 1)} if "tbTO_L" in m else {}))
            if s.b is not None and "mau_ij" in s.R[f"{ten}{h}"][0]:
                try: a, b, _ = BL.song(s.R[f"{ten}{h}"], s.b); so.dat(**{P + "WaveFar": f(a, 2), P + "WaveNear": f(b, 2)})
                except Exception: pass
        A = [x["phu"]["audit"] for h in (1, 2) for x in s.R.get(f"full{h}", [])]
        if A: so.dat(KAuditRuns=f(len(A)), KAuditSteps=f(sum(a["vehicle_steps"] for a in A) / 1e6, 0), KAuditRemoved=f(sum(a["removed"] for a in A)) if sum(a["removed"] for a in A) else "no", KAuditLong=f(max(a["lau"] for a in A), 0), KnSeeds=f(len({x["_"][1] for x in s.R["full1"]})))

    def bang(s, cot=("full", "sumo", "strict"), gio=(1, 2)):
        """Bang doi chieu: video, cac mo hinh, hai gio; so nghieng = ngoai tieu chi."""
        gio = [h for h in gio if f"video{h}" in s.KQ and any(f"{c}{h}" in s.KQ for c in cot)]; C = {(c, h): s.cham(c, h) for h in gio for c in cot if f"{c}{h}" in s.KQ}; n = len(cot) + 1
        r = [r"\begin{tabular}{@{}l" + ("r" * n + "@{\\hspace{9pt}}") * len(gio) + "l@{}}", r"\toprule", " & " + " & ".join(f"\\multicolumn{{{n}}}{{c}}{{{'Hour 1 (calibration)' if h == 1 else 'Hour 2 (test)'}}}" for h in gio) + r" & \\", "".join(f"\\cmidrule(lr){{{2 + i * n}-{1 + (i + 1) * n}}}" for i in range(len(gio))),
             "Measure & " + " & ".join("Video & " + " & ".join(TEN[c] for c in cot) for _ in gio) + r" & Criterion\\", r"\midrule"]
        def o(c, h, k, d):
            K = s.KQ.get(f"{c}{h}")
            if not K or K.get(k) is None: return "--"
            z = C.get((c, h), {}).get(k); t = f(K[k], d); return t if z is None or z[0] else f"\\textit{{{t}}}"
        nguong = lambda k, tc: "" if not tc else (f"$\\le${tc[1]:g}" + (r"\%" if k != "e_con" else "")) if tc[0] == "tran" else f"$\\pm${tc[1]:g}" + (r"\%" if tc[0] == "ti" else " s" if k == "nguong" else " veh." if k == "sotTO" else " points")
        for h in gio:
            for c in cot:
                if f"{c}{h}" in s.KQ and "gL" in s.KQ[f"{c}{h}"]: s.KQ[f"{c}{h}"].update(CS.so_them(s.KQ[f"{c}{h}"], s.KQ[f"video{h}"]))
        for k, t, d, tc in BL.HANG:
            if k in ("med_LVL_T", "trai_truoc", "xe_nut"): r.append(r"\addlinespace")
            r.append(t + " & " + " & ".join(o(c, h, k, d) for h in gio for c in ("video",) + tuple(cot)) + " & " + nguong(k, tc) + r"\\")
            if k == "med_SE_L":
                for loai, ten, muc in (("med", "Mean error of the medians (\\%)", 15), ("tb", "\\quad of the mean times (\\%)", 15), ("p85", "\\quad of the 85th percentiles (\\%)", 25)):
                    g = lambda c, h: (lambda z: "--" if z is None else (f(z[1], 0) if z[0] else f"\\textit{{{f(z[1], 0)}}}"))(C.get((c, h), {}).get(loai)); r.append(ten + "".join(" & & " + " & ".join(g(c, h) for c in cot) for h in gio) + f" & $\\le${muc}\\%\\\\")
        r.append(r"\addlinespace")
        for k, t, d, tc in CS.HANG_MOI:
            tr = tc[0] == "tran"; r.append(t + "".join(" & " + ("" if tr else o("video", h, k, d)) + " & " + " & ".join(o(c, h, k, d) for c in cot) for h in gio) + " & " + nguong(k, tc) + r"\\")
        m_ = lambda c, h: (lambda z: "--" if not z else f"{sum(v[0] for v in z.values())} of {len(z)}")(C.get((c, h))); r += [r"\midrule", "Criteria met" + "".join(" & & " + " & ".join(m_(c, h) for c in cot) for h in gio) + r" & \\", r"\bottomrule", r"\end{tabular}", ""]
        (s.bai / "tab_check.tex").write_text("\n".join(r), encoding="utf-8"); return C

    def thi_nghiem(s, muc, bt):
        """muc: [(khoa, tieu de, gio)]; bt: [(ma, ten cot)]. Bien the bi khoa: co tep .ket.json, chi dem."""
        BL.BT = list(bt); ket = {}
        for k, _, h in muc:
            o = {}
            for b in ["full"] + [x for x, _ in bt]:
                o[b] = {}
                for t in s.luot(b, h): v, sd = re.search(r"_(\d+h\d+_\d+h\d+)_(\d+)\.npz", t).groups(); o[b][(v, sd)] = TN.mot(t[:-9])
                for t in s.ket(b, h): v, sd = re.search(r"_(\d+h\d+_\d+h\d+)_(\d+)\.ket", t).groups(); o[b][(v, sd)] = dict(ket=json.load(open(t))["ket"])
            o = {b: d for b, d in o.items() if d}; q_ = [c for c, _, _ in TN.CHI]
            for d in o.values():
                for m in d.values():
                    for c in q_: m.setdefault(c, np.nan)
            ket[k] = dict(goc="full", hieu={b: {q: TN.hieu(o, "full", b, q) for q in q_} for b in o if b != "full"}, tho={b: {f"{v}|{x}": m for (v, x), m in d.items()} for b, d in o.items()})
            for b, d in o.items():
                P = f"X{k}{b.capitalize()}"; kh = [m["ket"] for m in d.values() if m["ket"] is not None and np.isfinite(m["ket"])]
                s.so.dat(**{P + "Lock": f(len(kh)) if kh else "none", P + "Runs": f(len(d)), P + "Pairs": f(ket[k]["hieu"][b]["trai_dung_s"]["n"]) if b != "full" else f(len(d))})
                if kh: s.so[P + "LockMin"] = f(np.median(kh) / 60, 0)
        mu = [(k, t) for k, t, _ in muc if k in ket]; (s.bai / "tab_factorial.tex").write_text(BL.bang_thi_nghiem(ket, mu, s.so, TN.CHI, (mu[0][0],)), encoding="utf-8"); s.kq_tn = ket; k = mu[0][0]
        s.so.dat(XnClips=f(3), XnSeeds=f(len({x.split("|")[1] for x in ket[k]["tho"]["full"]})), XnSeedsVar=f(max((len({x.split("|")[1] for x in ket[k]["tho"][b]}) for b in ket[k]["tho"] if b != "full"), default=0))); return ket

    def ghi(s, ten="values_sim4.tex"): s.so.ghi(s.bai / ten, "% Written by gia_tri_v4.py from the final runs of the free-plane model, SUMO and the video. Do not edit by hand.\n")
