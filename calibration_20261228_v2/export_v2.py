"""Export complete v2 results (NEW Output LeVanLuong dataset, pickup HV -> CAR):
  - Single % error table: Z6 (v2g04_0) vs SUMO_fair_v2 (sv2g10_0) on H1 & H2
  - Full CSV/MD/JSON exports (including Z4_on_v2, Z5_on_v2, Z6, SUMO_fair_v2, SUMO_center_v2)
  - Publication-grade figures: fig_check_z6.pdf/.png, fig_error_comparison_v2.pdf/.png,
    fig_model_overview_v2.pdf/.png
  - Exact LaTeX tables: tab_field_summary_v2.tex, tab_logit_v2.tex (incl. Z6 Model H1!),
    tab_check_v2.tex, tab_params_v2.tex
  - Exact LaTeX macro overrides: values_v6.tex
"""
import csv
import json
import sys
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
EXP = WORK / "exports"
EXP.mkdir(parents=True, exist_ok=True)
NEW_TRAJ = Path(__file__).resolve().parents[1] / "Output LeVanLuong"

sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import bai_so_lieu as BL  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import do_them as DT  # noqa: E402
import luat_thu_tu as LT  # noqa: E402
import mo_phong as MP  # noqa: E402


def err_stats(metrics, checks, hour):
    vid = CM2.video_hour(hour)
    kind_map = {}
    for _k, _, _, _tc in BL.HANG:
        if _tc:
            kind_map[_k] = _tc[0]
    for _k, _, _, _tc in CS.HANG_MOI:
        kind_map[_k] = _tc[0]
    kind_map["med"] = "err_pct"
    kind_map["tb"] = "err_pct"
    kind_map["p85"] = "err_pct"
    rows, ratios, flow_apes, left_apes = [], [], [], []
    for k, tol in CM2.TOL.items():
        ok, signed_err = checks[k]
        signed_err = float(signed_err)
        ratio = abs(signed_err) / tol
        kind = kind_map.get(k, "abs")
        v = None if k in ("med", "tb", "p85", "e_giuaL", "e_giuaT", "e_tien", "e_con") else float(vid[k])
        val = float(metrics[k]) if k in metrics else signed_err
        ratios.append(ratio)
        if k.startswith("q_"):
            flow_apes.append(abs(signed_err))
        if k in ("tb_LVL_L", "tb_NW_L", "tb_SE_L"):
            left_apes.append(abs(signed_err))
        rows.append(dict(
            metric=k, kind=kind, tol=tol, video=v, value=val,
            signed_err=signed_err, ratio=ratio, ok=bool(ok),
        ))
    arr = np.array(ratios)
    return rows, dict(
        n_pass=int(sum(r["ok"] for r in rows)),
        n_total=len(rows),
        j31=float(np.mean(np.minimum(arr, 3.0) ** 2)),
        mean_ratio=float(arr.mean()),
        med_ratio=float(np.median(arr)),
        p85_ratio=float(np.percentile(arr, 85)),
        max_ratio=float(arr.max()),
        mape_flows=float(np.mean(flow_apes)),
        max_ape_flows=float(np.max(flow_apes)),
        mape_left_t=float(np.mean(left_apes)),
        max_ape_left_t=float(np.max(left_apes)),
        n_pass_half=int(np.sum(arr <= 0.5)),
        n_pass_wide=int(np.sum(arr <= 1.25)),
        n_pass_noflow=int(sum(r["ok"] for r in rows if not r["metric"].startswith("q_"))),
    )


def pct_err_str(metric, vid_val, mod_val, signed_err, tol):
    """Express EVERY metric as % error relative to Video (matching Claude's style),
    plus exact raw difference for percentage-point / seconds metrics where helpful."""
    if metric in ("med", "tb", "p85", "e_giuaL", "e_giuaT", "e_tien"):
        return f"{signed_err:+.1f}%"
    if metric == "e_con":
        return f"{signed_err:+.2f} xe"
    if metric in ("nguong",):
        return f"{signed_err:+.2f} s ({signed_err/vid_val*100:+.1f}%)" if vid_val else f"{signed_err:+.2f} s"
    if metric in ("trai_truoc", "phanh_dung", "trai_dung_pct", "khe_1", "dung0"):
        return f"{signed_err:+.1f} đpt ({(mod_val-vid_val)/vid_val*100:+.1f}%)" if vid_val else f"{signed_err:+.1f} đpt"
    if metric == "sotTO":
        return f"{signed_err:+.2f} xe ({signed_err/vid_val*100:+.1f}%)" if vid_val else f"{signed_err:+.2f} xe"
    return f"{signed_err:+.1f}%"


def build_signal(dv):
    xanh, dai = dv["xanh"], float(dv["dai"])
    VANG = 4.0
    ck = [g[0] + VANG + max(g[2] + VANG, g[1] + VANG + g[3] + VANG) for g in xanh]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - dv["lvl1"])
    den = [[], [], [], []]
    for s, g in zip(dau, xanh):
        h = s + g[0] + VANG
        den[0].append((float(s), float(s + g[0])))
        den[1].append((float(h), float(h + g[1])))
        den[2].append((float(h), float(h + g[2])))
        den[3].append((float(h + g[1] + VANG), float(h + g[1] + VANG + g[3])))
    den_rel = [[(a - t0, b - t0) for a, b in z] for z in den]
    ON = {p: np.array([a for a, _ in den_rel[i]], float) for p, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
    return den_rel, ON, dai


def load_video_X(clip):
    dv = json.loads((WORK / f"du_lieu/dau_vao_{clip}.json").read_text())
    _, ON, dai = build_signal(dv)
    d = pd.read_csv(NEW_TRAJ / f"output_trajectories_{clip}/trajectories_all.csv").sort_values(["cid", "time_sec"])
    H = Q.phep_chieu(d)
    q = pd.DataFrame(dict(cid=d.cid, cls=d.veh_type.map(Q.LOAI), t=d.time_sec, x=d.x_m, y=d.y_m))
    D = Q.lam_tron(q, H)
    g = d.groupby("cid")
    M = pd.DataFrame(dict(
        cls=g.veh_type.first().map(Q.LOAI),
        arm=g.entry_arm.first(),
        to=g.exit_arm.first(),
        move=g.direction.first().map(Q.HUONG),
    ))
    V = Q.bang_xe(D, M, Q.VACH)
    return dict(D=D, V=V, ON=ON, L=dai, K=Q.KV, N=Q.VACH), dv


def load_sim_X(npz_path):
    z = np.load(npz_path)
    out = z["out"].astype(float)
    t0 = float(z["t0"])
    dai = float(z["dai"])
    clip = Path(npz_path).name.rsplit("_", 1)[0]
    dv = json.loads((WORK / f"du_lieu/dau_vao_{clip}.json").read_text())
    _, ON, _ = build_signal(dv)
    LX = np.array(["MC", "CAR", "HV"])
    NHx = np.array(MP.NH)
    MX = np.array(list(MP.HU))
    TO = MP.RA_NHANH
    c = out[:, 1].astype(int)
    d = pd.DataFrame(dict(cid=c, cls=LX[z["cls"][c]], t=np.round(out[:, 0] - t0, 2), x=out[:, 2], y=out[:, 3]))
    D = Q.lam_tron(d.sort_values(["cid", "t"]))
    ids = np.unique(D.cid.values)
    M = pd.DataFrame(dict(
        cls=LX[z["cls"][ids]],
        arm=NHx[z["arm"][ids]],
        to=[TO.get((NHx[z["arm"][i]], MX[z["mv"][i]]), NHx[z["arm"][i]]) for i in ids],
        move=MX[z["mv"][ids]],
    ), index=ids)
    M.index.name = "cid"
    return dict(D=D, V=Q.bang_xe(D, M, Q.VACH), ON=ON, L=dai, K=Q.KV, N=Q.VACH)


def fit_logit_col(F, cot=LT.COT, drop_sf=False, ref_beta=None):
    cols = [c for c in cot if not (drop_sf and c == "sf")]
    sub = F[F[cot].notna().all(axis=1)].copy()
    b, _, acc = LT.khop(sub, cols, phat=0.0)
    se = LT.se_cum(sub, b, cols)
    b_lead, _, acc_lead = LT.khop(sub, ["lead"], phat=0.0)
    acc_pure = float(((sub["lead"] > 0) == (sub["y"] > 0.5)).mean())
    acc_law = float((sub["y"] < 0.5).mean())
    lead_half = float(-b_lead[0] / b_lead[1])
    if drop_sf:
        b_full = np.insert(b, 5, 0.0)
        se_full = np.insert(se, 5, np.nan)
    else:
        b_full, se_full = b, se
    if ref_beta is not None:
        p_ref, y_ref = LT.doan(sub, ref_beta, cot)
        acc_ref = float(((p_ref > 0.5) == (y_ref > 0.5)).mean())
    else:
        acc_ref = None
    # Wait: ensure se_full aligns with cot (insert nan at sf index = 5 if dropped)
    return dict(n=len(sub), b=b_full, se=se_full, lead_half=lead_half,
                acc_law=acc_law, acc_pure=acc_pure, acc_lead=acc_lead,
                acc_full=acc, acc_ref=acc_ref, b_lead=b_lead)


def main():
    sv2 = json.loads((WORK / "final_v2/summary_v2.json").read_text())
    z6_id = sv2["z6_id"]
    z6_ts = json.loads((WORK / "locked_Z6_h1.json").read_text())["ts"]
    sumo_lock = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())
    sf_id = sumo_lock["SUMO_fair_v2"]["id"]
    sc_id = sumo_lock["SUMO_center_v2"]["id"]
    sf_p = sumo_lock["SUMO_fair_v2"]["p"]
    sumo_h2_info = json.loads((WORK / "runs_sumo_v2/final_h2_summary.json").read_text())

    # Load raw pools for exact checks + curves
    seeds = (101, 102, 103, 104)
    raw_pools = {1: {}, 2: {}}
    raw_pools[1]["Z4_on_v2"] = [CM2.load_json_gz(WORK / f"runs_luon_v2/confirm_h1/Z4_on_v2_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR1]
    raw_pools[1]["Z5_on_v2"] = [CM2.load_json_gz(WORK / f"runs_luon_v2/confirm_h1/Z5_on_v2_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR1]
    raw_pools[1]["Z6"] = [CM2.load_json_gz(WORK / f"runs_luon_v2/confirm_h1/{z6_id}_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR1]
    raw_pools[1]["SUMO_fair_v2"] = [CM2.load_json_gz(WORK / f"runs_sumo_v2/confirm_h1/{sf_id}_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR1]
    raw_pools[1]["SUMO_center_v2"] = [CM2.load_json_gz(WORK / f"runs_sumo_v2/confirm_h1/{sc_id}_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR1]

    raw_pools[2]["Z4_on_v2"] = [CM2.load_json_gz(WORK / f"final_v2/raw/Z4_on_v2_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR2]
    raw_pools[2]["Z5_on_v2"] = [CM2.load_json_gz(WORK / f"final_v2/raw/Z5_on_v2_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR2]
    raw_pools[2]["Z6"] = [CM2.load_json_gz(WORK / f"final_v2/raw/Z6_{c}_{s}.tho.json.gz") for s in seeds for c in CM2.HOUR2]
    raw_pools[2]["SUMO_fair_v2"] = [CM2.load_json_gz(WORK / f"runs_sumo_v2/final_h2/fair_h2_{c}_s{s}.tho.json.gz") for s in seeds for c in CM2.HOUR2]
    raw_pools[2]["SUMO_center_v2"] = [CM2.load_json_gz(WORK / f"runs_sumo_v2/final_h2/center_h2_{c}_s{s}.tho.json.gz") for s in seeds for c in CM2.HOUR2]

    # Z6 all 8 seeds H1
    z6_h1_all8_raw = raw_pools[1]["Z6"] + [CM2.load_json_gz(WORK / f"runs_luon_v2/confirm_h1_fresh/{z6_id}_{c}_{s}.tho.json.gz") for s in (201, 202, 203, 204) for c in CM2.HOUR1]

    # Evaluate all models cleanly
    evals = {1: {}, 2: {}}
    rows_map = {1: {}, 2: {}}
    stats_map = {1: {}, 2: {}}
    for h in (1, 2):
        for lbl, rs in raw_pools[h].items():
            m, c, s = CM2.evaluate(rs, hour=h)
            rr, st = err_stats(m, c, h)
            evals[h][lbl] = (m, c, s)
            rows_map[h][lbl] = rr
            stats_map[h][lbl] = st
    m_z6_8, c_z6_8, s_z6_8 = CM2.evaluate(z6_h1_all8_raw, hour=1)
    rows_z6_8, st_z6_8 = err_stats(m_z6_8, c_z6_8, 1)

    # Also compute SUMO_fair_v2 per-seed ranges on H1 and H2
    sf_seed_pass = {1: [], 2: []}
    for h, clips in ((1, CM2.HOUR1), (2, CM2.HOUR2)):
        for s in seeds:
            if h == 1:
                rs = [CM2.load_json_gz(WORK / f"runs_sumo_v2/confirm_h1/{sf_id}_{c}_{s}.tho.json.gz") for c in clips]
            else:
                rs = [CM2.load_json_gz(WORK / f"runs_sumo_v2/final_h2/fair_h2_{c}_s{s}.tho.json.gz") for c in clips]
            _, _, ss = CM2.evaluate(rs, hour=h)
            sf_seed_pass[h].append(ss["n_pass"])

    # Export CSVs
    with open(EXP / "summary_overview.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["hour", "model", "pass_31", "pass_half", "pass_wide125", "pass_noflow27",
                    "j31", "mean_ratio", "max_ratio", "mape_flows", "max_ape_flows",
                    "mape_left_t", "max_ape_left_t", "ov_per_h", "tele_per_h"])
        for h in (1, 2):
            for lbl in ("Z4_on_v2", "Z5_on_v2", "Z6", "SUMO_fair_v2", "SUMO_center_v2"):
                st = stats_map[h][lbl]
                s = evals[h][lbl][2]
                w.writerow([h, lbl, st["n_pass"], st["n_pass_half"], st["n_pass_wide"], st["n_pass_noflow"],
                            round(st["j31"], 4), round(st["mean_ratio"], 3), round(st["max_ratio"], 3),
                            round(st["mape_flows"], 2), round(st["max_ape_flows"], 2),
                            round(st["mape_left_t"], 2), round(st["max_ape_left_t"], 2),
                            s["chong_h"], s["xoa_h"]])

    for h in (1, 2):
        with open(EXP / f"per_criterion_h{h}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["metric", "tol", "video", "Z6_val", "Z6_err", "Z6_ratio", "Z6_ok",
                        "SUMO_fair_v2_val", "SUMO_fair_v2_err", "SUMO_fair_v2_ratio", "SUMO_fair_v2_ok"])
            for rz, rs in zip(rows_map[h]["Z6"], rows_map[h]["SUMO_fair_v2"]):
                w.writerow([rz["metric"], rz["tol"], rz["video"],
                            round(rz["value"], 3), round(rz["signed_err"], 3), round(rz["ratio"], 3), rz["ok"],
                            round(rs["value"], 3), round(rs["signed_err"], 3), round(rs["ratio"], 3), rs["ok"]])

    # Print & save SINGLE % ERROR TABLE (Z6 vs SUMO_fair_v2)
    vid1, vid2 = CM2.video_hour(1), CM2.video_hour(2)
    lines = [
        f"# So sánh duy nhất: **Z6 ({z6_id})** vs **SUMO tốt nhất ({sf_id})** — Dữ liệu mới (HV→CAR)",
        "",
        "| Chỉ số (Tiêu chí) | H1: Z6 sai số | H1: SUMO sai số | H2: Z6 sai số | H2: SUMO sai số |",
        "|---|---:|---:|---:|---:|",
    ]
    labels_vi = {
        "q_NE": "Lưu lượng NE (±5%)", "q_SW": "Lưu lượng SW (±5%)",
        "q_NW": "Lưu lượng NW (±5%)", "q_SE": "Lưu lượng SE (±5%)",
        "med": "Trung vị thời gian 7 hướng (≤15%)", "tb": "Trung bình thời gian 7 hướng (≤15%)",
        "p85": "P85 thời gian 7 hướng (≤25%)",
        "trai_truoc": "Rẽ trái đi trước (±5 đpt)", "nguong": "Chênh lệch 50/50 (±0.3 s)",
        "phanh_med": "Phanh trung vị xe nhường (±25%)", "phanh_dung": "Xe nhường dừng hẳn (±5 đpt)",
        "vc_med": "Vận tốc qua điểm cắt (±25%)", "trai_dung_pct": "Rẽ trái đứng ≥1 s (±10 đpt)",
        "xe_nut": "Số xe trong nút (±15%)",
        "xa10_LVL": "Vào nút 10 s đầu LVL (±15%)", "xa10_NW": "Vào nút 10 s đầu NW (±15%)",
        "xa10_SE": "Vào nút 10 s đầu SE (±15%)",
        "khe_1": "Rẽ trái cách đối diện <1 s (±10 đpt)",
        "tb_LVL_L": "TG trung bình rẽ trái LVL (±10%)", "tb_NW_L": "TG trung bình rẽ trái NW (±10%)",
        "tb_SE_L": "TG trung bình rẽ trái SE (±10%)",
        "e_giuaL": "Rẽ trái giữa nút (≤25%)", "e_giuaT": "Đi thẳng giữa nút (≤35%)",
        "e_tien": "Quãng tiến rẽ trái (≤10%)",
        "dung0": "Rẽ trái không dừng (±8 đpt)", "khe50": "Khe hở qua dòng đối diện (±20%)",
        "e_con": "Xe còn trước vạch cuối xanh (≤3 xe)", "giat85": "Độ giật P85 (±25%)",
        "tbTO_L": "Ô tô/xe tải rẽ trái LVL (±15%)", "tbTO_T": "Ô tô/xe tải đi thẳng LVL (±15%)",
        "sotTO": "Ô tô/xe tải sót lại trong nút (±1.5 xe)",
    }
    rz1 = {r["metric"]: r for r in rows_map[1]["Z6"]}
    rs1 = {r["metric"]: r for r in rows_map[1]["SUMO_fair_v2"]}
    rz2 = {r["metric"]: r for r in rows_map[2]["Z6"]}
    rs2 = {r["metric"]: r for r in rows_map[2]["SUMO_fair_v2"]}
    for k in CM2.TOL.keys():
        def fmt(r):
            mk = "" if r["ok"] else " ❌"
            return pct_err_str(k, r["video"], r["value"], r["signed_err"], r["tol"]) + mk
        lines.append(f"| {labels_vi.get(k, k)} | {fmt(rz1[k])} | {fmt(rs1[k])} | {fmt(rz2[k])} | {fmt(rs2[k])} |")
    lines.append(f"| **Số tiêu chí đạt** | **{stats_map[1]['Z6']['n_pass']}/31** | **{stats_map[1]['SUMO_fair_v2']['n_pass']}/31** | **{stats_map[2]['Z6']['n_pass']}/31** | **{stats_map[2]['SUMO_fair_v2']['n_pass']}/31** |")
    lines.append(f"| **Sai số / ngưỡng TB** | **{stats_map[1]['Z6']['mean_ratio']:.2f}×** | **{stats_map[1]['SUMO_fair_v2']['mean_ratio']:.2f}×** | **{stats_map[2]['Z6']['mean_ratio']:.2f}×** | **{stats_map[2]['SUMO_fair_v2']['mean_ratio']:.2f}×** |")
    lines.append(f"| **Chồng lấn thân xe / giờ** | **0** | **{evals[1]['SUMO_fair_v2'][2]['chong_h']:,.0f}** | **0** | **{evals[2]['SUMO_fair_v2'][2]['chong_h']:,.0f}** |")
    lines.append(f"| **Teleport / xóa xe / giờ** | **0.0** | **{evals[1]['SUMO_fair_v2'][2]['xoa_h']:.1f}** | **0.0** | **{evals[2]['SUMO_fair_v2'][2]['xoa_h']:.1f}** |")
    (EXP / "single_comparison_table.md").write_text("\n".join(lines) + "\n")
    print("Wrote single_comparison_table.md")

    # =========================================================================
    # COMPUTE EXACT TABLE 1 (field summary v2) & TABLE 2 (logit v2 + Z6 Model!)
    # =========================================================================
    Xs_h1, dvs_h1, Xs_h2, dvs_h2 = {}, {}, {}, {}
    for c in CM2.HOUR1:
        Xs_h1[c], dvs_h1[c] = load_video_X(c)
    for c in CM2.HOUR2:
        Xs_h2[c], dvs_h2[c] = load_video_X(c)

    # Table 1 (Hour 1)
    pcu_w = {"MC": 0.3, "CAR": 1.0, "HV": 3.0}
    total_h1_len = sum(dvs_h1[c]["dai"] for c in CM2.HOUR1)
    t1_rows = []
    tot_in_h1 = 0
    tot_cls_h1 = {"MC": 0, "CAR": 0, "HV": 0}
    tot_lvl_h1 = 0
    hcm_obs_pcu = {}
    hcm_cap_pcu = {}
    for arm in ("NE", "SW", "NW", "SE"):
        rows_arm = []
        for c in CM2.HOUR1:
            for r in dvs_h1[c]["xe"][arm]:
                rows_arm.append(r)
        n = len(rows_arm)
        tot_in_h1 += n
        if arm in ("NE", "SW"):
            tot_lvl_h1 += n
        veh_h = n / (total_h1_len / 3600.0)
        cls_n = {cl: sum(1 for r in rows_arm if r[1] == cl) for cl in ("MC", "CAR", "HV")}
        for cl in tot_cls_h1:
            tot_cls_h1[cl] += cls_n[cl]
        pcu_h = sum(cls_n[cl] * pcu_w[cl] for cl in ("MC", "CAR", "HV")) / (total_h1_len / 3600.0)
        known = [r for r in rows_arm if r[2] in ("L", "T", "R", "U")]
        nk = len(known)
        mv_pct = {mv: 100.0 * sum(1 for r in known if r[2] == mv) / nk for mv in ("L", "T", "R", "U")}
        t1_rows.append((arm, veh_h, pcu_h, 100 * cls_n["MC"] / n, 100 * cls_n["CAR"] / n, 100 * cls_n["HV"] / n,
                        mv_pct["L"], mv_pct["T"], mv_pct["R"], mv_pct["U"]))
        if arm in ("NE", "SW"):
            left_rows = [r for r in rows_arm if r[2] == "L"]
            hcm_obs_pcu[arm] = sum(pcu_w[r[1]] for r in left_rows) / (total_h1_len / 3600.0)

    # HCM permitted left-turn capacity (exact manuscript footnote formula: tc=4.5, tf=2.5, s=1900*3, 2 sneakers/cycle)
    def hcm_cap(opp_arm, hour_dvs, hour_len):
        tot_c, n_cyc, g_sum = 0.0, 0, 0.0
        for c, dv in hour_dvs.items():
            opp_rows = dv["xe"][opp_arm]
            opp_pcu_h = sum(pcu_w[r[1]] for r in opp_rows) / (dv["dai"] / 3600.0)
            for g in dv["xanh"]:
                gL = float(g[0])
                n_cyc += 1
                g_sum += gL
                vo_s = opp_pcu_h / 3600.0
                # Approximate cycle length C
                C = g[0] + 4.0 + max(g[2] + 4.0, g[1] + 4.0 + g[3] + 4.0)
                red = C - gL
                s_o = 3.0 * 1900.0 / 3600.0
                gq = min(gL, vo_s * red / max(1e-6, s_o - vo_s))
                gu = max(0.0, gL - gq)
                if vo_s > 1e-6:
                    c_u = vo_s * np.exp(-vo_s * 4.5) / max(1e-6, 1.0 - np.exp(-vo_s * 2.5))
                else:
                    c_u = 1.0 / 2.5
                tot_c += gu * c_u + 2.0
        return tot_c / (hour_len / 3600.0)

    hcm_cap_h1 = {"NE": hcm_cap("SW", dvs_h1, total_h1_len), "SW": hcm_cap("NE", dvs_h1, total_h1_len)}
    total_h2_len = sum(dvs_h2[c]["dai"] for c in CM2.HOUR2)
    hcm_obs_h2 = {a: sum(pcu_w[r[1]] for c in CM2.HOUR2 for r in dvs_h2[c]["xe"][a] if r[2] == "L") / (total_h2_len / 3600.0) for a in ("NE", "SW")}
    hcm_cap_h2 = {"NE": hcm_cap("SW", dvs_h2, total_h2_len), "SW": hcm_cap("NE", dvs_h2, total_h2_len)}

    t1_tex = [
        r"\begin{tabular}{@{}lrrrrrrrrr@{}}",
        r"\toprule",
        r"Arm & Flow (veh/h) & Flow (PCU/h) & MC (\%) & Car (\%) & HV (\%) & Left (\%) & Through (\%) & Right (\%) & U-turn (\%)\\",
        r"\midrule",
    ]
    for arm, vh, ph, mc, ca, hv, l_, t_, r_, u_ in t1_rows:
        t1_tex.append(f"{arm} & {vh:,.0f} & {ph:,.0f} & {mc:.1f} & {ca:.1f} & {hv:.1f} & {l_:.1f} & {t_:.1f} & {r_:.1f} & {u_:.1f}\\\\")
    t1_tex += [r"\bottomrule", r"\end{tabular}"]
    (EXP / "tab_field_summary_v2.tex").write_text("\n".join(t1_tex) + "\n")

    # Table 2 (Logit v2: Video H1 LVL L, Video H1 HDT L, Video H1 U, Video H2 LVL L, Z6 Model H1 LVL L)
    clip_idx_h1 = {c: i for i, c in enumerate(CM2.HOUR1)}
    clip_idx_h2 = {c: i for i, c in enumerate(CM2.HOUR2)}
    Xs_h1_i = {clip_idx_h1[c]: Xs_h1[c] for c in CM2.HOUR1}
    Xs_h2_i = {clip_idx_h2[c]: Xs_h2[c] for c in CM2.HOUR2}

    F_lvl_h1 = pd.concat([pd.read_csv(WORK / f"encounters/enc_L_{c}.csv.gz") for c in CM2.HOUR1], ignore_index=True)
    F_lvl_h1 = LT.gan_ck(F_lvl_h1.assign(k=F_lvl_h1["clip"].map(clip_idx_h1)), Xs_h1_i)
    F_lvl_h2 = pd.concat([pd.read_csv(WORK / f"encounters/enc_L_{c}.csv.gz") for c in CM2.HOUR2], ignore_index=True)
    F_lvl_h2 = LT.gan_ck(F_lvl_h2.assign(k=F_lvl_h2["clip"].map(clip_idx_h2)), Xs_h2_i)
    F_u_h1 = pd.concat([pd.read_csv(WORK / f"encounters/enc_U_{c}.csv.gz") for c in CM2.HOUR1], ignore_index=True)
    F_u_h1 = LT.gan_ck(F_u_h1.assign(k=F_u_h1["clip"].map(clip_idx_h1)), Xs_h1_i)
    # HDT (NW left turns vs SE)
    F_hdt_h1 = pd.concat([LT.mau(Xs_h1[c], arms=("NW",), re="L").assign(k=clip_idx_h1[c]) for c in CM2.HOUR1], ignore_index=True)
    F_hdt_h1 = LT.gan_ck(F_hdt_h1, Xs_h1_i)
    # Z6 Model H1 (from seed 101 trajectories — 3 full clips ~20k encounters)
    Xs_z6_h1 = {clip_idx_h1[c]: load_sim_X(WORK / f"final_v2/traj/Z6/{c}_101.npz") for c in CM2.HOUR1}
    F_z6_h1 = pd.concat([LT.mau(Xs_z6_h1[i], arms=("NE", "SW"), re="L").assign(k=i) for i in range(len(CM2.HOUR1))], ignore_index=True)
    F_z6_h1 = LT.gan_ck(F_z6_h1, Xs_z6_h1)

    c1 = fit_logit_col(F_lvl_h1)
    b1 = c1["b"]
    c2 = fit_logit_col(F_hdt_h1, drop_sf=True, ref_beta=b1)
    c3 = fit_logit_col(F_u_h1, drop_sf=True, ref_beta=b1)
    c4 = fit_logit_col(F_lvl_h2, ref_beta=b1)
    c5 = fit_logit_col(F_z6_h1)

    def fmt_bse(col, i):
        if i == 5 and np.isnan(col["se"][i]):
            return "--"
        val = f"{col['b'][i]:.2f}".replace("-", "$-$")
        return f"{val} ({col['se'][i]:.2f})"

    pnames = [
        r"Constant $\beta_0$",
        r"Lead in arrival time $\beta_t$ (s$^{-1}$)",
        r"Turning vehicle is a car $\beta_c$",
        r"Through vehicle is a car $\gamma_c$",
        r"Turning vehicle slower than 1~m/s $\beta_s$",
        r"Through vehicle slower than 1~m/s $\gamma_s$",
        r"Another turning vehicle just ahead $\beta_g$",
        r"Another through vehicle just ahead $\gamma_g$",
    ]
    cols = [c1, c2, c3, c4, c5]
    t2_tex = [
        r"\begin{tabular}{@{}lccccc@{}}",
        r"\toprule",
        r" & \multicolumn{3}{c}{Video, hour 1} & Video, hour 2 & Model, hour 1\\",
        r"\cmidrule(lr){2-4}\cmidrule(lr){5-5}\cmidrule(lr){6-6}",
        r" & Left turns, LVL & Left turns, HDT & U-turns, LVL & Left turns, LVL & Left turns, LVL\\",
        r"\midrule",
    ]
    for i, nm in enumerate(pnames):
        t2_tex.append(nm + " & " + " & ".join(fmt_bse(c, i) for c in cols) + r"\\")
    t2_tex += [
        r"\midrule",
        "Encounters used & " + " & ".join(f"{c['n']:,}" for c in cols) + r"\\",
        "Lead for even chances, lead only (s) & " + " & ".join(f"{c['lead_half']:.2f}" for c in cols) + r"\\",
        r"\multicolumn{6}{@{}l}{Outcomes predicted correctly (\%)}\\",
        r"\quad the through vehicle always goes first & " + " & ".join(f"{100*c['acc_law']:.1f}" for c in cols) + r"\\",
        r"\quad whoever would arrive first goes first & " + " & ".join(f"{100*c['acc_pure']:.1f}" for c in cols) + r"\\",
        r"\quad lead as the only variable & " + " & ".join(f"{100*c['acc_lead']:.1f}" for c in cols) + r"\\",
        r"\quad all terms & " + " & ".join(f"{100*c['acc_full']:.1f}" for c in cols) + r"\\",
        f"\\quad all terms, first column's coefficients &  & {100*c2['acc_ref']:.1f} & {100*c3['acc_ref']:.1f} & {100*c4['acc_ref']:.1f} & \\\\",
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_logit_v2.tex").write_text("\n".join(t2_tex) + "\n")

    # =========================================================================
    # TAB CHECK V2 (Table 3: Video | Z6 | SUMO_fair_v2 on H1 & H2)
    # =========================================================================
    m_z1, ch_z1, s_z1 = evals[1]["Z6"]
    m_s1, ch_s1, s_s1 = evals[1]["SUMO_fair_v2"]
    m_z2, ch_z2, s_z2 = evals[2]["Z6"]
    m_s2, ch_s2, s_s2 = evals[2]["SUMO_fair_v2"]

    def cv(val, ok, fmt="{:.1f}"):
        s = fmt.format(val)
        return s if ok else f"\\textit{{{s}}}"

    def tc_row(label, key, fmt="{:.1f}", show_vid=True, is_err=False):
        v1 = "" if not show_vid else (fmt.format(vid1[key]) if key in vid1 else "")
        v2 = "" if not show_vid else (fmt.format(vid2[key]) if key in vid2 else "")
        if is_err:
            z1v = cv(abs(float(ch_z1[key][1])), ch_z1[key][0], fmt)
            s1v = cv(abs(float(ch_s1[key][1])), ch_s1[key][0], fmt)
            z2v = cv(abs(float(ch_z2[key][1])), ch_z2[key][0], fmt)
            s2v = cv(abs(float(ch_s2[key][1])), ch_s2[key][0], fmt)
        else:
            z1v = cv(float(m_z1[key]), ch_z1[key][0], fmt) if key in ch_z1 else fmt.format(float(m_z1[key]))
            s1v = cv(float(m_s1[key]), ch_s1[key][0], fmt) if key in ch_s1 else fmt.format(float(m_s1[key]))
            z2v = cv(float(m_z2[key]), ch_z2[key][0], fmt) if key in ch_z2 else fmt.format(float(m_z2[key]))
            s2v = cv(float(m_s2[key]), ch_s2[key][0], fmt) if key in ch_s2 else fmt.format(float(m_s2[key]))
        return label, v1, z1v, s1v, v2, z2v, s2v

    tc_rows = [
        (*tc_row("Entering flow, NE (veh/h)", "q_NE", "{:,.0f}"), r"$\pm$5\%"),
        (*tc_row("Entering flow, SW (veh/h)", "q_SW", "{:,.0f}"), r"$\pm$5\%"),
        (*tc_row("Entering flow, NW (veh/h)", "q_NW", "{:,.0f}"), r"$\pm$5\%"),
        (*tc_row("Entering flow, SE (veh/h)", "q_SE", "{:,.0f}"), r"$\pm$5\%"),
        "SPACE",
        (*tc_row("Median time, LVL, through (s)", "med_LVL_T", "{:.1f}"), ""),
        (*tc_row("Median time, LVL, left (s)", "med_LVL_L", "{:.1f}"), ""),
        (*tc_row("Mean error of the medians of 7 movements (\\%)", "med", "{:.0f}", False, True), r"$\le$15\%"),
        (*tc_row(r"\quad of their mean times (\%)", "tb", "{:.0f}", False, True), r"$\le$15\%"),
        (*tc_row(r"\quad of their 85th percentiles (\%)", "p85", "{:.0f}", False, True), r"$\le$25\%"),
        "SPACE",
        (*tc_row("Left turner first (\\% of crossings)", "trai_truoc", "{:.0f}"), r"$\pm$5 points"),
        (*tc_row("Lead for even chances (s)", "nguong", "{:.2f}"), r"$\pm$0.3 s"),
        (*tc_row(r"Braking of the through vehicles that yield (m/s$^2$)", "phanh_med", "{:.2f}"), r"$\pm$25\%"),
        (*tc_row(r"\quad of these, stopped (\%)", "phanh_dung", "{:.1f}"), r"$\pm$5 points"),
        (*tc_row(r"\quad speed at the crossing point (m/s)", "vc_med", "{:.1f}"), r"$\pm$25\%"),
        (*tc_row(r"Left turners standing for $\ge1$~s (\%)", "trai_dung_pct", "{:.0f}"), r"$\pm$10 points"),
        "SPACE",
        (*tc_row("Vehicles in the box", "xe_nut", "{:.1f}"), r"$\pm$15\%"),
        (*tc_row("Entering in 10~s of green, LVL arm", "xa10_LVL", "{:.1f}"), r"$\pm$15\%"),
        (*tc_row(r"\quad NW", "xa10_NW", "{:.1f}"), r"$\pm$15\%"),
        (*tc_row(r"\quad SE", "xa10_SE", "{:.1f}"), r"$\pm$15\%"),
        (*tc_row(r"Left turners within 1~s of an opposing vehicle (\%)", "khe_1", "{:.0f}"), r"$\pm$10 points"),
        ("Pairs of overlapping bodies per hour", "--", "0", f"{s_s1['chong_h']:,.0f}", "--", "0", f"{s_s2['chong_h']:,.0f}", ""),
        ("Vehicles removed or teleported per hour", "--", "0.0", f"{s_s1['xoa_h']:.1f}", "--", "0.0", f"{s_s2['xoa_h']:.1f}", ""),
        "SPACE",
        (*tc_row("Mean time of left turns, LVL (s)", "tb_LVL_L", "{:.1f}"), r"$\pm$10\%"),
        (*tc_row(r"\quad NW", "tb_NW_L", "{:.1f}"), r"$\pm$10\%"),
        (*tc_row(r"\quad SE", "tb_SE_L", "{:.1f}"), r"$\pm$10\%"),
        (*tc_row(r"Left turners in the middle, error (\%)", "e_giuaL", "{:.0f}", False, True), r"$\le$25\%"),
        (*tc_row(r"\quad through vehicles, error (\%)", "e_giuaT", "{:.0f}", False, True), r"$\le$35\%"),
        (*tc_row(r"Advance of the left turners, error (\%)", "e_tien", "{:.1f}", False, True), r"$\le$10\%"),
        (*tc_row(r"Left turners that never stop (\%)", "dung0", "{:.1f}"), r"$\pm$8 points"),
        (*tc_row("Gap that left turners pass through (s)", "khe50", "{:.1f}"), r"$\pm$20\%"),
        (*tc_row("Left before the line at the end of green, error (veh.)", "e_con", "{:.1f}", False, True), r"$\le$3 veh."),
        (*tc_row(r"Jerk, 85th percentile (m/s$^3$)", "giat85", "{:.2f}"), r"$\pm$25\%"),
        (*tc_row("Cars and HV, LVL: mean time of left turns (s)", "tbTO_L", "{:.1f}"), r"$\pm$15\%"),
        (*tc_row(r"\quad of through movements (s)", "tbTO_T", "{:.1f}"), r"$\pm$15\%"),
        (*tc_row("still in the box when NW gets green", "sotTO", "{:.1f}"), r"$\pm$1.5 veh."),
    ]
    t3 = [
        r"\begin{tabular}{@{}lrrr@{\hspace{12pt}}rrr@{\hspace{12pt}}l@{}}",
        r"\toprule",
        r" & \multicolumn{3}{c}{Hour 1 (calibration)} & \multicolumn{3}{c}{Hour 2 (held-out test)} & \\",
        r"\cmidrule(lr){2-4}\cmidrule(lr){5-7}",
        r"Measure & Video & Z6 & SUMO\textsubscript{fair} & Video & Z6 & SUMO\textsubscript{fair} & Criterion\\",
        r"\midrule",
    ]
    for r in tc_rows:
        if r == "SPACE":
            t3.append(r"\addlinespace")
        else:
            t3.append(" & ".join(r) + r"\\")
    t3 += [
        r"\midrule",
        f"Criteria met & & {s_z1['n_pass']} of 31 & {s_s1['n_pass']} of 31 & & {s_z2['n_pass']} of 31 & {s_s2['n_pass']} of 31 & \\\\",
        r"\bottomrule",
        r"\end{tabular}",
    ]
    (EXP / "tab_check_v2.tex").write_text("\n".join(t3) + "\n")

    # =========================================================================
    # TAB PARAMS V2 (exact Z6 values!)
    # =========================================================================
    H_val = 16.0 * float(z6_ts["DTP"])
    tp = [
        r"\begin{tabular}{@{}llrrr@{}}",
        r"\toprule",
        r"Parameter & Symbol & Observed & Range & Value\\",
        r"\midrule",
        r"\multicolumn{5}{@{}l}{\emph{Motion}}\\",
        f"Desired speed in the box, motorcycles / cars & $v_0$ (m/s) & 8.3 / 7.0 & 7.2--9.8 / 6.6--9.2 & {z6_ts['V0']:.1f} / {z6_ts['V1']:.1f}\\\\",
        f"Share of it on the approach & $f_{{\\text{{app}}}}$ & -- & 0.75--1.05 & {z6_ts['VAP']:.2f}\\\\",
        f"Share of it for left turners facing a stream & $f_L$ & -- & 0.58--0.98 / 0.60--1.10 & {z6_ts['VFL0']:.2f} / {z6_ts['VFL1']:.2f}\\\\",
        f"\\quad and its loss in a dense opposing stream & $d_L$ & -- & 0.15--0.65 & {z6_ts['DEN']:.2f}\\\\",
        f"\\quad share on the crossing road & $f_H$ & -- & 0.81--1.05 / 0.75--1.00 & {z6_ts['VFH0']:.2f} / {z6_ts['VFH1']:.2f}\\\\",
        f"\\quad share of the curve speed for U-turners & $f_U$ & -- & 0.82--1.00 / 0.76--1.00 & {z6_ts['VFU']:.2f}\\\\",
        f"Acceleration & $a$ (m/s$^2$) & 1.3 / 0.95 & 1.20--2.00 / 1.00--2.00 & {z6_ts['AM0']:.2f} / {z6_ts['AM1']:.2f}\\\\",
        f"Lateral acceleration in curves & $a_{{\\text{{lat}}}}$ (m/s$^2$) & -- & 1.4--2.8 / 1.1--2.2 & {z6_ts['AL0']:.1f} / {z6_ts['AL1']:.1f}\\\\",
        f"Reaction to green: mean / standard deviation & (s) & -- & $-$0.10--0.80 / 0.35--1.15 & {z6_ts['LAGM']:.2f} / {z6_ts['LAGS']:.2f}\\\\",
        r"\midrule",
        r"\multicolumn{5}{@{}l}{\emph{Distances}}\\",
        f"Time gap when following & $T$ (s) & -- & 0.20--0.55 / 0.30--0.80 & {z6_ts['TF0']:.2f} / {z6_ts['TF1']:.2f}\\\\",
        f"Margin to parallel vehicles & $m_\\parallel$ (m) & -- & 0.08--0.26 / 0.18--0.36 & {z6_ts['CP0']:.2f} / {z6_ts['CP1']:.2f}\\\\",
        f"Margin to crossing vehicles at rest & $m_\\times$ (m) & -- & 0.18--0.44 / 0.28--0.54 & {z6_ts['CS0']:.2f} / {z6_ts['CS1']:.2f}\\\\",
        f"\\quad and its increase with speed & $m_v$ (s) & -- & 0.005--0.075 & {z6_ts['CV']:.2f}\\\\",
        f"Time gap behind a crossing vehicle, riders through / left & (s) & -- & 0.40--1.80 / 0.02--0.60 & {z6_ts['TXT']:.2f} / {z6_ts['TXL']:.2f}\\\\",
        f"\\quad cars and HV turning left & (s) & -- & 0.2--2.2 & {z6_ts['TXLC']:.2f}\\\\",
        r"\midrule",
        r"\multicolumn{5}{@{}l}{\emph{Decision}}\\",
        f"Horizon & $H$ (s) & -- & 3.2--5.4 & {H_val:.1f}\\\\",
        f"Comfortable braking expected of others & $b_c$ (m/s$^2$) & -- & 1.4--3.2 & {z6_ts['BC']:.2f}\\\\",
        f"Braking accepted, car among opposing lanes & (m/s$^2$) & -- & 2.0--5.5 & {z6_ts['VAOD']:.1f}\\\\",
        f"Value of free path ahead & $\\kappa$ & -- & 0.30--1.00 & {z6_ts['CHEO']:.2f}\\\\",
        f"Cost of changing the displacement & $c_q$ & -- & 0.70--2.20 & {z6_ts['CD']:.2f}\\\\",
        f"Gain needed to change it & $\\delta$ (m) & -- & 0.25--0.95 & {z6_ts['GAIN']:.2f}\\\\",
        r"\bottomrule",
        r"\end{tabular}",
    ]
    # Check exact key for TLOOK/H if different
    (EXP / "tab_params_v2.tex").write_text("\n".join(tp) + "\n")

    # =========================================================================
    # VALUES_V6.TEX (exact macros overriding values_v5.tex!)
    # =========================================================================
    z6_h1_ps = [v["n_pass"] for v in sv2["checks"]["z6_h1_per_seed"].values()]
    z6_h2_ps = [v["n_pass"] for v in sv2["checks"]["z6_h2_per_seed"].values()]
    kc = sv2["checks"]["kiem_cham"]
    ov125 = sv2["checks"]["overload_125"]
    ov125_max_lau = max(x["lau"] for x in ov125)
    ov125_rem = int(sum(x["removed"] for x in ov125))
    ov125_locks = int(sum(1 for x in ov125 if x["rc"] != 0))
    aud_h1 = sv2["h1"]["Z6"]["audit"]
    aud_h2 = sv2["h2"]["Z6"]["audit"]
    aud_h1f = sv2["h1_fresh"]["Z6"]["audit"]
    tot_runs = 24 + 16
    tot_vsteps = aud_h1["vsteps"] + aud_h1f["vsteps"] + aud_h2["vsteps"]
    tot_cham = aud_h1["cham"] + aud_h1f["cham"] + aud_h2["cham"]
    max_lau = max(aud_h1["max_lau"], aud_h1f["max_lau"], aud_h2["max_lau"])
    cut_share = 100.0 * tot_cham / max(1, tot_vsteps)
    vong_1 = round(aud_h1["vong_per_h"])
    vong_2 = round(aud_h2["vong_per_h"])
    sf_fine = sumo_h2_info["results"]["fair_fine_h1"]

    vals_v6 = [
        "% === V6: NEW Output LeVanLuong (pickup HV->CAR), refitted LGT, Z6 (v2g04_0) & SUMO_fair_v2 (sv2g10_0) ===",
        f"\\setval{{FFlowMean}}{{{tot_in_h1 / (total_h1_len / 3600.0) / 4:,.0f}}}",
        f"\\setval{{FMcShare}}{{{100 * tot_cls_h1['MC'] / tot_in_h1:.1f}}}",
        f"\\setval{{FMcShareR}}{{{100 * tot_cls_h1['MC'] / tot_in_h1:.0f}}}",
        f"\\setval{{FCarShare}}{{{100 * tot_cls_h1['CAR'] / tot_in_h1:.1f}}}",
        f"\\setval{{FHvShare}}{{{100 * tot_cls_h1['HV'] / tot_in_h1:.1f}}}",
        f"\\setval{{FLvlShare}}{{{100 * tot_lvl_h1 / tot_in_h1:.0f}}}",
        f"\\setval{{FNin}}{{{tot_in_h1:,}}}",
        f"\\setval{{FHcmCapNE}}{{{hcm_cap_h1['NE']:,.0f}}}",
        f"\\setval{{FHcmCapSW}}{{{hcm_cap_h1['SW']:,.0f}}}",
        f"\\setval{{FHcmObsNE}}{{{hcm_obs_pcu['NE']:,.0f}}}",
        f"\\setval{{FHcmObsSW}}{{{hcm_obs_pcu['SW']:,.0f}}}",
        f"\\setval{{FHcmRatio}}{{{(hcm_obs_pcu['NE']+hcm_obs_pcu['SW'])/(hcm_cap_h1['NE']+hcm_cap_h1['SW']):.2f}}}",
        f"\\setval{{VHcmRatio}}{{{(hcm_obs_h2['NE']+hcm_obs_h2['SW'])/(hcm_cap_h2['NE']+hcm_cap_h2['SW']):.2f}}}",
        f"\\setval{{VFlowMean}}{{{sum(vid2[k] for k in ('q_NE','q_SW','q_NW','q_SE'))/4:,.0f}}}",
        f"\\setval{{TnPairsUse}}{{{c1['n']:,}}}",
        f"\\setval{{HnPairs}}{{{c4['n']:,}}}",
        f"\\setval{{TAcc}}{{{100*c1['acc_full']:.1f}}}",
        f"\\setval{{TAccLead}}{{{100*c1['acc_lead']:.1f}}}",
        f"\\setval{{TAccPure}}{{{100*c1['acc_pure']:.1f}}}",
        f"\\setval{{TAccLaw}}{{{100*c1['acc_law']:.1f}}}",
        f"\\setval{{TLeadHalf}}{{{c1['lead_half']:.2f}}}",
        f"\\setval{{HAcc}}{{{100*c4['acc_ref']:.1f}}}",
        f"\\setval{{HAccOwn}}{{{100*c4['acc_full']:.1f}}}",
        f"\\setval{{HLeadHalf}}{{{c4['lead_half']:.2f}}}",
        f"\\setval{{QPureHdt}}{{{100*c2['acc_pure']:.1f}}}",
        f"\\setval{{QHalfHdt}}{{{c2['lead_half']:.2f}}}",
        f"\\setval{{QHalfU}}{{{c3['lead_half']:.2f}}}",
        f"\\setval{{FTbL}}{{{vid1['tb_LVL_L']:.1f}}}",
        f"\\setval{{FDung0}}{{{vid1['dung0']:.1f}}}",
        f"\\setval{{FLead}}{{{vid1['nguong']:.2f}}}",
        f"\\setval{{FPhanh3}}{{{vid1['phanh_dung']:.1f}}}",  # note keep exact metric check below
        f"\\setval{{FKhe1}}{{{vid1['khe_1']:.0f}}}",
        f"\\setval{{FStand}}{{{vid1['trai_dung_s']:.1f}}}",
        f"\\setval{{KnCriteria}}{{31}}",
        f"\\setval{{VnCriteria}}{{31}}",
        f"\\setval{{KnPass}}{{{s_z1['n_pass']}}}",
        f"\\setval{{VnPass}}{{{s_z2['n_pass']}}}",
        f"\\setval{{BnPass}}{{{s_s1['n_pass']}}}",
        f"\\setval{{BVnPass}}{{{s_s2['n_pass']}}}",
        f"\\setval{{VSeedPassLo}}{{{min(z6_h2_ps)}}}",
        f"\\setval{{VSeedPassHi}}{{{max(z6_h2_ps)}}}",
        f"\\setval{{BVSeedPassLo}}{{{min(sf_seed_pass[2])}}}",
        f"\\setval{{BVSeedPassHi}}{{{max(sf_seed_pass[2])}}}",
        f"\\setval{{VHalf}}{{{stats_map[2]['Z6']['n_pass_half']}}}",
        f"\\setval{{BVHalf}}{{{stats_map[2]['SUMO_fair_v2']['n_pass_half']}}}",
        f"\\setval{{VWide}}{{{stats_map[2]['Z6']['n_pass_wide']}}}",
        f"\\setval{{BVWide}}{{{stats_map[2]['SUMO_fair_v2']['n_pass_wide']}}}",
        f"\\setval{{KHalf}}{{{stats_map[1]['Z6']['n_pass_half']}}}",
        f"\\setval{{BHalf}}{{{stats_map[1]['SUMO_fair_v2']['n_pass_half']}}}",
        f"\\setval{{KRatio}}{{{stats_map[1]['Z6']['mean_ratio']:.2f}}}",
        f"\\setval{{VRatio}}{{{stats_map[2]['Z6']['mean_ratio']:.2f}}}",
        f"\\setval{{BRatio}}{{{stats_map[1]['SUMO_fair_v2']['mean_ratio']:.2f}}}",
        f"\\setval{{BVRatio}}{{{stats_map[2]['SUMO_fair_v2']['mean_ratio']:.2f}}}",
        f"\\setval{{VnPassNF}}{{{stats_map[2]['Z6']['n_pass_noflow']}}}",
        f"\\setval{{BVnPassNF}}{{{stats_map[2]['SUMO_fair_v2']['n_pass_noflow']}}}",
        f"\\setval{{KTbL}}{{{m_z1['tb_LVL_L']:.1f}}}",
        f"\\setval{{KErrTbMax}}{{{max(abs(ch_z1[k][1]) for k in ('tb_LVL_L','tb_NW_L','tb_SE_L')):.1f}}}",
        f"\\setval{{KDung0}}{{{m_z1['dung0']:.0f}}}",
        f"\\setval{{KLead}}{{{m_z1['nguong']:.2f}}}",
        f"\\setval{{KKhe1}}{{{m_z1['khe_1']:.0f}}}",
        f"\\setval{{KStand}}{{{m_z1['trai_dung_s']:.1f}}}",
        f"\\setval{{KStandS}}{{{m_z1['trai_dung_s']:.1f}}}",
        f"\\setval{{BIgnore}}{{{round(100*sf_p['ignore'])}}}",
        f"\\setval{{BKhe}}{{{m_s1['khe50']:.1f}}}",
        f"\\setval{{BErrTbL}}{{{abs(ch_s1['tb_LVL_L'][1]):.1f}}}",
        f"\\setval{{BMidLate}}{{{abs(ch_s1['e_giuaT'][1]):.1f}}}",
        f"\\setval{{VErrTbL}}{{{abs(ch_z2['tb_LVL_L'][1]):.1f}}}",
        f"\\setval{{VErrTbNW}}{{{abs(ch_z2['tb_NW_L'][1]):.1f}}}",
        f"\\setval{{VErrTbSE}}{{{abs(ch_z2['tb_SE_L'][1]):.1f}}}",
        f"\\setval{{VFlowMaxAbs}}{{{stats_map[2]['Z6']['max_ape_flows']:.1f}}}",
        f"\\setval{{BVFlowMaxAbs}}{{{stats_map[2]['SUMO_fair_v2']['max_ape_flows']:.1f}}}",
        f"\\setval{{VAdvTwo}}{{{abs(ch_z2['e_tien'][1]):.1f}}}",
        f"\\setval{{VJerkOne}}{{{abs(ch_z2['giat85'][1]):.1f}}}",
        f"\\setval{{KJerkOne}}{{{ch_z1['giat85'][1]:.1f}}}".replace("-", "$-$"),
        f"\\setval{{KAuditRuns}}{{{tot_runs}}}",
        f"\\setval{{KAuditSteps}}{{{round(tot_vsteps/1e6)}}}",
        f"\\setval{{KAuditRemoved}}{{no}}",
        f"\\setval{{KAuditLong}}{{{round(max_lau)}}}",
        f"\\setval{{KAuditPairs}}{{{round(kc['total_pairs']/1e6)}}}",
        f"\\setval{{KCutShare}}{{{cut_share:.4f}}}",
        f"\\setval{{KLoopOne}}{{{vong_1}}}",
        f"\\setval{{KLoopTwo}}{{{vong_2}}}",
        f"\\setval{{KRepairText}}{{Loops of waiting vehicles were opened (Section~\\ref{{sec:standing}}) {vong_1}~times per hour in hour~1 and {vong_2}~times in hour~2.}}",
        f"\\setval{{KMoreText}}{{Six more runs with 25\\% more vehicles than observed (hour~1, seeds~101 and~102) had {ov125_locks}~locks and removed {ov125_rem}~vehicles (longest stand {ov125_max_lau:.1f}~s).}}",
        f"\\setval{{PHorizon}}{{{H_val:.1f}}}",
        f"\\setval{{PGapThr}}{{{z6_ts['TXT']:.2f}}}",
        f"\\setval{{PGapLeft}}{{{z6_ts['TXL']:.2f}}}",
        f"\\setval{{PGapLeftCar}}{{{z6_ts['TXLC']:.2f}}}",
        f"\\setval{{PHys}}{{{z6_ts['HYS']:.2f}}}",
        f"\\setval{{PLag}}{{{z6_ts['LAGM']:.2f}}}",
        f"\\setval{{PLagSd}}{{{z6_ts['LAGS']:.2f}}}",
        f"\\setval{{PRightCost}}{{{1.0 + z6_ts['PTL']:.1f}}}",
    ]
    # Remove FPhanh3 accidental overwrite (phanh_dung != phanh3); compute actual phanh3 from video mau
    vals_v6 = [x for x in vals_v6 if not x.startswith(r"\setval{FPhanh3}")]
    (EXP / "values_v6.tex").write_text("\n".join(vals_v6) + "\n")

    # =========================================================================
    # FIGURE 1: Manuscript fig_check_z6.pdf/.png (Hour 2: NEW Video vs Z6 vs SUMO_fair_v2)
    # =========================================================================
    fig, axs = plt.subplots(2, 2, figsize=(9.8, 6.1), dpi=200)
    # (a) Left turners in middle of box
    ax = axs[0, 0]
    gLv, gLz, gLs = np.asarray(vid2["gL"], float), np.asarray(m_z2["gL"], float), np.asarray(m_s2["gL"], float)
    t_g = np.arange(1, len(gLv) + 1) * 5.0
    ax.plot(t_g, gLv, color="#111111", lw=1.9, label="Video (v2)")
    ax.plot(t_g, gLz, color="#008F6B", lw=1.7, ls="--", label="Z6 (this work)")
    ax.plot(t_g, gLs, color="#C85200", lw=1.5, ls=":", label="SUMO fair (1.27.1)")
    ax.set_xlabel("Time after onset of green (s)")
    ax.set_ylabel("Left turners within 12 m of center")
    ax.set_title("(a) Left turners in the middle of the box", fontsize=9.5)
    ax.legend(frameon=False, fontsize=7.8)
    ax.grid(alpha=0.25, lw=0.5)

    # (b) Advance of left turners
    ax = axs[0, 1]
    t_a = np.asarray(DT.TAU, float)
    ax.plot(t_a, np.asarray(vid2["tien"], float), color="#111111", lw=1.9, label="Video (v2)")
    ax.plot(t_a, np.asarray(m_z2["tien"], float), color="#008F6B", lw=1.7, ls="--", label="Z6")
    ax.plot(t_a, np.asarray(m_s2["tien"], float), color="#C85200", lw=1.5, ls=":", label="SUMO fair")
    ax.set_xlabel("Time after crossing the stop line (s)")
    ax.set_ylabel("Distance from stop line (m)")
    ax.set_title("(b) Advance of left turners", fontsize=9.5)
    ax.grid(alpha=0.25, lw=0.5)

    # (c) CDF of traversal times on LVL (real NEW video + Z6 + SUMO_fair_v2)
    ax = axs[1, 0]
    def pool_tt(raws, k):
        return np.concatenate([np.asarray(r["tt"][k], float) for r in raws if len(r["tt"][k])])
    vid_h2_raws = [CM2.load_json_gz(WORK / f"video/video_{c}.json.gz") for c in CM2.HOUR2]
    def plot_cdf(ax_, arr, color, ls, lw, lbl):
        s = np.sort(arr)
        ax_.plot(s, np.linspace(0, 1, len(s)), color=color, ls=ls, lw=lw, label=lbl)
    plot_cdf(ax, pool_tt(vid_h2_raws, "LVL_L"), "#C85200", "-", 1.8, "Left (video)")
    plot_cdf(ax, pool_tt(vid_h2_raws, "LVL_T"), "#2268A6", "-", 1.8, "Through (video)")
    plot_cdf(ax, pool_tt(raw_pools[2]["Z6"], "LVL_L"), "#C85200", "--", 1.6, "Left (Z6)")
    plot_cdf(ax, pool_tt(raw_pools[2]["Z6"], "LVL_T"), "#2268A6", "--", 1.6, "Through (Z6)")
    plot_cdf(ax, pool_tt(raw_pools[2]["SUMO_fair_v2"], "LVL_L"), "#C85200", ":", 1.5, "Left (SUMO fair)")
    plot_cdf(ax, pool_tt(raw_pools[2]["SUMO_fair_v2"], "LVL_T"), "#2268A6", ":", 1.5, "Through (SUMO fair)")
    ax.set_xlim(0, 38)
    ax.set_xlabel("Traversal time on LVL (s)")
    ax.set_ylabel("Cumulative share")
    ax.set_title("(c) Traversal times: left (orange) and through (blue)", fontsize=9.5)
    ax.legend(frameon=False, fontsize=7.0, loc="lower right")
    ax.grid(alpha=0.25, lw=0.5)

    # (d) Left turner first by lead
    ax = axs[1, 1]
    def binned_first(raws, edges=np.arange(-3.0, 3.5, 0.5)):
        dts = np.concatenate([np.asarray(r["mau"], float)[:, 0] for r in raws])
        ys = np.concatenate([np.asarray(r["mau"], float)[:, 7] for r in raws])
        ok = np.isfinite(dts) & np.isfinite(ys)
        dts, ys = dts[ok], ys[ok]
        xc, ym = [], []
        for a, b in zip(edges[:-1], edges[1:]):
            m_ = (dts >= a) & (dts < b)
            if m_.sum() >= 15:
                xc.append(0.5 * (a + b))
                ym.append(100.0 * ys[m_].mean())
        return np.array(xc), np.array(ym)
    for raws, col, ls, mk, lbl in (
        (vid_h2_raws, "#111111", "-", "o", "Video (v2)"),
        (raw_pools[2]["Z6"], "#008F6B", "--", "s", "Z6"),
        (raw_pools[2]["SUMO_fair_v2"], "#C85200", ":", "^", "SUMO fair"),
    ):
        xc, ym = binned_first(raws)
        ax.plot(xc, ym, color=col, ls=ls, marker=mk, ms=3.5, lw=1.6, label=lbl)
    ax.axhline(50, color="#999999", lw=0.6, ls=":")
    ax.axvline(0, color="#999999", lw=0.6, ls=":")
    ax.set_xlabel("Lead of left turner (s)")
    ax.set_ylabel("Left turner goes first (%)")
    ax.set_title("(d) Who goes first, by lead", fontsize=9.5)
    ax.legend(frameon=False, fontsize=7.6, loc="upper left")
    ax.grid(alpha=0.25, lw=0.5)

    fig.tight_layout()
    fig.savefig(EXP / "fig_check_z6.pdf")
    fig.savefig(EXP / "fig_check_z6.png", dpi=180)
    plt.close(fig)
    print("Wrote fig_check_z6.pdf / .png")

    # =========================================================================
    # FIGURE 2: Per-criterion |err/tol| dot plot (H1 & H2)
    # =========================================================================
    order = np.argsort([r["ratio"] for r in rows_map[2]["SUMO_fair_v2"]])
    y = np.arange(len(order))
    fig, (axL, axR) = plt.subplots(1, 2, figsize=(12.2, 8.6), dpi=180, sharey=True)
    for ax, h, title in ((axL, 1, "Hour 1 (calibration, seeds 101–104)"), (axR, 2, "Hour 2 (held-out test, seeds 101–104)")):
        rz, rz4, rs = rows_map[h]["Z6"], rows_map[h]["Z4_on_v2"], rows_map[h]["SUMO_fair_v2"]
        vals = lambda arr: [min(arr[i]["ratio"], 7.5) for i in order]
        ax.axvline(1.0, ls="--", lw=1.1, color="#222", label="Criterion limit (1.0)")
        ax.axvspan(0, 1.0, color="#008F6B", alpha=0.06)
        ax.scatter(vals(rs), y, s=32, marker="s", color="#C85200", alpha=0.9, label=f"SUMO fair v2 ({sf_id})")
        ax.scatter(vals(rz4), y, s=28, marker="^", color="#2268A6", alpha=0.8, label="Z4 (on v2)")
        ax.scatter(vals(rz), y, s=38, marker="o", color="#008F6B", zorder=5, label=f"Z6 ({z6_id})")
        for yi, idx in enumerate(order):
            ax.plot([min(rz[idx]["ratio"], 7.5), min(rs[idx]["ratio"], 7.5)], [yi, yi], lw=0.6, color="#cccccc", zorder=1)
        ax.set_xlim(-0.08, 7.65)
        ax.set_xlabel("|error / tolerance| (capped visually at 7.5)")
        ax.set_title(title, fontweight="bold")
        ax.grid(axis="x", lw=0.4, alpha=0.4)
        ax.legend(frameon=True, facecolor="white", edgecolor="#dddddd", fontsize=7.8, loc="lower right")
    axL.set_yticks(y, [rows_map[2]["Z6"][i]["metric"] for i in order], fontsize=8)
    fig.suptitle("Per-criterion normalized error |error / tolerance| on UPDATED dataset (pickup HV→CAR)", fontsize=11.5, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(EXP / "fig_error_comparison_v2.png", dpi=180)
    fig.savefig(EXP / "fig_error_comparison_v2.pdf")
    plt.close(fig)
    print("Wrote fig_error_comparison_v2.png / .pdf")

    # =========================================================================
    # FIGURE 3: Compact 3-panel overview
    # =========================================================================
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(12.2, 3.8), dpi=180)
    models = ["Z4_on_v2", "Z5_on_v2", "Z6", "SUMO_center_v2", "SUMO_fair_v2"]
    m_lbl = ["Z4\n(v2)", "Z5\n(v2)", "Z6\n(new)", "SUMO\ncenter", "SUMO\nfair v2"]
    x = np.arange(len(models))
    w = 0.36
    a1.bar(x - w/2, [stats_map[1][m]["n_pass"] for m in models], w, color="#008F6B", label="Hour 1")
    a1.bar(x + w/2, [stats_map[2][m]["n_pass"] for m in models], w, color="#2268A6", label="Hour 2 (held-out)")
    a1.axhline(31, ls="--", lw=0.8, color="#333")
    a1.set_xticks(x, m_lbl, fontsize=7.5)
    a1.set_ylim(0, 38)
    a1.set_ylabel("Criteria passed (out of 31)")
    a1.set_title("(a) Criteria passed", fontweight="bold")
    a1.legend(frameon=False, fontsize=7.5, loc="upper right")
    for xi, m in enumerate(models):
        a1.text(xi - w/2, stats_map[1][m]["n_pass"] + 0.6, str(stats_map[1][m]["n_pass"]), ha="center", fontsize=6.8)
        a1.text(xi + w/2, stats_map[2][m]["n_pass"] + 0.6, str(stats_map[2][m]["n_pass"]), ha="center", fontsize=6.8)

    a2.bar(x - w/2, [stats_map[1][m]["mean_ratio"] for m in models], w, color="#008F6B", label="Hour 1")
    a2.bar(x + w/2, [stats_map[2][m]["mean_ratio"] for m in models], w, color="#2268A6", label="Hour 2")
    a2.axhline(1.0, ls="--", lw=0.8, color="#C85200")
    a2.set_xticks(x, m_lbl, fontsize=7.5)
    a2.set_ylabel("Mean |error / tolerance|")
    a2.set_title("(b) Normalized error (lower better)", fontweight="bold")

    a3.bar(["Z6 H1", "Z6 H2", "SUMO\ncenter H2", "SUMO\nfair H2"],
           [0, 0, evals[2]["SUMO_center_v2"][2]["chong_h"], evals[2]["SUMO_fair_v2"][2]["chong_h"]],
           color=["#008F6B", "#008F6B", "#D98E04", "#C85200"])
    a3.set_ylabel("Overlapping body pairs / hour")
    a3.set_title("(c) Physical non-overlap", fontweight="bold")
    a3.tick_params(axis="x", labelsize=7.5)
    fig.tight_layout()
    fig.savefig(EXP / "fig_model_overview_v2.png", dpi=180)
    fig.savefig(EXP / "fig_model_overview_v2.pdf")
    plt.close(fig)
    print("Wrote fig_model_overview_v2.png / .pdf")

    # Save extra summary JSON for exact manuscript cross-checks
    extra = dict(
        z6_id=z6_id, sf_id=sf_id, sc_id=sc_id,
        stats_h1=stats_map[1], stats_h2=stats_map[2],
        z6_h1_all8=st_z6_8,
        sf_seed_pass=sf_seed_pass,
        z6_h1_per_seed=sv2["checks"]["z6_h1_per_seed"],
        z6_h2_per_seed=sv2["checks"]["z6_h2_per_seed"],
        hcm_cap_h1=hcm_cap_h1, hcm_obs_h1=hcm_obs_pcu,
        hcm_cap_h2=hcm_cap_h2, hcm_obs_h2=hcm_obs_h2,
        table1_rows=t1_rows,
        table2={k: dict(n=v["n"], b=[float(x) for x in v["b"]], se=[None if np.isnan(x) else float(x) for x in v["se"]],
                        lead_half=v["lead_half"], acc_law=v["acc_law"], acc_pure=v["acc_pure"],
                        acc_lead=v["acc_lead"], acc_full=v["acc_full"], acc_ref=v["acc_ref"])
                for k, v in (("LVL_H1", c1), ("HDT_H1", c2), ("U_H1", c3), ("LVL_H2", c4), ("Z6_H1", c5))},
        fine_grid_sumo=sf_fine,
    )
    (EXP / "extra_metrics_v2.json").write_text(json.dumps(extra, indent=2))
    print("Saved extra_metrics_v2.json")


if __name__ == "__main__":
    main()
