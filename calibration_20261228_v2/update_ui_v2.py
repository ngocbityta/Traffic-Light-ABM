"""Atomically update the live comparison UI (http://127.0.0.1:8766/) to:
  - NEW Output LeVanLuong dataset (pickup trucks HV -> CAR)
  - Locked Z6 (v2g04_0) + luon_tai_may.dylib compiled from bin/luon_v2.c (NEW LGT)
  - Locked SUMO_fair_v2 (sv2g10_0) playback tracks (arm-verified)

Creates clean backups of the previous Z5/v1 UI data before swapping.
"""
import base64
import gzip
import json
import shutil
import subprocess
import sys
import zlib
from pathlib import Path
import numpy as np
import pandas as pd

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
NEW_TRAJ = Path(__file__).resolve().parents[1] / "Output LeVanLuong"
UI_ROOT = Path(__file__).resolve().parents[1] / "Claude outputs/2026-12-26_mo_hinh_chuyen_dong_tu_do/mo_phong"
UI_DATA = UI_ROOT / "trang/data"
UI_DL = UI_ROOT / "du_lieu"
UI_LOI = UI_ROOT / "loi"

sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
sys.path.insert(0, str(UI_ROOT))
import mo_phong as UI_MP  # noqa: E402

MA = UI_MP.MA


def pack_video_track(clip, dv, buoc=0.5):
    """Build UI-format video track directly from NEW Output LeVanLuong/output_trajectories_<clip>/."""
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
    cls_map = {"MC": 0, "CAR": 1, "HV": 2}
    L = float(dv["dai"])

    t_arr = D.t.to_numpy(float)
    x_arr = D.x.to_numpy(float)
    y_arr = D.y.to_numpy(float)
    c_arr = D.cid.to_numpy(np.int64)
    # Heading from smoothed dx, dy (or raw vx, vy)
    P = np.c_[x_arr, y_arr, np.ones(len(x_arr))] @ MA
    ids, i0 = np.unique(c_arr, return_index=True)
    i1 = np.r_[i0[1:], len(c_arr)]

    XE, DX, DY, DG = [], [], [], []
    for cid, a, b in zip(ids.tolist(), i0, i1):
        tt = t_arr[a:b]
        if len(tt) < 3:
            continue
        f = int(np.ceil(max(0.0, tt[0]) / buoc - 1e-6))
        e = int(np.floor(min(L, tt[-1]) / buoc + 1e-6))
        n = e - f + 1
        if n < 3:
            continue
        gr = (f + np.arange(n)) * buoc
        px = np.interp(gr, tt, P[a:b, 0])
        py = np.interp(gr, tt, P[a:b, 1])
        X = np.round(px / 0.05).astype(np.int64)
        Y = np.round(py / 0.05).astype(np.int64)
        # Estimate heading along smoothed track
        ux = np.gradient(px)
        uy = np.gradient(py)
        hdg = np.arctan2(uy, ux)
        # Forward-fill tiny stationary points
        spd = np.hypot(ux, uy)
        if np.any(spd > 0.05):
            last = hdg[np.argmax(spd > 0.05)]
            for k in range(len(hdg)):
                if spd[k] > 0.05:
                    last = hdg[k]
                else:
                    hdg[k] = last
        qg = np.round(np.unwrap(hdg) * 128 / np.pi).astype(np.int64)
        if cid in V.index:
            row = V.loc[cid]
            cl = cls_map.get(str(row.cls), 1)
            mv = str(row.move) if pd.notna(row.move) and str(row.move) in ("L", "T", "R", "U") else "?"
            arm = str(row.arm) if pd.notna(row.arm) else ""
            to = str(row.to) if pd.notna(row.to) else ""
            ti = None if pd.isna(row.vao) else round(float(row.vao), 1)
            to_ = None if pd.isna(row.tout) else round(float(row.tout), 1)
        else:
            cl = cls_map.get(str(M.loc[cid, "cls"]), 1) if cid in M.index else 1
            mv = "?"
            arm = str(M.loc[cid, "arm"]) if cid in M.index and pd.notna(M.loc[cid, "arm"]) else ""
            to = str(M.loc[cid, "to"]) if cid in M.index and pd.notna(M.loc[cid, "to"]) else ""
            ti, to_ = None, None
        if ti is not None and to_ is not None and to_ <= ti:
            to_ = None
        XE.append([cl, mv, arm, to, ti, to_, f, n, int(X[0]), int(Y[0]), int(qg[0] % 256)])
        for z, Z in ((X, DX), (Y, DY)):
            d1 = np.diff(z)
            Z.append(np.r_[d1[:1], np.diff(d1)])
        DG.append(np.diff(qg))

    dx = np.concatenate(DX)
    dy = np.concatenate(DY)
    dg = np.clip(np.concatenate(DG), -127, 127)
    raw = dx.astype(np.int16).tobytes() + dy.astype(np.int16).tobytes() + dg.astype(np.int8).tobytes()
    return dict(n=len(XE), m=int(len(dx)), xe=XE, b=base64.b64encode(zlib.compress(raw, 9)).decode())


def main():
    z6_lock = json.loads((WORK / "locked_Z6_h1.json").read_text())
    sumo_lock = json.loads((WORK / "locked_SUMO_v2_h1.json").read_text())["SUMO_fair_v2"]
    sumo_h2 = json.loads((WORK / "runs_sumo_v2/final_h2_summary.json").read_text())["results"]["fair_h2"]
    sum_v2 = json.loads((WORK / "final_v2/summary_v2.json").read_text())

    # 1. Backups (only create if not already backed up)
    if not (UI_DL / "dau_vao_v1_backup").exists():
        bkp = UI_DL / "dau_vao_v1_backup"
        bkp.mkdir(parents=True, exist_ok=True)
        for c in UI_MP.DOAN:
            shutil.copy2(UI_DL / f"dau_vao_{c}.json", bkp / f"dau_vao_{c}.json")
    if not (UI_DL / "tham_so.Z5_backup.json").exists():
        shutil.copy2(UI_DL / "tham_so.json", UI_DL / "tham_so.Z5_backup.json")
    if not (UI_ROOT / "trang/data_Z5_backup").exists():
        shutil.copytree(UI_DATA, UI_ROOT / "trang/data_Z5_backup")

    # 2. Copy NEW dau_vao_*.json & update tham_so.json -> Z6 & compile luon_tai_may.dylib from luon_v2.c
    for c in UI_MP.DOAN:
        shutil.copy2(WORK / f"du_lieu/dau_vao_{c}.json", UI_DL / f"dau_vao_{c}.json")
    ts_obj = json.loads((UI_DL / "tham_so.json").read_text())
    ts_obj["ten"] = f"Z6 ({z6_lock['locked_id']})"
    ts_obj["tham_so"] = z6_lock["ts"]
    ts_obj["ghi_chu"] = "Calibrated on updated Output LeVanLuong (pickup HV->CAR) with refitted LGT, Hour 1 only (8 seeds: 31/31)."
    (UI_DL / "tham_so.json").write_text(json.dumps(ts_obj, indent=2))

    # Compile luon_tai_may.dylib so live "Chạy mô phỏng" uses NEW LGT!
    subprocess.run(
        ["gcc", "-O3", "-march=native", "-ffast-math", "-shared", "-fPIC",
         "-o", str(UI_LOI / "luon_tai_may.dylib"), str(WORK / "bin/luon_v2.c"), "-lm"],
        check=True,
    )
    print("Compiled luon_tai_may.dylib from bin/luon_v2.c and updated dau_vao + tham_so (Z6).")

    # 3. Build all 7 UI clip JSONs (NEW video + Z6 model + SUMO_fair_v2)
    for c in UI_MP.DOAN:
        old_obj = json.loads((UI_DATA / f"{c}.json").read_text())
        dv = json.loads((WORK / f"du_lieu/dau_vao_{c}.json").read_text())
        kb = CM2.kich_ban_v2(c, 101, 1.0)
        z = np.load(WORK / f"final_v2/traj/Z6/{c}_101.npz")
        bx = {k: z[k] for k in ("arm", "cls", "mv")}
        model_track = UI_MP.doi_trang(z["out"].astype(float), bx, kb, buoc=0.5)
        video_track = pack_video_track(c, dv, buoc=0.5)
        with gzip.open(WORK / f"ui_sumo_tracks/{c}.json.gz", "rt") as f:
            st = json.load(f)
        out_obj = dict(
            id=c,
            len=old_obj["len"],
            step=0.5,
            green=old_obj["green"],
            video=video_track,
            model=model_track,
            model_version=f"Z6 ({z6_lock['locked_id']})",
            sumo=st["sumo"],
            sumo_meta=st["sumo_meta"],
            dataset="Output LeVanLuong v2 (pickup HV->CAR)",
        )
        (UI_DATA / f"{c}.json").write_text(json.dumps(out_obj, separators=(",", ":")))
        # Quick arm sanity print
        vc = {a: sum(1 for x in video_track["xe"] if x[2] == a and x[4] is not None and 0 <= x[4] < old_obj["len"]) for a in ("NE", "SW", "NW", "SE")}
        mc = {a: sum(1 for x in model_track["xe"] if x[2] == a and x[4] is not None and 0 <= x[4] < old_obj["len"]) for a in ("NE", "SW", "NW", "SE")}
        sc = {a: sum(1 for x in st["sumo"]["xe"] if x[2] == a and x[4] is not None and 0 <= x[4] < old_obj["len"]) for a in ("NE", "SW", "NW", "SE")}
        print(f"Updated {c}.json | Video={vc} | Z6={mc} | SUMO={sc} | ov={st['sumo_meta']['overlaps']}", flush=True)

    # 4. Update index.html labels with exact v2 scores
    z6_h1_p = sum_v2["h1_all8"]["Z6"]["summary"]["n_pass"]
    z6_h2_p = sum_v2["h2"]["Z6"]["summary"]["n_pass"]
    s_id = sumo_lock["id"]
    s_h1_p = sumo_lock["h1_101_104"]["n_pass"]
    s_h2_p = sumo_h2["n_pass"]
    z6_lbl = f"Z6 ({z6_lock['locked_id']})"
    s_lbl = f"SUMO ({s_id})"

    idx_path = UI_ROOT / "trang/index.html"
    if not (UI_ROOT / "trang/index.Z5_backup.html").exists():
        shutil.copy2(idx_path, UI_ROOT / "trang/index.Z5_backup.html")
    html = (UI_ROOT / "trang/index.Z5_backup.html").read_text()
    html = html.replace("Video · Z5 · SUMO, cùng một giây", "Video v2 · Z6 · SUMO, cùng một giây")
    html = html.replace("Z5 (g05_1)", z6_lbl)
    html = html.replace("SUMO (s2g04_1)", s_lbl)
    html = html.replace("Z5", "Z6")
    html = html.replace(
        f"<b>{z6_lbl}</b> là mô hình chuyển động tự do mới nhất, hiệu chỉnh trên giờ 1 (31/31 tiêu chí trên 8 seed; giờ 2 ngoài mẫu: 30/31, 0 chồng lấn, 0 xóa xe). "
        f"<b>SUMO tốt nhất (s2g04_1, 1.27.1 SL2015)</b> được hiệu chỉnh công bằng trên cùng 31 tiêu chí, cùng hình học và lưu lượng (giờ 1: 23/31, giờ 2: 15/31, bỏ qua quyền ưu tiên 96%).",
        f"<b>{z6_lbl}</b> là mô hình chuyển động tự do mới nhất trên bộ dữ liệu mới (đã sửa bán tải HV→CAR và ước lượng lại logit LGT), hiệu chỉnh trên giờ 1 ({z6_h1_p}/31 tiêu chí trên 8 seed; giờ 2 ngoài mẫu: {z6_h2_p}/31, 0 chồng lấn, 0 xóa xe). "
        f"<b>SUMO tốt nhất ({s_id}, 1.27.1 SL2015)</b> được hiệu chỉnh công bằng trên cùng 31 tiêu chí, cùng hình học và lưu lượng mới (giờ 1: {s_h1_p}/31, giờ 2: {s_h2_p}/31, bỏ qua quyền ưu tiên 96%).",
    )
    html = html.replace("window.__z5Label", "window.__z6Label")
    idx_path.write_text(html)
    print(f"Updated index.html -> {z6_lbl} ({z6_h1_p}/31 H1, {z6_h2_p}/31 H2) vs {s_lbl} ({s_h1_p}/31 H1, {s_h2_p}/31 H2).")


if __name__ == "__main__":
    main()
