"""Chạy mô phỏng LVL-HĐT với đúng đèn và đúng xe của một video, rồi ghi quỹ đạo quanh nút.

    python3 chay_mo_phong.py <thư mục code> "Output LeVanLuong" 12h30_12h50 ra.npz
            [--seed 1] [--giay 600] [--tham-so bo.json] [--ghi-de '{"vehicle": {...}}']
Sau đó: python3 do_chi_so_tu_quy_dao.py "Output LeVanLuong" ra.npz

- Đèn: mốc bật xanh từng chu kỳ trong den_LVL_HDT_theo_video.csv, đổi bằng change_split_timing().
- Xe: đếm từ quỹ đạo của chính video đó. Mỗi chu kỳ nhận đúng số xe, loại xe và hướng đi đã qua vạch dừng trong
  chu kỳ đó. Giờ đến: xe đã phải dừng (dưới 2 m/s trong 15 m trước vạch) là xe xếp hàng, giờ đến thật không thấy được
  nên rải đều trong lúc đèn đỏ; xe lăn bánh tới vạch mà không dừng thì đến 2 s trước lúc nó qua vạch.
- Phần trước giây 0 (làm nóng) và sau khi video hết lấy đèn mặc định và lưu lượng trung bình của video.
"""
import argparse
import csv
import gc
import json
import random
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import do_chi_so_tu_quy_dao as Q  # noqa: E402

CHAM, LAN = 2.0, 2.0                         # dưới tốc độ này (m/s) là đã xếp hàng; giây xe lăn bánh mất thêm
VANG, DI = 4.0, 10.0                         # vàng; giây từ chỗ xuất hiện tới vạch khi đường trống
MAC_DINH = [65.0, 31.0, 45.0, 30.0]          # LVL, NW thẳng, NW trái, SE


def lich_den(goc, v):
    """Xanh từng chu kỳ [LVL, NW thẳng, NW trái, SE] và giây bật xanh LVL của chu kỳ 1.
    Phần tử 0, 1: làm nóng; 2: chu kỳ 1 của video, 3: chu kỳ 2..."""
    d = pd.read_csv(Path(goc) / "den_LVL_HDT_theo_video.csv", encoding="utf-8-sig")
    d = d[d.video == v]
    bat = {n: d[d.den == n].set_index("chu_ky").bat_xanh_s.astype(float) for n in ("LVL", "NW đi thẳng", "SE")}
    trai = d[d.den == "NW rẽ trái"].set_index("chu_ky").xanh_tron5_s.astype(float)
    het_lvl = d[d.den == "LVL"].set_index("chu_ky").het_xanh_s.astype(float)
    dai, n = float(d.video_dai_s.iloc[0]), int(d.chu_ky.max())
    m, G = MAC_DINH, []
    for c in range(n + 1):
        lv, nw, se = (bat[k].get(c, np.nan) for k in ("LVL", "NW đi thẳng", "SE"))
        ke = bat["LVL"].get(c + 1, np.nan)
        tr = trai.get(c, np.nan)
        g = [nw - lv - VANG, se - nw - VANG, tr if np.isfinite(tr) else m[2], ke - se - VANG]
        if c == n and np.isfinite(lv) and not np.isfinite(g[0]):       # xanh LVL bị cắt ở cuối video
            het = het_lvl.get(c, np.nan)
            g[0] = het - lv if np.isfinite(het) else max(m[0], dai - lv + 5)
        if c == n and np.isfinite(nw) and not np.isfinite(g[1]):
            g[1] = max(m[1], dai - nw - VANG)
        if c == n and np.isfinite(se) and not np.isfinite(g[3]):
            g[3] = max(m[3], dai - se)
        G.append([x if np.isfinite(x) else y for x, y in zip(g, m)])
    G = [m] + G + [m] * 2
    return [[round(float(x) / 0.2) * 0.2 for x in g] for g in G], float(bat["LVL"][1]), dai


def toc_do_truoc_vach(D, V, K, xa=15.0):
    """Tốc độ nhỏ nhất của từng xe trên đoạn `xa` mét cuối trước vạch dừng (NaN: không thấy)."""
    kq = pd.Series(np.nan, index=V.index)
    for a in Q.NHANH:
        w = V[(V.arm == a) & V.tin.notna()]
        d = D[D.cid.isin(w.index)]
        p = Q.cuc_bo(d[["x", "y"]].values, K[a])[:, 0]
        m = (d.t.values <= d.cid.map(w.tin).values + 0.05) & (p > -xa - 1.0)
        kq.update(d[m].v.abs().groupby(d.cid[m]).min())
    return kq


def co_cau(V, phut):
    """Lưu lượng, tỉ lệ loại xe và hướng đi của từng nhánh trong video."""
    out = {}
    for a in Q.NHANH:
        q = V[(V.arm == a) & V.tin.notna()]
        k = q[q.move.isin(list("LTRU"))]
        out[a] = (len(q) / phut * 60, k.groupby(["cls", "move"]).size() / len(k))
    return out


def doc_lenh(lenh=None):
    p = argparse.ArgumentParser()
    for n in ("code", "du_lieu", "video", "ra"):
        p.add_argument(n)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--giay", type=float, default=None, help="chỉ chạy ngần này giây đầu của video")
    p.add_argument("--tham-so", default=None, help="tệp json; bỏ trống: calibration.json trong thư mục code")
    p.add_argument("--ghi-de", type=json.loads, default={})
    p.add_argument("--nhan", type=float, default=1.0, help="nhân lưu lượng: 1.2 = thêm ngẫu nhiên 20 %% số xe, xe cũ giữ nguyên")
    p.add_argument("--tien-do", action="store_true", help="in tình trạng nút mỗi 50 giây mô phỏng")
    p.add_argument("--bo-som", type=float, default=0.0, help="dừng khi hơn 60 xe đứng trong nút suốt ngần này giây")
    return p.parse_args(lenh)


def dung(a):
    """Dựng kịch bản: (sim, xanh từng chu kỳ, giây mô phỏng ứng với giây 0 của video, số bước, giây video, số xe)."""
    sys.path.insert(0, str(Path(a.code) / "python-simulation" / "simulation"))
    from python_simulation import field_scenario as S
    from python_simulation.demand import OCCUPIED
    from python_simulation.python_sim import (ARMS, DEFAULT_VEHICLE_PARAMS, DT, LANE_SUBLANES, VEHICLE_KINDS,
                                              road_lengths, traffic_sublanes, turn_lane_bounds)
    a.S = S

    def gop(b, e):
        o = {k: dict(v) if isinstance(v, dict) else v for k, v in b.items()}
        for k, v in e.items():
            o[k] = gop(o.get(k) or {}, v) if isinstance(v, dict) else v
        return o
    ts = gop(S.load_parameters(a.tham_so)[0], a.ghi_de)
    xanh, lvl1, dai0 = lich_den(a.du_lieu, a.video)
    dai = min(dai0, a.giay or dai0)
    kho = Path(a.du_lieu) / f".xe2_{a.video}.pkl"                # bảng xe của video, giữ lại cho lượt sau
    if kho.is_file():
        V = pd.read_pickle(kho)
    else:
        X = Q.doc_video(a.du_lieu, a.video)
        V = Q.bang_xe(X["D"], X["V"][["cls", "arm", "to", "move"]], Q.vach_dung(X["K"]))
        V["cham"] = toc_do_truoc_vach(X["D"], V, X["K"])
        V["muon"] = V.tin.isna() & V.vao.notna()                 # chỉ thấy khi đã qua vạch: giờ vào tính lùi
        v0 = X["D"].groupby("cid").v.first().reindex(V.index)
        V.loc[V.muon & (v0 >= 4.0), "cham"] = v0                 # đang chạy nhanh: không xếp hàng
        V["tin"] = V.vao
        try:
            V.to_pickle(kho)
        except OSError:
            pass
    ty_le = co_cau(V, dai0 / 60)
    ck = [g[0] + VANG + max(g[2] + VANG, g[1] + VANG + g[3] + VANG) for g in xanh]
    dau = np.r_[0, np.cumsum(ck)]
    t0 = float(dau[2] - lvl1)                                   # giây mô phỏng ứng với giây 0 của video
    tong = int(round((t0 + dai + (60 if dai == dai0 else 5)) / DT))
    het = {"LVL": [], "NW_T": [], "NW_L": [], "SE": []}
    for s, g in zip(dau, xanh):
        h = s + g[0] + VANG
        het["LVL"].append(s + g[0]); het["NW_T"].append(h + g[1]); het["NW_L"].append(h + g[2])
        het["SE"].append(h + g[1] + VANG + g[3])
    duong, hang = road_lengths(), []
    bh = ts.get("behavior") or {}

    def hanh_lang(nh, k, ch, m):
        """Các vệt mà xe đi hướng này xếp hàng (như ``_corridor_now`` của mô hình)."""
        rd = duong[f"{nh}_in"]
        lan = traffic_sublanes(rd, k)
        dau, cuoi = turn_lane_bounds(lan, ch, S.TURN_NAME[m])
        rong = (bh.get("left_corridor_lanes") or {}).get(nh, 1)
        if rong > 1:
            trong = max(0, lan - rong * LANE_SUBLANES)
            if m == "L":
                dau = min(cuoi, trong)
            elif m == "T" and (ch > 1 or not bh.get("riders_share_left_lanes")):
                cuoi = max(dau, min(cuoi, trong - ch))
        if rd.get("brt_sublanes"):
            if m == "T" and ch == 1 and bh.get("brt_through_open"):
                cuoi = max(dau, lan - 1)
            if m == "T" and ch > 1 and bh.get("car_through_wide"):
                cuoi = max(dau, lan - ch)
            if m == "L" and ch > 1 and bh.get("left_cars_inner"):
                dau = cuoi
        cach = (bh.get("left_car_aside") or {}).get(nh)
        if m == "L" and ch > 1 and cach:
            dau = cuoi = max(0, cuoi - int(cach))
        return dau, cuoi
    import kichban
    KB_ = kichban.kich_ban(sys.modules[__name__], a.du_lieu, a.video, a.seed, nhan=a.nhan, giay=a.giay)   # dung danh sach xe nhu mo hinh cua bai
    for goc, nh in enumerate(ARMS):
        r = random.Random(f"xe-that:{a.seed}:{nh}")
        ll, tl = ty_le[nh]
        cap, w = list(tl.index), list(tl.values)
        ngau = lambda: r.choices(cap, w)[0]
        den, nhom = [], {}
        for x in V[(V.arm == nh) & V.tin.notna()].sort_values("tin").itertuples():
            m = x.move
            if not isinstance(m, str):
                q = tl.get(x.cls)
                m = r.choices(list(q.index), list(q.values))[0] if q is not None else "T"
            tc = x.tin + t0
            if m == "R":
                den.append((tc - DI - r.random(), x.cls, m))
                continue
            d = "LVL" if nh in ("NE", "SW") else "SE" if nh == "SE" else "NW_T" if m == "T" else "NW_L"
            k = next((i for i, e in enumerate(het[d]) if e >= tc - 4.5), len(het[d]) - 1)
            bat = het[d][k] - xanh[min(k, len(xanh) - 1)][{"LVL": 0, "NW_T": 1, "NW_L": 2, "SE": 3}[d]]
            if x.cham == x.cham and x.cham >= CHAM and tc > bat + 4.0:
                den.append((tc - LAN - DI, x.cls, m))            # lăn bánh tới vạch, không xếp hàng
            else:
                nhom.setdefault((d, k), []).append((tc, x.cls, m))
        for (d, k), g in nhom.items():
            tren = het[d][k] - xanh[min(k, len(xanh) - 1)][{"LVL": 0, "NW_T": 1, "NW_L": 2, "SE": 3}[d]] + 2.0
            duoi = het[d][k - 1] if k else tren - 90
            for (tc, c, m), u in zip(sorted(g), sorted(duoi + (tren - duoi) * r.random() for _ in g)):
                den.append((min(u, tc) - DI, c, m))
        luu, t1, t2 = ll / 3600, t0 - DI, t0 + dai0 - DI
        den = [x for x in den if x[0] < t2]
        for _ in range(max(0, round(luu * t1) - sum(x[0] < t1 for x in den))):
            den.append((r.random() * t1, *ngau()))
        for _ in range(round(luu * max(0.0, tong * DT - t2))):
            den.append((t2 + r.random() * (tong * DT - t2), *ngau()))
        if a.nhan > 1.0:                                      # xe thêm: bản sao lệch giờ tối đa 10 s
            r2 = random.Random(f"xe-them:{a.seed}:{nh}")
            den += [(max(0.0, t + r2.uniform(-10, 10)), c, m) for t, c, m in sorted(den) if r2.random() < a.nhan - 1.0]
        den = [(t, c, m) for t, n2, c, m, u in KB_["xe"] if n2 == nh]
        da = set()
        for t, c, m in sorted(den):
            b = max(1, round(t / DT))
            while b in da:
                b += 1
            da.add(b)
            if b * DT >= tong * DT:
                continue
            k = S.KIND[c]
            lo, hi = hanh_lang(nh, k, OCCUPIED[k], m)
            v = dict(DEFAULT_VEHICLE_PARAMS[k], **(ts.get("vehicle") or {}).get(k, {}))
            hang.append((b, goc, VEHICLE_KINDS.index(k), max(1.0, v["speed_mean"] + v["speed_sd"] * r.gauss(0, 1)),
                         S.TURN_CODE[m], lo + int(r.random() * (hi - lo + 1))))
    hang.sort(key=lambda x: (x[0], x[1]))
    gc.collect(); gc.freeze(); gc.set_threshold(100_000, 20, 20)
    with tempfile.TemporaryDirectory() as tmp:
        tep = Path(tmp) / "demand.csv"
        with tep.open("w", newline="") as f:
            csv.writer(f).writerows(hang)
        vao = dict(signal_plan=dict(signal_plan="split_hdt", split_hdt_timing=tuple(xanh[0]), yellow=VANG, all_red=0.0))
        sim = S.build(a.seed, tep, vao, ts)
    return sim, xanh, t0, tong, dai, len(hang)


class Den:
    """Đổi đèn đúng lịch: gọi sau mỗi bước."""

    def __init__(self, xanh):
        self.xanh, self.ky = xanh, -1

    def __call__(self, sim):
        i = sim._split_clock(sim.cycle, sim._split_layout()[-1])[0]
        if i != self.ky:
            self.ky = i
            if i + 1 < len(self.xanh):
                sim.change_split_timing(tuple(self.xanh[i + 1]))


def main():
    a = doc_lenh()
    sim, xanh, t0, tong, dai, n_xe = dung(a)
    S = a.S
    from python_simulation.python_sim import ARMS, DT, VEHICLE_KINDS
    doi, den = Q.phep_doi(a.code), Den(xanh)                    # toạ độ mô hình -> mét BEV của video
    dong_ho = time.time()
    kiem = S.RunAudit(sim)
    cot, tin_hieu, xe = [[] for _ in range(8)], [], {}
    ket, t_ket = 0.0, float("nan")
    mang = [0.0, 0.0, 0]                                        # xe.giây trong cả mô hình, xe.giây đứng, số xe rời mô hình
    qua0 = None
    for _ in range(tong):
        sim.step(); kiem.update(sim); den(sim)
        t = sim.cycle * DT
        if t0 <= t < t0 + dai:
            qua0 = sim.passed if qua0 is None else qua0
            mang[0] += len(sim.vehicles) * DT; mang[1] += sum(v.speed < .5 for v in sim.vehicles) * DT; mang[2] = sim.passed - qua0
        if a.bo_som and sim.cycle % 5 == 0:
            dung_yen = sum(v.speed < .5 for v in sim.vehicles if v.road == v.conn_road)
            ket = ket + 5 * DT if dung_yen > 60 else 0.0
            if ket >= a.bo_som:
                t_ket = t - t0
                break
        if a.tien_do and sim.cycle % 250 == 0:
            tr = [v for v in sim.vehicles if v.road == v.conn_road]
            print(f"{t - t0:7.0f} s | trong nút {len(tr)}, đứng {sum(v.speed < .5 for v in tr)} | cả mô hình {len(sim.vehicles)}"
                  f" | {time.time() - dong_ho:.0f} s máy", flush=True)
        if t < t0 - 5:
            continue
        tin_hieu.append((t, *("gyr".index(sim._head_state(h)[0]) for h in ("LVL", "NW_T", "NW_L", "SE"))))
        for v in sim.vehicles:
            sim._road_state(v)
            if v.position - v.approach_end < -40 or v.position - v.connector_end > 25:
                continue
            g = sim._route_pose(v, v.position)
            if v.creation_id not in xe:
                xe[v.creation_id] = (v.arm, str(v.out_road).split("_")[0], S.MOVE_OF[v.maneuver], S.CLASS_OF_KIND[v.kind])
            for c, x in zip(cot, (t, v.creation_id, g.x, g.y, g.heading, v.speed, VEHICLE_KINDS.index(v.kind),
                                  ARMS.index(v.arm))):
                c.append(x)
    if doi is not None:
        P = doi(np.c_[cot[2], cot[3]])
        cot[2], cot[3] = P[:, 0], P[:, 1]
    n = sim._negotiation.negotiator
    np.savez_compressed(a.ra, **{k: np.asarray(c, float if k in "txy" else np.float32) for k, c in
                                 zip(("t", "vid", "x", "y", "heading", "speed", "kind", "arm"), cot)},
                        heads=np.asarray(tin_hieu), t_off=t0, t_end=t0 + dai,
                        records=np.asarray([json.dumps((i, *r)) for i, r in xe.items()]),
                        he="utm" if doi is None else "bev", mang=np.asarray(mang, float), kinds=np.asarray(VEHICLE_KINDS), t_ket=t_ket,
                        audit=json.dumps(kiem.result(sim), default=str),
                        thong_ke=json.dumps({k: float(v) for k, v in n.stats.items()}),
                        khe=np.asarray([(x[2], x[3], float(x[4])) for x in n.gap_events] or [(0, 0, 0)], float))
    print(f"xong {a.ra}: {n_xe} xe, {time.time() - dong_ho:.0f} s", kiem.result(sim), flush=True)


if __name__ == "__main__":
    main()
