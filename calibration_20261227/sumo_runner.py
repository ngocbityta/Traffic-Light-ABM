"""Standalone, fair SUMO 1.27.1 runner & evaluator matching kho_ma_nguon_20261227 identically.

Uses the exact same:
- Cycle-by-cycle signal timings (`MP.kich_ban`)
- Vehicle arrivals, classes, movements, and desired speed ratios (`MP.kich_ban`)
- UTM -> video BEV transform (`sumo_geom.json`, matching `Q.phep_doi`)
- Trajectory smoothing, counting lines, and 31-criterion measurement (`DG.tho` + `CS.tho_them`)
- SAT body-overlap counter (`overlaps()`)

Supports all standard documented SUMO parameters (Krauss or IDM car-following, SL2015 sublane,
junction model, speed heterogeneity, accurate HV length 6.5 m and measured road widths).
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common as CM  # noqa: E402
import bai_so_lieu as BL  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import danh_gia as DG  # noqa: E402
import do_chi_so_tu_quy_dao as Q  # noqa: E402
import mo_phong as MP  # noqa: E402

os.environ["SUMO_HOME"] = str(CM.SUMO_HOME)
BIN = CM.SUMO_BIN
GEOM = json.loads((CM.WORK / "sumo_geom.json").read_text())
X0, Y0 = GEOM["X0"], GEOM["Y0"]
C0 = np.asarray(GEOM["bev_c0"], float)
BM = np.asarray(GEOM["bev_M"], float)
VEH_DEF = GEOM["default_veh"]

ARMS = ("NE", "SE", "SW", "NW")
LEFT = {"NE": "SE", "SE": "SW", "SW": "NW", "NW": "NE"}
RIGHT = {v: k for k, v in LEFT.items()}
THROUGH = {"NE": "SW", "SW": "NE", "SE": "NW", "NW": "SE"}
BRT = {"NE", "SW"}
MC_CLS, CAR_CLS = "motorcycle", "passenger truck"
ALL_CLS = f"{MC_CLS} {CAR_CLS}"
VEHICLE_KINDS = ("motorbike", "car", "heavy")
DT = 0.2
VANG = 4.0

# Exact same connections as sumo_baseline.py
def connections():
    c = []
    for a in ("NE", "SW"):
        t, l, r = THROUGH[a], LEFT[a], RIGHT[a]
        c += [
            (a, 0, "R", r, 0, ALL_CLS), (a, 0, "T", t, 0, MC_CLS),
            (a, 1, "T", t, 1, ALL_CLS), (a, 2, "T", t, 2, ALL_CLS),
            (a, 2, "L", l, 1, ALL_CLS), (a, 3, "L", l, 2, MC_CLS),
            (a, 2, "U", a, 2, CAR_CLS), (a, 3, "U", a, 3, MC_CLS),
            (a, 3, "U", a, 2, MC_CLS),
        ]
    a, t, l, r = "SE", "NW", "SW", "NE"
    c += [
        (a, 0, "R", r, 0, ALL_CLS), (a, 0, "T", t, 0, MC_CLS),
        (a, 1, "T", t, 1, ALL_CLS), (a, 2, "T", t, 2, ALL_CLS),
        (a, 3, "L", l, 2, ALL_CLS), (a, 3, "L", l, 3, MC_CLS),
        (a, 3, "U", a, 2, ALL_CLS),
    ]
    a, t, l, r = "NW", "SE", "NE", "SW"
    c += [
        (a, 0, "R", r, 0, ALL_CLS), (a, 0, "T", t, 0, MC_CLS),
        (a, 1, "T", t, 1, ALL_CLS), (a, 1, "T", t, 2, MC_CLS),
        (a, 2, "L", l, 1, ALL_CLS), (a, 3, "L", l, 2, ALL_CLS),
        (a, 3, "L", l, 3, MC_CLS), (a, 3, "U", a, 2, ALL_CLS),
    ]
    return c


CONNS = connections()

# Exact cycle-by-cycle signal state lookup matching MP.kich_ban's den = [LVL, NW_T, NW_L, SE]
def make_signal_fn(den):
    def head_state(h_idx, t):
        for on, off in den[h_idx]:
            if on <= t < off:
                return 0  # g
            if off <= t < off + VANG:
                return 1  # y
        return 2  # r

    def sig_letter(arm, move, t):
        if move == "R":
            return "g"
        if arm in ("NE", "SW"):
            s = head_state(0, t)
        elif arm == "SE":
            s = head_state(3, t)
        elif move == "T":
            s = head_state(1, t)
        else:
            s = head_state(2, t)
        if s == 0:
            return "G" if move == "T" else "g"
        return "y" if s == 1 else "r"

    return head_state, sig_letter


def _trim_in_shape(pts, up_len=120.0):
    """Shorten the 600 m upstream stub to up_len while keeping the stop line exact."""
    (x0, y0), (x1, y1), (x2, y2) = pts
    dx, dy = x0 - x1, y0 - y1
    d = math.hypot(dx, dy)
    if d > up_len and d > 1e-6:
        x0, y0 = x1 + dx * up_len / d, y1 + dy * up_len / d
    return [[x0, y0], [x1, y1], [x2, y2]]


def build_net(folder, den, tend, p):
    layout = p.get("layout", "orig")
    L = GEOM[layout]
    shapes, hull, lin, lout = L["shapes"], L["hull"], L["lanes_in"], L["lanes_out"]
    sync = bool(p.get("sync_arrival", True))
    up_len = float(p.get("up_len", 120.0 if sync else 600.0))
    edge_lens = {}
    _, sig_letter = make_signal_fn(den)
    with open(folder / "n.nod.xml", "w") as f:
        f.write("<nodes>\n<node id='C' x='0' y='0' type='traffic_light' shape='%s'/>\n"
                % " ".join(f"{x:.2f},{y:.2f}" for x, y in hull))
        for a in ARMS:
            for k, i in (("in", 0), ("out", -1)):
                pts = _trim_in_shape(shapes[f"{a}_{k}"], up_len) if (k == "in" and up_len < 599.0) else shapes[f"{a}_{k}"]
                if k == "in":
                    edge_lens[a] = math.hypot(pts[1][0]-pts[0][0], pts[1][1]-pts[0][1]) + math.hypot(pts[2][0]-pts[1][0], pts[2][1]-pts[1][1])
                x, y = pts[i]
                f.write(f"<node id='{a}_{k}n' x='{x:.2f}' y='{y:.2f}' type='dead_end'/>\n")
        f.write("</nodes>\n")
    with open(folder / "e.edg.xml", "w") as f:
        f.write("<edges>\n")
        for a in ARMS:
            for k, widths in (("in", lin[a]), ("out", lout[a])):
                fr, to = (f"{a}_inn", "C") if k == "in" else ("C", f"{a}_outn")
                sp_edge = p.get("v_road", 60.0) / 3.6
                pts = _trim_in_shape(shapes[f"{a}_{k}"], up_len) if (k == "in" and up_len < 599.0) else shapes[f"{a}_{k}"]
                f.write(f"<edge id='{a}_{k}' from='{fr}' to='{to}' numLanes='{len(widths)}' speed='{sp_edge:.2f}' "
                        f"spreadType='right' shape='{' '.join(f'{x:.2f},{y:.2f}' for x, y in pts)}'>\n")
                for i, w in enumerate(widths):
                    allow = MC_CLS if a in BRT and i == 3 else ALL_CLS
                    f.write(f"<lane index='{i}' width='{w:.2f}' allow='{allow}'/>\n")
                f.write("</edge>\n")
        f.write("</edges>\n")
    cyc = int(math.ceil(tend)) + 20
    with open(folder / "c.con.xml", "w") as f, open(folder / "t.tll.xml", "w") as g:
        f.write("<connections>\n")
        g.write("<tlLogics>\n<tlLogic id='C' type='static' programID='0' offset='0'>\n")
        states = ["".join(sig_letter(a, m, t) for a, _, m, _, _, _ in CONNS) for t in range(cyc)]
        i = 0
        while i < cyc:
            j = i
            while j < cyc and states[j] == states[i]:
                j += 1
            g.write(f"<phase duration='{j - i}' state='{states[i]}'/>\n")
            i = j
        g.write("</tlLogic>\n")
        for n, (a, i_l, m, b, j_l, cls) in enumerate(CONNS):
            vb = (p["v_box"] if a in ("NE", "SW") else p["v_hdt"]) / 3.6
            if m == "T":
                v = vb
            elif m == "L":
                v = min(vb, p["v_left"] / 3.6) if a in ("NE", "SW") else min(vb, p.get("v_left_hdt", p["v_left"]) / 3.6)
            elif m == "U":
                v = p["v_uturn"] / 3.6
            elif m == "R":
                v = p.get("v_right", 0.0) / 3.6 if p.get("v_right") else None
            else:
                v = None
            f.write(f"<connection from='{a}_in' to='{b}_out' fromLane='{i_l}' toLane='{j_l}' allow='{cls}'"
                    + (f" speed='{v:.2f}'" if v else "") + "/>\n")
            g.write(f"<connection from='{a}_in' to='{b}_out' fromLane='{i_l}' toLane='{j_l}' tl='C' linkIndex='{n}'/>\n")
        f.write("</connections>\n")
        g.write("</tlLogics>\n")
    cmd = [
        str(BIN / "netconvert"), "-n", "n.nod.xml", "-e", "e.edg.xml", "-x", "c.con.xml", "-i", "t.tll.xml",
        "-o", "net.net.xml", "--offset.disable-normalization", "true", "--no-turnarounds", "true",
        "--junctions.limit-turn-speed", f"{p['a_lat']:.2f}",
        "--junctions.limit-turn-speed.min-angle", "10",
        "--junctions.internal-link-detail", "20",
        "--no-warnings", "true",
    ]
    r = subprocess.run(cmd, cwd=folder, capture_output=True, text=True)
    if r.returncode or not (folder / "net.net.xml").exists():
        raise RuntimeError(r.stdout[-800:] + r.stderr[-1500:])
    return edge_lens


def write_routes(folder, kb, p, seed, edge_lens=None):
    hv_len = float(p.get("hv_len", 6.5))
    cfm = p.get("cfm", "Krauss")
    lengths = {"motorbike": 1.9, "car": 4.5, "heavy": hv_len}
    widths = {"motorbike": 0.7, "car": 1.7, "heavy": 2.45}
    half_map = {0: lengths["motorbike"] / 2, 1: lengths["car"] / 2, 2: lengths["heavy"] / 2}
    wide_map = {0: widths["motorbike"] / 2, 1: widths["car"] / 2, 2: widths["heavy"] / 2}
    with open(folder / "r.rou.xml", "w") as f:
        f.write("<routes>\n")
        for kind in VEHICLE_KINDS:
            v = VEH_DEF[kind]
            mc = kind == "motorbike"
            car = kind == "car"
            acc = p["a_mc"] if mc else (p.get("a_car", v["accel"]) if car else p.get("a_hv", v["accel"]))
            dec = p.get("b_mc", v["decel"]) if mc else (p.get("b_car", v["decel"]) if car else p.get("b_hv", v["decel"]))
            tau = p["T_mc"] if mc else (p["T_car"] if car else p.get("T_hv", v["headway"]))
            mg = p.get("gap_mc", v["gap"]) if mc else (p.get("gap_car", v["gap"]) if car else v["gap"])
            sd = p.get("speedDev", 0.0) if mc else p.get("speedDev_car", p.get("speedDev", 0.0))
            sf = p.get("speedFactor_mc", 1.0) if mc else p.get("speedFactor_car", 1.0)
            v_lat = p.get("v_lat_mc", 1.0) if mc else p.get("v_lat_car", 0.6)
            lc_pushy = p["pushy"] if mc else p.get("pushy_car", 0.0)
            lc_ass = p["assertive"] if mc else p.get("assertive_car", 1.0)
            lc_imp = p.get("lc_imp", 0.5)
            lc_sub = p.get("lc_sublane", 2.0)
            lc_spd = p.get("lc_speed", 2.0)
            lc_str = p.get("lc_strat", 1.0)
            gap_lat = p["gap_lat"] if mc else p.get("gap_lat_car", 0.4)
            ign = p["ignore"]
            ign_j = p.get("ignore_junc", ign)
            ign_sp = p.get("ignore_speed", 30.0)
            jm_cross = p.get("crossing_gap", 10.0)
            jm_yel = p.get("drive_yellow", 0.0)
            em_dec = p.get("em_decel", 7.5)
            app_dec = p.get("app_decel", dec)
            align = p.get("lat_align_mc", "arbitrary") if mc else "center"
            extra_cfm = ""
            if cfm == "IDM":
                extra_cfm = f" carFollowModel='IDM' delta='4' stepping='0.2'"
            else:
                extra_cfm = f" carFollowModel='Krauss' sigma='{p['sigma']:.3f}'"
            f.write(
                f"<vType id='{kind}' vClass='{'motorcycle' if mc else 'passenger' if car else 'truck'}' "
                f"length='{lengths[kind]:.2f}' width='{widths[kind]:.2f}' accel='{acc:.3f}' decel='{dec:.3f}' "
                f"emergencyDecel='{em_dec:.2f}' apparentDecel='{app_dec:.3f}' tau='{max(tau, 0.1):.3f}' "
                f"minGap='{mg:.3f}' speedFactor='{sf:.3f}' speedDev='{sd:.3f}' "
                f"startupDelay='{p['startup']:.3f}' jmTimegapMinor='{p['gap_minor']:.3f}' "
                f"jmCrossingGap='{jm_cross:.2f}' jmDriveAfterYellowTime='{jm_yel:.2f}' "
                f"impatience='{p['impatience']:.3f}' jmIgnoreKeepClearTime='{p['keep_clear']:.1f}' "
                f"jmIgnoreFoeProb='{ign:.4f}' jmIgnoreFoeSpeed='{ign_sp:.1f}' "
                f"jmIgnoreJunctionFoeProb='{ign_j:.4f}' latAlignment='{align}' "
                f"lcStrategic='{lc_str:.2f}' lcPushy='{lc_pushy:.3f}' lcAssertive='{lc_ass:.3f}' "
                f"lcImpatience='{lc_imp:.3f}' minGapLat='{gap_lat:.3f}' maxSpeedLat='{v_lat:.2f}' "
                f"lcSpeedGain='{lc_spd:.2f}' lcSublane='{lc_sub:.2f}' laneChangeModel='SL2015'{extra_cfm}/>\n"
            )
        # Exact same vehicles, classes, movements, and arrival times as MP.kich_ban!
        # Match desire speed distribution (from field_scenario: speed_mean + speed_sd*gauss)
        rng = np.random.default_rng([seed, 99123])
        cls_map = {"MC": 0, "CAR": 1, "HV": 2}
        records = []
        used = set()
        sync = bool(p.get("sync_arrival", True)) and edge_lens is not None
        veh_entries = []
        for n, (t_arr, arm, cls, mv, _) in enumerate(kb["xe"]):
            k = cls_map[cls]
            kind = VEHICLE_KINDS[k]
            v = VEH_DEF[kind]
            spd_kmh = max(3.6, v["speed_mean"] + v["speed_sd"] * float(rng.standard_normal()))
            t_adj = t_arr
            if sync:
                # Shift depart time earlier so free vehicle passes (min(94, v*10)) m before stop line at t_arr (matching luon.c!)
                sf = p.get("speedFactor_mc", 1.0) if k == 0 else p.get("speedFactor_car", 1.0)
                v_mps = max(2.0, (spd_kmh / 3.6) * sf)
                back = min(94.0, (spd_kmh / 3.6) * 10.0)
                extra_d = max(0.0, edge_lens[arm] - back)
                t_adj = max(0.0, t_arr - extra_d / v_mps)
            veh_entries.append((t_adj, n, arm, cls, mv, k, kind, spd_kmh))
        veh_entries.sort(key=lambda z: (z[0], z[1]))
        for t_adj, n, arm, cls, mv, k, kind, spd_kmh in veh_entries:
            b = max(1, round(t_adj / DT))
            while (b, arm) in used:
                b += 1
            used.add((b, arm))
            t_dep = b * DT
            if t_dep >= kb["tend"]:
                continue
            if mv == "L":
                to = LEFT[arm]
            elif mv == "R":
                to = RIGHT[arm]
            elif mv == "T":
                to = THROUGH[arm]
            else:
                to = arm
            vid_str = f"{n}_{arm}_{mv}"
            f.write(
                f"<vehicle id='{vid_str}' type='{kind}' depart='{t_dep:.1f}' departLane='best' "
                f"departPos='base' departSpeed='max' departPosLat='random_free' "
                f"maxSpeed='{spd_kmh / 3.6:.2f}'><route edges='{arm}_in {to}_out'/></vehicle>\n"
            )
            records.append((n, arm, to, mv, cls, k, ARMS.index(arm)))
        f.write("</routes>\n")
    return records, half_map, wide_map


def overlaps(fcd, half_arr, wide_arr, t0, t1, depth=(0.0, 0.3)):
    inside = (fcd["lane"].astype(str).str.startswith(":C") & (fcd["time"] >= t0) & (fcd["time"] < t1)).to_numpy()
    b = fcd[inside]
    h = half_arr[inside]
    w = wide_arr[inside]
    ang = np.radians(b["angle"].to_numpy())
    data = np.column_stack([b["time"].to_numpy(), b["cx"].to_numpy(), b["cy"].to_numpy(), np.sin(ang), np.cos(ang), h, w])
    names = b["id"].to_numpy()
    found = [set() for _ in depth]
    order = np.argsort(data[:, 0], kind="stable")
    data, names = data[order], names[order]
    cuts = np.flatnonzero(np.diff(data[:, 0])) + 1
    for rows, ids in zip(np.split(data, cuts), np.split(names, cuts)):
        if len(rows) < 2:
            continue
        i, j = np.triu_indices(len(rows), 1)
        dx, dy = rows[j, 1] - rows[i, 1], rows[j, 2] - rows[i, 2]
        near = dx * dx + dy * dy < (rows[i, 5] + rows[j, 5] + 2.0) ** 2
        i, j, dx, dy = i[near], j[near], dx[near], dy[near]
        if not len(i):
            continue
        si, ci, li, wi = rows[i, 3], rows[i, 4], rows[i, 5], rows[i, 6]
        sj, cj, lj, wj = rows[j, 3], rows[j, 4], rows[j, 5], rows[j, 6]
        c, k = np.abs(si * sj + ci * cj), np.abs(si * cj - ci * sj)
        room = np.min([
            li + lj * c + wj * k - np.abs(dx * si + dy * ci),
            wi + lj * k + wj * c - np.abs(dx * ci - dy * si),
            lj + li * c + wi * k - np.abs(dx * sj + dy * cj),
            wj + li * k + wi * c - np.abs(dx * cj - dy * sj),
        ], axis=0)
        for d, bag in zip(depth, found):
            bag.update((ids[a], ids[b]) for a, b in zip(i[room > d], j[room > d]))
    return [len(x) for x in found]


def run_clip(clip, seed, p, timeout=300):
    t_wall = time.time()
    kb = MP.kich_ban(clip, seed)
    t0 = kb["t0"]
    dai = kb["dai"]
    tend = kb["tend"]
    lat_res = float(p.get("lat_res", 0.8))
    step_len = float(p.get("step_len", 0.2))
    with tempfile.TemporaryDirectory(prefix="sumo_fair_") as tmp:
        d = Path(tmp)
        edge_lens = build_net(d, kb["den"], tend, p)
        records, half_map, wide_map = write_routes(d, kb, p, seed, edge_lens=edge_lens)
        (d / "filt.add.xml").write_text(
            "<additional><poly id='roi' shape='-100,-100 100,-100 100,100 -100,100'/></additional>\n"
        )
        cmd = [
            str(BIN / "sumo"), "-n", "net.net.xml", "-r", "r.rou.xml", "-a", "filt.add.xml",
            "--begin", "0", "--end", f"{tend:.1f}", "--step-length", f"{step_len:.2f}",
            "--lateral-resolution", f"{lat_res:.2f}",
            "--fcd-output", "fcd.csv", "--fcd-output.attributes", "x,y,angle,speed,lane",
            "--fcd-output.filter-shapes", "roi", "--fcd-output.skip-empty", "true",
            "--seed", str(seed), "--time-to-teleport", "120",
            "--collision.action", "warn",
            "--ignore-junction-blocker", f"{p['blocker']:.2f}",
            "--time-to-impatience", f"{p['t_impatience']:.1f}",
            "--no-step-log", "true", "--xml-validation", "never",
            "--statistic-output", "stat.xml", "--error-log", "err.txt",
            "--max-depart-delay", "-1", "--ignore-route-errors", "true",
            "--no-warnings", "true",
        ]
        r = subprocess.run(cmd, cwd=d, capture_output=True, text=True, timeout=timeout)
        if r.returncode:
            raise RuntimeError(r.stderr[-1200:])
        fcd = pd.read_csv(d / "fcd.csv", sep=";")
        stat = (d / "stat.xml").read_text()
    fcd.columns = [c.replace("timestep_", "").replace("vehicle_", "") for c in fcd.columns]
    fcd = fcd.dropna(subset=["id"])
    # Record lookup by vehicle n
    rec_by_n = {rec[0]: rec for rec in records}
    so = fcd["id"].map(lambda s: int(s.split("_")[0])).to_numpy()
    kind_arr = np.asarray([rec_by_n[n][5] for n in so], dtype=np.int32)
    half_arr = np.asarray([half_map[k] for k in kind_arr], dtype=float)
    wide_arr = np.asarray([wide_map[k] for k in kind_arr], dtype=float)
    ang = np.radians(fcd["angle"].to_numpy(float))
    x = fcd["x"].to_numpy(float) - half_arr * np.sin(ang) + X0
    y = fcd["y"].to_numpy(float) - half_arr * np.cos(ang) + Y0
    t = fcd["time"].to_numpy(float)
    fcd["cx"] = x
    fcd["cy"] = y
    lap = overlaps(fcd, half_arr, wide_arr, t0, t0 + dai)
    tele_m = re.search(r'<teleports total="(\d+)"', stat)
    tele = int(tele_m.group(1)) if tele_m else 0
    coll_m = re.search(r'collisions="(\d+)"', stat)
    coll = int(coll_m.group(1)) if coll_m else 0

    m = (t >= t0 - 5) & (np.abs(x - X0) < 95) & (np.abs(y - Y0) < 95)
    P = np.c_[x[m] - C0[0], y[m] - C0[1], np.ones(int(m.sum()))] @ BM
    loai = np.array(["MC", "CAR", "HV"])
    df = pd.DataFrame(dict(
        cid=so[m],
        cls=loai[kind_arr[m]],
        t=np.round(t[m] - t0, 2),
        x=P[:, 0],
        y=P[:, 1],
    ))
    D = Q.lam_tron(df.sort_values(["cid", "t"]))
    seen = set(D.cid.unique())
    M_rows = [(n, cls, arm, to, mv) for n, arm, to, mv, cls, _, _ in records if n in seen]
    M = pd.DataFrame(M_rows, columns=["cid", "cls", "arm", "to", "move"]).set_index("cid")
    den_rel = [[(a - t0, b - t0) for a, b in z] for z in kb["den"]]
    ON = {k: np.array([a for a, _ in den_rel[i]]) for k, i in (("LVL", 0), ("NW", 1), ("SE", 3))}
    X = dict(D=D, V=Q.bang_xe(D, M, Q.VACH), ON=ON, L=float(dai), K=Q.KV, N=Q.VACH)
    res = DG.tho(X, True)
    res["them"] = CS.tho_them(X, den_rel)
    res["phu"] = dict(
        mang=None, L=float(dai), t_ket=None,
        audit=dict(teleports=tele, overlaps=lap, collisions=coll),
        vong=0, phut=float(t0 + dai) / 60.0,
        wall_s=round(time.time() - t_wall, 1),
    )
    return res


if __name__ == "__main__":
    p = json.loads((CM.BASE / "sumo/parameter_sets/sumo.json").read_text())
    p["layout"] = "orig"
    p["hv_len"] = 9.0
    t0 = time.time()
    r = run_clip("12h50_13h10", 101, p)
    print(f"SUMO parity wall={time.time()-t0:.1f}s audit={r['phu']['audit']}")
    ref = CM.load_json_gz(CM.BASE / "results/sumo/sumo_12h50_13h10_101.npz.tho.json.gz")
    mn = CM.pool_metrics([r])
    mr = CM.pool_metrics([ref])
    for k in ("q_NE", "q_SW", "q_NW", "q_SE", "med_LVL_L", "med_LVL_T", "med_LVL_U", "trai_dung_pct", "khe_1", "khe50", "giat85", "chong", "xoa"):
        print(f"  {k:15s}: new={mn.get(k, -1):8.2f}  ref={mr.get(k, -1):8.2f}")
