"""Comprehensive simulation experiments for the Elsevier microsimulation paper.

Experiments (fixed-time signal boundary):
  exp1  Layer-2 theoretical verification: saturated discharge vs. IDM q_max/HCM
        and delay-vs.-demand scaling against Webster's formula.
  exp2  CRN paired behavioral ablation (Full, No-Spread, No-GroupClaim,
        Ref-UTurn) across 1,800 and 3,000 veh/h/approach (8 seeds each),
        recording movement-specific stationary times, vehicle conservation,
        guard counters, exact junction SAT polygon checks, and 5 Hz SSMs.
  exp3  Sensitivity to U-turn share, heavy-vehicle share, axis imbalance, and
        computational runtime scaling (native Cython vs. pure Python).
  exp4  Diagnostic frames & traces (seed 101 spreading, seed 202 spillover,
        heavy-vehicle two-axle off-tracking, and logit curves).

Run with CPython 3.11 + native Cython extensions:
  train/venv/bin/python manuscript/mo_phong/run_experiments.py --workers 8
"""
from __future__ import annotations

import argparse
from importlib.machinery import EXTENSION_SUFFIXES
import csv
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SIM_DIR = REPO / "python-simulation" / "simulation"
sys.path.insert(0, str(SIM_DIR))

from python_simulation import calibration, python_sim, ssm  # noqa: E402
from python_simulation.demand import axis_flows, generate_demand  # noqa: E402
from python_simulation.python_sim import (  # noqa: E402
    ARMS, DEFAULT_UTURN_RATIO, DEFAULT_VEHICLE_PARAMS, DT,
    LeVanLuongSimulator,
)
from python_simulation.trajectory import TrajectoryRecorder, movement_conflict_points  # noqa: E402
from python_simulation.vehicle_geometry import polygons_overlap  # noqa: E402

PLAN = dict(green_lvl=43.0, green_hdt=47.0, yellow=4.0, all_red=0.0)
AXIS = {"NE": "LVL", "SW": "LVL", "SE": "HDT", "NW": "HDT"}
LANE_WIDTH_PHY = 3.375  # 13.5 m approach / 4 physical lanes

_WORKER_CP = None


def _init_worker(conflict_points):
    global _WORKER_CP
    _WORKER_CP = conflict_points


def ensure_conflict_points():
    probe = LeVanLuongSimulator(seed=1, flow_per_approach=0, **PLAN)
    return movement_conflict_points(probe, TrajectoryRecorder(probe))


# ---------------------------------------------------------------------------
# EXP 1: Theoretical verification (IDM/HCM discharge & Webster delay curve)
# ---------------------------------------------------------------------------
def _idm_qmax(p, delta=4.0):
    v0 = p["speed_mean"] / 3.6
    v = np.linspace(0.05, 0.999 * v0, 4000)
    s_e = (p["gap"] + v * p["headway"]) / np.sqrt(1.0 - (v / v0) ** delta)
    q = v / (s_e + p["length"]) * 3600.0
    i = int(np.argmax(q))
    return float(q[i]), float(v[i])


def _webster_delay(q, s, g_eff, cycle):
    lam = g_eff / cycle
    x = q / (s * lam)
    if x >= 1.0:
        return float("nan"), float(x)
    qs = q / 3600.0
    d = (cycle * (1.0 - lam) ** 2 / (2.0 * (1.0 - lam * x))
         + x ** 2 / (2.0 * qs * (1.0 - x))
         - 0.65 * (cycle / qs ** 2) ** (1.0 / 3.0) * x ** (2.0 + 5.0 * lam))
    return float(d), float(x)


def _run_discharge_job(job):
    label, arm, seed, mb_ratio, heavy_ratio = job
    m = calibration.measure_discharge(
        seed=seed, arm=arm, motorbike_ratio=mb_ratio,
        p_left=0.2, p_right=0.2, heavy_ratio=heavy_ratio, **PLAN
    )
    return label, arm, seed, m


def _run_delay_job(job):
    flow, seed, warmup, ticks = job
    sim = LeVanLuongSimulator(seed=seed, flow_per_approach=flow, **PLAN)
    removed_before = sim.step(warmup)["jam_removed"]
    alive = {v.creation_id: v for v in sim.vehicles}
    times_no_right = {arm: [] for arm in ARMS}
    times_all = {arm: [] for arm in ARMS}
    for _ in range(ticks):
        sim.step()
        now = {v.creation_id: v for v in sim.vehicles}
        for vid, v in alive.items():
            if vid not in now:
                tt = (sim.cycle - v.created_cycle) * DT
                times_all[v.arm].append(tt)
                if v.maneuver != "right":
                    times_no_right[v.arm].append(tt)
        alive = now
    if sim.snapshot()["jam_removed"] != removed_before:
        raise ValueError(f"Removed vehicle in travel-time sample: {job}")
    return flow, seed, {
        "no_right": {a: (float(np.mean(t)) if t else float("nan"), len(t))
                     for a, t in times_no_right.items()},
        "all": {a: (float(np.mean(t)) if t else float("nan"), len(t))
                for a, t in times_all.items()},
    }


def run_exp1(workers: int):
    t0 = time.time()
    print("[exp1] running discharge and delay verification...", flush=True)
    probe = LeVanLuongSimulator(seed=1, flow_per_approach=0, **PLAN)
    seeds = (1, 2, 3)
    jobs = []
    for arm in ARMS:
        for seed in seeds:
            jobs.append(("car_only", arm, seed, 0.0, 0.0))
            jobs.append(("hanoi_mix", arm, seed, 0.85, 0.015))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        res_d = list(pool.map(_run_discharge_job, jobs))

    out = {"plan": PLAN, "car_only": {}, "hanoi_mix": {}}
    for label in ("car_only", "hanoi_mix"):
        for arm in ARMS:
            runs = [m for (lb, a, _, m) in res_d if lb == label and a == arm]
            width = probe.roads[f"{arm}_in"]["num_lanes"] * 1.05
            out[label][arm] = {
                "num_sublanes": probe.roads[f"{arm}_in"]["num_lanes"],
                "approach_width_m": round(width, 3),
                "exit_width_m": round(probe.roads[f"{arm}_out"]["num_lanes"] * 1.05, 3),
                "lanes_3375": width / LANE_WIDTH_PHY,
                "car_columns": int(width // 2.1),
                "saturation_flow": float(np.mean([r["saturation_flow"] for r in runs])),
                "saturation_flow_sd": float(np.std([r["saturation_flow"] for r in runs])),
                "saturation_flow_per_m": float(np.mean([r["saturation_flow_per_m"] for r in runs])),
                "lost_time": float(np.mean([r["lost_time"] for r in runs])),
                "first_10s": float(np.mean([r["first_10s"] for r in runs])),
            }
    qmax, vmax = _idm_qmax(DEFAULT_VEHICLE_PARAMS["car"])
    car_per_lane = [v["saturation_flow"] / v["lanes_3375"] for v in out["car_only"].values()]
    car_per_col = [v["saturation_flow"] / v["car_columns"] for v in out["car_only"].values()]
    out["car_theory"] = {
        "idm_qmax_per_column": qmax,
        "idm_speed_at_qmax_ms": vmax,
        "sim_per_lane_3375_mean": float(np.mean(car_per_lane)),
        "sim_per_car_column_mean": float(np.mean(car_per_col)),
        "hcm_base_per_lane": 1900.0,
    }

    flows = (300, 600, 1200, 1800, 2400)
    delay_jobs = [(f, s, 600, 2400) for f in flows for s in seeds]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        res_t = list(pool.map(_run_delay_job, delay_jobs))

    # Build summary per flow + Webster reference on LVL and HDT axes
    delay_summary = []
    # Low-demand baseline includes stops at the fixed signal.
    base_no_right = {}
    for arm in ARMS:
        vals = [r["no_right"][arm][0] for (f, _, r) in res_t if f == 300]
        base_no_right[arm] = float(np.mean(vals))
    for f in flows:
        row = {"flow": f}
        for axis, arms, g_eff in (("LVL", ("NE", "SW"), 39.0),
                                  ("HDT", ("SE", "NW"), 43.0)):
            s_rep = sum(out["hanoi_mix"][a]["saturation_flow"] for a in arms) / len(arms)
            w0, _ = _webster_delay(300.0, s_rep, g_eff, 90.0)
            tt_vals = [r["no_right"][arm][0] for (fl, _, r) in res_t if fl == f for arm in arms]
            tt_all = [r["all"][arm][0] for (fl, _, r) in res_t if fl == f for arm in arms]
            base_ax = 0.5 * sum(base_no_right[a] for a in arms)
            w_d, x_vc = _webster_delay(float(f), s_rep, g_eff, 90.0)
            row[axis] = {
                "mean_tt_no_right": float(np.mean(tt_vals)),
                "sd_tt_no_right": float(np.std(tt_vals)),
                "mean_tt_all": float(np.mean(tt_all)),
                "excess_delay_sim": float(np.mean(tt_vals) - base_ax),
                "webster_delay": w_d,
                "webster_excess": float(w_d - w0) if math.isfinite(w_d) else float("nan"),
                "vc_ratio": x_vc,
            }
        delay_summary.append(row)
    out["delay_curve"] = delay_summary
    (HERE / "exp1_theory.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"[exp1] done in {time.time()-t0:.1f}s -> exp1_theory.json", flush=True)
    return out


# ---------------------------------------------------------------------------
# EXP 2: CRN Paired Ablation & Surrogate Safety Evaluation
# ---------------------------------------------------------------------------
VARIANTS = {
    "full": dict(
        gap_seek=True, gap_seek_car=True, left_rows=True,
        through_rows=True, through_rows_wide=True,
        group_claim=True, left_keep_clear=True,
        uturn_creep=True, uturn_creep_claim=True,
    ),
    "no_spread": dict(
        gap_seek=False, gap_seek_car=False, left_rows=False,
        through_rows=False, through_rows_wide=False,
        group_claim=True, left_keep_clear=True,
        uturn_creep=True, uturn_creep_claim=True,
    ),
    "no_claim": dict(
        gap_seek=True, gap_seek_car=True, left_rows=True,
        through_rows=True, through_rows_wide=True,
        group_claim=False, left_keep_clear=False,
        uturn_creep=True, uturn_creep_claim=True,
    ),
    "ref_uturn": dict(
        gap_seek=True, gap_seek_car=True, left_rows=True,
        through_rows=True, through_rows_wide=True,
        group_claim=True, left_keep_clear=True,
        uturn_creep=True, uturn_creep_claim=False,
    ),
}


def _junction_sat_overlaps(sim):
    """Post-step polygon overlaps for different-origin pairs on connectors."""
    conn = [v for v in sim.vehicles if v.road == v.conn_road]
    if len(conn) < 2:
        return 0
    polys = {}
    boxes = {}
    for v in conn:
        p, = sim._body_polygons(v)
        xs = [pt[0] for pt in p]
        ys = [pt[1] for pt in p]
        polys[v.creation_id] = p
        boxes[v.creation_id] = (min(xs), min(ys), max(xs), max(ys), v.arm)
    ids = list(polys)
    hits = 0
    for i in range(len(ids)):
        id_a = ids[i]
        ax0, ay0, ax1, ay1, arm_a = boxes[id_a]
        pa = polys[id_a]
        for j in range(i + 1, len(ids)):
            id_b = ids[j]
            bx0, by0, bx1, by1, arm_b = boxes[id_b]
            if arm_a == arm_b:
                continue
            if ax1 < bx0 or bx1 < ax0 or ay1 < by0 or by1 < ay0:
                continue
            if polygons_overlap(pa, polys[id_b], 0.0):
                hits += 1
    return hits


def _run_ablation_pair(job, variants=None):
    flow, seed = job
    warmup, observe = 900, 2700
    if _WORKER_CP is None:
        raise RuntimeError("Initialize conflict points before recording junction measures")
    rows = []
    with tempfile.TemporaryDirectory() as staging:
        schedule = Path(staging) / "demand.csv"
        digest = generate_demand(
            schedule, seed, warmup + observe,
            flow_per_approach=flow, motorbike_ratio=0.85,
            heavy_ratio=0.015, p_left=0.2, p_right=0.2,
            p_uturn=DEFAULT_UTURN_RATIO,
        )
        for vname, vkwargs in (VARIANTS if variants is None else variants).items():
            t_start = time.time()
            sim = LeVanLuongSimulator(
                seed=seed, demand_file=str(schedule), **PLAN, **vkwargs
            )
            start = sim.step(warmup)
            rec = TrajectoryRecorder(sim)
            u_green = u_box = left_box = through_box = 0
            sat_junc_hits = 0
            alive_maneuver = {v.creation_id: v.maneuver for v in sim.vehicles}
            exits_by_man = {"through": 0, "left": 0, "right": 0, "uturn": 0}
            for _ in range(observe):
                sim.step()
                rec.record()
                sat_junc_hits += _junction_sat_overlaps(sim)
                now_ids = set()
                for v in sim.vehicles:
                    now_ids.add(v.creation_id)
                    alive_maneuver[v.creation_id] = v.maneuver
                    if v.speed >= 1.0 / 3.6:
                        continue
                    if v.maneuver == "uturn":
                        if v.road == v.conn_road:
                            u_box += 1
                        elif (v.road == v.in_road and sim.phase == AXIS[v.arm]
                              and 0.0 <= v.approach_end - v.position <= 15.0):
                            u_green += 1
                    elif v.maneuver == "left" and v.road == v.conn_road:
                        left_box += 1
                    elif v.maneuver == "through" and v.road == v.conn_road:
                        through_box += 1
                exited = set(alive_maneuver) - now_ids
                for vid in exited:
                    exits_by_man[alive_maneuver.pop(vid)] += 1
            end = sim.snapshot()
            chg = {
                k: end[k] - start[k]
                for k in ("created", "passed", "jam_removed", "queue_time_integral",
                          "system_time_integral", "hard_brake_events",
                          "entries_during_yellow", "entries_during_red",
                          "permitted_right_on_red_entries")
            }
            if start["active"] + chg["created"] != (
                    chg["passed"] + chg["jam_removed"] + end["active"]):
                raise ValueError(f"Conservation failed: {job}, {vname}")
            arr = rec.arrays()
            sm = ssm.summarize(arr, conflict_points=_WORKER_CP)
            rows.append({
                "flow": flow,
                "seed": seed,
                "variant": vname,
                "demand_sha256": digest,
                "active_start": start["active"],
                "arrivals": chg["created"],
                "exits": chg["passed"],
                "exits_through": exits_by_man["through"],
                "exits_left": exits_by_man["left"],
                "exits_right": exits_by_man["right"],
                "exits_uturn": exits_by_man["uturn"],
                "removals": chg["jam_removed"],
                "active_end": end["active"],
                "u_green_s": round(DT * u_green, 2),
                "u_box_s": round(DT * u_box, 2),
                "left_box_s": round(DT * left_box, 2),
                "through_box_s": round(DT * through_box, 2),
                "all_stopped_s": round(chg["queue_time_integral"], 2),
                "system_time_s": round(chg["system_time_integral"], 2),
                "hard_brake_events": chg["hard_brake_events"],
                "entries_yellow": chg["entries_during_yellow"],
                "entries_red": chg["entries_during_red"],
                "right_on_red": chg["permitted_right_on_red_entries"],
                "sat_junc_overlaps": sat_junc_hits,
                "rear_end_samples": sm["rear_end_samples"],
                "ttc_lt_1_5": sm["ttc_lt_1_5"],
                "mttc_lt_1_5": sm["mttc_lt_1_5"],
                "mttc_lt_1_0": sm["mttc_lt_1_0"],
                "drac_gt_3_4": sm["drac_gt_3_4"],
                "tet_ttc_s": round(sm["tet_ttc_s"], 2),
                "tit_ttc_s2": round(sm["tit_ttc_s2"], 3),
                "tet_mttc_s": round(sm["tet_mttc_s"], 2),
                "tit_mttc_per_veh_h": round(sm["tit_mttc_per_veh_h"], 3),
                "body_overlap_samples": sm["body_overlap_samples"],
                "hard_brake_samples": sm["hard_brake_samples"],
                "pet_events": sm["pet_events"],
                "pet_le_0": sm["pet_le_0"],
                "pet_lt_1_0": sm["pet_lt_1_0"],
                "pet_lt_1_5": sm["pet_lt_1_5"],
                "junction_ttc_lt_1_5": sm["junction_ttc_lt_1_5"],
                "junction_ttc_lt_1_0": sm["junction_ttc_lt_1_0"],
                "wall_s": round(time.time() - t_start, 2),
            })
    return rows


def run_exp2(workers: int):
    t0 = time.time()
    conflict_points = ensure_conflict_points()
    jobs = [(1800, s) for s in range(101, 109)] + [(3000, s) for s in range(201, 209)]
    print(f"[exp2] running {len(jobs)} CRN pairs x {len(VARIANTS)} variants "
          f"({len(jobs)*len(VARIANTS)} runs) on {workers} workers...", flush=True)
    with ProcessPoolExecutor(max_workers=workers, initializer=_init_worker,
                             initargs=(conflict_points,)) as pool:
        results = list(pool.map(_run_ablation_pair, jobs))
    out_path = HERE / "exp2_ablation_paired.csv"
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0][0]))
        writer.writeheader()
        for grp in results:
            writer.writerows(grp)
    print(f"[exp2] done in {time.time()-t0:.1f}s -> {out_path.name}", flush=True)


# ---------------------------------------------------------------------------
# EXP 3: Sensitivity & Scaling
# ---------------------------------------------------------------------------
def _run_sens_job(job):
    case, seed, imbalance, p_uturn, heavy_ratio, claiming = job
    warmup, observe = 600, 1800
    flow_map = axis_flows(scale=1.0, imbalance=imbalance, base_flow=2400.0)
    with tempfile.TemporaryDirectory() as staging:
        schedule = Path(staging) / "demand.csv"
        digest = generate_demand(
            schedule, seed, warmup + observe,
            flow_by_arm=flow_map, motorbike_ratio=0.85,
            heavy_ratio=heavy_ratio, p_left=0.2, p_right=0.2,
            p_uturn=p_uturn,
        )
        sim = LeVanLuongSimulator(
            seed=seed, demand_file=str(schedule), **PLAN,
            uturn_creep=True, uturn_creep_claim=claiming,
        )
        start = sim.step(warmup)
        u_green = u_box = left_box = 0
        for _ in range(observe):
            sim.step()
            for v in sim.vehicles:
                if v.speed >= 1.0 / 3.6:
                    continue
                if v.maneuver == "uturn":
                    if v.road == v.conn_road:
                        u_box += 1
                    elif (v.road == v.in_road and sim.phase == AXIS[v.arm]
                          and 0.0 <= v.approach_end - v.position <= 15.0):
                        u_green += 1
                elif v.maneuver == "left" and v.road == v.conn_road:
                    left_box += 1
        end = sim.snapshot()
        return {
            "case": case,
            "seed": seed,
            "imbalance": imbalance,
            "p_uturn": round(p_uturn, 4),
            "heavy_ratio": heavy_ratio,
            "rule": "zone" if claiming else "reference",
            "demand_sha256": digest,
            "exits": end["passed"] - start["passed"],
            "removals": end["jam_removed"] - start["jam_removed"],
            "hard_brakes": end["hard_brake_events"] - start["hard_brake_events"],
            "u_green_s": round(DT * u_green, 2),
            "u_box_s": round(DT * u_box, 2),
            "left_box_s": round(DT * left_box, 2),
            "all_stopped_s": round(end["queue_time_integral"] - start["queue_time_integral"], 2),
            "system_time_s": round(end["system_time_integral"] - start["system_time_integral"], 2),
        }


def run_exp3(workers: int):
    t0 = time.time()
    print("[exp3] running sensitivity & computational scaling...", flush=True)
    sens_jobs = []
    seeds = (301, 302, 303, 304)
    # 1. U-turn share sweep
    for p_u in (0.0, 0.2 / 6.0, 0.2 / 3.0, 0.10):
        for claiming in (True, False):
            if p_u == 0.0 and not claiming:
                continue
            for s in seeds:
                sens_jobs.append(("uturn_share", s, 0.0, p_u, 0.015, claiming))
    # 2. Heavy ratio sweep
    for h_r in (0.0, 0.03):
        for s in seeds:
            sens_jobs.append(("heavy_share", s, 0.0, 0.2 / 3.0, h_r, True))
    # 3. Asymmetric demand (HDT +20%)
    for claiming in (True, False):
        for s in seeds:
            sens_jobs.append(("axis_imbalance", s, 0.2, 0.2 / 3.0, 0.015, claiming))

    with ProcessPoolExecutor(max_workers=workers) as pool:
        sens_rows = list(pool.map(_run_sens_job, sens_jobs))
    sens_path = HERE / "exp3_sensitivity.csv"
    with sens_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(sens_rows[0]))
        writer.writeheader()
        writer.writerows(sens_rows)

    run_scaling()
    print(f"[exp3] done in {time.time()-t0:.1f}s -> {sens_path.name}, exp3_scaling.json", flush=True)


def run_scaling():
    t0 = time.time()
    if not any(python_sim.__file__.endswith(suffix) for suffix in EXTENSION_SUFFIXES):
        raise RuntimeError("The timing comparison needs a native build. Run python-simulation/scripts/build_native.py with this interpreter.")
    print("[scaling] running matched short-window timings (native vs pure Python)...", flush=True)
    # Short-window runtime comparison: 500-tick warmup + 500-tick observe
    scaling = {"native": [], "pure_python": []}
    for flow in (600, 1200, 1800, 2400, 3000):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=flow, **PLAN)
        sim.step(500)
        active_counts = []
        ts = time.time()
        for _ in range(500):
            sim.step()
            active_counts.append(len(sim.vehicles))
        wall = time.time() - ts
        scaling["native"].append({
            "flow": flow,
            "mean_active": round(float(np.mean(active_counts)), 2),
            "max_active": int(np.max(active_counts)),
            "ticks": 500,
            "wall_s": round(wall, 3),
            "ms_per_tick": round(wall / 500.0 * 1000.0, 3),
            "realtime_x": round(100.0 / wall, 2),
        })
    # Matched pure-Python comparison across all 5 flow levels (identical warmup+ticks)
    for flow in (600, 1200, 1800, 2400, 3000):
        env = dict(os.environ, LVL_PURE_PYTHON="1")
        code = (
            f"import sys, time; sys.path.insert(0, {str(SIM_DIR)!r}); "
            "from python_simulation.python_sim import LeVanLuongSimulator; "
            f"sim=LeVanLuongSimulator(seed=1, flow_per_approach={flow}, "
            "green_lvl=43.0, green_hdt=47.0, yellow=4.0, all_red=0.0); "
            "sim.step(500); "
            "t0=time.time(); acts=[sim.step()['active'] for _ in range(500)]; "
            "w=time.time()-t0; print(f'{w:.4f},{sum(acts)/len(acts):.2f},{max(acts)}')"
        )
        res = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, check=True)
        w_s, m_act, mx_act = res.stdout.strip().split(",")
        w_s = float(w_s)
        scaling["pure_python"].append({
            "flow": flow,
            "mean_active": round(float(m_act), 2),
            "max_active": int(mx_act),
            "ticks": 500,
            "wall_s": round(w_s, 3),
            "ms_per_tick": round(w_s / 500.0 * 1000.0, 3),
            "realtime_x": round(100.0 / w_s, 2),
        })
    (HERE / "exp3_scaling.json").write_text(json.dumps(scaling, indent=2), encoding="utf-8")
    print(f"[scaling] done in {time.time()-t0:.1f}s -> exp3_scaling.json", flush=True)


# ---------------------------------------------------------------------------
# EXP 4: Diagnostic simulation snapshots & heavy-vehicle rigid traces
# ---------------------------------------------------------------------------
def _capture_snapshot(sim):
    items = []
    for v in sim.vehicles:
        try:
            polys = sim._body_polygons(v)
        except Exception:
            polys = []
        items.append({
            "id": v.creation_id,
            "kind": v.kind,
            "arm": v.arm,
            "maneuver": v.maneuver,
            "road": v.road,
            "speed": round(v.speed, 3),
            "polys": [[[round(pt[0], 3), round(pt[1], 3)] for pt in p] for p in polys],
        })
    return {"cycle": sim.cycle, "time_s": round(sim.cycle * DT, 1),
            "phase": sim.phase, "yellow_phase": sim.yellow_phase or "",
            "vehicles": items}


def run_exp4():
    t0 = time.time()
    print("[exp4] capturing live simulator frames and heavy-vehicle trace...", flush=True)
    # 1. Seed 101: Full vs No-Spread at end of HDT red / LVL green (queue compression)
    #    and Seed 202: Full vs Ref-UTurn cumulative trace & peak snapshot
    diag = {}
    with tempfile.TemporaryDirectory() as staging:
        sched101 = Path(staging) / "d101.csv"
        generate_demand(sched101, 101, 1800, flow_per_approach=1800, motorbike_ratio=0.85,
                        heavy_ratio=0.015, p_left=0.2, p_right=0.2, p_uturn=DEFAULT_UTURN_RATIO)
        snaps101 = {}
        for name in ("full", "no_spread"):
            sim = LeVanLuongSimulator(seed=101, demand_file=str(sched101), **PLAN, **VARIANTS[name])
            # Run to tick 1560 (end of HDT red / early LVL green with rich queues)
            sim.step(1560)
            snaps101[name] = _capture_snapshot(sim)
        diag["seed101_spread"] = snaps101

        sched202 = Path(staging) / "d202.csv"
        generate_demand(sched202, 202, 3600, flow_per_approach=3000, motorbike_ratio=0.85,
                        heavy_ratio=0.015, p_left=0.2, p_right=0.2, p_uturn=DEFAULT_UTURN_RATIO)
        trace202 = {}
        for name in ("full", "ref_uturn"):
            sim = LeVanLuongSimulator(seed=202, demand_file=str(sched202), **PLAN, **VARIANTS[name])
            sim.step(900)
            series = []
            u_cum = l_cum = 0.0
            for k in range(2700):
                sim.step()
                u_cum += sum(DT for v in sim.vehicles
                             if v.maneuver == "uturn" and v.road == v.conn_road and v.speed < 1.0 / 3.6)
                l_cum += sum(DT for v in sim.vehicles
                             if v.maneuver == "left" and v.road == v.conn_road and v.speed < 1.0 / 3.6)
                if (k + 1) % 25 == 0:
                    series.append({
                        "t": round((k + 1) * DT, 1),
                        "u_box_min": round(u_cum / 60.0, 3),
                        "left_box_min": round(l_cum / 60.0, 3),
                        "active": len(sim.vehicles),
                    })
            trace202[name] = series
        diag["seed202_trace"] = trace202

        # Snapshot comparison of junction box lockup: Full vs No-Claim at 3,000 veh/h (seed 202)
        sim_nc = LeVanLuongSimulator(seed=202, demand_file=str(sched202), **PLAN, **VARIANTS["no_claim"])
        sim_nc.step(900)
        best_tick, best_cnt = 1500, -1
        for k in range(1800):
            sim_nc.step()
            cnt = sum(1 for v in sim_nc.vehicles
                      if v.road == v.conn_road and v.maneuver == "left" and v.speed < 1.0 / 3.6)
            if cnt > best_cnt:
                best_cnt = cnt
                best_tick = 900 + k + 1
        box_snaps = {}
        for name in ("full", "no_claim"):
            sim = LeVanLuongSimulator(seed=202, demand_file=str(sched202), **PLAN, **VARIANTS[name])
            sim.step(best_tick)
            box_snaps[name] = _capture_snapshot(sim)
        diag["seed202_box"] = box_snaps

    # 2. Heavy vehicle two-axle tractrix trace during a right turn
    sim_h = LeVanLuongSimulator(seed=3, flow_per_approach=2400, heavy_ratio=0.08, **PLAN)
    traces = {}
    turn_of = {}
    for _ in range(1800):
        sim_h.step()
        for v in sim_h.vehicles:
            if v.kind == "heavy" and v.road == v.conn_road:
                front, rear, _ = sim_h._axles(v)
                body = sim_h._body_polygons(v)[0]
                traces.setdefault(v.creation_id, []).append({
                    "front": [round(front.x, 3), round(front.y, 3)],
                    "rear": [round(rear[0], 3), round(rear[1], 3)],
                    "body": [[round(pt[0], 3), round(pt[1], 3)] for pt in body],
                })
                turn_of[v.creation_id] = (v.maneuver, v.arm)
    best = None
    for vid, tr in traces.items():
        if turn_of[vid][0] == "right" and len(tr) > 20 and (best is None or len(tr) > len(traces[best])):
            best = vid
    if best is None:
        best = max(traces, key=lambda k: len(traces[k]))
    diag["heavy_trace"] = {"vid": best, "maneuver": turn_of[best][0],
                           "arm": turn_of[best][1], "frames": traces[best]}

    (HERE / "exp4_diagnostics.json").write_text(json.dumps(diag), encoding="utf-8")
    print(f"[exp4] done in {time.time()-t0:.1f}s -> exp4_diagnostics.json", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--only", nargs="*", choices=["exp1", "exp2", "exp3", "scaling", "exp4"],
                        default=["exp1", "exp2", "exp3", "exp4"])
    args = parser.parse_args()
    if "exp1" in args.only:
        run_exp1(args.workers)
    if "exp2" in args.only:
        run_exp2(args.workers)
    if "exp3" in args.only:
        run_exp3(args.workers)
    elif "scaling" in args.only:
        run_scaling()
    if "exp4" in args.only:
        run_exp4()


if __name__ == "__main__":
    main()
