"""Lock Z6 (v2g04_0) strictly on NEW Hour 1, run held-out NEW Hour 2 (seeds 101..104)
for Z4_on_v2, Z5_on_v2, and Z6, save all 7 Z6 seed-101 .npz trajectories, and run the
complete safety, stress, numerical, and paired-ablation verification suite.
"""
import ctypes
import json
import multiprocessing as mp
import os
import subprocess
import sys
import time
from pathlib import Path
import numpy as np

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
sys.path.insert(0, str(WORK))
import common_v2 as CM2  # noqa: E402
import bai_so_lieu as BL  # noqa: E402
import chi_so_nhin as CS  # noqa: E402
import mo_phong as MP  # noqa: E402

_LIB = None
_TV = None


def _init_luon(lib_path):
    global _LIB, _TV
    _LIB = ctypes.CDLL(str(lib_path))
    _LIB.ten_tham_so.restype = ctypes.c_char_p
    _LIB.chay.restype = ctypes.c_int
    _LIB.ten = _LIB.ten_tham_so().decode().split()
    _TV = MP.duong_mau()


def _run_luon_job(args):
    ts, clip, seed, save_traj_dir, demand_factor = args
    kb = CM2.kich_ban_v2(clip, seed, nhan=demand_factor)
    t0 = time.time()
    out, bx, st, rc = MP.chay(kb, _TV, ts, seed, _LIB)
    st = [float(z) for z in st]
    traj_path = None
    if save_traj_dir:
        Path(save_traj_dir).mkdir(parents=True, exist_ok=True)
        traj_path = str(Path(save_traj_dir) / f"{clip}_{seed}.npz")
        np.savez_compressed(
            traj_path,
            out=out[:, :7].astype(np.float32),
            **{k: np.asarray(z) for k, z in bx.items()},
            t0=kb["t0"],
            dai=kb["dai"],
        )
    raw = None
    if rc == 0 and demand_factor == 1.0:
        raw = CM2.measure_luon(out, bx, kb)
        raw["phu"] = dict(
            L=float(kb["dai"]),
            t_ket=None,
            audit=dict(
                contacts=0, removed=st[3], vehicle_steps=st[0], steps=st[0],
                cham=st[1], manh=st[2], lau=st[6],
                dungtb=st[5] / max(1.0, float(kb["tend"])),
            ),
            vong=st[13],
            phut=float(kb["tend"]) / 60.0,
        )
    return dict(
        clip=clip, seed=seed, rc=rc, removed=st[3], lau=st[6],
        vsteps=st[0], cham=st[1], manh=st[2], vong=st[13],
        wall=round(time.time() - t0, 1), traj_path=traj_path, raw=raw,
    )


def run_batch(lib_path, ts, clips, seeds, workers=6, save_traj_dir=None, demand_factor=1.0):
    jobs = [(ts, c, s, save_traj_dir if (save_traj_dir and s == seeds[0]) else None, demand_factor) for s in seeds for c in clips]
    with mp.get_context("fork").Pool(workers, initializer=_init_luon, initargs=(lib_path,), maxtasksperchild=2) as pool:
        return pool.map(_run_luon_job, jobs)


def check_contacts(npz_path, kiem_lib):
    K = ctypes.CDLL(str(kiem_lib))
    K.kiem.restype = None
    z = np.load(npz_path)
    o = z["out"].astype(float)
    c = z["cls"][o[:, 1].astype(int)].astype(np.int32)
    t = np.round(o[:, 0] * 10).astype(int)
    assert (np.diff(t) >= 0).all(), "timestamps not sorted"
    off = np.r_[0, np.flatnonzero(np.diff(t)) + 1, len(t)].astype(np.int64)
    P = lambda a, ty: np.ascontiguousarray(a).ctypes.data_as(ctypes.POINTER(ty))
    ra = np.zeros(4)
    x, y, h = (np.ascontiguousarray(o[:, k]) for k in (2, 3, 4))
    K.kiem(
        ctypes.c_long(len(off) - 1), P(off, ctypes.c_long),
        P(x, ctypes.c_double), P(y, ctypes.c_double), P(h, ctypes.c_double),
        P(c, ctypes.c_int), P(ra, ctypes.c_double),
    )
    return dict(
        file=Path(npz_path).name, frames=int(len(off) - 1),
        min_gap_mm=round(float(ra[0] * 1000), 2),
        pairs=int(ra[1]), near=int(ra[2]), contacts=int(ra[3]),
    )


def build_patched_libs():
    bin_dir = WORK / "bin"
    src = bin_dir / "luon_v2.c"
    out = {}
    for name, patch_file in (("reverse", "reverse_order.patch"), ("halfstep", "half_step.patch")):
        c_out = bin_dir / f"luon_v2_{name}.c"
        lib_out = bin_dir / f"luon_v2_{name}.dylib"
        if not lib_out.exists():
            subprocess.run(["patch", "-s", "-o", str(c_out), str(src), str(CM2.BASE / "run/checks" / patch_file)], check=True)
            subprocess.run(["gcc", "-O3", "-march=native", "-ffast-math", "-shared", "-fPIC", "-o", str(lib_out), str(c_out), "-lm"], check=True)
        out[name] = lib_out
    return out


def luon_audit(raws, locks=0, removed=None):
    auds = [r["phu"]["audit"] for r in raws if r and "phu" in r and "audit" in r["phu"]]
    return dict(
        locks=locks,
        removed=sum(a["removed"] for a in auds) if removed is None else removed,
        max_lau=round(max((a["lau"] for a in auds), default=0.0), 2),
        vsteps=int(sum(a["vehicle_steps"] for a in auds)),
        cham=int(sum(a["cham"] for a in auds)),
        manh=int(sum(a["manh"] for a in auds)),
        vong_per_h=round(float(np.mean([r["phu"]["vong"] / (r["phu"]["L"] / 3600.0) for r in raws if r and "phu" in r])), 2) if raws else None,
    )


def main():
    workers = 6
    out_dir = WORK / "final_v2"
    raw_dir = out_dir / "raw"
    traj_dir = out_dir / "traj/Z6"
    raw_dir.mkdir(parents=True, exist_ok=True)
    traj_dir.mkdir(parents=True, exist_ok=True)

    conf_h1 = json.loads((WORK / "runs_luon_v2" / "confirm_h1.json").read_text())
    fresh_h1 = json.loads((WORK / "runs_luon_v2" / "confirm_h1_fresh.json").read_text())
    by_conf = {r["id"]: r for r in conf_h1}
    by_fresh = {r["id"]: r for r in fresh_h1}

    z6_id = "v2g04_0"
    z6_ts = by_fresh[z6_id]["ts"]
    z5_ts = by_fresh["Z5_on_v2"]["ts"]
    z4_ts = by_conf["Z4_on_v2"]["ts"]

    locked = {
        "locked_id": z6_id,
        "locked_strictly_on": "NEW Hour 1 (12h30_12h50, 12h50_13h10, 13h10_13h30), seeds 101..104 & 201..204 (24 clips), zero Hour-2 data seen",
        "ts": z6_ts,
        "h1_101_104": by_conf[z6_id]["summary"],
        "h1_201_204": by_fresh[z6_id]["fresh"],
        "h1_all8": by_fresh[z6_id]["all8"],
        "runner_up_v2g10_0": {
            "h1_101_104": by_conf["v2g10_0"]["summary"],
            "h1_201_204": by_fresh["v2g10_0"]["fresh"],
            "h1_all8": by_fresh["v2g10_0"]["all8"],
        },
    }
    (WORK / "locked_Z6_h1.json").write_text(json.dumps(locked, indent=2))
    print(f"=== Locked Z6 = {z6_id} strictly on NEW Hour 1 (all8: 31/31, j31={locked['h1_all8']['j31']}, max_r={locked['h1_all8']['max_r']}, obj={locked['h1_all8']['obj']}) ===", flush=True)

    lib_main = WORK / "bin/luon_v2.dylib"
    kiem_lib = WORK / "bin/kiem_cham.dylib"
    seeds4 = (101, 102, 103, 104)
    seeds_fresh = (201, 202, 203, 204)

    report = dict(z6_id=z6_id, h1={}, h1_fresh={}, h1_all8={}, h2={}, checks={}, ablations={})

    print("=== 1. Cached H1 (101..104, 201..204, all8) ===", flush=True)
    for label, cid, has_fresh in (("Z4_on_v2", "Z4_on_v2", False), ("Z5_on_v2", "Z5_on_v2", True), ("Z6", z6_id, True)):
        r1 = [CM2.load_json_gz(WORK / "runs_luon_v2/confirm_h1" / f"{cid}_{c}_{s}.tho.json.gz") for s in seeds4 for c in CM2.HOUR1]
        m1, _, s1 = CM2.evaluate(r1, hour=1)
        report["h1"][label] = dict(metrics=m1, summary=s1, audit=luon_audit(r1))
        print(f"H1 (101-104) {label:10s}: {s1['n_pass']}/31 j31={s1['j31']:.4f} max_r={s1['max_r']:.3f} failed={s1['failed']}", flush=True)
        if has_fresh:
            r1f = [CM2.load_json_gz(WORK / "runs_luon_v2/confirm_h1_fresh" / f"{cid}_{c}_{s}.tho.json.gz") for s in seeds_fresh for c in CM2.HOUR1]
            m1f, _, s1f = CM2.evaluate(r1f, hour=1)
            m8, _, s8 = CM2.evaluate(r1 + r1f, hour=1)
            report["h1_fresh"][label] = dict(metrics=m1f, summary=s1f, audit=luon_audit(r1f))
            report["h1_all8"][label] = dict(metrics=m8, summary=s8, audit=luon_audit(r1 + r1f))
            print(f"H1 (201-204) {label:10s}: {s1f['n_pass']}/31 j31={s1f['j31']:.4f} max_r={s1f['max_r']:.3f} failed={s1f['failed']}", flush=True)
            print(f"H1 (all8)    {label:10s}: {s8['n_pass']}/31 j31={s8['j31']:.4f} max_r={s8['max_r']:.3f} failed={s8['failed']}", flush=True)

    print("\n=== 2. Saving Z6 H1 seed-101 .npz trajectories ===", flush=True)
    rr_z6_h1s101 = run_batch(lib_main, z6_ts, CM2.HOUR1, (101,), 3, save_traj_dir=str(traj_dir))
    for r in rr_z6_h1s101:
        print(f"  [Z6 H1 s101] {r['clip']} rc={r['rc']} rem={r['removed']} lau={r['lau']:.1f}s ({r['wall']}s)", flush=True)

    print("\n=== 3. Held-out NEW Hour 2 (seeds 101..104) ===", flush=True)
    for label, ts, save_dir in (("Z4_on_v2", z4_ts, None), ("Z5_on_v2", z5_ts, None), ("Z6", z6_ts, str(traj_dir))):
        rr = run_batch(lib_main, ts, CM2.HOUR2, seeds4, workers, save_traj_dir=save_dir)
        locks = sum(1 for r in rr if r["rc"] != 0)
        rem = sum(r["removed"] for r in rr)
        raws = []
        for r in rr:
            if r["raw"] is not None:
                CM2.save_json_gz(raw_dir / f"{label}_{r['clip']}_{r['seed']}.tho.json.gz", r["raw"])
                raws.append(r["raw"])
        m2, _, s2 = CM2.evaluate(raws, hour=2)
        report["h2"][label] = dict(metrics=m2, summary=s2, audit=luon_audit(raws, locks=locks, removed=rem))
        print(f"H2 (101-104) {label:10s}: {s2['n_pass']}/31 j31={s2['j31']:.4f} max_r={s2['max_r']:.3f} locks={locks} rem={rem} failed={s2['failed']}", flush=True)
        # Per-seed breakdown for Z6
        if label == "Z6":
            per_seed = {}
            for s in seeds4:
                rs = [r["raw"] for r in rr if r["seed"] == s and r["raw"] is not None]
                _, _, ss = CM2.evaluate(rs, hour=2)
                per_seed[str(s)] = dict(n_pass=ss["n_pass"], j31=ss["j31"], max_r=ss["max_r"], failed=ss["failed"])
            report["checks"]["z6_h2_per_seed"] = per_seed
            print(f"  Z6 H2 per-seed: {per_seed}", flush=True)

    # Also per-seed breakdown for Z6 H1 (all 8 seeds)
    per_seed_h1 = {}
    for s in seeds4 + seeds_fresh:
        sub = "confirm_h1" if s in seeds4 else "confirm_h1_fresh"
        rs = [CM2.load_json_gz(WORK / f"runs_luon_v2/{sub}/{z6_id}_{c}_{s}.tho.json.gz") for c in CM2.HOUR1]
        _, _, ss = CM2.evaluate(rs, hour=1)
        per_seed_h1[str(s)] = dict(n_pass=ss["n_pass"], j31=ss["j31"], max_r=ss["max_r"], failed=ss["failed"])
    report["checks"]["z6_h1_per_seed"] = per_seed_h1
    print(f"  Z6 H1 per-seed: {per_seed_h1}", flush=True)

    print("\n=== 4. Independent kiem_cham body non-contact check (all 7 Z6 clips, seed 101) ===", flush=True)
    kc = []
    for clip in CM2.HOUR1 + CM2.HOUR2:
        res = check_contacts(traj_dir / f"{clip}_101.npz", kiem_lib)
        kc.append(res)
        print(f"  [KIEM] {res}", flush=True)
    report["checks"]["kiem_cham"] = dict(
        files=kc,
        total_pairs=sum(x["pairs"] for x in kc),
        total_contacts=sum(x["contacts"] for x in kc),
        min_gap_mm=min(x["min_gap_mm"] for x in kc),
    )

    print("\n=== 5. +25% overload stress test (Z6, NEW H1, seeds 101..102) ===", flush=True)
    rr_ov = run_batch(lib_main, z6_ts, CM2.HOUR1, (101, 102), workers, demand_factor=1.25)
    report["checks"]["overload_125"] = [
        dict(clip=r["clip"], seed=r["seed"], rc=r["rc"], removed=r["removed"], lau=round(r["lau"], 2))
        for r in rr_ov
    ]
    print(f"  [+25%] {report['checks']['overload_125']}", flush=True)

    print("\n=== 6. Reverse update order & half time-step (dt=0.05s) on NEW H1 s101 ===", flush=True)
    patched = build_patched_libs()
    for mode, lib_p in patched.items():
        rr = run_batch(lib_p, z6_ts, CM2.HOUR1, (101,), 3)
        locks = sum(1 for r in rr if r["rc"] != 0)
        rem = sum(r["removed"] for r in rr)
        raws = [r["raw"] for r in rr if r["raw"] is not None]
        mm, _, ss = CM2.evaluate(raws, hour=1)
        report["checks"][mode] = dict(
            locks=locks, removed=rem, standing_s=round(float(mm["trai_dung_s"]), 3),
            med_L=round(float(mm["med_LVL_L"]), 3), med_T=round(float(mm["med_LVL_T"]), 3), summary=ss,
        )
        print(f"  [{mode:8s}] pass={ss['n_pass']}/31 locks={locks} rem={rem} standing={mm['trai_dung_s']:.2f}s med_L={mm['med_LVL_L']:.2f}s med_T={mm['med_LVL_T']:.2f}s", flush=True)

    print("\n=== 7. Paired Z6 behavioral ablations (NEW H1 seeds 101..102; strict & beta0=0 also H2 101..102) ===", flush=True)
    base_h1 = [CM2.load_json_gz(WORK / f"runs_luon_v2/confirm_h1/{z6_id}_{c}_{s}.tho.json.gz") for s in (101, 102) for c in CM2.HOUR1]
    base_h2 = [CM2.load_json_gz(raw_dir / f"Z6_{c}_{s}.tho.json.gz") for s in (101, 102) for c in CM2.HOUR2]
    mb1, _, sb1 = CM2.evaluate(base_h1, hour=1)
    mb2, _, sb2 = CM2.evaluate(base_h2, hour=2)
    report["ablations"]["base_h1_101_102"] = dict(pass_31=sb1["n_pass"], j31=sb1["j31"], standing=mb1["trai_dung_s"], med_L=mb1["med_LVL_L"], med_T=mb1["med_LVL_T"], ton=mb1["ton"])
    report["ablations"]["base_h2_101_102"] = dict(pass_31=sb2["n_pass"], j31=sb2["j31"], standing=mb2["trai_dung_s"], med_L=mb2["med_LVL_L"], med_T=mb2["med_LVL_T"], ton=mb2["ton"])

    ablation_specs = [
        ("strict_h1", 1, dict(z6_ts, STRICT=1.0, VAOD=0.0)),
        ("strict_h2", 2, dict(z6_ts, STRICT=1.0, VAOD=0.0)),
        ("beta0_zero_h1", 1, dict(z6_ts, DB0=2.40)),
        ("beta0_zero_h2", 2, dict(z6_ts, DB0=2.40)),
        ("noweave_h1", 1, dict(z6_ts, NOSIDE=1.0)),
        ("nogroup_h1", 1, dict(z6_ts, KGR=0.0)),
        ("nokeep_h1", 1, dict(z6_ts, GIU=0.0)),
        ("noclear_h1", 1, dict(z6_ts, TDUNG=0.0)),
        ("nowave_h1", 1, dict(z6_ts, RHW=0.0, RHI=0.0, RHJ=0.0)),
    ]
    for name, hour, ts_mod in ablation_specs:
        clips = CM2.HOUR1 if hour == 1 else CM2.HOUR2
        rr = run_batch(lib_main, ts_mod, clips, (101, 102), workers)
        locks = sum(1 for r in rr if r["rc"] != 0)
        rem = sum(r["removed"] for r in rr)
        raws = [r["raw"] for r in rr if r["raw"] is not None]
        if raws:
            mm, _, ss = CM2.evaluate(raws, hour=hour)
            rec = dict(
                n_runs=len(rr), completed=len(raws), locks=locks, removed=rem,
                pass_31=ss["n_pass"], j31=ss["j31"], max_r=ss["max_r"], failed=ss["failed"],
                standing=round(float(mm["trai_dung_s"]), 3),
                med_L=round(float(mm["med_LVL_L"]), 3),
                med_T=round(float(mm["med_LVL_T"]), 3),
                ton=round(float(mm["ton"]), 3) if mm.get("ton") is not None else None,
                q_NW=round(float(mm["q_NW"]), 1) if mm.get("q_NW") is not None else None,
                nguong=round(float(mm["nguong"]), 3) if mm.get("nguong") is not None else None,
            )
        else:
            rec = dict(n_runs=len(rr), completed=0, locks=locks, removed=rem)
        report["ablations"][name] = rec
        print(f"  [ABL {name:14s}] {rec}", flush=True)

    (out_dir / "summary_v2.json").write_text(json.dumps(report, indent=1))
    print("\nSaved ->", out_dir / "summary_v2.json", flush=True)


if __name__ == "__main__":
    main()
