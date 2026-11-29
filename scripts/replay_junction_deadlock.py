"""Replay the two observed LVL incidents, optionally with recorded controller actions."""
import argparse
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

SIM = Path(__file__).resolve().parents[1] / "python-simulation" / "simulation"
sys.path.insert(0, str(SIM))
from python_simulation.demand import axis_flows, generate_demand
from python_simulation.python_sim import DT, LeVanLuongSimulator


def pressure_action(sim):
    waiting = {"LVL": 0, "HDT": 0}
    for v in sim.vehicles:
        if v.road == v.in_road and v.speed * 3.6 < 1:
            waiting["LVL" if v.arm in ("NE", "SW") else "HDT"] += 1
    if waiting["LVL"] == waiting["HDT"]:
        action = 2 if sim.phase == "HDT" else 0
    else:
        action = 2 if waiting["HDT"] > waiting["LVL"] else 0
    return action if sim.action_mask()[action] else 2 - action


def replay(args, demand):
    pressure = args.seed == 42000204
    ids = (2580, 2564, 2562, 2593) if pressure else (4273, 4393)
    sha = generate_demand(demand, seed=args.seed, horizon=8000, heavy_ratio=0.03,
                          flow_by_arm=axis_flows(0.9 if pressure else 1.1, 0.1))
    params = {} if args.storage is None else {"wait_storage": args.storage}
    sim = LeVanLuongSimulator(seed=args.seed, demand_file=demand, train_mode=pressure,
                              negotiation_params=params,
                              **({"jam_timeout": 0, "guard_teleport": 0} if args.no_delete else {}))
    actions = json.loads(args.actions.read_text()) if args.actions else {}
    recorded = {}
    longest = {vid: 0.0 for vid in ids}
    stopped = {}
    max_stop = 0
    outcome = {}
    samples = []
    for tick in range(1, 10001):
        if pressure and sim.dqn_waiting_action:
            action = actions[str(tick)] if args.actions and tick <= 8000 else pressure_action(sim)
            sim.set_action(action)
            if tick <= 8000:
                recorded[str(tick)] = action
        sim.step()
        current = {}
        for v in sim.vehicles:
            if v.road == v.conn_road and v.speed < 0.1:
                vid = v.creation_id
                current[vid] = stopped.get(vid, 0) + 1
                max_stop = max(max_stop, current[vid])
                if vid in longest:
                    longest[vid] = max(longest[vid], current[vid] * DT)
        stopped = current
        for vid, reason in sim.removed_this_tick.items():
            outcome[vid] = reason
        if tick % 25 == 0 and any(vid in current for vid in ids):
            decisions = sim._negotiation.negotiator.last_decisions
            samples.append({"tick": tick, "phase": sim.phase,
                            "waits": [(d.second, d.first, d.reason) for d in decisions
                                      if int(d.second) in ids]})
        if tick == 8000:
            at_horizon = sim.snapshot()
        if tick >= 8000 and not sim.vehicles:
            break
    return {"seed": args.seed, "demand_sha256": sha, "storage": args.storage,
            "disable_removal": args.no_delete, "horizon": at_horizon, "final_tick": tick,
            "created": sim.created, "passed": sim.passed, "remaining": len(sim.vehicles),
            "removed": outcome, "unresolved": sim.body_guard_unresolved,
            "longest_standstill_s": round(max_stop * DT, 1),
            "tracked_standstill_s": {k: round(v, 1) for k,v in longest.items()},
            "controller_actions": recorded, "wait_samples": samples}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seed", type=int, choices=(42000204, 42000303))
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--storage", type=int)
    parser.add_argument("--actions", type=Path, help="JSON mapping controller decision ticks to actions")
    parser.add_argument("--no-delete", action="store_true")
    args = parser.parse_args()
    with TemporaryDirectory() as work:
        result = replay(args, Path(work) / "demand.csv")
    args.output.write_text(json.dumps(result, indent=2) + "\n")
