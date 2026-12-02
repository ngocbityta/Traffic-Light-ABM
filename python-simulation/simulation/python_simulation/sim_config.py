"""Shared, validated configuration for the Python Le Van Luong simulator."""
import json
from pathlib import Path

DEFAULT_CONFIG = {"junction_model": "negotiation", "yellow": 4.0,
                  "all_red": 0.0, "vehicle_params": {}, "startup_params": {},
                  "min_green": 10.0, "jam_timeout": 120.0,
                  "curve_lat_accel": 3.0, "curve_decel": 2.0, "max_decel": 7.5,
                  # Share of heavy vehicles (trucks, buses) in generated demand.
                  "heavy_ratio": 0.015, "queue_anticipation": True,
                  "dynamic_filtering": True, "reactive_startup": True,
                  # Riders fill the width instead of waiting in single file
                  # (28/11/2026): gap seeking in approach queues, rows of left
                  # turners and of through riders waiting in the junction.
                  "gap_seek": True, "left_rows": True, "through_rows": True,
                  # Share of U-turns in generated demand (29/11/2026); the
                  # GAMA backend and runs saved before it use 0.
                  "p_uturn": 0.2 / 3,
                  # Random U-turn exit lane (30/11/2026): ratio q of the
                  # truncated geometric law over the feasible exit sublanes,
                  # per vehicle type; 0 = always the nearest exit.
                  "uturn_exit_q_moto": 0.5, "uturn_exit_q_car": 0.5,
                  # A left-turn group that holds the gap keeps it against
                  # through vehicles that can still brake; quicker lateral
                  # moves of slow motorbikes (29/11/2026).
                  "group_claim": True, "quick_lateral": True,
                  # A stopping stream keeps a crossing left group's paths
                  # clear; through riders held in the junction spread out to
                  # the kerb; a standing left turner gives up claims it cannot
                  # use (30/11/2026).
                  "left_keep_clear": True, "through_rows_wide": True,
                  "claim_withdraw": True,
                  # Gap seeking of cars (on) and rigid heavy vehicles (opt-in)
                  # (30/11/2026), see four_wheel_gap.py.
                  "gap_seek_car": True, "gap_seek_heavy": False,
                  "gap_seek_junction": False, "lateral_params": {},
                  # Sideways moves inside a heading cone (30/11/2026).
                  "heading_cone": True}
# Signal control and observation zone (27/11/2026). Not in DEFAULT_CONFIG,
# so configurations saved before keep their exact meaning; the simulator
# defaults apply (legacy phase choice every 10 s, no zone counters).
SIGNAL_FIELDS = {"signal_control", "max_green", "ext_step", "countdown_lock",
                 "decision_lead", "observation_zone",
                 # Fixed plan split (30/11/2026); absent = simulator default.
                 "green_lvl", "green_hdt"}
# Knot escape (28/11/2026): seconds a vehicle stands blocked on its connector
# before it steers around the standing body in front; 0 disables it. Not in
# DEFAULT_CONFIG either: the simulator default (5 s) applies when absent.
ALLOWED = (set(DEFAULT_CONFIG) | {"negotiation_params", "guard_teleport", "knot_after"}
           | SIGNAL_FIELDS)


def saved_driving_behavior(config):
    """Restore the behavior switches recorded in a trained policy's environment."""
    if config is not None and not isinstance(config, dict):
        raise ValueError("Saved simulation parameters must be a JSON object")
    config = dict(config or {})
    for name in ("queue_anticipation", "dynamic_filtering", "reactive_startup",
                 "gap_seek", "left_rows", "through_rows", "group_claim",
                 "quick_lateral", "left_keep_clear", "through_rows_wide",
                 "claim_withdraw", "gap_seek_car", "gap_seek_heavy",
                 "gap_seek_junction", "heading_cone"):
        config.setdefault(name, False)
    # Runs saved before U-turns existed (29/11/2026) trained without them.
    config.setdefault("p_uturn", 0.0)
    return config


def load_sim_config(path=None, *, config=None):
    result = {**DEFAULT_CONFIG, "vehicle_params": {}, "startup_params": {}, "lateral_params": {}}
    if path is not None:
        config = json.loads(Path(path).read_text(encoding="utf-8"))
    if config is None:
        return result
    if not isinstance(config, dict):
        raise ValueError("Simulation configuration must be a JSON object")
    if "training_config" in config:
        config = config["training_config"]
    if "simulation_config" in config:
        config = saved_driving_behavior(config["simulation_config"])
    # calibrate_discharge.py emits {best, kwargs, evaluations, history}.
    if "kwargs" in config:
        config = config["kwargs"]
    if not isinstance(config, dict):
        raise ValueError("Simulation parameters must be a JSON object")
    unknown = set(config) - ALLOWED
    if unknown:
        raise ValueError(f"Unknown simulation configuration fields: {sorted(unknown)}")
    result.update(config)
    return result
