"""Shared, validated configuration for the Python Le Van Luong simulator."""
import json
from pathlib import Path

DEFAULT_CONFIG = {"junction_model": "negotiation", "yellow": 4.0,
                  "all_red": 0.0, "vehicle_params": {}, "startup_params": {},
                  "min_green": 10.0, "jam_timeout": 120.0,
                  "curve_lat_accel": 3.0, "curve_decel": 2.0, "max_decel": 7.5,
                  # Share of heavy vehicles (trucks, buses) in generated demand.
                  "heavy_ratio": 0.03,
                  # Share of U-turns in generated demand (29/11/2026); the
                  # GAMA backend and runs saved before it use 0.
                  "p_uturn": 0.03}
# Signal control and observation zone (27/11/2026). Not in DEFAULT_CONFIG,
# so configurations saved before keep their exact meaning; the simulator
# defaults apply (legacy phase choice every 10 s, no zone counters).
SIGNAL_FIELDS = {"signal_control", "max_green", "ext_step", "countdown_lock",
                 "decision_lead", "observation_zone"}
ALLOWED = set(DEFAULT_CONFIG) | {"negotiation_params"} | SIGNAL_FIELDS


def load_sim_config(path=None, *, config=None):
    result = {**DEFAULT_CONFIG, "vehicle_params": {}, "startup_params": {}}
    if path is not None:
        config = json.loads(Path(path).read_text(encoding="utf-8"))
    if config is None:
        return result
    if not isinstance(config, dict):
        raise ValueError("Simulation configuration must be a JSON object")
    if "training_config" in config:
        config = config["training_config"]
    if "simulation_config" in config:
        config = config["simulation_config"]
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
