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
                  # U-turn phase 2 creeps between hold positions and encroaches
                  # on the opposing stream after a short wait (04/12/2026);
                  # runs saved before it keep the wait line and whole-path rule.
                  "uturn_creep": True,
                  # A U-turner held at its first hold point on green moves to
                  # the next exit option nearer the median (cars: swing
                  # connectors) and steers back to its wanted lane after the
                  # turn (04/12/2026); runs saved before it do not retarget.
                  # Off by default (04/12/2026): it made the probes worse.
                  "uturn_retarget": False,
                  # A U-turner takes the zones one by one on green, creeps at
                  # 1 m/s towards the first blocked one and claims the lane
                  # from a through vehicle or right turner that can still stop
                  # (05/12/2026). On by default since 05/12/2026 (the owner's
                  # choice, 7,180-tick probes, seeds 1, 3, 5, 6 at 3,000 veh/h,
                  # against the forcing of right turners on the same code:
                  # 18,355 vehicles passed against 18,334, worst U-turner stand
                  # on the green stop line 27 against 67 s, long box stands 89
                  # against 121; left turners held 5 s or more by a standing
                  # U-turner 38 against 18, hard brakes 564 against 488).
                  # The option that lets a standing left motorbike ride around a
                  # standing U-turner (``NegotiationParams.uturn_left_shift``)
                  # is off: the probes made it worse.
                  # Runs saved before it keep the old behavior
                  # (``saved_driving_behavior``).
                  "uturn_creep_claim": True,
                  # Gap seeking of cars (on) and rigid heavy vehicles (opt-in)
                  # (30/11/2026), see four_wheel_gap.py.
                  "gap_seek_car": True, "gap_seek_heavy": False,
                  "gap_seek_junction": False, "lateral_params": {},
                  # Sideways moves inside a heading cone (30/11/2026).
                  "heading_cone": True,
                  # Curve kinematics (04/12/2026): path scale of a connector
                  # without the [0.5, 1.6] clamp (U-turners ran up to 3x their
                  # speed), speed cap of U-turn and right-turn connectors from
                  # the local curvature; runs saved before it keep the old
                  # behavior.
                  "curve_kinematics_fix": True,
                  # Only a standing rider walks the bike sideways (04/12/2026).
                  # Off by default: the shuffle at every speed matches the
                  # turning of slow riders in field data.
                  "moto_shuffle_standing_only": False,
                  # A vehicle that stands before its stop line when the yellow
                  # starts stays there (05/12/2026). Off: a rider or U-turner
                  # that waits at the line on green and clears on the yellow is
                  # observed behavior; the narrow fix is ``yellow_go_lapse``.
                  "yellow_standing_stop": False,
                  # A "go" of the yellow lapses at the opposing green: a vehicle
                  # past its stop point whose nose is still before the line,
                  # held through the yellow, used to cross in the other green
                  # (car #215, seed 1, tick 1808); runs saved before it keep
                  # the old behavior (05/12/2026).
                  "yellow_go_lapse": True,
                  # Round 8 (07/12/2026, seed 6, 3,000 veh/h). ``apart_symmetric``:
                  # the "apart in the plane" test of the diverge rule no longer
                  # depends on the order of the two vehicles (SE U-turn car 1526
                  # frozen behind left car 1646 at tick 2626).
                  # ``diverge_ring_release``: a wait ring through a diverge hold
                  # (invisible to the cycle breakers) is released after 8 s.
                  # Runs saved before them keep the old behavior
                  # (``saved_driving_behavior``).
                  "apart_symmetric": True, "diverge_ring_release": True,
                  # Round 9 (07/12/2026, seed 6 case 2). ``blocked_holder``: the
                  # order of a pair no longer favours a vehicle that stands blocked
                  # (body or standing vehicle in a zone ahead) over one that can go
                  # (SE U-turn 2447 stood ~75 s behind NW leftovers that were
                  # blocked themselves). ``inside_commit``: a minor standing with
                  # its body in a through vehicle's zone is committed. Runs saved
                  # before them keep the old behavior (``saved_driving_behavior``).
                  "blocked_holder": True, "inside_commit": True}
# Signal control and observation zone (27/11/2026). Not in DEFAULT_CONFIG,
# so configurations saved before keep their exact meaning; the simulator
# defaults apply (legacy phase choice every 10 s, no zone counters).
SIGNAL_FIELDS = {"signal_control", "max_green", "ext_step", "countdown_lock",
                 "decision_lead", "observation_zone",
                 # Fixed plan split (30/11/2026); absent = simulator default.
                 "green_lvl", "green_hdt", "signal_plan", "split_hdt_timing"}
# Knot escape (28/11/2026): seconds a vehicle stands blocked on its connector
# before it steers around the standing body in front; 0 disables it. Not in
# DEFAULT_CONFIG either: the simulator default (5 s) applies when absent.
# Speed limit inside the box (17/12/2026); absent = simulator default (40 km/h).
ALLOWED = (set(DEFAULT_CONFIG) | {"negotiation_params", "guard_teleport", "knot_after",
                                  "junction_speed_kmh", "junction_speed_hdt_kmh"}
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
                 "gap_seek_junction", "heading_cone", "uturn_creep",
                 "uturn_retarget", "uturn_creep_claim", "curve_kinematics_fix",
                 "moto_shuffle_standing_only", "yellow_standing_stop",
                 "yellow_go_lapse", "apart_symmetric", "diverge_ring_release",
                 "blocked_holder", "inside_commit"):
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
