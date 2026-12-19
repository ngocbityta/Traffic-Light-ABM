"""Paired request schedule for the Le Van Luong GAMA and Python models."""

import csv
import hashlib
import math
import random
from pathlib import Path

from .python_sim import (ARMS, DEFAULT_HEAVY_RATIO, DEFAULT_UTURN_RATIO,
                         DEFAULT_VEHICLE_PARAMS, DT,
                         VEHICLE_KINDS, kind_from_draw, occupied_sublanes,
                         road_lengths, traffic_sublanes, turn_lane_bounds, vehicle_kind)

# Sublanes occupied by each vehicle type at its default width.
OCCUPIED = {kind: occupied_sublanes(DEFAULT_VEHICLE_PARAMS[kind]["width"])
            for kind in VEHICLE_KINDS}


def normalize_requested_lane(roads, arm, is_car, turn, lane):
    """Return the model's shared initial lane for a physically valid request.

    Demand files retain the requested lane. Both backends must apply this same
    turn-corridor rule when creating the vehicle. ``is_car`` is the legacy car
    flag (bool) or a vehicle type name ("motorbike", "car", "heavy").
    Turn codes: 0 left, 1 right, 2 through, 3 U-turn (Python model only; it
    queues in the left-turn corridor and the simulator narrows the lane).
    """
    if (arm not in ARMS or turn not in (0, 1, 2, 3) or
            not isinstance(is_car, (bool, str)) or
            (isinstance(is_car, str) and is_car not in VEHICLE_KINDS)):
        raise ValueError("Invalid arm, vehicle type, or turn")
    road = roads[f"{arm}_in"]
    kind = vehicle_kind(is_car)
    occupied = OCCUPIED[kind]
    lanes = traffic_sublanes(road, kind)
    maximum = lanes - occupied
    original_max = road.get("physical_num_lanes", road["num_lanes"]) - occupied
    if (isinstance(lane, bool) or not isinstance(lane, int) or maximum < 0
            or not 0 <= lane <= original_max):
        raise ValueError(f"Invalid requested lane {lane!r} for {arm} (valid: 0..{original_max})")
    # A historical file may name a physically valid lane now reserved for
    # BRT. Keep the original CSV value, but map it to mixed traffic at spawn.
    lane = min(lane, maximum)
    if turn == 2:
        return lane
    minimum, maximum = turn_lane_bounds(lanes, occupied,
                                        ("left", "right", "through", "uturn")[turn])
    return min(max(lane, minimum), maximum)


def read_demand(path, roads=None):
    """Read and validate the six-column paired demand format.

    The third column is the vehicle type: 0 motorbike, 1 car, 2 heavy vehicle
    (files written before heavy vehicles existed only hold 0 and 1). The fifth
    is the turn: 0 left, 1 right, 2 through, 3 U-turn (since 29/11/2026).
    """
    roads = road_lengths() if roads is None else roads
    rows = []
    previous = None
    with Path(path).open(newline="", encoding="utf-8") as stream:
        for line_number, raw in enumerate(csv.reader(stream), 1):
            if not raw:
                continue
            if len(raw) != 6:
                raise ValueError(f"Demand line {line_number}: expected 6 columns, got {len(raw)}")
            try:
                cycle, origin, car = int(raw[0]), int(raw[1]), int(raw[2])
                speed, turn, lane = float(raw[3]), int(raw[4]), int(raw[5])
            except (TypeError, ValueError) as exc:
                raise ValueError(f"Demand line {line_number}: invalid numeric field") from exc
            if cycle < 1 or not 0 <= origin < len(ARMS) or not 0 <= car < len(VEHICLE_KINDS):
                raise ValueError(f"Demand line {line_number}: invalid cycle, arm, or vehicle type")
            if not math.isfinite(speed) or speed <= 0 or turn not in (0, 1, 2, 3):
                raise ValueError(f"Demand line {line_number}: speed must be finite and positive; turn must be 0..3")
            arm = ARMS[origin]
            try:
                normalize_requested_lane(roads, arm, VEHICLE_KINDS[car], turn, lane)
            except ValueError as exc:
                raise ValueError(f"Demand line {line_number}: {exc}") from exc
            order = (cycle, origin)
            if previous is not None and order < previous:
                raise ValueError(f"Demand line {line_number}: rows must be ordered by cycle and arm")
            previous = order
            rows.append((cycle, origin, car, speed, turn, lane))
    return rows


BASE_FLOW = 2400.0          # vehicles/h per approach at 100 % demand
BUSY_AXIS = ("NW", "SE")    # Hoang Dao Thuy: the busier axis when unbalanced


def axis_flows(scale=1.0, imbalance=0.0, base_flow=BASE_FLOW, busy_axis=BUSY_AXIS):
    """Flow (vehicles/h) of every arm for a demand level.

    ``scale`` multiplies the mean flow of the four arms (1.0 = ``base_flow``);
    each arm of ``busy_axis`` carries ``1 + imbalance`` times the flow of each
    arm of the other axis, the mean staying ``scale * base_flow``.
    """
    if not (math.isfinite(scale) and math.isfinite(imbalance) and scale >= 0 and imbalance >= 0):
        raise ValueError("Invalid demand level")
    mean = base_flow * scale
    quiet = 2.0 * mean / (2.0 + imbalance)
    busy = quiet * (1.0 + imbalance)
    return {arm: (busy if arm in busy_axis else quiet) for arm in ARMS}


def sample_demand_level(seed, scale_min=1.0, scale_max=1.0, imbalance_max=0.0):
    """``(scale, imbalance)`` of one episode, uniform in the given ranges and
    fixed by the episode seed (its own stream: the arrivals keep ``seed``)."""
    if not (0 <= scale_min <= scale_max and imbalance_max >= 0):
        raise ValueError("Invalid demand level ranges")
    rng = random.Random(f"demand-level:{int(seed)}")
    scale = scale_min + (scale_max - scale_min) * rng.random()
    imbalance = imbalance_max * rng.random()
    return scale, imbalance


def generate_demand(path, seed, horizon, flow_per_approach=2400.0,
                    motorbike_ratio=0.85, p_left=0.2, p_right=0.2,
                    heavy_ratio=DEFAULT_HEAVY_RATIO, flow_by_arm=None,
                    p_uturn=DEFAULT_UTURN_RATIO):
    """CSV rows: cycle, arm, vehicle type, speed in km/h, turn, initial lane.

    Vehicle type: 0 motorbike, 1 car, 2 heavy vehicle (truck or bus). Turn:
    0 left, 1 right, 2 through, 3 U-turn. Pass ``heavy_ratio=0`` and
    ``p_uturn=0`` for the demand the GAMA model replays (it has neither).
    U-turns take a band of the turn draw, so ``p_uturn=0`` gives exactly the
    rows of the three-movement generator.
    ``flow_by_arm`` ({arm: vehicles/h}) replaces ``flow_per_approach`` arm by
    arm (see ``axis_flows``); the random stream is the same either way.
    """
    params = (flow_per_approach, motorbike_ratio, p_left, p_right, heavy_ratio, p_uturn)
    if (isinstance(horizon, bool) or not isinstance(horizon, int) or horizon < 0 or
            any(not math.isfinite(x) for x in params) or
            flow_per_approach < 0 or not 0 <= motorbike_ratio <= 1 or
            not 0 <= heavy_ratio <= 1 or motorbike_ratio + heavy_ratio > 1 + 1e-12 or
            p_left < 0 or p_right < 0 or p_uturn < 0 or p_left + p_right + p_uturn > 1):
        raise ValueError("Invalid demand parameters")
    if flow_by_arm is not None and (set(flow_by_arm) != set(ARMS) or any(
            not math.isfinite(flow_by_arm[arm]) or flow_by_arm[arm] < 0 for arm in ARMS)):
        raise ValueError("flow_by_arm needs a finite, non-negative flow for every arm")
    roads = road_lengths()
    rng = random.Random(seed)
    rows = []
    flows = [flow_per_approach if flow_by_arm is None else flow_by_arm[arm] for arm in ARMS]
    probabilities = [flow / 3600.0 * DT for flow in flows]
    if not all(0 <= probability <= 1 for probability in probabilities):
        raise ValueError("Arrival probability must be between zero and one")
    for cycle in range(1, horizon + 1):
        for origin, arm in enumerate(ARMS):
            if rng.random() >= probabilities[origin]:
                continue
            draw = rng.random()
            turn = (0 if draw < p_left else 1 if draw < p_left + p_right else
                    3 if draw < p_left + p_right + p_uturn else 2)
            kind = kind_from_draw(rng.random(), motorbike_ratio, heavy_ratio)
            occupied = OCCUPIED[kind]
            turn_name = ("left", "right", "through", "uturn")[turn]
            lanes = traffic_sublanes(roads[f"{arm}_in"], kind)
            minimum, maximum = ((0, lanes - occupied) if turn_name == "through"
                                else turn_lane_bounds(lanes, occupied, turn_name))
            lane = rng.randrange(minimum, maximum + 1)
            kind_params = DEFAULT_VEHICLE_PARAMS[kind]
            speed = max(1.0, rng.gauss(kind_params["speed_mean"], kind_params["speed_sd"]))
            rows.append((cycle, origin, VEHICLE_KINDS.index(kind), speed, turn, lane))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        csv.writer(stream).writerows(rows)
    read_demand(path, roads)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def demand_parameters(path):
    return [{"name": "demand_file_path", "type": "string",
             "value": str(Path(path).resolve())}]
