"""The observed Le Van Luong - Hoang Dao Thuy scenario, in one place.

The calibration and validation runs and
the observer (``scripts/lvl_observer_server.py``) both build their simulator
from this module, so that what is watched is what is measured:

* ``load_inputs``      flows, class shares, turning shares and signal plan of
                       one hour of video (``includes/observed_inputs.json``);
* ``load_parameters``  the behavioural parameter set (key ``best`` of
                       ``includes/calibration.json``);
* ``simulator_kwargs`` the constructor arguments of that parameter set;
* ``write_demand``     the arrival schedule;
* ``build``            the simulator;
* ``LineCounter``      counts and traversal times at the counting lines of the
                       video (middle of the pedestrian crossing of every arm);
* ``RunAudit``         physical checks of a run: contacts, removals, hard stops,
                       red running, standing times, locks.
"""
import collections
import csv
import json
import math
import random
from pathlib import Path

from .demand import OCCUPIED, read_demand
from .python_sim import (ARMS, BEHAVIOR_FIELDS, DEFAULT_SPLIT_HDT_TIMING,
                         DEFAULT_VEHICLE_PARAMS, DT, VEHICLE_KINDS,
                         LeVanLuongSimulator, road_lengths, traffic_sublanes, turn_lane_bounds)
from .vehicle_geometry import polygons_overlap

PACKAGE = Path(__file__).resolve().parent
REPO = PACKAGE.parents[2]
INPUTS_FILE = PACKAGE / "includes" / "observed_inputs.json"
PARAMETERS_FILE = PACKAGE / "includes" / "calibration.json"

# Timing of a run, in steps: warm-up, observation window (see ``window_ticks``),
# tail in which the vehicles that entered in the window leave.
WARMUP_TICKS = 900          # 3 min
TAIL_TICKS = 600            # 2 min

CLASSES = ("MC", "CAR", "HV")
KIND = {"MC": "motorbike", "CAR": "car", "HV": "heavy"}
CLASS_OF_KIND = {kind: name for name, kind in KIND.items()}
MOVES = ("L", "T", "R", "U")
TURN_CODE = {"L": 0, "R": 1, "T": 2, "U": 3}
TURN_NAME = {"L": "left", "R": "right", "T": "through", "U": "uturn"}
MOVE_OF = {name: move for move, name in TURN_NAME.items()}


# ------------------------------------------------------------------ inputs
def load_inputs(path=None, hour=None):
    """Observed inputs of one hour of video (the first one by default)."""
    data = json.loads(Path(path or INPUTS_FILE).read_text(encoding="utf-8"))
    key = str(hour) if hour is not None else min(data, key=int)
    return data[key]


def load_parameters(path=None):
    """``(parameters, description)`` of a calibration file; a file that holds
    only a parameter set is accepted as well."""
    path = Path(path or PARAMETERS_FILE)
    data = json.loads(path.read_text(encoding="utf-8"))
    parameters = data.get("best", data)
    name = str(data.get("best_name") or path.stem)
    return parameters, {"file": path.name, "name": name, "status": data.get("status", "")}


def clock_label(inputs):
    """``"12:50-13:10"`` from the counting blocks (clock in minutes after
    midnight), or ``""``."""
    blocks = [b for b in inputs.get("blocks", ()) if b.get("clock") is not None]
    if not blocks:
        return ""

    def text(minutes):
        minutes = int(minutes)
        return f"{minutes // 60 % 24:02d}:{minutes % 60:02d}"
    return f"{text(blocks[0]['clock'])}-{text(blocks[-1]['clock'] + blocks[-1]['minutes'])}"


# ------------------------------------------------------------------ parameters
def simulator_kwargs(parameters):
    """Constructor arguments of a parameter set:

    ``vehicle`` {type: {parameter: value}}, ``gap_shift_s`` and
    ``gap_shift_car_s`` (delta, s: the logit constant of the class becomes
    b0 - delta * b_Tg; without the second one cars take the first),
    ``curve_lat_accel``, ``junction_speed_kmh`` and ``junction_speed_hdt_kmh``
    (speed limits inside the box), ``negotiation`` (NegotiationParams
    fields), ``startup`` (SafeStartupScheduler), ``behavior`` (class-level
    settings, see ``BEHAVIOR_FIELDS``) and ``switches`` / ``rules`` (other
    keywords). ``attrs`` and ``vehicle_extra`` are the older spellings of
    ``behavior`` and of extra ``vehicle`` entries.
    """
    p = parameters or {}
    kwargs = {}
    vehicle = {}
    for source in (p.get("vehicle") or {}, p.get("vehicle_extra") or {}):
        for kind, values in source.items():
            vehicle.setdefault(kind, {}).update(values)
    if vehicle:
        kwargs["vehicle_params"] = vehicle
    delta = float(p.get("gap_shift_s", 0.0))
    delta_car = float(p.get("gap_shift_car_s", delta))
    negotiation = dict(p.get("negotiation", {}))
    if delta or delta_car:
        from .junction_negotiation import NegotiationParams
        base = NegotiationParams()
        for name, c, d in (("logit_moto", base.logit_moto, delta),
                           ("logit_car", base.logit_car, delta_car)):
            negotiation[name] = tuple(c[:4]) + (c[4] - d * c[0],)
    if negotiation:
        kwargs["negotiation_params"] = negotiation
    if p.get("startup"):
        kwargs["startup_params"] = dict(p["startup"])
    for name in ("curve_lat_accel", "junction_speed_kmh", "junction_speed_hdt_kmh"):
        if p.get(name) is not None:
            kwargs[name] = float(p[name])
    behavior = {**(p.get("attrs") or {}), **(p.get("behavior") or {})}
    if behavior:
        unknown = set(behavior) - set(BEHAVIOR_FIELDS)
        if unknown:
            raise ValueError(f"unknown behavior settings {sorted(unknown)}")
        kwargs["behavior"] = behavior
    kwargs.update(p.get("switches", {}))
    kwargs.update(p.get("rules", {}))
    return kwargs


# ------------------------------------------------------------------ demand
def _composition(arm_inputs, n):
    """``n`` (class, movement) pairs in the observed proportions (largest
    remainders), in a fixed order."""
    cells = [(c, m, arm_inputs["class_share"][c] * arm_inputs["turn_share"][c][m])
             for c in CLASSES for m in MOVES]
    total = sum(share for _, _, share in cells)
    exact = [n * share / total for _, _, share in cells]
    counts = [int(math.floor(x)) for x in exact]
    order = sorted(range(len(cells)), key=lambda i: (counts[i] - exact[i], i))
    for i in order[:n - sum(counts)]:
        counts[i] += 1
    return [(c, m) for (c, m, _), k in zip(cells, counts) for _ in range(k)]


def cycle_seconds(inputs):
    """Length (s) of the signal cycle of the observed plan."""
    plan = inputs["signal_plan"]
    yellow, all_red = float(plan.get("yellow", 0.0)), float(plan.get("all_red", 0.0))
    if plan.get("signal_plan") == "split_hdt":
        lvl, nw_through, nw_left, se = plan.get("split_timing") or DEFAULT_SPLIT_HDT_TIMING
        return (lvl + yellow + all_red +
                max(nw_left + yellow, nw_through + yellow + se + yellow) + all_red)
    return float(plan["green_lvl"]) + float(plan["green_hdt"]) + 2.0 * all_red


def window_ticks(inputs):
    """First and last step of the observation window.

    The window is the whole number of signal cycles closest to the length of
    the video (11 cycles of 117 s, 21.45 min, for 20.6 min). An arm enters
    vehicles only on its green: a window that holds 10.2 greens of one street
    and 11 of the other in 10.56 cycles would shift the flows by -3 % and
    +4 % whatever the model does, and the phase at which the video starts is
    not known. Over whole cycles the flow does not depend on that phase."""
    cycle = int(round(cycle_seconds(inputs) / DT))
    cycles = max(1, int(round(inputs["minutes"] * 60.0 / DT / cycle)))
    return WARMUP_TICKS, WARMUP_TICKS + cycles * cycle


def window_minutes(inputs):
    """Length of the observation window (min)."""
    first, last = window_ticks(inputs)
    return (last - first) * DT / 60.0


def run_segments(inputs, ticks=None):
    """Tick bounds of one run (warm-up, window, tail), cut at ``ticks`` or, for
    a longer run, continued with further windows."""
    start, end = window_ticks(inputs)
    bounds = [0, start, end, end + TAIL_TICKS]
    if ticks is None:
        return tuple(bounds)
    while bounds[-1] < ticks:
        bounds.append(bounds[-1] + end - start)
    return tuple(b for b in bounds if b < ticks) + (ticks,)


def write_demand(path, seed, ticks, inputs, vehicle_params=None, segments=None, exact=True):
    """Write the six-column replay schedule of the observed inputs.

    ``exact`` (default): in every segment each arm receives exactly the number
    of vehicles its observed flow implies, in the observed proportions of class
    and movement. The seed decides the arrival steps (drawn without
    replacement: Bernoulli arrivals conditioned on their number), the order of
    the vehicles, their sublanes and their desired speeds. The observation
    window is one segment, so every run is offered exactly the flow counted in
    the video and the flow error is the model's own. ``exact=False``: each
    step draws an arrival with the observed rate and a vehicle with the
    observed shares (the number of vehicles then varies between seeds).

    ``segments``: tick bounds, e.g. ``(0, warmup, warmup + window, total)``.
    Desired speeds use ``vehicle_params`` (``speed_mean``, ``speed_sd``) over
    the defaults; the random streams do not depend on them.
    Returns the number of vehicles.
    """
    roads = road_lengths()
    bounds = tuple(segments) if segments else (0, ticks)
    if bounds[0] != 0 or bounds[-1] != ticks or list(bounds) != sorted(set(bounds)):
        raise ValueError("segments must increase from 0 to ticks")
    rows = []
    for origin, arm in enumerate(ARMS):
        a = inputs["arms"][arm]
        rng = random.Random(f"field-demand:{int(seed)}:{arm}")
        rate = a["flow_veh_h"] / 3600.0 * DT
        # One segment after the other, so that a longer schedule starts with
        # exactly the rows of a shorter one.
        for lo, hi in zip(bounds, bounds[1:]):
            if exact:
                n = min(hi - lo, int(round(rate * (hi - lo))))
                kinds = _composition(a, n)
                rng.shuffle(kinds)
                arrivals = list(zip(sorted(rng.sample(range(lo + 1, hi + 1), n)), kinds))
            else:
                arrivals = []
                for step in range(lo + 1, hi + 1):
                    if rng.random() < rate:
                        c = rng.choices(CLASSES, [a["class_share"][k] for k in CLASSES])[0]
                        m = rng.choices(MOVES, [a["turn_share"][c][k] for k in MOVES])[0]
                        arrivals.append((step, (c, m)))
            for step, (c, m) in arrivals:
                kind = KIND[c]
                occupied = OCCUPIED[kind]
                # Cars and heavy vehicles stay out of the BRT strip.
                lanes = traffic_sublanes(roads[f"{arm}_in"], kind)
                low, high = ((0, lanes - occupied) if m == "T" else
                             turn_lane_bounds(lanes, occupied, TURN_NAME[m]))
                lane = low + int(rng.random() * (high - low + 1))
                v = dict(DEFAULT_VEHICLE_PARAMS[kind], **(vehicle_params or {}).get(kind, {}))
                speed = max(1.0, v["speed_mean"] + v["speed_sd"] * rng.gauss(0.0, 1.0))
                rows.append((step, origin, VEHICLE_KINDS.index(kind), speed, TURN_CODE[m], lane))
    rows.sort(key=lambda r: (r[0], r[1]))
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        csv.writer(stream).writerows(rows)
    read_demand(path, roads)
    return len(rows)


def build(seed, demand_file, inputs, parameters=None, **overrides):
    """Simulator of the observed scenario under a parameter set."""
    kwargs = {**inputs["signal_plan"], **simulator_kwargs(parameters), **overrides}
    return LeVanLuongSimulator(seed=seed, demand_file=str(demand_file), **kwargs)


# ------------------------------------------------------------------ measurement
def counting_lines(sim):
    """Outward unit vector of every arm and the position of its counting line
    (middle of the pedestrian crossing) along it."""
    areas = json.loads((PACKAGE / "includes" / "areas.geojson").read_text(encoding="utf-8"))
    lines = {}
    for a in ARMS:
        road = sim._geometry_roads[f"{a}_in"]
        end = road.pose(sim.roads[f"{a}_in"]["length"], 0.0)
        u = (-end.tx, -end.ty)
        points = [p for f in areas["features"] if f["properties"]["kind"] == "crosswalk"
                  and f["properties"]["arm"] == a for p in f["geometry"]["coordinates"][0]]
        projection = [x * u[0] + y * u[1] for x, y in points]
        d = 0.5 * (min(projection) + max(projection))
        if end.x * u[0] + end.y * u[1] <= d:
            raise ValueError(f"{a}: stop line inside the counting line")
        lines[a] = (u, d)
    return lines


class LineCounter:
    """Entry and exit times of every vehicle at the counting lines.

    Call ``update`` once after every step. ``records`` maps a creation id to
    ``arm``, ``to``, ``move``, ``cls``, ``tin`` and ``tout`` (s, interpolated
    within the step; ``None`` before the crossing)."""

    def __init__(self, sim):
        self.lines = counting_lines(sim)
        self.records = {}
        self.fallback_in = self.fallback_out = 0

    def update(self, sim):
        t = sim.cycle * DT
        for v in sim.vehicles:
            on_conn = v.road == v.conn_road
            r = self.records.get(v.creation_id)
            if r is None:
                if not on_conn:
                    continue
                r = self.records[v.creation_id] = dict(
                    arm=v.arm, to=str(v.out_road).split("_")[0], move=MOVE_OF[v.maneuver],
                    cls=CLASS_OF_KIND[v.kind], tin=None, tout=None, pin=None, pout=None,
                    armed=False)
            if r["tout"] is not None:
                continue
            on_exit = v.road == v.out_road
            if not (on_conn or on_exit):
                continue
            pose = sim._route_pose(v, v.position)
            (ui, di), (uo, do) = self.lines[r["arm"]], self.lines[r["to"]]
            pin = pose.x * ui[0] + pose.y * ui[1] - di
            pout = pose.x * uo[0] + pose.y * uo[1] - do
            if r["tin"] is None:
                if pin <= 0.0:
                    if r["pin"] is not None and r["pin"] > 0.0:
                        r["tin"] = t - DT * (-pin) / (r["pin"] - pin)
                    else:
                        r["tin"] = t
                        self.fallback_in += 1
            elif not r["armed"]:
                if pout < 0.0:
                    r["armed"] = True
            elif pout >= 0.0:
                before = r["pout"]
                r["tout"] = (t - DT * pout / (pout - before)
                             if before is not None and before < 0 else t)
            if on_exit and r["tout"] is None:
                # reached the exit leg before the line was seen crossed
                if r["tin"] is None:
                    r["tin"] = t
                    self.fallback_in += 1
                r["tout"] = t
                self.fallback_out += 1
            r["pin"], r["pout"] = pin, pout

    def entered(self, start=0.0, end=math.inf):
        """Vehicles that entered the box in ``[start, end)``, by arm."""
        counts = dict.fromkeys(ARMS, 0)
        for r in self.records.values():
            if r["tin"] is not None and start <= r["tin"] < end:
                counts[r["arm"]] += 1
        return counts


class RunAudit:
    """Physical checks of a run. Call ``update`` once after every step.

    ``lock_at``: time (s) at which the box was found locked: at least
    ``LOCK_VEHICLES`` vehicles in it and fewer than ``LOCK_EXITS`` leaving it in
    the last ``LOCK_WINDOW`` s. ``contacts``: pairs of vehicles whose bodies
    touched, from a test of all pairs with zero clearance every ``CONTACT_EVERY``
    steps, independent of the simulator's guards. ``hard_stops_fast``: steps in which a
    vehicle lost speed faster than the emergency deceleration from more than
    ``FAST`` m/s (the body guards also end crawls, over a few centimetres).
    ``result`` returns all checks."""
    LOCK_VEHICLES, LOCK_EXITS, LOCK_WINDOW = 60, 5, 40.0
    CONTACT_EVERY = 5
    LONG_STAND = 20.0
    FAST = 2.0

    def __init__(self, sim):
        self.lock_at = None
        self.hard_stops_fast = 0
        self.contacts = set()
        self.max_deceleration = 0.0
        self.vehicle_steps = 0
        self.longest = {"through": 0.0, "turning": 0.0}
        self.long_standing = {"through": 0, "turning": 0}
        self.peak_box = 0
        self._speed, self._stand, self._box = {}, {}, set()
        self._exits = collections.deque(maxlen=int(round(self.LOCK_WINDOW / DT)))

    def update(self, sim):
        speeds, box = {}, set()
        for v in sim.vehicles:
            vid = v.creation_id
            speeds[vid] = v.speed
            before = self._speed.get(vid)
            if before is not None:
                braking = (before - v.speed) / DT
                self.max_deceleration = max(self.max_deceleration, braking)
                if before > self.FAST and braking > sim.max_decel + 0.5:
                    self.hard_stops_fast += 1
            if v.road != v.conn_road:
                self._stand.pop(vid, None)
                continue
            box.add(vid)
            if v.speed >= 0.1:
                self._stand.pop(vid, None)
                continue
            group = "through" if v.maneuver == "through" else "turning"
            stood = self._stand[vid] = self._stand.get(vid, 0.0) + DT
            self.longest[group] = max(self.longest[group], stood)
            if stood - DT < self.LONG_STAND <= stood:
                self.long_standing[group] += 1
        self.vehicle_steps += len(speeds)
        self._exits.append(len(self._box - box))
        self._speed, self._box = speeds, box
        self.peak_box = max(self.peak_box, len(box))
        if (self.lock_at is None and len(box) >= self.LOCK_VEHICLES and
                len(self._exits) == self._exits.maxlen and sum(self._exits) < self.LOCK_EXITS):
            self.lock_at = round(sim.cycle * DT, 1)
        if sim.cycle % self.CONTACT_EVERY == 0:
            self._contact_test(sim)

    def _contact_test(self, sim):
        memo, bodies = {}, []
        for v in sim.vehicles:
            polygons, box = sim._body_entry(v, memo)
            bodies.append((box, polygons, v.creation_id))
        bodies.sort(key=lambda b: b[0][0])
        for i, (box, polygons, vid) in enumerate(bodies):
            for other_box, other_polygons, other in bodies[i + 1:]:
                if other_box[0] > box[2]:
                    break
                if other_box[1] > box[3] or other_box[3] < box[1]:
                    continue
                if any(polygons_overlap(a, b, 0.0) for a in polygons for b in other_polygons):
                    self.contacts.add((min(vid, other), max(vid, other)))

    def result(self, sim):
        return {"lock_at_s": self.lock_at, "contacts": len(self.contacts),
                "removed": sim.jam_removed, "guard_unresolved": sim.body_guard_unresolved,
                "guard_hard_stops": sim.guard_hard_stops,
                "movement_hard_stops": sim.hard_brake_events,
                "hard_stops_fast": self.hard_stops_fast,
                "vehicle_steps": self.vehicle_steps,
                "max_deceleration": round(self.max_deceleration, 2),
                "front_entries_on_red": sim.front_entries_on_red,
                "longest_stand_through_s": round(self.longest["through"], 1),
                "longest_stand_turning_s": round(self.longest["turning"], 1),
                "stands_20s_through": self.long_standing["through"],
                "stands_20s_turning": self.long_standing["turning"],
                "peak_box": self.peak_box}
