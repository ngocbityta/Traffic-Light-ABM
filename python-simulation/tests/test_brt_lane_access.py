"""Three BRT sublanes on LVL allow motorbikes, but not cars or trucks.

Exercise raw geometry, real vehicle footprints, existing demand replay and
ordinary seeded arrivals without using the implementation's lane-policy helper
as the test oracle. No bus-specific demand is introduced here.
"""
import json
import math

import pytest

from python_simulation.demand import generate_demand, read_demand
from python_simulation.python_sim import ARMS, ROOT, SUBLANE_WIDTH, LeVanLuongSimulator
from python_simulation.vehicle_geometry import polygons_overlap


PHYSICAL = {"NE_in": 16, "NE_out": 16, "SW_in": 16, "SW_out": 16}
GENERAL = {road: count - 4 for road, count in PHYSICAL.items()}
UNRESTRICTED = {"SE_in": 16, "SE_out": 12, "NW_in": 15, "NW_out": 12}
RESTRICTED_KINDS = {"car", "heavy"}


@pytest.fixture(scope="module")
def idle():
    return LeVanLuongSimulator(seed=5, flow_per_approach=0, mode="safe")


def _boundary(road):
    # from the curb: centres are i * W, so the physical stripe is midway
    # between the last general centre and the first reserved centre.
    return (GENERAL[road] - 0.5) * SUBLANE_WIDTH


def _reserved_strips(sim):
    strips = {}
    for rid, total in PHYSICAL.items():
        road = sim._geometry_roads[rid]
        # The four protected approach/exit roads consist of straight lines.
        assert len(road.points) == 2
        edge = _boundary(rid) + 0.01  # ignore touch/tolerance at the stripe
        median = (total - 0.5) * SUBLANE_WIDTH
        poses = [road.pose(s, lateral) for s, lateral in (
            (0.01, edge), (road.length - 0.01, edge),
            (road.length - 0.01, median), (0.01, median))]
        strips[rid] = tuple((p.x, p.y) for p in poses)
    return strips


def _ordinary_footprint(sim, vehicle, road):
    assert vehicle.lane >= 0
    # A two-sublane car must not straddle the line even if its leftmost
    # index is legal. A partially completed change owns both footprints.
    occupied = set(range(vehicle.lane, vehicle.lane + vehicle.occupied))
    if vehicle.lane_change_progress < 1 and vehicle.lane_change_from >= 0:
        occupied.update(range(vehicle.lane_change_from,
                              vehicle.lane_change_from + vehicle.occupied))
    assert max(occupied) < GENERAL[road], (sim.cycle, vehicle.creation_id, road, occupied)
    assert math.isfinite(vehicle.current_lateral_shift)
    assert vehicle.current_lateral_shift + vehicle.half_width <= _boundary(road) + 0.01, (
        sim.cycle, vehicle.creation_id, vehicle.kind, road,
        vehicle.current_lateral_shift, vehicle.half_width)


def _hull(points):
    """Convex hull of two consecutive rectangles, independent of lane IDs."""
    def side(a, b, c):
        return (b[0]-a[0]) * (c[1]-a[1]) - (b[1]-a[1]) * (c[0]-a[0])

    ordered = sorted(set(points))
    lower, upper = [], []
    for half, corners in ((lower, ordered), (upper, reversed(ordered))):
        for point in corners:
            while len(half) >= 2 and side(half[-2], half[-1], point) <= 0:
                half.pop()
            half.append(point)
    return lower[:-1] + upper[:-1]


def _check_tick(sim, strips, history=None):
    """Reject a body or sampled swept footprint in BRT, even at a road seam."""
    seen = set()
    if history is None:
        history = {}
    latest = {}
    for v in sim.vehicles:
        if v.kind not in RESTRICTED_KINDS:
            continue
        road = v.road or v.in_road
        if road in GENERAL:
            _ordinary_footprint(sim, v, road)
            seen.add((v.kind, road))
        if not v.road:
            continue
        # Include the mouth of the destination road before a vehicle is
        # registered on it (nose first), and the old road while its tail exits.
        near_start = v.position <= v.approach_end + v.length
        near_exit = v.position >= v.connector_end - v.length
        check = [(road, True), (v.in_road, near_start), (v.out_road, near_exit)]
        affected = {rid for rid, near in check if near and rid in strips}
        before, prior_strips = history.get(v.creation_id, ((), set()))
        tested = affected | prior_strips
        if tested:
            after = sim._body_polygons(v)
            for body in after:
                for rid in tested:
                    assert not polygons_overlap(body, strips[rid]), (
                        sim.cycle, v.creation_id, v.kind, road, rid, v.position)
            for prior, current in zip(before, after):
                swept = _hull((*prior, *current))
                for rid in tested:
                    assert not polygons_overlap(swept, strips[rid]), (
                        "swept BRT overlap", sim.cycle, v.creation_id, v.kind, road, rid)
            if affected:
                latest[v.creation_id] = (after, affected)
    history.clear()
    history.update(latest)
    return seen


def _record_riding_in_brt(sim, strips, ranges):
    # Require ownership of a marked BRT sublane, and confirm actual geometry
    # there; merely being permitted by a capacity table is not enough.
    for v in sim.vehicles:
        if v.kind != "motorbike" or v.road not in GENERAL or v.lane < GENERAL[v.road]:
            continue
        if not any(polygons_overlap(p, strips[v.road]) for p in sim._body_polygons(v)):
            continue
        key = (v.road, v.creation_id)
        lo, hi = ranges.setdefault(key, (v.position, v.position))
        ranges[key] = min(lo, v.position), max(hi, v.position)


def _roads_actually_ridden(ranges):
    # More than one tick or a single spawn: travel at least 3 m in the strip.
    return {road for (road, _), (lo, hi) in ranges.items() if hi - lo > 3.0}


def test_four_reservations_keep_measured_geometry_but_reduce_mixed_capacity(idle):
    geojson = json.loads((ROOT / "includes" / "roads.geojson").read_text(encoding="utf-8"))
    roads = {f["properties"]["id"]: f["properties"] for f in geojson["features"]}
    assert {r for r, p in roads.items() if p.get("brt_sublanes", 0)} == set(PHYSICAL)
    assert SUBLANE_WIDTH == pytest.approx(0.80)
    for rid, physical in {**PHYSICAL, **UNRESTRICTED}.items():
        assert roads[rid]["num_lanes"] == physical
        assert idle._geometry_roads[rid].num_lanes == physical
        assert idle._lane_count(rid, "motorbike") == physical
        for kind in RESTRICTED_KINDS:
            assert idle._lane_count(rid, kind) == GENERAL.get(rid, physical)
        if rid in GENERAL:
            assert roads[rid]["brt_sublanes"] == 4


def test_direct_requests_admit_motorbikes_and_clamp_cars_and_trucks(idle):
    for arm in ("NE", "SW"):
        rid = f"{arm}_in"
        for kind in ("car", "motorbike", "heavy"):
            occupied = idle._occupied[kind]
            # Both an apparently legal starting index with a straddling
            # footprint and a fully reserved request used to be possible.
            boundary_request = GENERAL[rid] - 1 if kind in RESTRICTED_KINDS else GENERAL[rid]
            for requested in sorted({boundary_request, PHYSICAL[rid] - occupied}):
                try:
                    # (22/12/2026) In safe mode a through request is placed
                    # inside the through corridor since 20/12, which never
                    # reaches the BRT stripe; the left-turn corridor (the
                    # innermost 3.2 m lane) is the one that borders it, so the
                    # direct requests are checked with left turns.
                    idle._create_vehicle(arm, "left", kind, requested, 40)
                    v = idle.vehicles[-1]
                    if kind == "motorbike":
                        assert v.lane == requested
                        assert v.current_lateral_shift == pytest.approx(requested * SUBLANE_WIDTH)
                    else:
                        assert v.lane == GENERAL[rid] - occupied
                        if kind == "car":
                            assert v.occupied == 3
                        _ordinary_footprint(idle, v, rid)
                finally:
                    idle.vehicles.clear()
            with pytest.raises(ValueError):
                idle._create_vehicle(arm, "left", kind, PHYSICAL[rid] - occupied + 1, 40)


def test_connector_mapping_cannot_put_a_car_or_truck_on_reserved_exit_sublanes(idle):
    # Probe both destination arms and all three entering movements. The last
    # legal connector lane may map inward, past the BRT stripe, if one only
    # aligns centre lines and forgets the full two-sublane car footprint.
    routes = [
        (arm, turn)
        for arm in ARMS
        for turn in ("through", "left", "right")
        if idle._connectors_by_turn[arm, turn]["to_arm"] in ("NE", "SW")
    ]
    assert len(routes) == 6
    for arm, turn in routes:
        for kind in ("car", "heavy"):
            try:
                idle._create_vehicle(arm, turn, kind, 0, 40)
                v = idle.vehicles[-1]
                if v.maneuver != turn:
                    # The old turning-radius rule may send a wide truck
                    # straight rather than allowing a physically tight right.
                    assert kind == "heavy" and turn == "right" and v.maneuver == "through"
                if v.out_road not in GENERAL:
                    assert v.maneuver != turn
                    continue
                for lane in range(idle._geometry_roads[v.conn_road].num_lanes - v.occupied + 1):
                    mapped = idle._mapped_lane(v, lane, v.conn_road, v.out_road)
                    assert 0 <= mapped <= GENERAL[v.out_road] - v.occupied, (
                        arm, turn, kind, lane, mapped)
            finally:
                idle.vehicles.clear()


def test_seeded_live_traffic_keeps_car_and_truck_bodies_out_of_reserved_strips():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=2400.0, mode="safe")
    strips = _reserved_strips(sim)
    seen = set()
    changing = set()
    history = {}
    for _ in range(520):
        sim.step(1)
        seen.update(_check_tick(sim, strips, history))
        changing.update(v.road for v in sim.vehicles
                        if v.kind == "car" and v.road in GENERAL
                        and v.lane_change_progress < 1 and v.lane_change_from >= 0)
    assert {rid for kind, rid in seen if kind == "car"} == set(GENERAL)
    assert changing, "The seed did not exercise any real multi-sublane lane change"
    assert sim.passed > 0


def test_legacy_replay_through_and_uturn_cross_real_seams(tmp_path):
    schedule = tmp_path / "legacy-lanes.csv"
    schedule.write_text("".join(
        f"{cycle},{ARMS.index(arm)},1,40,{turn},{PHYSICAL[arm + '_in'] - 3}\n"
        for cycle, turn in ((1, 3), (3, 2))
        for arm in sorted(("NE", "SW"), key=ARMS.index)), encoding="utf-8")
    legacy_rows = read_demand(schedule)
    assert len(legacy_rows) == 4
    assert all(lane == PHYSICAL[f"{ARMS[origin]}_in"] - 3
               for _, origin, _, _, _, lane in legacy_rows)
    sim = LeVanLuongSimulator(seed=17, flow_per_approach=0, demand_file=schedule,
                              mode="safe", uturn_retarget=True)
    strips = _reserved_strips(sim)
    seen = set()
    history = {}
    for _ in range(450):
        sim.step(1)
        _check_tick(sim, strips, history)
        seen.update((v.arm, v.maneuver, v.road) for v in sim.vehicles
                    if v.kind == "car" and v.road in GENERAL)
        if sim.passed == 4:
            break
    assert sim.created == sim.passed == 4
    for arm, opposite in (("NE", "SW"), ("SW", "NE")):
        assert (arm, "uturn", f"{arm}_out") in seen
        assert (arm, "through", f"{opposite}_out") in seen


def test_motorbikes_really_ride_all_four_brt_sections_but_trucks_do_not(tmp_path):
    demand = tmp_path / "motorbikes-and-trucks.csv"
    # Two actual motorbike U-turns seeded on the inner lane, and two
    # west/east through-trucks with old lane requests in the BRT zone.
    # All move through the real connectors and both LVL roadside strips.
    demand.write_text("".join(
        f"{1 + 30 * i},{ARMS.index(arm)},{kind},32,{turn},{PHYSICAL[arm + '_in'] - width}\n"
        for i, (arm, kind, turn, width) in enumerate((
            ("NE", 0, 3, 1), ("SW", 0, 3, 1),
            ("NE", 2, 2, 4), ("SW", 2, 2, 4)))), encoding="utf-8")
    sim = LeVanLuongSimulator(seed=17, demand_file=demand, flow_per_approach=0,
                              mode="safe", uturn_retarget=False)
    strips = _reserved_strips(sim)
    ranges, history, truck_related = {}, {}, set()
    for _ in range(450):
        sim.step(1)
        _record_riding_in_brt(sim, strips, ranges)
        truck_related.update(rid for kind, rid in _check_tick(sim, strips, history)
                             if kind == "heavy")
        if sim.passed == 4:
            break
    assert sim.created == sim.passed == 4
    assert truck_related == set(GENERAL)
    assert _roads_actually_ridden(ranges) == set(GENERAL), ranges


def test_generated_observer_style_demand_uses_legal_initial_requests(tmp_path):
    schedule = tmp_path / "generated.csv"
    generate_demand(schedule, seed=17, horizon=240)
    requests = read_demand(schedule)
    brt_requests = [(cycle, ARMS[origin], kind, lane)
                    for cycle, origin, kind, _, _, lane in requests
                    if f"{ARMS[origin]}_in" in GENERAL]
    assert {arm for _, arm, _, _ in brt_requests} == {"NE", "SW"}
    assert {kind for _, _, kind, _ in brt_requests} >= {0, 1}
    assert any(kind == 0 and lane >= GENERAL[f"{arm}_in"]
               for _, arm, kind, lane in brt_requests), "No generated motorbike requested BRT"
    for cycle, arm, kind, lane in brt_requests:
        bound = PHYSICAL[f"{arm}_in"] if kind == 0 else GENERAL[f"{arm}_in"]
        assert lane + (1, 3, 4)[kind] <= bound, (cycle, arm, kind, lane)



def _clip_area(subject, clip):
    """Area of two convex polygons; subtract a local origin before clipping."""
    ox, oy = clip[0]
    work = [(x - ox, y - oy) for x, y in subject]
    band = [(x - ox, y - oy) for x, y in clip]

    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]

    def edges(points):
        return zip(points, points[1:] + points[:1])

    signed = sum(cross(p, q) for p, q in edges(band))
    if signed < 0:
        band.reverse()
    for a, b in edges(band):
        if not work:
            return 0.0
        side = (b[0] - a[0], b[1] - a[1])

        def distance(p):
            return cross(side, (p[0] - a[0], p[1] - a[1]))

        original, work = work, []
        for p, q in edges(original):
            dp, dq = distance(p), distance(q)
            if (dp >= 0.0) != (dq >= 0.0):
                u = dp / (dp - dq)
                work.append((p[0] + u * (q[0] - p[0]), p[1] + u * (q[1] - p[1])))
            if dq >= 0.0:
                work.append(q)
    return abs(sum(cross(p, q) for p, q in edges(work))) / 2.0


def _exit_paint():
    """Same surveyed crosswalk start and 3.20 m band as the observer.

    Split at the logical exit origin so a pre-registration intrusion cannot
    be hidden by adequate lane indices on the actual exit road.
    """
    source = ROOT / "includes"
    roads = json.loads((source / "roads.geojson").read_text(encoding="utf-8"))["features"]
    areas = json.loads((source / "areas.geojson").read_text(encoding="utf-8"))["features"]
    result = {}
    for road in roads:
        props = road["properties"]
        rid = props["id"]
        if rid not in {"NE_out", "SW_out"}:
            continue
        q, t = road["geometry"]["coordinates"]
        dx, dy = t[0] - q[0], t[1] - q[1]
        length = math.hypot(dx, dy)
        tx, ty = dx / length, dy / length
        d = 4 * SUBLANE_WIDTH
        crosswalk = [pt for area in areas
                     if area["properties"]["kind"] == "crosswalk"
                     and area["properties"]["arm"] == props["arm"]
                     and area["geometry"]["type"] == "Polygon"
                     for pt in area["geometry"]["coordinates"][0]]
        edge = max((x-q[0])*tx + (y-q[1])*ty for x, y in crosswalk) + 0.02
        assert edge < 0.0  # Must exercise the real extension, not only the exit road.
        start = (q[0] + edge*tx, q[1] + edge*ty)

        def band_right(p):
            return p[0] + d*ty, p[1] - d*tx

        result[rid] = {"before": [start, q, band_right(q), band_right(start)],
                       "after": [q, t, band_right(t), band_right(q)]}
    assert set(result) == {"NE_out", "SW_out"}
    return result


def test_left_turn_car_and_truck_avoid_crosswalk_to_exit_brt_paint():
    """Old NW/SE highest ordinary lanes swept into the visible exit paint."""
    sim = LeVanLuongSimulator(seed=9, flow_per_approach=0)
    bands = _exit_paint()
    for arm in ("NW", "SE"):
        for kind in ("car", "heavy"):
            request = sim.roads[f"{arm}_in"]["num_lanes"] - sim._occupied[kind]
            sim._create_vehicle(arm, "left", kind, request, 35)
    entered = set()
    maxima = {}
    for _ in range(699):
        sim.step(1)
        for v in sim.vehicles:
            rid = v.out_road
            if rid not in bands or v.road not in (v.conn_road, rid):
                continue
            entered.add((v.arm, v.kind, v.road == rid))
            for body in sim._body_polygons(v):
                for section, zone in bands[rid].items():
                    area = _clip_area(body, zone)
                    key = (v.arm, v.kind, rid, section)
                    if area > maxima.get(key, (0.0, -1))[0]:
                        maxima[key] = area, sim.cycle
        if sim.passed == 4:
            break
    assert sim.created == sim.passed == 4
    assert entered == {(arm, kind, on_exit)
                       for arm in ("NW", "SE") for kind in ("car", "heavy")
                       for on_exit in (False, True)}
    assert not {key: value for key, value in maxima.items() if value[0] > 1e-5}, maxima

