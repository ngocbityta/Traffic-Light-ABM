"""Standing mergers and entry placement (01/12/2026 audit, seed 1, x1.3).

A through truck that entered into a standing queue in the left-turn
sublanes slid three sublanes towards its corridor without rolling. Its
rigid body swung 37 deg about the rear axle, over the entry sublanes, and
the next rider was placed into it; the final body guard then put the truck
back every tick and the approach stayed locked to the end of the run.
"""
import math

from python_simulation.python_sim import (
    CAR_HEADING_SLOPE, CAR_MERGE_SLOPE, DT, LeVanLuongSimulator, MOTO_HEADING_SLOPE,
    MOTO_SHUFFLE_SPEED, polygons_overlap, turn_lane_bounds)
from test_lane_change_followups_20261128 import _place


def _standing_merger(kind):
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    lanes = sim.roads["SW_in"]["num_lanes"]
    occupied = sim._occupied[kind]
    _, last = turn_lane_bounds(lanes, occupied, "through")
    lane = min(lanes - occupied, last + 2)
    sim._create_vehicle("SW", "through", kind, lane, 30)
    merger = sim.vehicles[-1]
    _place(merger, 30.0, lane, speed=0.0)
    # A body of the same kind standing right ahead in its band keeps it
    # standing; the sublanes towards its corridor are free.
    sim._create_vehicle("SW", "through", kind, lane, 30)
    block = sim.vehicles[-1]
    _place(block, 30.0 + (merger.length + block.length) / 2 + 0.5, lane)
    block.desired = 0.01
    assert merger.lane != sim._route_target_lane(merger)
    return sim, merger


def _assert_inside_cone(sim, merger, slope, allowance=0.0, ticks=80):
    """Each tick: sideways step <= slope * distance rolled + allowance."""
    moved_sideways = 0.0
    for _ in range(ticks):
        position, shift = merger.position, merger.current_lateral_shift
        sim.step(1)
        if merger not in sim.vehicles:
            break
        step = abs(merger.current_lateral_shift - shift)
        assert step <= slope * max(0.0, merger.position - position) + allowance + 1e-9
        moved_sideways += step
    return moved_sideways


def test_creeping_car_merges_only_as_far_as_it_rolls():
    sim, car = _standing_merger("car")
    assert _assert_inside_cone(sim, car, CAR_MERGE_SLOPE) > 0.0


def test_creeping_truck_merges_only_as_far_as_it_rolls():
    sim, truck = _standing_merger("heavy")
    _assert_inside_cone(sim, truck, CAR_HEADING_SLOPE, ticks=120)


def test_standing_rider_walks_its_bike_over_slowly():
    sim, bike = _standing_merger("motorbike")
    moved = _assert_inside_cone(sim, bike, MOTO_HEADING_SLOPE, MOTO_SHUFFLE_SPEED * DT)
    assert moved > 0.0  # it still merges


def test_entry_is_clear_of_a_yawed_truck_body():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("SW", "through", "heavy", 4, 30)
    truck = sim.vehicles[-1]
    # The state found by the audit: standing at the entry, its rear axle
    # four metres to the left of its front axle's sublane.
    _place(truck, 2.5313112151675887, 4, shift=6.277698834938815)
    truck.rear_axle = (583515.1112779129, 2322851.11440192)
    truck.front_axle_s = 5.831311215066193
    sim._axle_cache.clear()
    sim._create_vehicle("SW", "left", "motorbike", 10, 30)
    bike = sim.vehicles[-1]
    truck_polys = sim._body_entry(truck, {})[0]
    bike_polys = sim._body_entry(bike, {})[0]
    assert not any(polygons_overlap(a, b, 0.0) for a in truck_polys for b in bike_polys)
    assert bike.position <= 0.0
    assert math.isfinite(bike.position)
