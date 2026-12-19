"""Turn corridors start inside their connector (01/12/2026 audit).

The NW through corridor (sublanes 2-7 of 11) mapped to -1.05 ... 4.2 m on
the 8-sublane NW_SE connector: riders and cars from its curb sublane
crossed the junction beside the connector and entered the SE exit over
its curb, and a body standing in sublane 0 of the exit beside them stopped
them in one tick.
"""
import pytest

from python_simulation.python_sim import (
    ARMS, LeVanLuongSimulator, SUBLANE_WIDTH, turn_lane_bounds)


def _connector(sim, arm, turn):
    road = sim._connectors_by_turn[arm, turn]
    return next(key for key, value in sim.roads.items() if value is road)


def test_every_turn_corridor_starts_inside_its_connector():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    for arm in ARMS:
        for turn in ("through", "left", "right"):
            conn = _connector(sim, arm, turn)
            lanes_in = sim.roads[f"{arm}_in"]["num_lanes"]
            lanes = sim.roads[conn]["num_lanes"]
            first, last = turn_lane_bounds(lanes_in, 1, turn)
            for lane in (first, last):
                shift = sim._continuous_seam_pose(f"{arm}_in", conn, lane * SUBLANE_WIDTH)[1]
                assert -0.05 <= shift <= (lanes - 1) * SUBLANE_WIDTH + 0.05, (arm, turn, lane, shift)


def test_connectors_still_end_on_their_exit():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    for arm in ARMS:
        for turn in ("through", "left"):
            conn = _connector(sim, arm, turn)
            exit_road = sim.roads[conn]["to_arm"] + "_out"
            exit_lanes = sim.roads[exit_road]["num_lanes"]
            for lane in range(sim.roads[conn]["num_lanes"]):
                shift = sim._continuous_seam_pose(conn, exit_road, lane * SUBLANE_WIDTH)[1]
                assert -0.05 <= shift <= (exit_lanes - 1) * SUBLANE_WIDTH + 0.05


def test_mapped_sublane_matches_the_continuous_shift():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    first, last = turn_lane_bounds(sim.roads["NW_in"]["num_lanes"], 1, "through")
    sim._create_vehicle("NW", "through", "motorbike", first, 30)
    bike = sim.vehicles[-1]
    conn = bike.conn_road
    shift = sim._continuous_seam_pose(bike.in_road, conn, first * SUBLANE_WIDTH)[1]
    assert abs(shift) < 0.05
    assert sim._mapped_lane(bike, first, bike.in_road, conn) == 0
    assert sim._mapped_lane(bike, last, bike.in_road, conn) == last - first


@pytest.mark.parametrize("arm", ARMS)
@pytest.mark.parametrize("kind", ["motorbike", "car", "heavy"])
def test_blocked_exit_rolls_back_to_the_same_connector_sublane(arm, kind):
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    for _ in range(2):
        sim._create_vehicle(arm, "left", kind, 0, 30)
    follower, leader = sim.vehicles
    # The centre is partway between sublanes as the follower crosses the seam.
    shift = ((follower.occupied - 1) / 2 + 0.25) * SUBLANE_WIDTH
    _, exit_shift = sim._continuous_seam_pose(follower.conn_road, follower.out_road, shift)
    for vehicle, progress in ((follower, 0.1), (leader, 0.6)):
        vehicle.road = vehicle.out_road
        vehicle.position = vehicle.connector_end + progress
        vehicle.current_lateral_shift = exit_shift
        vehicle.lane = sim._mapped_lane(vehicle, 0, vehicle.conn_road, vehicle.out_road)
    start = follower.connector_end - 0.2
    sim._resolve_road_conflicts({follower.creation_id: start})
    assert follower.road == follower.conn_road
    assert follower.position == pytest.approx(start)
    assert follower.lane == 0
    assert follower.current_lateral_shift == pytest.approx(shift)
    assert follower.target_lateral_shift == pytest.approx(shift)


def test_nw_through_rider_from_the_curb_sublane_stays_on_the_exit():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("NW", "through", "motorbike", 2, 30)
    bike = sim.vehicles[-1]
    for _ in range(1500):
        sim.step(1)
        if bike not in sim.vehicles:
            break
        road = sim._road_state(bike)[0]
        lanes = sim.roads[road]["num_lanes"]
        assert bike.current_lateral_shift - bike.half_width >= -SUBLANE_WIDTH / 2 - 0.05
        assert bike.current_lateral_shift + bike.half_width <= (lanes - 0.5) * SUBLANE_WIDTH + 0.05
    assert bike not in sim.vehicles  # it crossed and left
