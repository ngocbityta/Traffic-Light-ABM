"""Turn corridors start inside their connector (01/12/2026 audit).

The NW through corridor (sublanes 2-7 of 11) mapped to -1.05 ... 4.2 m on
the 8-sublane NW_SE connector: riders and cars from its curb sublane
crossed the junction beside the connector and entered the SE exit over
its curb, and a body standing in sublane 0 of the exit beside them stopped
them in one tick.
"""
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
    sim._create_vehicle("NW", "through", "motorbike", 2, 30)
    bike = sim.vehicles[-1]
    conn = bike.conn_road
    shift = sim._continuous_seam_pose(bike.in_road, conn, 2 * SUBLANE_WIDTH)[1]
    assert abs(shift) < 0.05
    assert sim._mapped_lane(bike, 2, bike.in_road, conn) == 0
    assert sim._mapped_lane(bike, 7, bike.in_road, conn) == 5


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
