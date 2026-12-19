"""Cut-ins that left the follower no braking room (01/12/2026 audit).

Each stopped a vehicle from 6-9 m/s in one tick: the vehicle that moved
into its band did not see it, or saw it and still claimed the band.
"""
from python_simulation.python_sim import LeVanLuongSimulator, SUBLANE_WIDTH
from test_lane_change_followups_20261128 import _place


def _lane_maps(sim, road):
    return {road: [[] for _ in range(sim.roads[road]["num_lanes"])]}


def test_vehicle_still_on_its_connector_follows_a_change_just_past_the_exit():
    # A rider 0.2 m into the SW exit looked for sublane 4 with a truck at
    # 9.4 m/s 8 m behind it, still on NE_SW: the truck was not seen.
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("NE", "through", "motorbike", 5, 30)
    bike = sim.vehicles[-1]
    sim._create_vehicle("NE", "through", "heavy", 2, 30)
    truck = sim.vehicles[-1]
    _place(bike, bike.connector_end + 0.2, 5, speed=6.2)
    bike.road = bike.out_road
    _place(truck, bike.position - 8.0, 2, shift=3 * SUBLANE_WIDTH, speed=9.4)
    truck.road = truck.conn_road
    sim._neighbor_road_state = {id(bike): (bike.out_road, 0.2)}
    _, _, follower, back = sim._neighbors(bike, 4, _lane_maps(sim, bike.out_road))
    assert follower is truck
    assert back < 8.0
    # Its own sublane is clear of the truck's band.
    _, _, follower, _ = sim._neighbors(bike, 6, _lane_maps(sim, bike.out_road))
    assert follower is None


def _claim_pair(follower_speed):
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("NW", "through", "car", 1, 30)
    car = sim.vehicles[-1]
    sim._create_vehicle("NW", "through", "motorbike", 4, 30)
    bike = sim.vehicles[-1]
    _place(bike, 100.0, 4, speed=follower_speed)
    # A car 1 m ahead in the next band claims the bike's sublane.
    _place(car, 100.0 + (car.length + bike.length) / 2 + 1.0, 1,
           shift=(1 + (car.occupied - 1) / 2.0) * SUBLANE_WIDTH)
    car.merge_claim_shift = (2 + (car.occupied - 1) / 2.0) * SUBLANE_WIDTH
    sim._neighbor_road_state = {id(bike): ("NW_in", bike.position)}
    leader, gap, _, _ = sim._neighbors(bike, 4, _lane_maps(sim, "NW_in"))
    return leader, gap, car


def test_claim_does_not_stop_a_follower_that_cannot_yield():
    leader, _, car = _claim_pair(7.7)
    assert leader is not car


def test_claim_still_holds_a_follower_that_can_yield():
    leader, gap, car = _claim_pair(1.5)
    assert leader is car
    assert abs(gap - 1.0) < 1e-6
