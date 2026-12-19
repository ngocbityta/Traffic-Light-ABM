"""One-tick stops found by the 30/11/2026 audit (> 8 m/s^2 in a tick)."""
from python_simulation.python_sim import LeVanLuongSimulator, DT, SUBLANE_WIDTH
from python_simulation.vehicle_geometry import LATERAL_CLEARANCE, polygons_overlap
from test_lane_change_followups_20261128 import _place


def _pair(follower_speed, leader_speed, gap):
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("SW", "through", "motorbike", 3, 30)
    follower = sim.vehicles[-1]
    sim._create_vehicle("SW", "through", "motorbike", 3, 30)
    leader = sim.vehicles[-1]
    _place(follower, 40.0, 3, speed=follower_speed)
    _place(leader, 40.0 + (follower.length + leader.length) / 2 + gap, 3,
           speed=leader_speed)
    follower.desired = leader.desired = 15.0
    return sim, follower, leader


def _bumper_gap(sim, follower, leader):
    return (sim._road_state(leader)[1] - sim._road_state(follower)[1] -
            (follower.length + leader.length) / 2)


def test_opening_gap_is_held_not_restored_in_one_tick():
    # A faster rider 0.15 m ahead: the follower eases off, it is not stopped.
    sim, follower, leader = _pair(9.0, 10.0, 0.15)
    before = _bumper_gap(sim, follower, leader)
    sim.step(1)
    assert follower.speed > 9.0 - (sim.max_decel + 0.5) * DT
    assert _bumper_gap(sim, follower, leader) >= before - 1e-9
    assert sim.hard_brake_events == 0


def test_closing_gap_still_keeps_the_road_clearance():
    # A slower leader: bodies must never overlap, and while still laterally
    # aligned the follower may not close in below the clearance.
    sim, follower, leader = _pair(8.0, 2.0, 6.0)
    for _ in range(30):
        sim.step(1)
        assert not any(polygons_overlap(a, b)
                       for a in sim._body_polygons(follower)
                       for b in sim._body_polygons(leader))
        if (abs(follower.current_lateral_shift - leader.current_lateral_shift) <
                follower.half_width + leader.half_width + LATERAL_CLEARANCE):
            assert _bumper_gap(sim, follower, leader) >= 0.0


def test_overlapping_bodies_get_the_full_clearance():
    sim, follower, leader = _pair(5.0, 5.0, -0.2)
    sim._resolve_road_conflicts()
    assert _bumper_gap(sim, follower, leader) >= 1.0 - 1e-9


def test_road_guard_never_moves_a_clear_body_behind_its_tick_start():
    # Bodies clear of each other but inside the 1 m clearance: with the
    # tick's start positions, only this tick's move is taken back.
    sim, follower, leader = _pair(3.0, 0.0, 0.4)
    start = follower.position - 0.2
    sim._resolve_road_conflicts({follower.creation_id: start,
                                 leader.creation_id: leader.position})
    assert follower.position >= start - 1e-9


def test_standing_car_does_not_slide_sideways_on_an_optional_change():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("SW", "through", "car", 4, 30)
    car = sim.vehicles[-1]
    _place(car, 60.0, 4, speed=0.0)
    # A standing car just ahead across both bands keeps it standing.
    sim._create_vehicle("SW", "through", "car", 4, 30)
    block = sim.vehicles[-1]
    _place(block, 60.0 + 4.5 + 1.0, 4, shift=car.current_lateral_shift + 0.5)
    block.desired = 0.01
    # Half-way through an optional change one sublane over.
    car.lane_change_from = 4
    car.lane = 5
    car.start_lateral_shift = car.current_lateral_shift
    car.target_lateral_shift = car.current_lateral_shift + SUBLANE_WIDTH
    car.lane_change_progress = 0.4
    car.current_lateral_shift += SUBLANE_WIDTH * (3 * 0.4 ** 2 - 2 * 0.4 ** 3)  # Bezier profile
    car.lateral_duration = 2.0
    for _ in range(5):
        position, shift = car.position, car.current_lateral_shift
        sim.step(1)
        if abs(car.position - position) < 1e-12:
            assert car.current_lateral_shift == shift


def test_cut_tail_allows_easing_off_but_never_stopping():
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    adapter = sim._negotiation
    from python_simulation.junction_negotiation import Agent
    ag = Agent(vid="1", movement="m", arm="SW", turn="through", front=0.0, length=1.9,
               speed=6.0, accel=2.0, decel=3.0, max_decel=7.5, min_gap=0.3, desired=10.0,
               motorbike=True, on_junction=True, arm_green=True)
    early = adapter.negotiator.arrival(ag, 10.0)
    late = adapter._latest_arrival(ag, 10.0)
    assert late > early
    # Rolling at evade_min_speed at the end: finite.
    assert late < 10.0 / adapter.negotiator.p.evade_min_speed + 6.0


def test_road_guard_never_throws_a_body_alongside_backwards():
    # 01/12/2026: a rider standing 5 cm beside a car (inside the 10 cm
    # clearance, no contact) was moved 2.6 m back behind it.
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
    sim._create_vehicle("SW", "through", "car", 4, 30)
    car = sim.vehicles[-1]
    sim._create_vehicle("SW", "through", "motorbike", 3, 30)
    bike = sim.vehicles[-1]
    _place(car, 60.0, 4)
    _place(bike, 59.4, 3, shift=car.current_lateral_shift - (0.85 + 0.35 + 0.05))
    # Walking its bike over from sublane 2 (half-way through the change).
    bike.lane_change_from = 2
    bike.start_lateral_shift = 2 * SUBLANE_WIDTH
    bike.target_lateral_shift = 3 * SUBLANE_WIDTH
    bike.lane_change_progress = 0.4
    start = {car.creation_id: car.position, bike.creation_id: bike.position}
    sim._resolve_road_conflicts(start)
    assert bike.position == 59.4
    assert car.position == 60.0
