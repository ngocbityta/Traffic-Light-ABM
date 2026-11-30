"""One-tick stops found by the 30/11/2026 audit (> 8 m/s^2 in a tick)."""
from python_simulation.python_sim import LeVanLuongSimulator, DT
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
    # A slower leader: the follower may not close in below the clearance.
    sim, follower, leader = _pair(8.0, 2.0, 6.0)
    for _ in range(30):
        sim.step(1)
        assert _bumper_gap(sim, follower, leader) >= 0.0


def test_overlapping_bodies_get_the_full_clearance():
    sim, follower, leader = _pair(5.0, 5.0, -0.2)
    sim._resolve_road_conflicts()
    assert _bumper_gap(sim, follower, leader) >= 1.0 - 1e-9
