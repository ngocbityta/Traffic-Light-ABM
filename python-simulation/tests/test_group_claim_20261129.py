"""A left-turn group that holds the gap, and quicker lateral moves (29/11/2026).

- ``group_claim``: once one member of a left-turn group stands in the zone of
  a moving through vehicle, the members chained to it go on against through
  vehicles that can still brake (the far vehicle brakes, the group does not
  stop for it), for at most ``group_claim_window`` seconds.
- ``quick_lateral``: slow motorbikes move sideways faster and decide earlier.
"""
import math
import unittest

from python_simulation.junction_negotiation import CLAIM_FOE_SPEED
from python_simulation.python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator

from test_deadlock_regressions_20261127 import ThroughFilterTests, make_agent, make_neg
from test_queue_spread_20261128 import place_at_line


def group_scene(neg, f1_speed=5.0):
    """g1 stands in the zone of f1 (S_W crosses N_S_east at s = 10); m2 is
    chained 2.5 m behind it; f2 comes fast on N_S_mid (crosses at s = 19)."""
    g1 = make_agent("g1", "S_W@0:1", 11.5, 0.0, "left", "S")
    m2 = make_agent("m2", "S_W@0:1", 9.0, 2.0, "left", "S", connector_shift=SUBLANE_WIDTH)
    f1 = make_agent("f1", "N_S_east@0:1", 12.0, f1_speed, "through", "N")
    f2 = make_agent("f2", "N_S_mid@0:1", -5.0, 10.0, "through", "N")
    return neg.decide([g1, m2, f1, f2], now=0.0)


class GroupClaimTests(unittest.TestCase):
    def test_follower_keeps_the_gap_and_the_through_vehicles_brake(self):
        stop, _ = group_scene(make_neg())
        self.assertEqual(stop["m2"][0], math.inf)
        self.assertTrue(math.isfinite(stop["f1"][0]))
        self.assertTrue(math.isfinite(stop["f2"][0]))

    def test_without_the_claim_the_follower_waits_for_the_fast_vehicle(self):
        stop, _ = group_scene(make_neg(group_claim_window=0.0))
        self.assertLess(stop["m2"][0], 19.0)  # before the zone it shares with f2
        self.assertEqual(stop["f2"][0], math.inf)

    def test_a_slow_through_vehicle_gives_no_claim(self):
        # Going ahead of a body that (nearly) stands still is not taking a gap.
        neg = make_neg()
        group_scene(neg, f1_speed=0.5 * CLAIM_FOE_SPEED)
        self.assertEqual(neg._group_go, set())

    def test_the_claim_runs_out_and_is_not_renewed_at_once(self):
        neg = make_neg(group_claim_window=1.0)
        g1 = make_agent("g1", "S_W@0:1", 11.5, 0.0, "left", "S")
        m2 = make_agent("m2", "S_W@0:1", 9.0, 2.0, "left", "S")
        f1 = make_agent("f1", "N_S_east@0:1", 12.0, 5.0, "through", "N")
        f2 = make_agent("f2", "N_S_mid@0:1", -5.0, 10.0, "through", "N")
        neg.decide([g1, m2, f1, f2], now=0.0)
        self.assertEqual(neg._group_go, {"g1", "m2"})
        neg.decide([g1, m2, f1, f2], now=1.2)
        self.assertEqual(neg._group_go, set())
        neg.decide([g1, m2, f1, f2], now=1.8)
        self.assertEqual(neg._group_go, set())

    def test_switch_and_saved_policies(self):
        from python_simulation.sim_config import load_sim_config
        names = ("group_claim", "quick_lateral")
        self.assertTrue(all(load_sim_config()[name] for name in names))
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertTrue(all(old[name] is False for name in names))
        sim = LeVanLuongSimulator(flow_per_approach=0, group_claim=False, quick_lateral=False)
        self.assertEqual(sim._negotiation.negotiator.p.group_claim_window, 0.0)
        self.assertFalse(sim.quick_lateral)
        self.assertGreater(LeVanLuongSimulator(flow_per_approach=0)
                           ._negotiation.negotiator.p.group_claim_window, 0.0)


class QuickLateralTests(unittest.TestCase):
    def lateral_time(self, quick):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, quick_lateral=quick)
        place_at_line(sim, "SE", "through", "motorbike", 5, 0.0)
        rider = place_at_line(sim, "SE", "through", "motorbike", 5, 2.2)
        started = None
        for k in range(60):
            sim.step(1)
            if started is None and rider.lane_change_progress < 1.0:
                started = k
            if started is not None and rider.lane_change_progress >= 1.0:
                return (k - started) * DT
        return math.inf

    def test_standing_rider_shifts_a_sublane_in_under_two_seconds(self):
        # Since the heading cone (30/11/2026) a standing rider walks the
        # bike over at MOTO_SHUFFLE_SPEED: one sublane in about 2.1 s.
        from python_simulation.python_sim import MOTO_SHUFFLE_SPEED, SUBLANE_WIDTH
        quick, slow = self.lateral_time(True), self.lateral_time(False)
        self.assertLessEqual(quick, SUBLANE_WIDTH / MOTO_SHUFFLE_SPEED + DT)
        self.assertGreaterEqual(slow, 3.5)
        self.assertLess(quick, slow)

    def test_a_rolling_held_through_rider_filters_at_once(self):
        helper = ThroughFilterTests()
        sim, bike = helper._make_stalled_pair(quick_lateral=True)
        bike.speed = 1.0
        sim._negotiation.hold[bike.creation_id] = 0.2
        sim._negotiation.negotiator.p.evade = False
        sim.step(1)
        self.assertGreaterEqual(sim._negotiation.filter_moves, 1)

    def test_standing_bodies_side_by_side_are_not_pushed_back(self):
        # A motorbike 1.27 m beside a car (bodies 1.2 m apart): no overlap.
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        car = place_at_line(sim, "SE", "through", "car", 6, 0.0)
        bike = place_at_line(sim, "SE", "through", "motorbike", 5, 0.3)
        for v in (car, bike):
            v.lane_change_progress = 1.0
        bike.current_lateral_shift = bike.target_lateral_shift = bike.start_lateral_shift = (
            car.current_lateral_shift - 1.27)
        before = bike.position
        sim.step(5)
        self.assertEqual(sim.road_safety_corrections, 0)
        self.assertGreaterEqual(bike.position, before - 1e-9)


if __name__ == "__main__":
    unittest.main()
