"""Round 8 (07/12/2026), seed 6 of the UI scenario (3,000 veh/h): two switches.

* ``apart_symmetric``: ``JunctionNegotiator.apart_in_plane`` does not depend on the
  order of its arguments. SE U-turn car 1526 and left car 1646 at tick 2626 are
  side by side with headings 60 degrees apart; (1526, 1646) gave False (1646 taken
  as the rear vehicle, 1.84 m across its heading, need 1.85) and (1646, 1526)
  True, so the diverge rule froze 1526 behind 1646.
* ``diverge_ring_release``: a wait ring through a ``diverge`` hold, which is not an
  edge and so invisible to ``_break_cycles`` / ``_release_blocked_minor_claims``,
  is released after ``squeeze_after`` s.
"""
import math
import random
import unittest

from python_simulation.junction_negotiation import (
    Agent, JunctionNegotiator, NegotiationParams, ZoneMap)
from python_simulation.python_sim import DT, LeVanLuongSimulator
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior
from test_junction_negotiation import agent
from test_uturn_creep_20261204 import CREEP_PATHS

SWITCHES = ("apart_symmetric", "diverge_ring_release")


def pose(a, x, y, deg, half_width=0.85, length=None):
    a.xy = (x, y)
    a.heading = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
    a.half_width = half_width
    if length is not None:
        a.length = length
    return a


def pair_1526_1646(front=3.0):
    """The two cars of seed 6, tick 2626 (centres and headings as measured)."""
    u = pose(agent("1526", "S_U@0:1", front, 0.0, "uturn", "S"), 583641.13, 2322930.48, -149, length=4.5)
    left = pose(agent("1646", "S_L@0:1", front, 0.0, "left", "S"), 583639.29, 2322933.60, 151, length=4.5)
    return u, left


def neg_diverge(**params):
    return JunctionNegotiator(ZoneMap(lambda k: CREEP_PATHS[k], lateral_margin=0.2),
                              NegotiationParams(**params))


class SwitchTests(unittest.TestCase):
    def test_defaults(self):
        p = NegotiationParams()
        for name in SWITCHES:
            self.assertIs(getattr(p, name), False, name)      # a bare params object: the old behavior
            self.assertIs(DEFAULT_CONFIG[name], True, name)
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        q = sim._negotiation.negotiator.p
        for name in SWITCHES:
            self.assertIs(getattr(q, name), True, name)
            self.assertIs(getattr(sim, name), True, name)
        off = LeVanLuongSimulator(seed=1, flow_per_approach=0, **{n: False for n in SWITCHES})
        for name in SWITCHES:
            self.assertIs(getattr(off._negotiation.negotiator.p, name), False, name)

    def test_saved_policies_keep_the_old_behavior_and_old_pickles_load(self):
        saved = saved_driving_behavior({})
        for name in SWITCHES:
            self.assertIs(saved[name], False, name)
        self.assertTrue(all(load_sim_config()[n] for n in SWITCHES))
        p = NegotiationParams()
        state = {k: v for k, v in p.__dict__.items() if k not in SWITCHES}
        q = NegotiationParams.__new__(NegotiationParams)
        q.__setstate__(state)
        for name in SWITCHES:
            self.assertIs(getattr(q, name), False, name)

    def test_non_boolean_switch_is_rejected(self):
        with self.assertRaises(ValueError):
            LeVanLuongSimulator(seed=1, flow_per_approach=0, diverge_ring_release=1)


class ApartInPlaneTests(unittest.TestCase):
    apart = staticmethod(JunctionNegotiator.apart_in_plane)

    def test_seed_6_pair_old_behavior_depends_on_the_order(self):
        u, left = pair_1526_1646()
        self.assertFalse(self.apart(u, left))      # 1646 taken as rear: 1.84 m < need 1.85
        self.assertTrue(self.apart(left, u))       # 1526 taken as rear: 3.62 m

    def test_seed_6_pair_is_apart_in_both_orders_when_symmetric(self):
        u, left = pair_1526_1646()
        self.assertTrue(self.apart(u, left, 0.15, True))
        self.assertTrue(self.apart(left, u, 0.15, True))

    def test_a_leader_straight_ahead_is_never_apart(self):
        a = pose(agent("a", "S_U@0:1", 3.0, 0.0, "through", "S"), 0.0, 0.0, 90, length=4.5)
        b = pose(agent("b", "S_U@0:1", 8.0, 0.0, "through", "S"), 0.0, 5.0, 90, length=4.5)
        for sym in (False, True):
            self.assertFalse(self.apart(a, b, 0.15, sym), sym)
            self.assertFalse(self.apart(b, a, 0.15, sym), sym)

    def test_facing_vehicles_take_the_smaller_offset(self):
        # Each is in front of the other (heads on); 1.0 m across: not apart, 3 m: apart.
        for lateral, expect in ((1.0, False), (3.0, True)):
            a = pose(agent("a", "S_U@0:1", 3.0, 0.0, "through", "S"), 0.0, 0.0, 0, length=4.5)
            b = pose(agent("b", "S_L@0:1", 3.0, 0.0, "through", "S"), 5.0, lateral, 180, length=4.5)
            self.assertEqual(self.apart(a, b, 0.15, True), expect, lateral)
            self.assertEqual(self.apart(b, a, 0.15, True), expect, lateral)

    def test_symmetric_for_random_poses_and_equal_to_the_old_rule_when_one_is_behind(self):
        rng = random.Random(7)
        changed = 0
        for _ in range(400):
            a = pose(agent("a", "S_U@0:1", 3.0, 0.0, "uturn", "S"), rng.uniform(-6, 6), rng.uniform(-6, 6),
                     rng.uniform(-180, 180), rng.choice((0.35, 0.85)))
            b = pose(agent("b", "S_L@0:1", 3.0, 0.0, "left", "S"), rng.uniform(-6, 6), rng.uniform(-6, 6),
                     rng.uniform(-180, 180), rng.choice((0.35, 0.85)))
            self.assertEqual(self.apart(a, b, 0.15, True), self.apart(b, a, 0.15, True))
            if self.apart(a, b) != self.apart(a, b, 0.15, True):
                changed += 1
                # Only the "side by side" and "facing" cases may differ from the old answer.
                dx, dy = b.xy[0] - a.xy[0], b.xy[1] - a.xy[1]
                pa = dx * a.heading[0] + dy * a.heading[1]
                pb = -(dx * b.heading[0] + dy * b.heading[1])
                self.assertEqual(pa >= 0.0, pb >= 0.0)
        self.assertGreater(changed, 0)

    def test_the_diverge_rule_uses_it_when_the_switch_is_on(self):
        # Pair loop order (1526, 1646): with the switch off 1646 follows 1526 (hold at
        # lead.back - min_gap); on, the pair is apart in the plane and nothing is held.
        for sym, held in ((False, True), (True, False)):
            neg = neg_diverge(apart_symmetric=sym)
            u, left = pair_1526_1646()
            stop, _ = neg.decide([u, left], now=0.0)
            self.assertEqual(any(d.reason == "diverge" for d in neg.last_decisions), held, sym)
            self.assertEqual(math.isfinite(stop["1646"][0]), held, sym)
        # The other order: apart whatever the switch says (the order dependence).
        for sym in (False, True):
            neg = neg_diverge(apart_symmetric=sym)
            u, left = pair_1526_1646()
            neg.decide([left, u], now=0.0)
            self.assertFalse(any(d.reason == "diverge" for d in neg.last_decisions), sym)


class DivergeRingTests(unittest.TestCase):
    def run_ticks(self, neg, seconds, body_blocks, speed=0.0):
        first_free = None
        for i in range(int(seconds / DT) + 1):
            u, left = pair_1526_1646()
            u.speed = left.speed = speed
            stop, _ = neg.decide([u, left], now=i * DT, body_blocks=body_blocks)
            if first_free is None and not math.isfinite(stop["1646"][0]):
                first_free = i * DT
        return first_free

    def test_the_hold_is_released_after_squeeze_after_in_a_ring(self):
        # 1646 follows 1526 (diverge hold) and 1526 is body-blocked by 1646: a closed ring that
        # only the new rule sees.
        ring = (("1526", "1646"),)
        neg = neg_diverge(diverge_ring_release=False)
        self.assertIsNone(self.run_ticks(neg, 20.0, ring))
        neg = neg_diverge(diverge_ring_release=True)
        t = self.run_ticks(neg, 20.0, ring)
        self.assertIsNotNone(t)
        self.assertAlmostEqual(t, neg.p.squeeze_after + DT, delta=2 * DT)
        self.assertEqual(neg.stats["diverge_ring_release"], 1)
        self.assertEqual(neg.stats["diverge"], round(neg.p.squeeze_after / DT) + 1)

    def test_no_ring_no_release(self):
        neg = neg_diverge(diverge_ring_release=True)
        self.assertIsNone(self.run_ticks(neg, 20.0, ()))
        self.assertEqual(neg.stats.get("diverge_ring_release", 0), 0)

    def test_a_moving_follower_is_not_released(self):
        neg = neg_diverge(diverge_ring_release=True)
        self.assertIsNone(self.run_ticks(neg, 20.0, (("1526", "1646"),), speed=1.0))
        self.assertEqual(neg.stats.get("diverge_ring_release", 0), 0)

    def test_the_timer_restarts_when_the_ring_opens(self):
        neg = neg_diverge(diverge_ring_release=True)
        ring = (("1526", "1646"),)
        self.run_ticks(neg, 6.0, ring)                    # 6 s in the ring
        u, left = pair_1526_1646()
        neg.decide([u, left], now=6.4, body_blocks=())    # the ring is open for a tick
        t = self.run_ticks(neg, 4.0, ring)                # 4 s more: no release yet
        self.assertIsNone(t)
        self.assertEqual(neg.stats.get("diverge_ring_release", 0), 0)

    def test_a_released_pair_is_forgotten_when_the_branch_stops_evaluating_it(self):
        neg = neg_diverge(diverge_ring_release=True)
        self.run_ticks(neg, 10.0, (("1526", "1646"),))
        self.assertEqual(len(neg._diverge_released), 1)
        u, left = pair_1526_1646(front=30.0)               # paths have separated: no zone any more
        neg.decide([u, left], now=11.0)
        self.assertEqual(len(neg._diverge_released), 0)
        # And when one vehicle is gone.
        neg = neg_diverge(diverge_ring_release=True)
        self.run_ticks(neg, 10.0, (("1526", "1646"),))
        u, left = pair_1526_1646()
        neg.decide([left], now=11.0)
        self.assertEqual(len(neg._diverge_released), 0)

    def test_helper_on_a_synthetic_ring(self):
        neg = neg_diverge(diverge_ring_release=True)
        u, left = pair_1526_1646()
        by_id = {"1526": u, "1646": left}
        holds = [("1646", "1526")]
        for i in range(int(8.0 / DT) + 1):
            newly = neg._diverge_ring_update(holds, [], [], [], [(left, u)], [], [u, left], by_id, i * DT)
            self.assertEqual(newly, [] if i < 40 else [("1526", "1646")], i)
        self.assertEqual(neg.stats["diverge_ring_release"], 1)


if __name__ == "__main__":
    unittest.main()
