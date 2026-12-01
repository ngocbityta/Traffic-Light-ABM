"""Regressions for deadlock, starvation, and lateral filtering fixes (27/11/2026)."""
import math
import unittest

import numpy as np

try:
    from python_simulation.junction_negotiation import (
        Agent, JunctionNegotiator, NegotiationParams, PathSample, ZoneMap)
    from python_simulation.python_sim import DT, LeVanLuongSimulator
except ImportError:  # flat layout
    from junction_negotiation import (
        Agent, JunctionNegotiator, NegotiationParams, PathSample, ZoneMap)
    from python_sim import DT, LeVanLuongSimulator


def line(p0, p1, half_width=0.35, step=0.25):
    p0, p1 = np.array(p0, float), np.array(p1, float)
    length = float(np.linalg.norm(p1 - p0))
    s = np.linspace(0.0, length, int(length / step) + 1)
    pts = p0 + (p1 - p0)[None, :] * (s / length)[:, None]
    return PathSample(pts, s, half_width, length)


PATHS = {
    "S_W@0:1": line((20.0, 0.0), (-20.0, 0.0)),       # minor west-bound: x=14 at s=6, x=6 at s=14, x=0 at s=20
    "N_S_east@0:1": line((10.0, 20.0), (10.0, -20.0)), # crosses S_W at s_sw=10
    "N_S_mid@0:1": line((1.0, 20.0), (1.0, -20.0)),    # crosses S_W at s_sw=19
    "N_S_west@0:1": line((-6.0, 20.0), (-6.0, -20.0)), # crosses S_W at s_sw=26
    "E_W_left@0:1": line((5.0, 20.0), (5.0, -20.0)),   # crosses S_W at s_sw=15 (between x=10 and x=0)
}


def make_neg(**kw):
    zmap = ZoneMap(lambda m: PATHS[m], lateral_margin=0.2)
    return JunctionNegotiator(zmap, NegotiationParams(**kw))


def make_agent(vid, movement, front, speed, turn, arm, **kw):
    base = dict(
        vid=vid, movement=movement, arm=arm, turn=turn, front=front,
        length=1.9, speed=speed, accel=2.0, decel=3.0, max_decel=6.0,
        min_gap=0.5, desired=11.0, motorbike=True, on_junction=front > 0,
        arm_green=True, road=movement.split("@")[0] if front > 0 else f"{arm}_in",
    )
    base.update(kw)
    return Agent(**base)


class BoxRulePullbackTests(unittest.TestCase):
    def test_box_rule_pullback_prunes_claimed_foe_beyond_stop(self):
        # Left turner m (S_W@0:1, front=5.0) encounters:
        # 1) green foe f_mid at s_sw=15 that it can force/go ahead of;
        # 2) a clearing leftover c at x=5 (s_sw=15)? Wait: put leftover at x=6 (s_sw=14)
        #    and f_mid at x=1 (s_sw=19) plus downstream blocker f_west at x=-6 (s_sw=26)
        #    so m has a finite stop target at s_sw~25, gets pulled back by box_rule
        #    to s_sw~13 (before s_sw=14), and must release f_mid at s_sw=19.
        neg = make_neg(box_clear=True, impatience_base_moto=0.8)
        m = make_agent("m", "S_W@0:1", 5.0, 2.0, "left", "S",
                       length=4.5, motorbike=False, wait_time=3.0, commit_time=None)
        c_left = make_agent("c_left", "E_W_left@0:1", 10.0, 0.0, "through", "N",
                            arm_green=False, on_junction=True, road="E_W_left")
        f_mid = make_agent("f_mid", "N_S_mid@0:1", 12.0, 0.0, "through", "N",
                           length=4.0, motorbike=False)
        f_west = make_agent("f_west", "N_S_west@0:1", 19.5, 0.0, "through", "N",
                            length=4.0, motorbike=False)
        stop, _ = neg.decide([m, c_left, f_mid, f_west], now=0.0)
        z_left = neg.zones.zones("S_W@0:1", "E_W_left@0:1")[0]
        # m is pulled back before z_left.a_in (around 13.5), not held only at f_west (25.1).
        self.assertLessEqual(stop["m"][0], z_left.a_in - m.min_gap + 1e-6)
        # Because m stops behind z_left, any earlier ahead/forced claim on f_mid (at s_sw=19)
        # must be pruned so m and f_mid do not block each other.
        mid_reasons = [d.reason for d in neg.last_decisions
                       if d.first == "m" and d.second == "f_mid"]
        self.assertEqual(mid_reasons, [])
        self.assertEqual(stop["f_mid"][0], math.inf)


class WeaveStarvationTests(unittest.TestCase):
    def test_weave_stops_starving_long_held_leftover_unless_hard_held(self):
        neg = make_neg(squeeze_after=8.0)
        g = make_agent("g", "N_S_east@0:1", 0.0, 3.0, "through", "N", arm_green=True)
        # S_W crosses N_S_east at s_sw = 10.0 (zone ~9.1..10.9). Leftover front=5.0 -> b_in - front >= 3.0.
        # g_out from 0 to ~10.9 at 3 m/s takes >2s, while c reaches ~9.1 in ~2.0s -> not pure_ahead.
        c = make_agent("c", "S_W@0:1", 5.0, 0.0, "left", "S",
                       arm_green=False, on_junction=True, hold_time=10.0)
        zones = [q.swapped() for q in neg.zones.zones("S_W@0:1", "N_S_east@0:1")]
        self.assertEqual(neg.weave(g, c, zones), "ahead")

        # Past 2 * squeeze_after without a hard hold in the previous tick, weave must yield.
        c.hold_time = 20.0
        neg._prev_hard_held.clear()
        self.assertEqual(neg.weave(g, c, zones), "wait")

        # Within the starvation window (2 * squeeze_after .. + starve_window)
        # weave stays closed even when c was hard-held on the prior tick: the
        # vehicles holding it are typically the ones that slipped in ahead of
        # it (28/11/2026, leftover starved 57 s in seed 42000303).
        neg._prev_hard_held.add("c")
        self.assertEqual(neg.weave(g, c, zones), "wait")

        # After the window, a hard-held leftover is treated as stuck again and
        # weave reopens, so a leftover that truly cannot move does not hold
        # the new phase for ever.
        c.hold_time = 40.0
        self.assertEqual(neg.weave(g, c, zones), "ahead")


class CycleAndFollowParityTests(unittest.TestCase):
    def test_follow_edges_matches_80cm_lateral_clearance(self):
        a = make_agent("a", "N_S_east@0:1", 10.0, 0.0, "through", "N",
                       half_width=0.35, connector_shift=0.0, connector_span=(0.0, 0.0),
                       xy=(10.0, 10.0), heading=(0.0, -1.0))
        b = make_agent("b", "N_S_east@0:1", 6.0, 0.0, "through", "N", stalled=True,
                       half_width=0.35, connector_shift=0.80, connector_span=(0.80, 0.80),
                       xy=(10.80, 14.0), heading=(0.0, -1.0))
        edges_80 = JunctionNegotiator._follow_edges([a, b])
        self.assertEqual([(f.vid, l.vid) for f, l in edges_80], [("b", "a")])

        b_far = make_agent("b_far", "N_S_east@0:1", 6.0, 0.0, "through", "N", stalled=True,
                           half_width=0.35, connector_shift=0.85, connector_span=(0.85, 0.85),
                           xy=(10.85, 14.0), heading=(0.0, -1.0))
        self.assertEqual(JunctionNegotiator._follow_edges([a, b_far]), [])

    def test_body_blocks_closes_and_breaks_negotiation_cycle(self):
        neg = make_neg(gap_model="sumo", impatience_base_moto=0.8)
        # m (minor, uncommitted) forces f ahead on N_S_east, while body_blocks says m waits for f.
        m = make_agent("m", "S_W@0:1", 4.0, 2.0, "left", "S",
                       wait_time=2.0, commit_time=None, hold_time=10.0)
        f = make_agent("f", "N_S_east@0:1", 12.0, 2.0, "through", "N")
        stop, _ = neg.decide([m, f], now=0.0, body_blocks=[("m", "f")])
        self.assertGreater(neg.stats.get("claim_released", 0) + neg.stats.get("deadlock_break", 0), 0)
        self.assertEqual(stop["f"][0], math.inf)


class ThroughFilterTests(unittest.TestCase):
    def _make_stalled_pair(self, quick_lateral=False):
        # The thresholds below are those without ``quick_lateral``; the quick
        # rule (29/11/2026) is tested in test_group_claim_20261129.py.
        from python_simulation.python_sim import turn_lane_bounds
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe",
                                  quick_lateral=quick_lateral)
        sim.phase = "LVL"
        lo_sw, hi_sw = turn_lane_bounds(sim.roads["SW_in"]["num_lanes"], 1, "through")
        sw_lane = (lo_sw + hi_sw) // 2
        ne_left_lane = turn_lane_bounds(sim.roads["NE_in"]["num_lanes"], 1, "left")[0]
        sim._create_vehicle("SW", "through", False, sw_lane, 30)
        bike = sim.vehicles[-1]
        bike.road = bike.conn_road
        bike.speed = 0.0
        bike.lane_change_progress = 1.0
        bike.time_since_lane_change = 10.0
        # Crossing motorbike whose tail barely overlaps bike's current band,
        # so shifting laterally by 1-2 sublanes places bike behind blocker's tail.
        sim._create_vehicle("NE", "left", False, ne_left_lane, 30)
        blocker = sim.vehicles[-1]
        blocker.road = blocker.conn_road
        blocker.speed = 0.0
        ad = sim._negotiation
        zones = ad.zone_map.zones(
            ad._band_path(bike, bike.conn_road, True),
            ad._band_path(blocker, blocker.conn_road, True),
        )
        self.assertTrue(zones)
        z = zones[0]
        bike.position = bike.approach_end + z.a_in - bike.length / 2.0 - 1.5
        blocker.position = blocker.approach_end + z.b_out + blocker.length / 2.0 - 0.35
        return sim, bike

    def test_filter_moves_stalled_through_motorbike_only(self):
        sim, bike = self._make_stalled_pair()
        ad = sim._negotiation
        ad.hold[bike.creation_id] = 0.2
        sim.step(1)
        self.assertEqual(ad.filter_moves, 0)

        # Once stalled below 0.5 m/s and held >= 0.6 s, _filter shifts the through bike laterally.
        sim2, bike2 = self._make_stalled_pair()
        ad2 = sim2._negotiation
        bike2.speed = 1.0
        ad2.hold[bike2.creation_id] = 1.0
        # Speed >= 0.5 must skip _filter even when hold_time >= 0.6 (handled by _evade instead).
        ad2.negotiator.p.evade = False
        sim2.step(1)
        self.assertEqual(ad2.filter_moves, 0)

        sim3, bike3 = self._make_stalled_pair()
        ad3 = sim3._negotiation
        bike3.speed = 0.0
        ad3.hold[bike3.creation_id] = 1.0
        sim3.step(1)
        self.assertGreaterEqual(ad3.filter_moves, 1)


if __name__ == "__main__":
    unittest.main()
