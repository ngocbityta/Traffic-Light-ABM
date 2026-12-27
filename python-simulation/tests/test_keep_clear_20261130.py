"""Left groups keep their paths, claims that cannot be used are given up,
through rows reach the kerb (30/11/2026).

- ``left_keep_clear``: a through vehicle that stops while a left-turn group
  crosses its stream stops before the path of every member still waiting in
  the junction, not with its body in it (the outer members went last, or
  not at all, while the stream stood in the gaps between their paths).
- ``claim_withdraw`` (``claim_withdraw_after``, ``claim_clear_check``): a
  left turner standing at its wait point (or behind a standing body) gives
  up the zones it claimed ahead of through vehicles after 0.5 s, and no left
  turner claims a zone it could not leave before its wait point further on,
  so a through vehicle does not stand facing a rider that cannot go (the
  front vehicles of both streams stood 2-3 s).
- ``through_rows_wide``: held through riders spread out to the kerb edge
  of the connector, never towards the median.
"""
import math
import unittest

from python_simulation.junction_negotiation import (
    JunctionNegotiator, NegotiationParams, ZoneMap)
from python_simulation.python_sim import LeVanLuongSimulator

from test_deadlock_regressions_20261127 import PATHS, line, make_agent

# A second, outer left path of the same connector (corridor "S_W"): the
# through stream N_S_east (heading south) meets it at s = 17, before the
# inner path S_W (s = 20). A second through stream N_S_e2 crosses S_W at
# s_sw = 11.5, right after N_S_east (s_sw = 10).
KC_PATHS = dict(PATHS)
KC_PATHS["S_W#out"] = line((20.0, 3.0), (-20.0, 3.0))
KC_PATHS["N_S_e2@0:1"] = line((8.5, 20.0), (8.5, -20.0))


def kc_neg(**kw):
    zmap = ZoneMap(lambda m: KC_PATHS[m], lateral_margin=0.2)
    return JunctionNegotiator(zmap, NegotiationParams(**kw))


def keep_clear_scene(neg, **outer):
    """Inner member g1 stands in the zone of through vehicle t; the outer
    member c waits for t before its own zone with t, which t meets first.
    (The tests run without the group claim, which would let c go ahead of
    t here anyway; the rule matters when no claim holds.)"""
    g1 = make_agent("g1", "S_W@0:1", 11.0, 0.0, "left", "S")
    c = make_agent("c", "S_W#out", 8.0, 0.0, "left", "S", **outer)
    t = make_agent("t", "N_S_east@0:1", 12.0, 2.0, "through", "N")
    stop, _ = neg.decide([g1, c, t], now=0.0)
    z_out = neg.zones.zones("N_S_east@0:1", "S_W#out")[0]
    return stop, z_out, t


class KeepLeftClearTests(unittest.TestCase):
    def test_stream_stops_before_the_outer_members_path(self):
        stop, z_out, t = keep_clear_scene(kc_neg(group_claim_window=0.0))
        self.assertLessEqual(stop["t"][0], z_out.a_in - t.min_gap + 1e-9)

    def test_without_the_rule_it_stands_in_that_path(self):
        stop, z_out, t = keep_clear_scene(kc_neg(left_keep_clear=False,
                                                 group_claim_window=0.0))
        self.assertGreater(stop["t"][0], z_out.a_in - t.min_gap)
        self.assertLess(stop["t"][0] - t.length, z_out.a_out)  # body inside it

    def test_a_member_behind_a_standing_body_is_not_protected(self):
        stop, z_out, t = keep_clear_scene(kc_neg(group_claim_window=0.0), stalled=True)
        self.assertGreater(stop["t"][0], z_out.a_in - t.min_gap)

    def test_switch_and_saved_policies(self):
        from python_simulation.sim_config import load_sim_config
        names = ("left_keep_clear", "through_rows_wide", "claim_withdraw")
        self.assertTrue(all(load_sim_config()[name] for name in names))
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertTrue(all(old[name] is False for name in names))
        sim = LeVanLuongSimulator(flow_per_approach=0, left_keep_clear=False,
                                  through_rows_wide=False, claim_withdraw=False)
        p = sim._negotiation.negotiator.p
        self.assertEqual((p.left_keep_clear, p.through_rows_wide, p.claim_withdraw_after),
                         (False, False, -1.0))
        p = LeVanLuongSimulator(flow_per_approach=0)._negotiation.negotiator.p
        self.assertEqual((p.left_keep_clear, p.through_rows_wide, p.claim_withdraw_after),
                         (True, True, 0.5))

    def test_old_pickled_parameters_keep_the_old_rules(self):
        params = NegotiationParams()
        state = dict(params.__dict__)
        for name in ("left_keep_clear", "through_rows_wide", "claim_withdraw_after",
                     "claim_clear_check"):
            del state[name]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        self.assertEqual((old.left_keep_clear, old.through_rows_wide,
                          old.claim_withdraw_after, old.claim_clear_check),
                         (False, False, -1.0, False))


def standoff_scene(neg, hold_time):
    """m stands 1.2 m before its wait point (f2 stands in the next zone);
    it could go ahead of the standing, stalled through vehicle f in the
    zone just before (forced), but cannot get past it to anywhere."""
    m = make_agent("m", "S_W@0:1", 8.9, 0.0, "left", "S", hold_time=hold_time)
    f = make_agent("f", "N_S_east@0:1", 18.5, 0.0, "through", "N", stalled=True)
    f2 = make_agent("f2", "N_S_e2@0:1", 20.5, 0.0, "through", "N")
    stop, _ = neg.decide([m, f, f2], now=0.0)
    return stop


class ClaimWithdrawTests(unittest.TestCase):
    def test_a_standing_minor_gives_up_a_claim_it_cannot_use(self):
        neg = kc_neg()
        stop = standoff_scene(neg, hold_time=1.0)
        self.assertEqual(stop["f"][0], math.inf)
        self.assertFalse([d for d in neg.last_decisions
                          if d.first == "m" and d.second == "f"])

    def test_not_at_once(self):
        # The time rule alone (the clear check below would drop it at once, and so does
        # the rule of 22/12/2026 to cross the whole stream or wait at its edge).
        alone = dict(claim_clear_check=False, left_clear_stream=False)
        stop = standoff_scene(kc_neg(**alone), hold_time=0.2)
        self.assertTrue(math.isfinite(stop["f"][0]))
        stop = standoff_scene(kc_neg(**alone), hold_time=1.0)
        self.assertEqual(stop["f"][0], math.inf)

    def test_old_rule_keeps_the_claim_for_squeeze_after(self):
        stop = standoff_scene(kc_neg(claim_withdraw_after=-1.0, left_clear_stream=False),
                              hold_time=1.0)
        self.assertTrue(math.isfinite(stop["f"][0]))


class ClaimClearCheckTests(unittest.TestCase):
    def scene(self, neg):
        # m rolls towards the zone of f; right behind it f2 stands in the
        # next zone, so m would stop with its body in f's lane.
        m = make_agent("m", "S_W@0:1", 6.0, 2.0, "left", "S")
        f = make_agent("f", "N_S_east@0:1", 18.5, 0.0, "through", "N", stalled=True)
        f2 = make_agent("f2", "N_S_e2@0:1", 20.5, 0.0, "through", "N")
        stop, _ = neg.decide([m, f, f2], now=0.0)
        return stop

    def test_a_moving_minor_does_not_claim_a_lane_it_cannot_leave(self):
        stop = self.scene(kc_neg())
        z = kc_neg().zones.zones("S_W@0:1", "N_S_east@0:1")[0]
        self.assertEqual(stop["f"][0], math.inf)
        self.assertLessEqual(stop["m"][0], z.a_in)

    def test_without_the_check_it_claims_and_pins_the_through_vehicle(self):
        stop = self.scene(kc_neg(claim_clear_check=False, left_clear_stream=False))
        self.assertTrue(math.isfinite(stop["f"][0]))


class ThroughRowBandTests(unittest.TestCase):
    def test_band_reaches_the_kerb_not_the_median(self):
        wide = LeVanLuongSimulator(seed=1, flow_per_approach=0)._negotiation
        narrow = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                     through_rows_wide=False)._negotiation
        for road in ("NE_SW", "SW_NE", "SE_NW", "NW_SE"):
            lo_w, hi_w = wide._through_row_band(road, road[:2])
            lo_n, hi_n = narrow._through_row_band(road, road[:2])
            self.assertEqual(lo_w, 0)
            self.assertEqual(hi_w, hi_n)
            self.assertLess(hi_w, wide.sim._lane_count(road, "motorbike") - 1)


if __name__ == "__main__":
    unittest.main()
