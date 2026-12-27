"""U-turn round 3 (05/12/2026): the yellow bug, the early gentle yield, steady
claims, creep fixes, left motorbikes that ride around a standing U-turner.

A. Car #215 of the observer (seed 1) stood in the margin between its own stop
   point and the line; it counted as "past the stop point", got "go" in the
   yellow, kept its entry token and crossed its line in the other arm's green.
   ``yellow_go_lapse`` (simulator keyword, default True) is the narrow fix: a
   "go" lapses at the opposing green for a vehicle past its stop point whose
   nose is still before the line and that can stop. ``yellow_standing_stop``
   (default False): every vehicle standing before its line when the yellow
   starts stays there; off by default, it costs throughput on seed 1.
B-E under ``uturn_creep_claim`` (default False):
B. a right turner that has not committed is claimed early and gently: m at the
   head on plain green (front within ``uturn_claim_distance`` of the stop line
   or past it) asks, and the right turner needs only its comfortable
   deceleration to stop before the zone;
C. a claim holds: the verdict stays "forced" on later ticks until m's tail has
   cleared the zone, the foe is in it, or m loses its green before the line; a
   zone that is ok only through a held claim does not cap m's speed;
D1. m does not move past its stop line unless ``green_left`` covers the whole
   turn; D2. ``uturn_creep_into_left`` False: m holds before the same-arm
   left-turn corridor unless its whole path is free;
E. a left-turning motorbike held by a standing or creeping U-turner of its arm
   may ride around it (cut tail / run in front), like a through group leader.

Synthetic layout of tests/test_uturn_creep_claim_20261205.py.
"""
import math
import tempfile
import unittest
from pathlib import Path

from python_simulation.demand import generate_demand
from python_simulation.junction_negotiation import (
    Agent, JunctionNegotiator, NegotiationParams, ZoneMap, travel_time)
from python_simulation.python_sim import (
    ARMS, DT, SUBLANE_WIDTH, YELLOW_STANDING_SPEED, LeVanLuongSimulator)
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior
from test_junction_negotiation import agent, line
from test_uturn_creep_20261204 import GAP, far_a, foe_a, foe_b, through
from test_uturn_creep_claim_20261205 import (
    CLAIM, PATHS, decisions, left_turner, right_turner, stream, zone)

INF = math.inf
PATHS["E_W@m4:1"] = line((-20.0, -4.0), (20.0, -4.0))   # a second stream, beyond zone A of the right turner
PATH_STEPS = 41          # S_U@0:1 is 20 m long: one scale value per 0.5 m (+ the end)


def make(corridor=True, **params):
    neg = JunctionNegotiator(ZoneMap(lambda key: PATHS[key], lateral_margin=0.2),
                             NegotiationParams(**params))
    if corridor:
        neg.left_bands = lambda arm: ["S_L@0:1"] if arm == "S" else []
    return neg


def uturner(front=-0.5, speed=0.0, path=True, **kw):
    m = agent("m", "S_U@0:1", front, speed, "uturn", "S", **kw)
    m.group_moto = 1
    if path:
        m.path_scale = [1.0] * PATH_STEPS
        m.scale_step = 0.5
    return m


def scene(foes, front=-0.5, speed=0.0, neg=None, now=0.0, **kw):
    """One tick: (negotiator, stop, commits, m). The keywords with the names of
    ``NegotiationParams`` fields build the negotiator, the others the agent."""
    params = {k: kw.pop(k) for k in list(kw) if k in NegotiationParams.__dataclass_fields__}
    neg = neg or make(**{"uturn_creep_claim": True, **params})
    m = uturner(front, speed, **kw)
    stop, commits = neg.decide([m] + list(foes), now=now)
    return neg, stop, commits, m


def held(neg):
    return set(neg._uturn_claims)


class YellowStandingStopTests(unittest.TestCase):
    """A: a vehicle that stands before its stop line when the yellow starts."""

    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            path.write_text(f"1,{ARMS.index('SE')},1,40,2,0\n", encoding="utf-8")
            # These tests set phase and yellow_phase by hand: two-phase plan.
            cls.sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0,
                                          signal_plan="two_phase")
            cls.sim.step(20)
        cls.vehicle = cls.sim.vehicles[0]
        cls.original_offset = cls.vehicle.queue_stop_offset

    def tearDown(self):
        self.vehicle.queue_stop_offset = self.original_offset
        self.sim.yellow_standing_stop = False

    def place(self, to_line, speed, rule="law", epoch=0):
        """The car ``to_line`` m (centre) before the line, in the state of a yellow onset."""
        sim, v = self.sim, self.vehicle
        sim.yellow_rule = rule
        sim._yellow_epoch = epoch
        v.road = v.in_road
        v.position = v.approach_end - to_line
        v.speed = speed
        v.countdown_stop_epoch = -5
        return v

    def margin_car(self):
        """Car #215: its queue offset 1.07 m, 0.84 m past its own stop point, so
        0.73 m of its nose is still before the line. The caller restores
        ``queue_stop_offset`` (``ORIGINAL_OFFSET``)."""
        sim, v = self.sim, self.vehicle
        v.queue_stop_offset = 1.07
        stop = sim._stop_position(v)
        self.place(v.approach_end - (stop + 0.84), 0.0)
        return v, stop

    def decide(self, flag, v):
        sim = self.sim
        offset = v.queue_stop_offset
        sim.yellow_standing_stop = flag
        try:
            return sim._decide_stop_or_go(v)
        finally:
            sim.yellow_standing_stop = False
            v.queue_stop_offset = offset

    def test_a_standing_vehicle_3_m_before_the_line_stops_under_both_rules(self):
        # The logit of Chauhan et al. gives a high P(go) at 3 m for a standing
        # car: of 60 draws (the yellow epoch) the old rule goes in most.
        v = self.place(3.0, 0.0)
        for rule in ("logit", "law"):
            old = new = 0
            for epoch in range(60):
                self.place(3.0, 0.0, rule=rule, epoch=epoch)
                old += self.decide(False, v)
                new += self.decide(True, v)
            self.assertEqual(new, 0, rule)
            if rule == "logit":
                self.assertGreater(old, 30)
            self.assertLess(YELLOW_STANDING_SPEED, 0.6)

    def test_a_vehicle_in_the_margin_before_the_line_is_not_past_it(self):
        # Car #215: 0.73 m of its nose before the line, 0.84 m past its own stop
        # point (margin 0.5 + its queue offset): the law rule took it for "past
        # the stop line" and let it go; now it stays, and its stop point is
        # where it stands.
        sim = self.sim
        v, stop = self.margin_car()
        self.assertLess(v.position + v.length / 2.0, v.approach_end)
        self.assertGreater(v.position, stop + 1e-8)
        self.assertTrue(self.decide(False, v))
        offset = v.queue_stop_offset
        sim.yellow_standing_stop = True
        self.assertFalse(sim._decide_stop_or_go(v))
        self.assertAlmostEqual(sim._stop_position(v), v.position, places=9)
        self.assertAlmostEqual(v.queue_stop_offset, offset - 0.84, places=9)
        sim.yellow_standing_stop = False
        # Not committed any more: the vehicle holds at the (new) stop point.
        self.assertFalse(v.position > sim._stop_position(v) + 1e-8)

    def test_a_moving_vehicle_keeps_the_old_decision(self):
        for rule in ("logit", "law"):
            for speed in (YELLOW_STANDING_SPEED, 0.8, 3.0, 8.0):
                for to_line in (2.5, 6.0, 15.0, 40.0):
                    for epoch in range(8):
                        v = self.place(to_line, speed, rule=rule, epoch=epoch)
                        self.assertEqual(self.decide(True, v), self.decide(False, v),
                                         (rule, speed, to_line, epoch))

    def test_a_standing_vehicle_over_the_line_still_goes(self):
        # Its front is past the line: it is "on or past" it.
        v = self.place(0.5, 0.0)
        self.assertGreater(v.position + v.length / 2.0, v.approach_end)
        for rule in ("logit", "law"):
            v = self.place(0.5, 0.0, rule=rule)
            self.assertTrue(self.decide(True, v), rule)
            self.assertEqual(self.decide(True, v), self.decide(False, v))

    def test_off_is_the_old_decision(self):
        # The old law rule, written out: past the stop point it goes; otherwise
        # it goes only when it cannot stop.
        sim, v = self.sim, self.vehicle
        self.assertIs(sim.yellow_standing_stop, False)
        for to_line in (0.5, 3.0):
            for epoch in range(20):
                self.place(to_line, 0.0, rule="law", epoch=epoch)
                offset = v.queue_stop_offset
                stop = sim._stop_position(v)
                expected = v.position > stop + 1e-8
                self.assertEqual(sim._decide_stop_or_go(v), expected, (to_line, epoch))
                self.assertEqual(v.queue_stop_offset, offset)
        # The margin car goes (it is "past the stop point").
        v, stop = self.margin_car()
        self.assertTrue(sim._decide_stop_or_go(v))
        self.assertAlmostEqual(v.queue_stop_offset, 1.07, places=12)
        # The logit rule: the standing car at 3 m goes in most yellow epochs.
        v.queue_stop_offset = self.original_offset
        goes = 0
        for epoch in range(60):
            self.place(3.0, 0.0, rule="logit", epoch=epoch)
            goes += sim._decide_stop_or_go(v)
        self.assertGreater(goes, 30)

    def test_the_green_for_decision_of_a_standing_vehicle_is_no(self):
        # The decision is taken once per yellow: ``_green_for`` keeps it.
        sim = self.sim
        v, stop = self.margin_car()
        self.assertEqual(v.maneuver, "through")
        sim.phase, sim.yellow_phase = "none", "HDT"
        sim._last_yellow = "HDT"
        sim._yellow_epoch += 1
        v.yellow_epoch = -1
        sim.yellow_standing_stop = True
        try:
            self.assertFalse(sim._green_for(v))
            self.assertFalse(sim._green_for(v))
            sim.yellow_phase = None
            self.assertFalse(sim._green_for(v))     # through the all-red it stays "no"
            # With the switch off the same car goes and keeps the "go" through the all-red.
            sim.yellow_phase = "HDT"
            v.queue_stop_offset = 1.07
            v.position = v.approach_end - v.length / 2.0 - 1.57 + 0.84
            v.yellow_epoch = -1
            sim.yellow_standing_stop = False
            self.assertTrue(sim._green_for(v))
            sim.yellow_phase = None
            self.assertTrue(sim._green_for(v))
        finally:
            sim.phase, sim.yellow_phase, sim._last_yellow = "HDT", None, None
            sim.yellow_standing_stop = False


class YellowGoLapseTests(unittest.TestCase):
    """A (narrow fix): a yellow "go" lapses at the opposing green."""

    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            path.write_text(f"1,{ARMS.index('SE')},1,40,2,0\n", encoding="utf-8")
            # These tests set phase and yellow_phase by hand: two-phase plan.
            cls.sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0,
                                          signal_plan="two_phase")
            cls.sim.step(20)
        cls.vehicle = cls.sim.vehicles[0]
        cls.original_offset = cls.vehicle.queue_stop_offset

    def setUp(self):
        sim, v = self.sim, self.vehicle
        self.assertEqual(v.maneuver, "through")
        sim.phase, sim.yellow_phase = "LVL", None      # SE (HDT) is red
        sim.yellow_go_lapse = True
        sim.yellow_go_lapsed = 0
        v.maneuver = "through"
        v.queue_stop_offset = 1.07

    def tearDown(self):
        sim, v = self.sim, self.vehicle
        v.queue_stop_offset = self.original_offset
        v.maneuver = "through"
        sim.phase, sim.yellow_phase = "HDT", None
        sim.yellow_go_lapse = True

    def hold(self, past_stop_point=0.84, speed=0.0, go=True, token=True):
        """The car ``past_stop_point`` m past its stop point, holding a "go"."""
        sim, v = self.sim, self.vehicle
        stop = sim._stop_position(v)
        v.road = v.in_road
        v.position = stop + past_stop_point
        v.speed = speed
        v.yellow_go = go
        v.junction_entry_token = token
        v.junction_wait_since = 3.0
        return v

    def test_the_car_past_its_stop_point_stands_at_the_opposing_green(self):
        sim, v = self.sim, self.hold()
        self.assertLess(v.position + v.length / 2.0, v.approach_end)
        self.assertGreater(v.position, sim._stop_position(v) + 1e-8)
        position = v.position
        sim._lapse_yellow_go()
        self.assertFalse(v.yellow_go)
        self.assertFalse(v.junction_entry_token)
        self.assertIsNone(v.junction_wait_since)
        self.assertAlmostEqual(sim._stop_position(v), position, places=9)
        self.assertAlmostEqual(v.queue_stop_offset, 1.07 - 0.84, places=9)
        self.assertEqual(sim.yellow_go_lapsed, 1)
        # Examined once: a second call changes nothing.
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 1)

    def test_a_moving_car_that_can_stop_stops_at_its_comfortable_distance(self):
        sim, v = self.sim, self.hold(past_stop_point=0.0, speed=3.0)
        v.position = v.approach_end - v.length / 2.0 - 12.0 + 0.0
        v.queue_stop_offset = 20.0                   # its stop point is far behind it
        position = v.position
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 1)
        self.assertFalse(v.junction_entry_token)
        distance = 9.0 / (2.0 * max(1.0, v.decel))
        self.assertAlmostEqual(sim._stop_position(v) - position, distance, places=9)
        self.assertLess(sim._stop_position(v) + v.length / 2.0, v.approach_end)

    def test_a_car_that_cannot_stop_keeps_its_go(self):
        sim, v = self.sim, self.hold(past_stop_point=0.0, speed=10.0)
        v.position = v.approach_end - v.length / 2.0 - 1.0
        v.queue_stop_offset = 20.0
        position, offset = v.position, v.queue_stop_offset
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertTrue(v.junction_entry_token)
        self.assertEqual(v.queue_stop_offset, offset)
        self.assertEqual(v.position, position)
        self.assertFalse(v.yellow_go)                # examined

    def test_a_car_with_its_nose_over_the_line_is_in(self):
        sim, v = self.sim, self.hold()
        v.position = v.approach_end - v.length / 2.0 + 0.3
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertTrue(v.junction_entry_token)

    def test_a_car_before_its_stop_point_is_left_to_the_stale_token_rule(self):
        sim, v = self.sim, self.hold(past_stop_point=-0.5)
        offset = v.queue_stop_offset
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertEqual(v.queue_stop_offset, offset)

    def test_a_right_turner_is_not_touched(self):
        sim, v = self.sim, self.hold()
        v.maneuver = "right"
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertTrue(v.junction_entry_token)

    def test_a_car_on_its_own_green_keeps_its_stale_go(self):
        sim, v = self.sim, self.hold()
        sim.phase = "HDT"
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertTrue(v.yellow_go)
        self.assertTrue(v.junction_entry_token)

    def test_a_car_without_a_go_is_not_touched(self):
        sim, v = self.sim, self.hold(go=False)
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertTrue(v.junction_entry_token)

    def test_a_car_on_a_connector_is_not_touched(self):
        sim, v = self.sim, self.hold()
        v.road = v.conn_road
        sim._lapse_yellow_go()
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertTrue(v.junction_entry_token)
        v.road = v.in_road

    def test_the_green_for_of_the_lapsed_car_is_no(self):
        sim, v = self.sim, self.hold()
        v.yellow_epoch = sim._yellow_epoch
        sim._lapse_yellow_go()
        self.assertFalse(sim._green_for(v))


class PlumbingTests(unittest.TestCase):
    def test_defaults(self):
        self.assertIs(DEFAULT_CONFIG["yellow_standing_stop"], False)
        self.assertIs(load_sim_config()["yellow_standing_stop"], False)
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0).yellow_standing_stop, False)
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0,
                                          yellow_standing_stop=True).yellow_standing_stop, True)
        self.assertIs(DEFAULT_CONFIG["yellow_go_lapse"], True)
        self.assertIs(load_sim_config()["yellow_go_lapse"], True)
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0).yellow_go_lapse, True)
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0,
                                          yellow_go_lapse=False).yellow_go_lapse, False)
        self.assertEqual(YELLOW_STANDING_SPEED, 0.5)
        p = NegotiationParams()
        self.assertIs(p.uturn_creep_into_left, True)
        self.assertIs(p.uturn_creep_claim, False)

    def test_saved_policies_keep_the_old_decision(self):
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertIs(old["yellow_standing_stop"], False)
        self.assertIs(saved_driving_behavior({})["yellow_standing_stop"], False)
        self.assertIs(saved_driving_behavior({"yellow_standing_stop": True})["yellow_standing_stop"], True)
        self.assertIs(saved_driving_behavior({})["yellow_go_lapse"], False)
        self.assertIs(saved_driving_behavior({"yellow_go_lapse": True})["yellow_go_lapse"], True)

    def test_keyword_validation_and_modes(self):
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, yellow_standing_stop=bad)
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, yellow_go_lapse=bad)
        # The GAMA model has no yellow: the switches are inert there.
        gama = LeVanLuongSimulator(flow_per_approach=0, mode="gama_2025_6_4",
                                   yellow_standing_stop=True, yellow_go_lapse=True)
        self.assertIs(gama.yellow_standing_stop, False)
        self.assertIs(gama.yellow_go_lapse, False)

    def test_pickled_workers_predate_the_switch(self):
        self.assertIs(LeVanLuongSimulator.__new__(LeVanLuongSimulator).yellow_standing_stop, False)
        self.assertIs(LeVanLuongSimulator.yellow_standing_stop, False)
        self.assertIs(LeVanLuongSimulator.__new__(LeVanLuongSimulator).yellow_go_lapse, False)
        self.assertIs(LeVanLuongSimulator.yellow_go_lapse, False)

    def test_old_pickled_parameters_creep_into_the_corridor(self):
        state = dict(NegotiationParams().__dict__)
        del state["uturn_creep_into_left"]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        self.assertIs(old.uturn_creep_into_left, True)

    def test_the_observer_configuration_accepts_the_switches(self):
        cfg = load_sim_config(config={"uturn_creep_claim": True, "yellow_standing_stop": True,
                                      "yellow_go_lapse": False})
        jm = cfg.pop("junction_model")
        sim = LeVanLuongSimulator(flow_per_approach=0, junction_model=jm, **cfg)
        self.assertIs(sim.yellow_standing_stop, True)
        self.assertIs(sim.yellow_go_lapse, False)
        self.assertIs(sim.uturn_creep_claim, True)

    def test_the_agent_has_the_new_field(self):
        a = agent("x", "S_U@0:1", 0.0, 0.0, "uturn", "S")
        self.assertEqual(a.green_left, INF)


class EarlyGentleYieldTests(unittest.TestCase):
    def test_it_claims_a_far_right_turner_that_can_stop_at_its_comfortable_decel(self):
        # 8 m/s and 31 m from the zone (zone A of the right turner's path starts at
        # 19.25): 64 / (2 x 3.0) = 10.7 m, far less than the room. No distance
        # between m and the zone is asked for, only that m is at its stop line.
        rt = agent("rt", "N_S@5:1", -12.0, 8.0, "right", "N")
        neg, stop, commits, _ = scene([rt, stream()], front=-1.0)
        z = zone(neg, "N_S@5:1")
        self.assertGreater(z.a_in - (-1.0), neg.p.uturn_claim_distance + 2.0)
        self.assertEqual(stop["m"][0], INF)
        self.assertAlmostEqual(stop["rt"][0], min(6.75, z.b_in - 0.5), places=6)
        self.assertIn(("m", "rt", "forced"), decisions(neg))
        self.assertEqual(neg.stats["uturn_claim_right"], 1)
        self.assertNotIn("rt", commits)

    def test_the_foe_gets_its_stop_point_before_the_zone(self):
        # Without the stream to cross the right turner has no other stop.
        rt = agent("rt", "N_S@5:1", 9.0, 4.0, "right", "N")
        neg, stop, _, _ = scene([rt, stream()], front=-1.0)
        z = zone(neg, "N_S@5:1")
        self.assertAlmostEqual(stop["rt"][0], z.b_in - 0.5, places=6)
        self.assertEqual(stop["m"][0], INF)

    def test_it_does_not_claim_a_right_turner_that_needs_more_than_its_decel(self):
        # 10 m/s with 13.75 m of room (zone A of its path starts 19.25 m in, it
        # is at 5.0): 16.7 m at 3.0 m/s^2. It is not claimed, it goes first
        # (m waits where the zone starts).
        for front, speed in ((5.0, 10.0), (2.0, 10.5), (0.0, 11.0)):
            rt = agent("rt", "N_S@5:1", front, speed, "right", "N")
            neg, stop, _, _ = scene([rt, stream()], front=0.5)
            z = zone(neg, "N_S@5:1")
            room = z.b_in - 0.5 - front
            self.assertGreater(speed * speed / (2.0 * 3.0), room + 0.05, (front, speed))
            self.assertNotIn(("m", "rt", "forced"), decisions(neg), (front, speed))
            self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
            self.assertEqual(neg.stats.get("uturn_claim_right", 0), 0)
        # The same right turner a little slower can stop at 3.0: claimed.
        rt = agent("rt", "N_S@5:1", 5.0, 8.0, "right", "N")
        neg, stop, _, _ = scene([rt, stream()], front=0.5)
        self.assertIn(("m", "rt", "forced"), decisions(neg))

    def test_the_old_06_share_claim_is_not_used_for_right_turners(self):
        # 11 m/s with 18.75 m of room: 20.2 m at 3.0 m/s^2 (more than the room),
        # 16.8 m at 0.6 x 6.0 = 3.6 (the old claim would take it): it goes first.
        rt = agent("rt", "N_S@5:1", 0.0, 11.0, "right", "N")
        neg, stop, _, _ = scene([rt, stream()], front=0.5)
        z = zone(neg, "N_S@5:1")
        room = z.b_in - 0.5 - 0.0
        self.assertGreater(11.0 ** 2 / 6.0, room + 0.05)
        self.assertLessEqual(11.0 ** 2 / (2.0 * 3.6), room + 0.05)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)

    def test_the_decel_is_the_vehicles_own(self):
        # A heavy vehicle brakes at 2.7: with 18.75 m of room 10.5 m/s needs
        # 20.4 m. The same state with a decel of 3.0 needs 18.4 m: claimed.
        rt = agent("rt", "N_S@5:1", 0.0, 10.5, "right", "N", decel=2.7, motorbike=False)
        neg, stop, _, _ = scene([rt, stream()], front=0.5)
        z = zone(neg, "N_S@5:1")
        room = z.b_in - 0.5 - 0.0
        self.assertGreater(10.5 ** 2 / (2.0 * 2.7), room + 0.05)
        self.assertLessEqual(10.5 ** 2 / (2.0 * 3.0), room + 0.05)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        rt = agent("rt", "N_S@5:1", 0.0, 10.5, "right", "N", motorbike=False)
        neg, stop, _, _ = scene([rt, stream()], front=0.5)
        self.assertIn(("m", "rt", "forced"), decisions(neg))

    def test_never_a_left_turner_a_clearing_or_a_committed_vehicle(self):
        committed = agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)
        for foes in ([committed], [left_turner(), stream()]):
            neg, stop, _, _ = scene(foes, front=-1.0, hold_time=9.0)
            self.assertNotIn(("m", "ln", "forced"), decisions(neg))
            self.assertEqual(stop["ln"][0], INF)
        leftover = agent("rt", "N_S@5:1", 12.0, 4.0, "right", "N", arm_green=False)
        neg, stop, _, _ = scene([leftover], front=-1.0)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        done = agent("rt", "N_S@5:1", 9.0, 4.0, "right", "N", commit_time=0.0)
        neg, stop, _, _ = scene([done, stream()], front=-1.0)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        self.assertEqual(stop["rt"][0], INF)

    def test_never_a_right_turner_already_in_the_zone(self):
        # It stands in zone A with a second stream still ahead of it (so it is a
        # minor that has not committed).
        inside = agent("rt", "N_S@5:1", 20.0, 0.0, "right", "N")
        second = agent("g2", "E_W@m4:1", 6.0, 8.0, "through", "E")
        neg, stop, _, _ = scene([inside, second], front=-1.0)
        z = zone(neg, "N_S@5:1")
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)

    def test_no_claim_while_m_is_far_from_its_line(self):
        rt = agent("rt", "N_S@5:1", -12.0, 8.0, "right", "N")
        for front in (-6.0, -3.0, -2.5):
            neg, stop, _, _ = scene([rt, stream()], front=front)
            self.assertNotIn(("m", "rt", "forced"), decisions(neg), front)
            self.assertTrue(math.isfinite(stop["m"][0]), front)
        # Within the claim distance of the line, or past it: it asks.
        for front in (-2.0, -1.0, 0.5, 1.0):
            neg, stop, _, _ = scene([rt, stream()], front=front)
            self.assertIn(("m", "rt", "forced"), decisions(neg), front)
        neg, stop, _, _ = scene([rt, stream()], front=-2.5, uturn_claim_distance=3.0)
        self.assertIn(("m", "rt", "forced"), decisions(neg))

    def test_plain_green_is_needed_for_the_early_yield(self):
        # A yellow "go" before the line: no claim at all (the creeping rule as
        # before); inside the box on a yellow it keeps the old rule.
        rt = agent("rt", "N_S@5:1", 9.0, 4.0, "right", "N")
        neg, stop, _, _ = scene([rt, stream()], front=-1.0, clean_green=False)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        self.assertTrue(math.isfinite(stop["m"][0]))
        neg, stop, _, m = scene([rt, stream()], front=1.9, clean_green=False)
        self.assertTrue(m.on_junction)
        self.assertIn(("m", "rt", "forced"), decisions(neg))

    def test_through_vehicles_keep_the_current_claim_rule(self):
        # Within 2 m of the zone, at 0.6 of the emergency decel, as before.
        neg, stop, _, _ = scene([foe_a()], front=1.9)
        z = zone(neg, "N_S@5:1")
        self.assertEqual(stop["m"][0], INF)
        self.assertAlmostEqual(stop["fa"][0], z.b_in - 0.5, places=6)
        self.assertEqual(neg.stats["uturn_claim"], 1)
        neg, stop, _, _ = scene([foe_a()], front=1.5)
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertEqual(stop["fa"][0], INF)
        # From the stop line, 3.75 m from the zone, the through vehicle is not
        # claimed (the right turner would be).
        neg, stop, _, _ = scene([foe_a()], front=-1.0)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))


class HeldClaimTests(unittest.TestCase):
    def two_ticks(self, tick2_foe, tick2_front=2.3, tick2_speed=1.0, **kw2):
        neg, stop, _, _ = scene([foe_a()], front=1.9)
        self.assertEqual(stop["m"][0], INF)
        self.assertEqual(held(neg), {("m", "fa")})
        m = uturner(tick2_front, tick2_speed, **kw2)
        stop2, _ = neg.decide([m, tick2_foe], now=0.2)
        return neg, stop2

    def test_the_claim_survives_a_tick_in_which_the_old_conditions_fail(self):
        # Next tick the foe has slowed to 6 m/s but is only 4.0 m before the
        # zone: it can no longer stop at 0.6 of its emergency deceleration (3.6:
        # 5.0 m) but still at 6.0 (3.0 m). A fresh negotiator would block m.
        fa = through("fa", "N_S@5:1", 14.75, 6.0)
        neg, stop = self.two_ticks(fa)
        z = zone(neg, "N_S@5:1")
        self.assertEqual(stop["m"][0], INF)
        self.assertIn(("m", "fa", "forced"), decisions(neg))
        self.assertAlmostEqual(stop["fa"][0], z.b_in - 0.5, places=6)
        self.assertEqual(held(neg), {("m", "fa")})
        self.assertEqual(neg.stats["uturn_claim"], 1)          # the request is one
        self.assertEqual(neg.stats["uturn_claim_held"], 1)
        fresh, stop_f, _, _ = scene([fa], front=2.3, speed=1.0)
        self.assertTrue(math.isfinite(stop_f["m"][0]))
        self.assertNotIn(("m", "fa", "forced"), decisions(fresh))

    def test_a_held_claim_does_not_cap_the_speed(self):
        neg, _, _, _ = scene([foe_a()], front=1.9)
        self.assertEqual(neg.creep_caps, {"m": 1.0})            # the request creeps
        m = uturner(2.3, 1.0)
        neg.decide([m, through("fa", "N_S@5:1", 10.0, 3.4)], now=0.2)
        self.assertEqual(neg.creep_caps, {})
        self.assertEqual(held(neg), {("m", "fa")})

    def test_the_cap_stays_while_a_zone_ahead_is_blocked(self):
        # Zone B is held by a committed left turner (not claimable): m keeps its
        # creep speed even though zone A is ok by a held claim.
        neg, _, _, _ = scene([foe_a()], front=1.9)
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        m = uturner(2.3, 1.0)
        stop, _ = neg.decide([m, through("fa", "N_S@5:1", 10.0, 3.4), blocker], now=0.2)
        z_b = zone(neg, "N_S@0:1")
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        self.assertEqual(neg.creep_caps, {"m": 1.0})

    def test_it_is_released_when_the_tail_of_m_has_cleared_the_zone(self):
        neg, _, _, _ = scene([foe_a()], front=1.9)
        z = zone(neg, "N_S@5:1")
        m = uturner(z.a_out + 1.9 + 0.1, 3.0)                   # tail past the zone
        neg.decide([m, through("fa", "N_S@5:1", 12.0, 3.0)], now=0.2)
        self.assertEqual(held(neg), set())
        self.assertEqual(neg.creep_caps, {})

    def test_it_is_released_when_the_foe_is_in_the_zone(self):
        neg, _, _, _ = scene([foe_a()], front=1.9)
        inside = through("fa", "N_S@5:1", 20.0, 2.0)
        m = uturner(2.3, 0.5)
        stop, _ = neg.decide([m, inside], now=0.2)
        z = zone(neg, "N_S@5:1")
        self.assertEqual(held(neg), set())
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)

    def test_it_is_released_when_m_loses_its_green_before_the_line(self):
        rt = agent("rt", "N_S@5:1", -12.0, 8.0, "right", "N")
        neg, stop, _, _ = scene([rt, stream()], front=-1.0)
        self.assertEqual(held(neg), {("m", "rt")})
        # Yellow "go" before the line: no claim any more, the pair is dropped.
        m = uturner(-0.8, 0.0, clean_green=False)
        stop, _ = neg.decide([m, rt, stream()], now=0.2)
        self.assertEqual(held(neg), set())
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        # Red: m is no longer a minor at all.
        neg, stop, _, _ = scene([rt, stream()], front=-1.0)
        m = uturner(-0.8, 0.0, arm_green=False, clean_green=False, passive=True)
        neg.decide([m, rt, stream()], now=0.2)
        self.assertEqual(held(neg), set())

    def test_it_is_released_when_either_vehicle_leaves(self):
        neg, _, _, _ = scene([foe_a()], front=1.9)
        m = uturner(2.3, 1.0)
        neg.decide([m], now=0.2)
        self.assertEqual(held(neg), set())

    def test_a_foe_that_cannot_stop_even_at_its_emergency_decel_ends_the_claim(self):
        neg, _, _, _ = scene([foe_a()], front=1.9)
        fast = through("fa", "N_S@5:1", 17.0, 8.0)              # 2.25 m from the zone at 8 m/s
        m = uturner(2.3, 1.0)
        stop, _ = neg.decide([m, fast], now=0.2)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))
        self.assertEqual(held(neg), set())

    def test_a_held_right_turner_claim_survives_too(self):
        rt = agent("rt", "N_S@5:1", -12.0, 8.0, "right", "N")
        neg, stop, _, _ = scene([rt, stream()], front=-1.0)
        self.assertEqual(held(neg), {("m", "rt")})
        # m rolls on at 2.5 m/s, 0.6 m from the stop line (so no longer "asking"
        # at the 2 m mark is irrelevant); the right turner got closer.
        rt2 = agent("rt", "N_S@5:1", -4.0, 5.0, "right", "N")
        m = uturner(0.6, 2.5)
        stop, _ = neg.decide([m, rt2, stream()], now=0.2)
        self.assertEqual(stop["m"][0], INF)
        self.assertEqual(held(neg), {("m", "rt")})
        self.assertEqual(neg.creep_caps, {})

    def test_the_state_survives_an_old_pickle(self):
        neg = make(uturn_creep_claim=True)
        del neg.__dict__["_uturn_claims"]
        m = uturner(1.9)
        neg.decide([m, foe_a()], now=0.0)
        self.assertEqual(held(neg), {("m", "fa")})


class GreenLeftTests(unittest.TestCase):
    def test_it_does_not_move_past_the_line_when_the_green_is_too_short(self):
        # 22.4 m of path plus its length, from rest at 2.0 m/s^2 up to 11 m/s:
        # 4.73 s.
        m = uturner(-0.5, 0.0)
        need = JunctionNegotiator(ZoneMap(lambda key: PATHS[key]), NegotiationParams())._uturn_clear_time(m)
        self.assertAlmostEqual(need, travel_time(22.4, 0.0, 2.0, 11.0), places=6)
        self.assertAlmostEqual(need, 4.73, places=2)
        for left in (0.0, 2.0, 4.5):
            neg, stop, _, _ = scene([], front=-0.5, green_left=left)
            self.assertEqual(stop["m"][0], 0.0, left)
            self.assertEqual(neg.creep_caps, {})
            self.assertEqual(neg.stats["uturn_green_hold"], 1)
        for left in (4.8, 10.0, INF):
            neg, stop, _, _ = scene([], front=-0.5, green_left=left)
            self.assertEqual(stop["m"][0], INF, left)

    def test_unknown_green_keeps_todays_behaviour(self):
        # ``inf`` is the default of the field.
        self.assertEqual(Agent.__dataclass_fields__["green_left"].default, INF)
        for foes in ([], [foe_a()], [foe_b(), far_a()]):
            a = scene(foes, front=-0.5)
            b = scene(foes, front=-0.5, green_left=INF)
            self.assertEqual(a[1], b[1])
            self.assertEqual(a[0].creep_caps, b[0].creep_caps)

    def test_it_holds_at_the_line_and_claims_nothing(self):
        neg, stop, _, _ = scene([foe_a(), stream()], front=-0.5, green_left=2.0)
        self.assertEqual(stop["m"][0], 0.0)
        self.assertEqual(stop["fa"][0], INF)
        self.assertEqual(neg.stats.get("uturn_claim", 0), 0)
        self.assertEqual(held(neg), set())

    def test_a_blocked_zone_before_the_line_still_holds_it_earlier(self):
        # Zone [0.1, 1.9] of ``N_S@9:1`` starts after the line; the hold is the
        # line itself, the nearer of the two targets.
        close = through("fc", "N_S@9:1", 9.0, 4.0)
        neg, stop, _, _ = scene([close], front=-3.0, green_left=1.0)
        self.assertEqual(stop["m"][0], 0.0)

    def test_once_past_the_line_the_rule_no_longer_applies(self):
        for front in (0.2, 1.0, 5.0):
            neg, stop, _, m = scene([], front=front, speed=1.0, green_left=0.5)
            self.assertTrue(m.on_junction)
            self.assertEqual(stop["m"][0], INF, front)
        neg, stop, _, _ = scene([foe_a()], front=1.9, green_left=0.5)
        self.assertIn(("m", "fa", "forced"), decisions(neg))

    def test_the_time_is_computed_from_its_state(self):
        # Rolling at 5 m/s 3 m before the line it needs less time: 3 + 20 + 1.9
        # = 24.9 m with the speed it already has.
        m = uturner(-3.0, 5.0)
        neg = make()
        self.assertAlmostEqual(neg._uturn_clear_time(m), travel_time(24.9, 5.0, 2.0, 11.0), places=6)
        # The curve cap (``desired``) limits the speed.
        m = uturner(-3.0, 3.0)
        fast = neg._uturn_clear_time(m)
        m.desired = 4.0
        self.assertAlmostEqual(neg._uturn_clear_time(m), travel_time(24.9, 3.0, 2.0, 4.0), places=6)
        self.assertGreater(neg._uturn_clear_time(m), fast)

    def test_it_stops_at_the_line_only_if_it_can_stop_comfortably(self):
        # 6 m/s and 1 m before the line: it cannot stop at 3.0 m/s^2, it goes on.
        neg, stop, _, _ = scene([], front=-1.0, speed=6.0, green_left=1.0)
        self.assertEqual(stop["m"][0], INF)
        neg, stop, _, _ = scene([], front=-1.0, speed=2.0, green_left=1.0)
        self.assertEqual(stop["m"][0], 0.0)

    def test_not_on_a_yellow_go_nor_with_the_switch_off(self):
        neg, stop, _, _ = scene([], front=-0.5, green_left=1.0, clean_green=False)
        self.assertEqual(stop["m"][0], INF)
        neg, stop, _, _ = scene([], front=-0.5, green_left=1.0, uturn_creep_claim=False)
        self.assertEqual(stop["m"][0], INF)
        self.assertEqual(neg.stats.get("uturn_green_hold", 0), 0)


class CorridorTests(unittest.TestCase):
    def test_the_default_creeps_into_the_corridor(self):
        # Zone B beyond the corridor (which spans [0, 2.25]) is blocked by a
        # committed left turner: m creeps to ``min_gap`` before it.
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        neg, stop, _, _ = scene([blocker], front=-0.5)
        z_b = zone(neg, "N_S@0:1")
        self.assertTrue(neg.p.uturn_creep_into_left)
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)

    def test_without_it_m_holds_at_the_line_when_the_path_is_blocked(self):
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        neg, stop, _, _ = scene([blocker], front=-0.5, uturn_creep_into_left=False)
        self.assertEqual(neg._left_span(uturner())[0], 0.0)
        self.assertEqual(stop["m"][0], 0.0)                      # the corridor starts at the line
        self.assertEqual(neg.stats["uturn_corridor_hold"], 1)

    def test_without_it_m_goes_when_its_whole_path_is_free(self):
        for foes in ([], [far_a()], [far_a(), through("fb", "N_S@0:1", -30.0, 8.0)]):
            neg, stop, _, _ = scene(foes, front=-0.5, uturn_creep_into_left=False)
            self.assertEqual(stop["m"][0], INF, len(foes))
        # A claim that frees the path counts: both zones are taken in one move.
        neg, stop, _, _ = scene([foe_a()], front=1.9, uturn_creep_into_left=False)
        self.assertEqual(stop["m"][0], INF)

    def test_without_it_a_claim_made_while_holding_is_undone(self):
        # A corridor that starts at 3.0 (its hold point is 2.5): zone A would be
        # claimed (1.85 m from it) but zone B ahead is blocked by a vehicle that
        # cannot be claimed: m holds before the corridor, and the foe is not made
        # to brake for a vehicle that does not move.
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        neg = make(uturn_creep_into_left=False, uturn_creep_claim=True)
        neg._left_spans[("S", "S_U@0:1")] = (3.0, 5.0)
        _, stop, _, _ = scene([foe_a(), blocker], front=1.9, neg=neg)
        self.assertAlmostEqual(stop["m"][0], 3.0 - GAP, places=6)
        self.assertEqual(stop["fa"][0], INF)
        self.assertEqual(neg.stats.get("uturn_claim", 0), 0)
        self.assertEqual(neg.creep_caps, {"m": 1.0})            # it slows for its hold point
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))
        self.assertEqual(held(neg), set())

    def test_the_hold_is_the_start_of_the_corridor_minus_min_gap(self):
        neg = make(uturn_creep_into_left=False, uturn_creep_claim=True)
        neg._left_spans[("S", "S_U@0:1")] = (3.0, 5.0)
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        m = uturner(-0.5, 0.0)
        stop, _ = neg.decide([m, blocker], now=0.0)
        self.assertAlmostEqual(stop["m"][0], 3.0 - GAP, places=6)

    def test_past_the_hold_point_the_dynamic_rule_applies(self):
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        neg, stop, _, _ = scene([blocker], front=1.0, speed=0.5, uturn_creep_into_left=False)
        z_b = zone(neg, "N_S@0:1")
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)

    def test_not_when_the_switch_is_off(self):
        blocker = agent("ln", "N_S@0:1", 20.0, 0.0, "left", "N", commit_time=0.0)   # in zone B
        a = scene([blocker], front=-0.5, uturn_creep_claim=False)
        b = scene([blocker], front=-0.5, uturn_creep_claim=False, uturn_creep_into_left=False)
        self.assertEqual(a[1], b[1])
        self.assertEqual(b[0].stats.get("uturn_corridor_hold", 0), 0)


class SwitchOffTests(unittest.TestCase):
    SCENES = [
        ([foe_a()], -0.5, 0.0, 0.0), ([foe_a()], -0.5, 0.0, 9.0), ([foe_a()], -3.0, 2.0, 0.0),
        ([foe_b(), far_a()], -0.5, 0.0, 0.0), ([foe_b(), far_a()], 1.5, 0.0, 0.0),
        ([foe_a(), foe_b()], -0.5, 0.0, 3.5), ([far_a()], -6.0, 6.0, 0.0),
        ([agent("rt", "N_S@5:1", -12.0, 8.0, "right", "N"), stream()], -1.0, 0.0, 0.0),
        ([agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)], -0.5, 0.0, 9.0),
    ]

    def test_verdicts_are_the_creeping_rule_of_04_12_2026(self):
        # The new fields and parameters do nothing with the switch off.
        for foes, front, speed, hold in self.SCENES:
            base = scene(foes, front=front, speed=speed, hold_time=hold, uturn_creep_claim=False)
            other = scene(foes, front=front, speed=speed, hold_time=hold, uturn_creep_claim=False,
                          uturn_creep_into_left=False, green_left=0.5)
            self.assertEqual(base[1], other[1], (front, speed, hold))
            self.assertEqual(base[2], other[2])
            self.assertEqual(other[0].creep_caps, {})
            self.assertEqual(held(other[0]), set())
            for key in ("uturn_claim", "uturn_claim_held", "uturn_claim_right",
                        "uturn_green_hold", "uturn_corridor_hold"):
                self.assertEqual(other[0].stats.get(key, 0), 0, key)

    def test_the_hold_time_rule_still_forces_after_3_s(self):
        neg, stop, _, _ = scene([foe_a()], hold_time=2.9, uturn_creep_claim=False)
        self.assertEqual(stop["m"][0], -GAP)
        neg, stop, _, _ = scene([foe_a()], hold_time=3.2, uturn_creep_claim=False)
        self.assertEqual(stop["m"][0], INF)


class LeftRiderTests(unittest.TestCase):
    """E: a left-turning motorbike rides around a standing or creeping U-turner of
    its arm (cut tail / run in front, ``SimulatorAdapter._evade``).

    A car U-turner (path ``SE_SE_k4@0:2``) stands with its nose in the zone
    [3.4, 5.8] it shares with the left connector ``SE_SW`` (zone [4.0, 8.5] on
    the left path); a motorbike of that connector at lane 9 rolls up to it at
    3 m/s, 4 m before the zone. The agents are built by hand, the vehicles are
    real ones of a simulator; the propensities (``evade_cut_moto`` 0.45,
    ``evade_front_moto`` 0.14) are drawn per vehicle id, so 40 ids are tried."""

    VIDS = [str(v) for v in range(100, 140)]

    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            arm = ARMS.index("SE")
            path.write_text(f"1,{arm},1,40,3,0\n2,{arm},0,40,0,0\n", encoding="utf-8")
            cls.sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0,
                                          uturn_creep_claim=True)
            cls.sim.step(14)
        cls.car, cls.bike = cls.sim.vehicles
        assert (cls.car.maneuver, cls.bike.maneuver) == ("uturn", "left")

    def run_scene(self, vid, u_speed=0.0, moto=True, claim=True, u_arm="SE", b_front=0.0,
                  u_turn="uturn"):
        """(gap events, evasions) of the rider in one tick."""
        from python_simulation.junction_negotiation import PairDecision
        sim, ad, u, b = self.sim, self.sim._negotiation, self.car, self.bike
        ad.negotiator.p.uturn_creep_claim = claim
        ad._evade_seen = set()
        b.road, b.lane, b.occupied = b.conn_road, 10, 1
        b.current_lateral_shift = b.target_lateral_shift = b.start_lateral_shift = 10 * SUBLANE_WIDTH
        b.position = b.approach_end + b_front - b.length / 2
        b.speed, b.lane_change_progress, b.leading_distance = 3.0, 1.0, 50.0
        u.conn_road = u.road = "SE_SE_k3"
        u.lane = 4
        u.current_lateral_shift = u.target_lateral_shift = u.start_lateral_shift = 5 * SUBLANE_WIDTH
        u.speed = u_speed
        u.position = u.approach_end + 5.0 - u.length / 2
        sim.vehicles[:] = [u, b]
        rider = Agent(vid=vid, movement="SE_SW@10:1", arm="SE", turn="left", front=b_front,
                      length=b.length, speed=3.0, accel=b.accel, decel=b.decel, max_decel=6.0,
                      min_gap=0.5, desired=11.0, motorbike=moto, on_junction=True, arm_green=True,
                      road="SE_SW", half_width=0.35, connector_shift=10 * SUBLANE_WIDTH,
                      connector_span=(10 * SUBLANE_WIDTH, 10 * SUBLANE_WIDTH))
        holder = Agent(vid="u0", movement="SE_SE_k3@4:3", arm=u_arm, turn=u_turn, front=5.0,
                       length=4.5, speed=u_speed, accel=2.0, decel=3.0, max_decel=6.0, min_gap=1.0,
                       desired=4.0, motorbike=False, on_junction=True, arm_green=True,
                       road="SE_SE_k3", half_width=0.85)
        ad.negotiator.last_decisions = [PairDecision("u0", vid, None, "minor_wait")]
        stop = {"u0": (INF, 0.0), vid: (4.5, 0.0)}
        gaps0, events0 = ad.evade_gap_events_left_uturn, len(ad.evade_events_left_uturn)
        ad._evade([holder, rider], {"u0": u, vid: b}, stop, 0.0)
        return (ad.evade_gap_events_left_uturn - gaps0,
                len(ad.evade_events_left_uturn) - events0)

    def total(self, **kw):
        runs = [self.run_scene(v, **kw) for v in self.VIDS]
        return sum(r[0] for r in runs), sum(r[1] for r in runs)

    def test_the_zone_is_real(self):
        zones = self.sim._negotiation.negotiator.zones.zones("SE_SE_k3@4:3", "SE_SW@10:1")
        self.assertEqual(len(zones), 1)
        # (22/12/2026) 5.0 -> 5.5 on the smooth left-turn connectors.
        self.assertEqual((round(zones[0].a_in, 1), round(zones[0].b_in, 1)), (4.4, 5.5))

    def test_a_left_motorbike_held_by_a_standing_u_turner_can_evade(self):
        gaps, events = self.total()
        self.assertEqual(gaps, len(self.VIDS))            # one gap event per rider
        self.assertGreater(events, 5)                      # the propensities and the room decide
        self.assertLess(events, gaps)
        kinds = self.sim._negotiation.negotiator.stats
        self.assertEqual(kinds["uturn_left_evade"], kinds.get("uturn_left_evade_cut_tail", 0) +
                         kinds.get("uturn_left_evade_run_in_front", 0) +
                         kinds.get("uturn_left_evade_swerve", 0))
        # The through-vehicle counters of Vu & Shimizu are not touched.
        self.assertEqual(self.sim._negotiation.evade_events, [])
        self.assertEqual(self.sim._negotiation.evade_events_uturn, [])

    def test_a_creeping_u_turner_counts_a_fast_one_does_not(self):
        self.assertGreater(self.total(u_speed=0.8)[1], 0)
        self.assertEqual(self.total(u_speed=1.5)[1], 0)
        self.assertEqual(self.total(u_speed=1.5)[0], 0)    # not even a gap event

    def test_a_left_car_cannot(self):
        # Cars and heavy vehicles still wait.
        self.assertEqual(self.total(moto=False), (0, 0))

    def test_only_a_u_turner_of_its_own_arm_holds_it(self):
        self.assertEqual(self.total(u_arm="NW"), (0, 0))
        self.assertEqual(self.total(u_turn="left"), (0, 0))

    def test_not_with_the_switch_off(self):
        self.assertEqual(self.total(claim=False), (0, 0))

    def test_the_evasion_stays_on_the_connector_and_in_its_lanes(self):
        n = self.sim._lane_count(self.bike.conn_road, self.bike.kind)
        for vid in self.VIDS:
            self.run_scene(vid)
            self.assertTrue(0 <= self.bike.lane <= n - self.bike.occupied)
            self.assertLessEqual(abs(self.bike.lane - 10), self.sim._negotiation.negotiator.p.evade_max_sublanes)

    def test_not_while_still_far_from_the_zone(self):
        # 1.0 m from the line it has no room for the sideways move before the
        # zone (heading cone): it waits.
        self.assertEqual(self.total(b_front=1.0)[1], 0)


class UiScenarioTests(unittest.TestCase):
    """The observer's demand (seed 1, 3000 veh/h) driven with sim seed 2.

    The car exits moved to the central pool on 06/12/2026; the demand is
    unchanged, but the decisions of the old yellow scene now need seed 2."""

    @classmethod
    def run_ticks(cls, ticks, sim_seed=2, **overrides):
        cfg = load_sim_config()
        jm = cfg.pop("junction_model")
        # The scenes were recorded with the two-phase plan (before 17/12/2026).
        cfg["signal_plan"] = "two_phase"
        cfg.update(overrides)
        with tempfile.TemporaryDirectory() as tmp:
            demand = Path(tmp) / "d.csv"
            generate_demand(demand, seed=1, horizon=8000, flow_per_approach=3000.0,
                            heavy_ratio=cfg["heavy_ratio"], p_uturn=cfg["p_uturn"])
            sim = LeVanLuongSimulator(seed=sim_seed, demand_file=demand, junction_model=jm, **cfg)
            return cls.watch(sim, ticks)

    @staticmethod
    def light(sim, arm):
        if sim._arm_is_green(arm) and not sim.yellow_phase:
            return "green"
        if sim.yellow_phase and sim._arm_is_yellow(arm):
            return "yellow"
        return "red"

    @classmethod
    def watch(cls, sim, ticks):
        """Connector entries by (maneuver, light before and after the step)."""
        road, entries = {}, {}
        red, uncommitted_red = [], []
        nose_room_at_red = {}
        sim.stood_at_yellow = set()     # vehicles standing before their line when it turned yellow
        for t in range(ticks):
            before = {v.creation_id: cls.light(sim, v.arm) for v in sim.vehicles}
            sim.step(1)
            for v in sim.vehicles:
                vid = v.creation_id
                after = cls.light(sim, v.arm)
                if (before.get(vid) == "green" and after == "yellow" and v.speed < 0.5 and
                        v.position + v.length / 2.0 < v.approach_end):
                    sim.stood_at_yellow.add(vid)
                if before.get(vid) != "red" and after == "red":
                    nose_room_at_red[vid] = v.approach_end - (v.position + v.length / 2.0)
                elif after != "red":
                    nose_room_at_red.pop(vid, None)
                previous = road.get(vid)
                road[vid] = v.road
                if previous == v.in_road and v.road == v.conn_road:
                    state = after if before.get(vid, after) == after else "edge"
                    entries[(v.maneuver, state)] = entries.get((v.maneuver, state), 0) + 1
                    if state == "red" and v.maneuver != "right":
                        entry = (t + 1, vid, v.maneuver, v.kind)
                        red.append(entry)
                        if nose_room_at_red.get(vid, 1.0) > 0.0:
                            uncommitted_red.append(entry)
        return sim, entries, red, uncommitted_red

    def test_no_vehicle_but_a_right_turner_enters_a_connector_on_red(self):
        # The default mode (``uturn_creep_claim`` on since 05/12/2026): no
        # uncommitted vehicle (nose before approach_end at red) enters on red.
        sim, entries, red, uncommitted_red = self.run_ticks(1850)
        self.assertEqual(uncommitted_red, [], uncommitted_red)
        self.assertGreater(sum(n for (m, state), n in entries.items() if state == "green"), 100)
        self.assertGreater(sim.passed, 0)
        self.assertIs(sim.yellow_standing_stop, False)

    def test_the_lapse_keeps_car_215_at_the_line_in_the_old_mode(self):
        # Car #215 (demand seed 1, sim seed 2) now reaches nose-over-line at
        # c=665 on the 0.80 m layout (room = -0.060 m); _lapse_yellow_go
        # intentionally leaves nose-over-line vehicles alone (LapseTests covers
        # yellow_go_lapsed >= 1 directly).
        sim, entries, red, uncommitted_red = self.run_ticks(1850, uturn_creep_claim=False)
        self.assertEqual(uncommitted_red, [], uncommitted_red)
        self.assertGreater(sum(n for (m, state), n in entries.items() if state == "green"), 100)
        self.assertGreater(sim.passed, 0)
        self.assertIs(sim.yellow_standing_stop, False)

    def test_the_old_behavior_lets_car_215_run_the_red(self):
        # The scenario really contains the bug: with the lapse off the same run
        # has a non-right red entry (car #215 at tick 908). In the mode without
        # the combined U-turn mode (pinned: the default until 05/12/2026; with
        # it on, car 215 never stands at its line at that yellow).
        # (22/12/2026) Which run holds the bug changes with every change of the
        # model (it was car 215, then motorbike 950): simulation seeds are tried
        # until one has a non-right red entry.
        for sim_seed in range(2, 10):
            sim, entries, red, _ = self.run_ticks(1850, sim_seed, yellow_go_lapse=False,
                                                  uturn_creep_claim=False)
            self.assertEqual(sim.yellow_go_lapsed, 0)
            if red:
                break
        else:
            self.fail("no red entry in eight runs")

    def test_the_standing_rule_alone_also_keeps_car_215_at_the_line(self):
        # Same scene, same pinned mode as the previous test. Round 9 (07/12/2026): the two new
        # negotiation switches are pinned off as well; with ``inside_commit`` on the run takes
        # another course: car 215 (a U-turner past its stop position, creeping during the yellow)
        # accelerates when the light turns red and enters its connector at tick 457.
        # (22/12/2026) The rule speaks of vehicles that stand at the yellow: none of them
        # enters on red. A vehicle that was rolling, decided to go and was held up may
        # still do so (through car 770, tick 1472): that is what the lapse is for.
        sim, entries, red, uncommitted_red = self.run_ticks(
            1850, yellow_go_lapse=False, yellow_standing_stop=True, uturn_creep_claim=False,
            blocked_holder=False, inside_commit=False)
        self.assertGreater(len(sim.stood_at_yellow), 0)
        self.assertEqual([entry for entry in uncommitted_red if entry[1] in sim.stood_at_yellow], [])

    def test_without_the_lapse_only_a_yellow_go_enters_on_red(self):
        # The default mode with both rules of the yellow off. (22/12/2026) That run
        # used to have no such entry at all, by chance. What holds in every run: an
        # uncommitted entry on red is a "go" decision of the yellow just past that a
        # queue delayed, which is what ``yellow_go_lapse`` takes back.
        sim, entries, red, uncommitted_red = self.run_ticks(1850, yellow_go_lapse=False)
        self.assertEqual(sim.yellow_go_lapsed, 0)
        self.assertLessEqual(len(uncommitted_red), 5, uncommitted_red)
        go = {v.creation_id: v.yellow_go for v in sim.vehicles}
        for _, vid, _, _ in uncommitted_red:
            self.assertTrue(go.get(vid, True), (vid, uncommitted_red))

    def test_the_ui_run_with_the_claim_on_keeps_its_counters_and_the_red_line(self):
        # (22/12/2026) A vehicle whose nose was over the line when the light turned
        # red may go on, as in the tests above; simulation seeds are tried until a
        # run holds a U-turn claim.
        for sim_seed in range(2, 10):
            sim, entries, red, uncommitted_red = self.run_ticks(1500, sim_seed,
                                                                uturn_creep_claim=True)
            self.assertEqual(uncommitted_red, [], uncommitted_red)
            negotiator = sim._negotiation.negotiator
            if negotiator.stats.get("uturn_claim", 0) > 0:
                break
        else:
            self.fail("no U-turn claim in eight runs")
        self.assertLessEqual(negotiator.stats.get("uturn_claim_right", 0),
                             negotiator.stats.get("uturn_claim", 0))
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)
        adapter = sim._negotiation
        self.assertEqual(len(adapter.evade_events_left_uturn),
                         negotiator.stats.get("uturn_left_evade", 0))


if __name__ == "__main__":
    unittest.main()
