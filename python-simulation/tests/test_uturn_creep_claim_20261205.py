"""U-turner that creeps into the box and claims the lane (05/12/2026,
``uturn_creep_claim``).

A U-turner whose arm is plain green (or that is already inside the box) takes
the zones of its path one by one instead of holding before the same-arm
left-turn corridor, stops ``min_gap`` before the first zone it cannot take,
creeps at ``uturn_creep_speed`` while a zone ahead is blocked, and claims
("forced") a zone from a through vehicle blocked by the gap model, or from a
right turner that has not committed, as soon as its front is within
``uturn_claim_distance`` of it and the foe can still stop at
``logit_force_decel_share`` of its emergency deceleration. Never a left turner,
another minor, a clearing, leftover or committed vehicle. (Round 3, 05/12/2026:
on plain green a right turner is claimed early, from the head of the lane, when
it can stop at its comfortable deceleration; see test_uturn_round3_20261205.)

Synthetic layout of tests/test_uturn_creep_20261204.py: m is a motorbike-sized
U-turner of arm S on ``S_U@0:1`` (s = 10 - x), zone A of the through foe
``N_S@5:1`` is [3.75, 5.25] (inside the old segment, H1 = 4.45), zone B of
``N_S@0:1`` is [9.25, 10.75]; ``N_S@9:1`` crosses before the stop line
(zone [0.1, 1.9]).
"""
import math
import tempfile
import unittest
from pathlib import Path

from python_simulation.demand import generate_demand
from python_simulation.junction_negotiation import (
    Agent, JunctionNegotiator, NegotiationParams, ZoneMap)
from python_simulation.python_sim import ARMS, LeVanLuongSimulator
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior
from test_junction_negotiation import agent, line
from test_uturn_creep_20261204 import CREEP_PATHS, GAP, HOLD, H1, far_a, foe_a, foe_b, through

PATHS = dict(CREEP_PATHS)
PATHS["N_S@9:1"] = line((9.0, 20.0), (9.0, -20.0))      # crosses m at x = 9: zone before the line
PATHS["N_S@2:1"] = line((2.0, 20.0), (2.0, -20.0))      # crosses m at x = 2: zone [7.1, 8.9]
PATHS["E_W@4:1"] = line((-20.0, 4.0), (20.0, 4.0))      # a stream ahead of a right turner at s = 16
CLAIM = {"uturn_creep_claim": True}


def make(corridor=True, **params):
    neg = JunctionNegotiator(ZoneMap(lambda key: PATHS[key], lateral_margin=0.2),
                             NegotiationParams(**params))
    if corridor:
        neg.left_bands = lambda arm: ["S_L@0:1"] if arm == "S" else []
    return neg


def scene(foes, front=-0.5, speed=0.0, hold_time=0.0, movement="S_U@0:1", clean_green=True,
          **params):
    """One tick with U-turner m and ``foes``: (negotiator, stop, commits, m)."""
    neg = make(**params)
    m = agent("m", movement, front, speed, "uturn", "S", hold_time=hold_time,
              clean_green=clean_green)
    m.group_moto = 1
    stop, commits = neg.decide([m] + list(foes), now=0.0)
    return neg, stop, commits, m


def zone(neg, foe_movement, movement="S_U@0:1"):
    return neg.zones.zones(movement, foe_movement)[0]


def decisions(neg):
    return [(d.first, d.second, d.reason) for d in neg.last_decisions]


def right_turner(front=9.0, speed=4.0, **kw):
    # A right turner on foe A's path that has not committed: it still has the
    # stream ``g`` to cross (it is inside its zone at s = 8).
    return agent("rt", "N_S@5:1", front, speed, "right", "N", **kw)


def stream():
    return agent("g", "E_W@0:1", 6.0, 8.0, "through", "E")


def left_turner(front=9.0, speed=4.0, **kw):
    return agent("ln", "N_S@5:1", front, speed, "left", "N", **kw)


class StopsBeforeTheBlockedZoneTests(unittest.TestCase):
    def test_a_blocked_zone_it_cannot_claim_holds_it_before_that_zone(self):
        # A committed left turner holds zone A (not claimable). With the switch
        # off m waits before the corridor (its hold point, -0.5); on, it creeps
        # to ``min_gap`` before the zone and waits there.
        left = agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)
        neg, stop, _, _ = scene([left], hold_time=9.0)
        self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
        self.assertEqual(neg.creep_caps, {})
        neg, stop, _, _ = scene([left], hold_time=9.0, **CLAIM)
        z = zone(neg, "N_S@5:1")
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertGreater(stop["m"][0], HOLD - GAP + 3.0)
        self.assertEqual(stop["ln"][0], math.inf)
        self.assertNotIn(("m", "ln", "forced"), decisions(neg))

    def test_no_stand_between_the_corridor_and_h1_is_required_any_more(self):
        # The old rule never stood between the corridor and H1; this one stands
        # where the blocked zone starts, even inside that span.
        left = agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)
        neg, stop, _, m = scene([left], **CLAIM)
        self.assertLess(stop["m"][0], H1)
        self.assertGreater(stop["m"][0], HOLD)

    def test_it_takes_the_free_zones_and_stops_before_the_first_blocked_one(self):
        # Zone A is free (its vehicle is far away), zone B is held by a vehicle
        # that cannot be claimed from here (8.25 m away): it passes A and
        # stops before B.
        neg, stop, _, _ = scene([foe_b(), far_a()], front=1.0, **CLAIM)
        z_b = zone(neg, "N_S@0:1")
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        self.assertEqual(neg.stats.get("uturn_whole_path_wait", 0), 0)

    def test_the_same_for_an_approaching_u_turner_that_has_decided_nothing(self):
        # Far from its first zone it is still undecided: it heads for the same
        # stop point, but it is not creeping yet (no speed cap).
        near = through("fa", "N_S@5:1", 13.0, 6.0)   # cannot stop at the comfortable decel
        neg, stop, _, _ = scene([near], front=-6.0, speed=6.0, **CLAIM)
        z = zone(neg, "N_S@5:1")
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertEqual(neg.creep_caps, {})


class ClaimTests(unittest.TestCase):
    def test_a_through_vehicle_that_can_stop_is_claimed_within_the_distance(self):
        # Foe A blocks by the gap model, can stop at 0.6 of its emergency
        # decel. Within 2 m of zone A (front >= 1.75) m claims it at once: no
        # hold-time wait; the foe gets a stop point before the zone.
        neg, stop, _, _ = scene([foe_a()], front=1.9, hold_time=0.0, **CLAIM)
        z = zone(neg, "N_S@5:1")
        self.assertLessEqual(z.a_in - 1.9, neg.p.uturn_claim_distance)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertAlmostEqual(stop["fa"][0], z.b_in - 0.5, places=6)
        self.assertIn(("m", "fa", "forced"), decisions(neg))
        self.assertEqual(neg.stats["uturn_claim"], 1)
        self.assertEqual(neg.creep_caps, {"m": 1.0})

    def test_not_before_it_is_within_the_distance(self):
        # Decided (2.5 m from the zone) but still 2.25 m away: no claim, it
        # creeps up to the zone and waits ``min_gap`` before it.
        neg, stop, _, _ = scene([foe_a()], front=1.5, **CLAIM)
        z = zone(neg, "N_S@5:1")
        self.assertGreater(z.a_in - 1.5, neg.p.uturn_claim_distance)
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertEqual(stop["fa"][0], math.inf)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))
        self.assertEqual(neg.creep_caps, {"m": 1.0})
        # The distance is a parameter.
        neg, stop, _, _ = scene([foe_a()], front=1.5, uturn_claim_distance=2.5, **CLAIM)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertIn(("m", "fa", "forced"), decisions(neg))
        neg, stop, _, _ = scene([foe_a()], front=1.9, uturn_claim_distance=1.5, **CLAIM)
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)

    def test_a_right_turner_that_has_not_committed_is_claimed(self):
        neg, stop, commits, _ = scene([right_turner(), stream()], front=1.9, **CLAIM)
        z = zone(neg, "N_S@5:1")
        self.assertNotIn("rt", commits)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertAlmostEqual(stop["rt"][0], z.b_in - 0.5, places=6)
        self.assertIn(("m", "rt", "forced"), decisions(neg))
        # 05/12/2026 (round 3, tests/test_uturn_round3_20261205.py): on plain
        # green a right turner is claimed early and gently (m at the head, the
        # foe can stop at its comfortable decel), with no distance condition
        # between m and the zone; the 2 m rule of the first version applies
        # only when m's green is not clean (a yellow "go"), and m is not asking
        # while it is still more than ``uturn_claim_distance`` before its line.
        neg, stop, _, _ = scene([right_turner(), stream()], front=1.0, **CLAIM)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertIn(("m", "rt", "forced"), decisions(neg))
        neg, stop, _, _ = scene([right_turner(), stream()], front=1.0, clean_green=False, **CLAIM)
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))
        neg, stop, _, _ = scene([right_turner(), stream()], front=-4.0, **CLAIM)
        self.assertNotIn(("m", "rt", "forced"), decisions(neg))

    def test_it_does_not_claim_a_vehicle_that_cannot_stop_at_06_of_its_decel(self):
        # 9 m/s, 9.75 m from the zone: it stops at its emergency decel (6.0:
        # 6.75 m) but not at 0.6 of it (3.6: 11.25 m).
        for foe, extra in ((through("fa", "N_S@5:1", 9.0, 9.0), []),
                           (right_turner(speed=9.0), [stream()])):
            neg, stop, _, _ = scene([foe] + extra, front=1.9, **CLAIM)
            z = zone(neg, "N_S@5:1")
            self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6, msg=foe.turn)
            self.assertEqual(stop[foe.vid][0], math.inf, foe.turn)
            self.assertNotIn(("m", foe.vid, "forced"), decisions(neg), foe.turn)
        # The same right turner, slower, is claimed (the speed decides).
        neg, stop, _, _ = scene([right_turner(speed=4.0), stream()], front=1.9, **CLAIM)
        self.assertEqual(stop["m"][0], math.inf)
        # ... and the share is the existing parameter.
        foe = through("fa", "N_S@5:1", 9.0, 9.0)
        neg, stop, _, _ = scene([foe], front=1.9, logit_force_decel_share=1.0, **CLAIM)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertIn(("m", "fa", "forced"), decisions(neg))

    def test_never_a_left_turner(self):
        # Neither one standing in the junction nor one that has not committed.
        committed = agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)
        for foes in ([committed], [left_turner(), stream()]):
            neg, stop, _, _ = scene(foes, front=1.9, hold_time=9.0, **CLAIM)
            z = zone(neg, "N_S@5:1")
            self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
            self.assertEqual(stop["ln"][0], math.inf)
            self.assertNotIn(("m", "ln", "forced"), decisions(neg))

    def test_never_a_clearing_or_leftover_vehicle(self):
        leftover = through("fa", "N_S@5:1", 12.0, 4.0, arm_green=False)
        neg, stop, _, _ = scene([leftover], front=1.9, hold_time=9.0, **CLAIM)
        self.assertTrue(math.isfinite(stop["m"][0]))
        self.assertEqual(stop["fa"][0], math.inf)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))

    def test_never_a_committed_vehicle(self):
        for foe in (through("fa", "N_S@5:1", 9.0, 4.0, commit_time=0.0),
                    right_turner(commit_time=0.0)):
            neg, stop, _, _ = scene([foe], front=1.9, **CLAIM)
            z = zone(neg, "N_S@5:1")
            self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6, msg=foe.turn)
            self.assertEqual(stop[foe.vid][0], math.inf, foe.turn)
            self.assertNotIn(("m", foe.vid, "forced"), decisions(neg), foe.turn)

    def test_never_another_minor_a_u_turner_of_another_arm(self):
        other = agent("ut", "N_S@5:1", 9.0, 2.0, "uturn", "N")
        other.group_moto = 1
        neg, stop, _, _ = scene([other, stream()], front=1.9, **CLAIM)
        self.assertNotIn(("m", "ut", "forced"), decisions(neg))

    def test_a_foe_already_in_the_zone_is_not_claimed(self):
        # It stands in zone A: m waits before the zone (physical in_zone verdict).
        inside = through("fa", "N_S@5:1", 20.0, 0.0)
        neg, stop, _, _ = scene([inside], front=1.9, **CLAIM)
        z = zone(neg, "N_S@5:1")
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))

    def test_the_claim_needs_a_zone_it_can_clear_before_the_next_blocked_one(self):
        # A zone [7.1, 8.9] right behind A is held by a committed left turner
        # (not claimable): taking A would leave m (1.9 m long) standing inside
        # it, so it keeps the rule of the left turners (claim_clear_check) and
        # stops before A. Nothing is forced. (With the blocker at zone B, 4 m
        # further, A is claimed: m clears it first.)
        blocker = agent("ln", "N_S@2:1", 19.0, 0.0, "left", "N", commit_time=0.0)
        neg, stop, _, _ = scene([foe_a(), blocker], front=1.9, **CLAIM)
        z_a = zone(neg, "N_S@5:1")
        self.assertAlmostEqual(stop["m"][0], z_a.a_in - GAP, places=6)
        self.assertEqual(stop["fa"][0], math.inf)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))
        far_blocker = agent("ln", "N_S@0:1", 19.0, 0.0, "left", "N", commit_time=0.0)
        neg, stop, _, _ = scene([foe_a(), far_blocker], front=1.9, **CLAIM)
        z_b = zone(neg, "N_S@0:1")
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        self.assertIn(("m", "fa", "forced"), decisions(neg))

    def test_the_distance_counts_from_the_start_of_the_run_of_zones(self):
        # Zone C of ``N_S@2:1`` [7.1, 8.9] starts before m (1.9 m long) could
        # clear zone A [3.75, 5.25] and stand ``min_gap`` before it (7.65): A and
        # C are one run, m holds its wait point before A and asks from there,
        # 1.85 m from the run, though C itself is 5.2 m away.
        foe_c = through("fc", "N_S@2:1", 9.0, 4.0)
        neg, stop, _, _ = scene([far_a(), foe_c], front=1.9, **CLAIM)
        z_c = zone(neg, "N_S@2:1")
        self.assertGreater(z_c.a_in - 1.9, neg.p.uturn_claim_distance)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertAlmostEqual(stop["fc"][0], z_c.b_in - 0.5, places=6)
        self.assertIn(("m", "fc", "forced"), decisions(neg))
        # Not from further back than the claim distance from the run.
        neg, stop, _, _ = scene([far_a(), foe_c], front=1.5, **CLAIM)
        self.assertAlmostEqual(stop["m"][0], z_c.a_in - GAP, places=6)
        # Zone B [9.25, 10.75] is not part of that run (m clears A first):
        # claimed only from 2 m before it.
        neg, stop, _, _ = scene([far_a(), foe_b()], front=1.9, **CLAIM)
        z_b = zone(neg, "N_S@0:1")
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        self.assertNotIn(("m", "fb", "forced"), decisions(neg))
        foe_b2 = through("fb", "N_S@0:1", 8.0, 4.0)
        neg, stop, _, _ = scene([far_a(), foe_b2], front=6.0, speed=1.0, **CLAIM)
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        neg, stop, _, _ = scene([far_a(), foe_b2], front=7.4, speed=1.0, **CLAIM)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertIn(("m", "fb", "forced"), decisions(neg))

    def test_a_claim_before_the_stop_line_on_plain_green_only(self):
        # Zone [0.1, 1.9] of ``N_S@9:1`` lies in front of the stop line.
        close = through("fc", "N_S@9:1", 9.0, 4.0)
        neg, stop, _, m = scene([close], front=-0.5, **CLAIM)
        z = zone(neg, "N_S@9:1")
        self.assertFalse(m.on_junction)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertAlmostEqual(stop["fc"][0], z.b_in - 0.5, places=6)
        # On a yellow "go" before the line: the creeping rule as before.
        neg, stop, _, _ = scene([close], front=-0.5, clean_green=False, **CLAIM)
        self.assertTrue(math.isfinite(stop["m"][0]))
        self.assertEqual(stop["fc"][0], math.inf)
        self.assertEqual(neg.creep_caps, {})
        # Already inside the box on a yellow: it claims (it is past the line).
        neg, stop, _, m = scene([foe_a()], front=1.9, clean_green=False, **CLAIM)
        self.assertTrue(m.on_junction)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertIn(("m", "fa", "forced"), decisions(neg))

    def test_it_needs_the_creeping_rule(self):
        neg, stop, _, _ = scene([foe_a()], front=1.9, uturn_creep=False, **CLAIM)
        self.assertNotIn(("m", "fa", "forced"), decisions(neg))
        self.assertEqual(neg.creep_caps, {})
        self.assertEqual(neg.stats.get("uturn_claim", 0), 0)


class CreepSpeedTests(unittest.TestCase):
    def test_capped_while_blocked_and_while_claiming(self):
        left = agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)
        for foes, front in (([left], -0.5), ([foe_a()], 1.5), ([foe_a()], 1.9)):
            neg, _, _, _ = scene(foes, front=front, **CLAIM)
            self.assertEqual(neg.creep_caps, {"m": 1.0}, (foes[0].vid, front))
        neg, _, _, _ = scene([foe_a()], front=1.9, uturn_creep_speed=0.7, **CLAIM)
        self.assertEqual(neg.creep_caps, {"m": 0.7})

    def test_not_capped_when_the_path_is_free(self):
        for foes in ([], [far_a()], [far_a(), through("fb", "N_S@0:1", -30.0, 8.0)]):
            for front, speed in ((-6.0, 6.0), (-0.5, 0.0), (1.9, 1.0), (3.0, 3.0)):
                neg, stop, _, _ = scene(foes, front=front, speed=speed, **CLAIM)
                self.assertEqual(neg.creep_caps, {}, (len(foes), front, speed))
                self.assertEqual(stop["m"][0], math.inf, (len(foes), front, speed))

    def test_not_capped_while_undecided_nor_when_the_switch_is_off(self):
        near = through("fa", "N_S@5:1", 13.0, 6.0)
        neg, stop, _, _ = scene([near], front=-6.0, speed=6.0, **CLAIM)
        self.assertTrue(math.isfinite(stop["m"][0]))
        self.assertEqual(neg.creep_caps, {})
        neg, _, _, _ = scene([foe_a()], front=1.9)
        self.assertEqual(neg.creep_caps, {})
        self.assertEqual(neg.stats.get("uturn_claim", 0), 0)

    def test_the_cap_is_for_this_tick_only(self):
        neg, _, _, _ = scene([foe_a()], front=1.9, **CLAIM)
        self.assertEqual(neg.creep_caps, {"m": 1.0})
        m = agent("m", "S_U@0:1", 1.9, 0.0, "uturn", "S")
        m.group_moto = 1
        neg.decide([m, far_a()], now=0.2)
        self.assertEqual(neg.creep_caps, {})

    def test_the_simulator_caps_the_speed_of_the_vehicle(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            path.write_text(f"1,{ARMS.index('SE')},1,40,3,0\n", encoding="utf-8")
            sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0,
                                      uturn_creep_claim=True)
            sim.step(60)
            v = sim.vehicles[0]
            v.speed = 5.0
            sim._free_idm_cache = {}
            free = sim._idm(v, math.inf, 0.0)
            sim._creep_caps = {v.creation_id: 1.0}
            sim._free_idm_cache = {}
            capped = sim._idm(v, math.inf, 0.0)
            self.assertGreater(free, capped)
            self.assertLessEqual(capped, -v.decel + 1e-9)      # brakes comfortably towards 1 m/s
            # At the cap the free term is exhausted (the vehicle is also
            # braking for the red stop line, hence the comparison).
            v.speed = 1.0
            sim._free_idm_cache = {}
            at_cap = sim._idm(v, math.inf, 0.0)
            sim._creep_caps = {}
            sim._free_idm_cache = {}
            uncapped = sim._idm(v, math.inf, 0.0)
            self.assertGreater(uncapped - at_cap, 0.8 * v.accel)
            # Another vehicle is not capped.
            sim._creep_caps = {v.creation_id + 1: 1.0}
            sim._free_idm_cache = {}
            self.assertAlmostEqual(sim._idm(v, math.inf, 0.0), uncapped)


class SwitchOffTests(unittest.TestCase):
    SCENES = [
        ([foe_a()], -0.5, 0.0, 0.0), ([foe_a()], -0.5, 0.0, 9.0), ([foe_a()], -3.0, 2.0, 0.0),
        ([foe_b(), far_a()], -0.5, 0.0, 0.0), ([foe_b(), far_a()], 1.5, 0.0, 0.0),
        ([foe_a(), foe_b()], -0.5, 0.0, 3.5), ([far_a()], -6.0, 6.0, 0.0),
        ([through("fa", "N_S@5:1", 15.5, 6.0)], -6.0, 0.0, 0.0),
        ([agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)], -0.5, 0.0, 9.0),
        ([through("fa", "N_S@5:1", 12.0, 4.0, arm_green=False)], -0.5, 0.0, 9.0),
    ]

    def test_off_is_the_creeping_rule_of_04_12_2026(self):
        # The default and an explicit False give the same verdicts, no cap, no
        # claim; the rule is the one of test_uturn_creep_20261204 (waits at the
        # hold point before the corridor, forces after 3 s).
        for foes, front, speed, hold in self.SCENES:
            default = scene(foes, front=front, speed=speed, hold_time=hold)
            off = scene(foes, front=front, speed=speed, hold_time=hold, uturn_creep_claim=False)
            self.assertEqual(default[1], off[1], (front, speed, hold))
            self.assertEqual(default[2], off[2])
            self.assertEqual(off[0].creep_caps, {})
            self.assertEqual(off[0].stats.get("uturn_claim", 0), 0)
        neg, stop, _, _ = scene([foe_a()], hold_time=2.9)
        self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
        neg, stop, _, _ = scene([foe_a()], hold_time=3.2)
        self.assertEqual(stop["m"][0], math.inf)

    def test_on_yellow_before_the_line_it_is_the_same_as_off(self):
        for foes, front, speed, hold in self.SCENES:
            if front > 0.0:
                continue
            off = scene(foes, front=front, speed=speed, hold_time=hold)
            yellow = scene(foes, front=front, speed=speed, hold_time=hold,
                           clean_green=False, **CLAIM)
            self.assertEqual(off[1], yellow[1], (front, speed, hold))
            self.assertEqual(off[2], yellow[2])
            self.assertEqual(yellow[0].creep_caps, {})

    def test_without_the_creeping_rule_the_switch_does_nothing(self):
        for foes, front, speed, hold in self.SCENES:
            a = scene(foes, front=front, speed=speed, hold_time=hold, uturn_creep=False)
            b = scene(foes, front=front, speed=speed, hold_time=hold, uturn_creep=False, **CLAIM)
            self.assertEqual(a[1], b[1], (front, speed, hold))
            self.assertEqual(b[0].creep_caps, {})

    def test_other_movements_are_unaffected(self):
        # A left turner and a through vehicle never creep or claim, switch on or off.
        for turn in ("left", "through"):
            results = []
            for params in ({}, CLAIM):
                neg = make(**params)
                a = agent("x", "S_U@0:1", -0.5, 0.0, turn, "S")
                a.group_moto = 1
                stop, _ = neg.decide([a, foe_a()], now=0.0)
                results.append((stop["x"], stop["fa"], neg.creep_caps))
            self.assertEqual(results[0], results[1], turn)


class PlumbingTests(unittest.TestCase):
    def test_defaults(self):
        p = NegotiationParams()
        self.assertEqual((p.uturn_creep_claim, p.uturn_creep_speed, p.uturn_claim_distance),
                         (False, 1.0, 2.0))
        self.assertEqual(p.logit_force_decel_share, 0.6)
        # The combined mode is the default since 05/12/2026 (the owner's choice,
        # round 4); the negotiator's own default, the class attribute (pickled
        # workers) and the saved policies keep the old behavior.
        self.assertIs(DEFAULT_CONFIG["uturn_creep_claim"], True)
        self.assertIs(load_sim_config()["uturn_creep_claim"], True)
        self.assertIs(LeVanLuongSimulator.uturn_creep_claim, False)
        self.assertTrue(Agent.__dataclass_fields__["clean_green"].default)

    def test_saved_policies_do_not_claim(self):
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertIs(old["uturn_creep_claim"], False)
        self.assertIs(saved_driving_behavior({})["uturn_creep_claim"], False)
        self.assertIs(saved_driving_behavior({"uturn_creep_claim": True})["uturn_creep_claim"], True)
        self.assertIs(load_sim_config(config={"uturn_creep_claim": True})["uturn_creep_claim"], True)

    def test_old_pickled_parameters_do_not_claim(self):
        state = dict(NegotiationParams().__dict__)
        for name in ("uturn_creep_claim", "uturn_creep_speed", "uturn_claim_distance"):
            del state[name]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        self.assertEqual((old.uturn_creep_claim, old.uturn_creep_speed, old.uturn_claim_distance),
                         (False, 1.0, 2.0))

    def test_simulator_keyword(self):
        # On by default since 05/12/2026 (round 4): the keyword turns it off.
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, True)
        self.assertIs(sim.uturn_creep_claim, True)
        self.assertEqual(sim._creep_caps, {})
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_creep_claim=False)
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, False)
        self.assertIs(sim.uturn_creep_claim, False)
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_creep_claim=True)
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, True)
        self.assertIs(sim.uturn_creep_claim, True)
        # Without the creeping rule the claim is inert.
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_creep=False, uturn_creep_claim=True)
        self.assertIs(sim.uturn_creep_claim, False)
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, uturn_creep_claim=bad)

    def test_the_keyword_decides_over_the_negotiation_parameters(self):
        # Whichever way the parameters say it, the keyword (default True since
        # round 4) decides.
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_creep_claim=False,
                                  negotiation_params={"uturn_creep_claim": True})
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, False)
        sim = LeVanLuongSimulator(flow_per_approach=0,
                                  negotiation_params={"uturn_creep_claim": False})
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, True)

    def test_the_observer_configuration_accepts_the_switch(self):
        cfg = load_sim_config(config={"uturn_creep_claim": True})
        jm = cfg.pop("junction_model")
        sim = LeVanLuongSimulator(flow_per_approach=0, junction_model=jm, **cfg)
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, True)


class UiScenarioClaimTests(unittest.TestCase):
    """The UI run (seed 1, 3000 veh/h, observer configuration) with the switch
    on: only U-turners are capped, a vehicle that keeps its cap creeps at
    ``uturn_creep_speed``, the claim fires, nothing is removed as a jam, and
    a U-turner waiting inside the box (clearing hold) never closes the
    approach of the through, left or right vehicles behind it (box clear:
    ``waiting_inside`` closes only vehicles of the same connector, and a
    U-turner has a connector of its own)."""

    def test_the_ui_run_with_the_switch_on(self):
        # (22/12/2026) Demand seeds are tried until a run holds a claim: few runs
        # of 1500 ticks do now. The other assertions hold in every run.
        for demand_seed in range(2, 10):
            if self.run_and_check(demand_seed) > 0:
                break
        else:
            self.fail("no U-turn claim in eight runs")

    def run_and_check(self, demand_seed):
        cfg = load_sim_config()
        jm = cfg.pop("junction_model")
        cfg["uturn_creep_claim"] = True
        with tempfile.TemporaryDirectory() as tmp:
            demand = Path(tmp) / "d.csv"
            generate_demand(demand, seed=demand_seed, horizon=8000, flow_per_approach=3000.0,
                            heavy_ratio=cfg["heavy_ratio"], p_uturn=cfg["p_uturn"])
            sim = LeVanLuongSimulator(seed=1, demand_file=demand, junction_model=jm, **cfg)
            negotiator = sim._negotiation.negotiator
            run, capped_ever, others, fastest = {}, set(), set(), 0.0
            unexplained = set()
            adapter = sim._negotiation
            for _ in range(1500):
                sim.step(1)
                by_id = {str(v.creation_id): v for v in sim.vehicles}
                holds = negotiator.clearing_holds
                for vid in adapter._last_blocked_by_clearing:
                    v = by_id.get(vid)
                    if v is None or v.maneuver == "uturn":
                        continue
                    if vid in holds or any(
                            str(w.creation_id) in holds and w.conn_road == v.conn_road and
                            w.maneuver != "uturn" for w in sim.vehicles if w is not v):
                        continue
                    unexplained.add(vid)
                caps = sim._creep_caps
                live = set()
                for v in sim.vehicles:
                    if v.creation_id not in caps:
                        continue
                    live.add(v.creation_id)
                    capped_ever.add(v.creation_id)
                    if v.maneuver != "uturn":
                        others.add(v.creation_id)
                    run[v.creation_id] = run.get(v.creation_id, 0) + 1
                    if run[v.creation_id] >= 15:      # 3 s under the cap: it has slowed down
                        fastest = max(fastest, v.speed)
                run = {vid: n for vid, n in run.items() if vid in live}
        self.assertGreater(len(capped_ever), 0)
        self.assertEqual(unexplained, set())
        self.assertEqual(others, set())
        self.assertLessEqual(fastest, negotiator.p.uturn_creep_speed + 0.3)
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)
        return negotiator.stats.get("uturn_claim", 0)


if __name__ == "__main__":
    unittest.main()
