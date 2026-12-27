"""Dynamics and liveness fixes of 22/12/2026.

* Left-turn and through connectors are smooth curves: riders abreast do not touch.
* The car-following law and the movement guard keep one jam distance.
* No constraint of the movement pass asks for more than the emergency deceleration.
* The loop procedures leave no waiting loop made of decisions alone.
* Through riders use the kerb sublanes on green only, away from right turners.
"""
import itertools
import math
import random
import unittest

import numpy as np

from python_simulation.junction_negotiation import (
    CLAIM_REASONS, FIXED_REASONS, INF, JunctionNegotiator, NegotiationParams, PathSample, Zone,
    ZoneMap)
from python_simulation.python_sim import (
    ARMS, DT, SUBLANE_WIDTH, LeVanLuongSimulator, check_behavior)
from python_simulation.vehicle_geometry import footprint, polygons_overlap
from test_junction_negotiation import PATHS, agent, line, zmap


def polyline(*corners):
    """Path through ``corners`` (as ``line`` between two points)."""
    parts = [line(a, b) for a, b in zip(corners, corners[1:])]
    points = np.vstack([parts[0].points] + [q.points[1:] for q in parts[1:]])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
    return PathSample(points, s, 0.35, float(s[-1]))


def connector(sim, arm, turn):
    return sim._connectors_by_turn[arm, turn]["id"]


class SmoothConnectorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)

    def test_ends_are_tangent_to_approach_and_exit(self):
        for arm, turn in itertools.product(ARMS, ("left", "through")):
            road = self.sim._geometry_roads[connector(self.sim, arm, turn)]
            approach = self.sim._geometry_roads[f"{arm}_in"]
            to_arm = self.sim._connectors_by_turn[arm, turn]["to_arm"]
            exit_road = self.sim._geometry_roads[f"{to_arm}_out"]
            for pose, ref in ((road.pose(0.0), approach.pose(approach.length)),
                              (road.pose(road.length), exit_road.pose(0.0))):
                self.assertGreater(pose.tx * ref.tx + pose.ty * ref.ty, math.cos(math.radians(0.5)))

    def test_heading_changes_gradually(self):
        # The 13-point lines turned by 17 deg within one 4.4 m segment.
        for arm in ARMS:
            road = self.sim._geometry_roads[connector(self.sim, arm, "through")]
            for i in range(int(road.length / 0.5) - 2):
                a, b = road.pose(i * 0.5), road.pose(i * 0.5 + 1.0)
                self.assertGreater(a.tx * b.tx + a.ty * b.ty, math.cos(math.radians(1.5)))

    def test_riders_abreast_do_not_touch(self):
        for arm, turn in itertools.product(ARMS, ("left", "through")):
            road = self.sim._geometry_roads[connector(self.sim, arm, turn)]
            for lane in range(road.num_lanes - 1):
                for i, k in itertools.product(range(int(road.length)), range(-6, 7)):
                    other = i + 0.4 * k
                    if not 0.0 <= other <= road.length:
                        continue
                    a = footprint(road.pose(float(i), lane * SUBLANE_WIDTH), "motorbike")
                    b = footprint(road.pose(other, (lane + 1) * SUBLANE_WIDTH), "motorbike")
                    self.assertFalse(polygons_overlap(a, b, 0.0), (arm, turn, lane, i, k))

    def test_switch_off_keeps_the_layout_lines(self):
        old = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                  behavior={"smooth_connectors": False})
        self.assertEqual(len(old._geometry_roads["NW_SE"].points), 13)
        self.assertGreater(len(self.sim._geometry_roads["NW_SE"].points), 40)


class LoopTests(unittest.TestCase):
    """Random wait-for graphs: what the two procedures guarantee."""
    Z = [Zone(1.0, 2.0, 1.0, 2.0, "cross")]

    @staticmethod
    def has_cycle(pairs):
        ahead = {}
        for first, second in pairs:
            ahead.setdefault(second, set()).add(first)
        left = set(ahead) | {f for f, _ in pairs}
        while True:
            free = {v for v in left if not ahead.get(v, set()) & left}
            if not free:
                return bool(left)
            left -= free

    def agents(self, rng):
        return [agent(f"v{i}", "N_S@0:1", rng.uniform(-5, 20), 0.0, "through", "N",
                      hold_time=rng.choice([0.0, rng.uniform(0, 12)]))
                for i in range(rng.randint(3, 9))]

    def test_every_loop_left_holds_a_loop_of_fixed_relations(self):
        rng, neg, left = random.Random(5), JunctionNegotiator(zmap()), 0
        for _ in range(1500):
            ags, edges = self.agents(rng), []
            share = rng.choice([0.0, 0.2, 0.4])
            for a, b in itertools.combinations(ags, 2):
                if rng.random() < 0.55:
                    a, b = (a, b) if rng.random() < 0.5 else (b, a)
                    reason = (rng.choice(sorted(FIXED_REASONS)) if rng.random() < share else
                              rng.choice(["committed", "mutual", "natural", "forced", "group"]))
                    edges.append([a, b, list(self.Z), reason])
            blocks = [(ags[0].vid, ags[1].vid)] if rng.random() < 0.3 else []
            n = len(edges)
            self.assertLessEqual(neg._break_cycles(edges, blocks), n)
            body = [(b, a) for a, b in blocks]
            whole = [(e[0].vid, e[1].vid) for e in edges] + body
            fixed = [(e[0].vid, e[1].vid) for e in edges if e[3] in FIXED_REASONS] + body
            decided = [(e[0].vid, e[1].vid) for e in edges if e[3] not in FIXED_REASONS]
            self.assertFalse(self.has_cycle(decided))
            if self.has_cycle(whole):
                left += 1
                self.assertTrue(self.has_cycle(fixed))
        self.assertGreater(left, 0)

    def test_no_claim_is_left_on_a_loop(self):
        rng, neg = random.Random(7), JunctionNegotiator(zmap())
        for _ in range(1500):
            ags, edges, waits = self.agents(rng), [], []
            for a, b in itertools.combinations(ags, 2):
                if rng.random() < 0.6:
                    a, b = (a, b) if rng.random() < 0.5 else (b, a)
                    k = rng.random()
                    if k < 0.2:
                        waits.append((a, b))
                    else:
                        reasons = (CLAIM_REASONS if k < 0.55 else
                                   FIXED_REASONS if k < 0.8 else ("committed",))
                        edges.append([a, b, list(self.Z), rng.choice(sorted(reasons))])
            neg._release_blocked_minor_claims(edges, waits, {g.vid: (INF, 0.0) for g in ags})
            pairs = [(e[0].vid, e[1].vid) for e in edges] + [(f.vid, m.vid) for f, m in waits]
            claims = [(e[0].vid, e[1].vid) for e in edges if e[3] in CLAIM_REASONS]
            component = neg._components(self.waits(pairs)) if pairs else {}
            self.assertFalse(any(component[f] == component[s] for f, s in claims))

    @staticmethod
    def waits(pairs):
        waits = {}
        for first, second in pairs:
            waits.setdefault(second, []).append(first)
        return waits

    def steps(self, ags, fixed, decided, pairs, takes, relations, n=4):
        """``n`` time steps in which nobody moves. ``fixed`` and ``decided``:
        ``(first, second, reason)``; ``pairs``: ``(turning vehicle, foe)``, a claim if in
        ``takes`` or if its gap wait lay on a loop, otherwise a gap wait."""
        neg, out = JunctionNegotiator(zmap()), []
        neg._loop_gaps = set()
        for _ in range(n):
            edges = [[a, b, list(self.Z), reason] for a, b, reason in fixed + decided]
            neg._break_cycles(edges, relations)
            goes, waits, ranks = set(), [], {}
            for m, f in pairs:
                if (m.vid, f.vid) in neg._loop_gaps:
                    goes.add((m.vid, f.vid))
                if (m.vid, f.vid) in goes | takes:
                    edges.append([m, f, list(self.Z), "forced"])
                else:
                    waits.append((f, m))
            new, stop = len(waits), {g.vid: (INF, 0.0) for g in ags}
            neg._release_blocked_minor_claims(edges, waits, stop, relations, goes, ranks)
            while neg._break_cycles(edges, relations, claims=False, ranks=ranks,
                                    waiting=waits[new:]):
                neg._release_blocked_minor_claims(edges, waits, stop, relations, goes, ranks)
            neg._loop_gaps |= goes
            own = [(e[0].vid, e[1].vid) for e in edges if e[3] not in FIXED_REASONS]
            self.assertFalse(self.has_cycle(own))          # (iii) decisions and claims alone
            out.append({*((e[0].vid, e[1].vid) for e in edges), *((f.vid, m.vid) for f, m in waits),
                        *((b, a) for a, b in relations)})
        return out

    def test_no_loop_lasts_without_a_loop_of_fixed_relations(self):
        rng, seen = random.Random(3), 0
        for _ in range(2500):
            ags = self.agents(rng)
            minors = [a for a in ags if rng.random() < 0.5]
            p_fixed, p_decided = rng.choice([0.15, 0.3, 0.45]), rng.choice([0.2, 0.5, 0.8])
            fixed, decided, pairs = [], [], []
            for a, b in itertools.combinations(ags, 2):
                a, b = (a, b) if rng.random() < 0.5 else (b, a)
                if rng.random() < p_fixed:
                    fixed.append((a, b, "diverge"))
                elif rng.random() < p_decided:
                    decided.append((a, b, "natural"))
                if a in minors and rng.random() < 0.5:
                    pairs.append((a, b))
                elif b in minors and rng.random() < 0.5:
                    pairs.append((b, a))
            if self.has_cycle([(a.vid, b.vid) for a, b, _ in fixed]):
                continue
            seen += 1
            queues = [x for x in fixed if rng.random() < 0.5]
            out = self.steps(ags, [x for x in fixed if x not in queues], decided, pairs,
                             {(m.vid, f.vid) for m, f in pairs if rng.random() < 0.5},
                             [(b.vid, a.vid) for a, b, _ in queues])
            for before, after in zip(out, out[1:]):
                self.assertFalse(self.has_cycle(before & after))
        self.assertGreater(seen, 1000)

    def test_a_zone_taken_to_open_a_loop_is_kept(self):
        # v1 waits for a gap in front of v2, which stands behind v1; v3 claims a zone from
        # v0, for which it is held itself. The claim of v1 used to be given back first,
        # in every step (23/12/2026).
        v = [agent(f"v{i}", "N_S@0:1", 0.0, 0.0, "through", "N", hold_time=t)
             for i, t in enumerate((3.9, 6.2, 4.1, 6.9))]
        out = self.steps(v, [(v[2], v[3], "diverge")], [], [(v[1], v[0]), (v[3], v[0]), (v[1], v[2])],
                         {("v3", "v0")}, [("v1", "v0"), ("v2", "v1")])
        self.assertIn(("v2", "v1"), out[0])
        self.assertNotIn(("v2", "v1"), out[1])
        self.assertFalse(self.has_cycle(out[1]))

    def test_every_loop_left_in_traffic_holds_a_fixed_relation(self):
        # The whole of ``decide`` in dense traffic: pair decisions, claims, gap
        # waits, queues, diverging leaders and bodies.
        sim = LeVanLuongSimulator(seed=4, flow_per_approach=4000.0)
        neg, kept, last = sim._negotiation.negotiator, {}, set()
        release, decide = neg._release_blocked_minor_claims, neg.decide
        seen = {"holds": 0, "lasting": 0}

        def keep(edges, minor_waits, stop, relations=(), goes=(), ranks=None, fixed=None):
            kept.update(edges=edges, waits=minor_waits, relations=relations, goes=goes,
                        ranks=ranks)
            return release(edges, minor_waits, stop, relations, goes, ranks, fixed)

        def body_in_zone(minor, foe):
            return any(neg.in_zone(foe, z.b_in, z.b_out)
                       for z in neg.zones.zones(minor.movement, foe.movement))

        def check(*args, **kwargs):
            out = decide(*args, **kwargs)
            edges, waits = kept["edges"], kept["waits"]
            fixed = {(e[0].vid, e[1].vid) for e in edges if e[3] in FIXED_REASONS}
            fixed |= {(holder, held) for held, holder in kept["relations"]}
            decided = [(e[0].vid, e[1].vid) for e in edges if e[3] not in FIXED_REASONS]
            gaps = [(foe.vid, minor.vid) for foe, minor in waits]
            seen["holds"] += len(decided) + len(gaps)
            # (iii) no loop of decisions and claims alone; a claim on a loop opens another
            self.assertFalse(self.has_cycle(decided))
            whole = [*fixed, *decided, *gaps]
            component = neg._components(self.waits(whole)) if whole else {}
            for e in edges:
                pair = (e[0].vid, e[1].vid)
                if e[3] in CLAIM_REASONS and component[pair[0]] == component[pair[1]]:
                    self.assertIn(pair, kept["goes"])
                    self.assertLess(kept["ranks"][pair[0]], kept["ranks"][pair[1]])
            # (iv) a loop of standing vehicles that lasts for two steps needs a loop
            # of fixed relations
            standing = {g.vid for e in edges for g in e[:2] if g.speed < 0.5}
            standing |= {g.vid for pair in waits for g in pair if g.speed < 0.5}
            fixed |= {(foe.vid, minor.vid) for foe, minor in waits if body_in_zone(minor, foe)}
            now = {h for h in {*fixed, *decided, *gaps} if h[0] in standing and h[1] in standing}
            lasting = now & last
            if self.has_cycle(lasting):
                seen["lasting"] += 1
                self.assertTrue(self.has_cycle(fixed))
            last.clear()
            last.update(now)
            return out
        neg._release_blocked_minor_claims, neg.decide = keep, check
        for _ in range(1500):
            sim.step()
        self.assertGreater(seen["holds"], 5000)

    def test_a_car_does_not_wait_for_the_rider_it_holds_itself(self):
        # A U-turning car whose body stands in the way of a through rider, and which
        # waited for that rider at the exit (11.6 s in the observer's run).
        rider = agent("f", "N_S@0:1", 0.0, 0.0, "through", "N", hold_time=3.0)
        car = agent("m", "S_W@0:1", 0.0, 0.0, "left", "S", hold_time=3.0)
        neg = JunctionNegotiator(zmap())
        edges = [[car, rider, list(self.Z), "in_zone"]]
        neg._release_blocked_minor_claims(edges, [(rider, car)], {"f": (INF, 0.0), "m": (INF, 0.0)})
        self.assertEqual(neg._loop_gaps, {("m", "f")})
        rider.speed = 2.0            # not standing: it may still come
        neg._release_blocked_minor_claims(edges, [(rider, car)], {"f": (INF, 0.0), "m": (INF, 0.0)})
        self.assertEqual(neg._loop_gaps, set())


class StreamRuleTests(unittest.TestCase):
    """How left turners cross the opposing stream, and who is not waited for."""
    LEFT, NEAR, FAR = "S_W@1:1", "N_S@0:1", "N_S@3:1"      # the left turn meets FAR first

    def scene(self, **params):
        neg = JunctionNegotiator(zmap(), NegotiationParams(impatience_base_moto=0.0, **params))
        rider = agent("m", self.LEFT, 5.0, 3.0, "left", "S")
        coming = agent("f1", self.NEAR, 6.0, 9.0, "through", "N")
        far = agent("f2", self.FAR, -60.0, 9.0, "through", "N")
        return neg, rider, coming, far

    def test_a_left_turner_waits_before_a_stream_it_cannot_clear(self):
        for switch, lane in ((True, self.FAR), (False, self.NEAR)):
            neg, rider, coming, far = self.scene(left_clear_stream=switch)
            stop, _ = neg.decide([rider, coming, far], now=0.0)
            zone = neg.zones.zones(self.LEFT, lane)[0]
            self.assertAlmostEqual(stop["m"][0], zone.a_in - rider.min_gap, places=6)

    def test_the_edge_of_the_stream_comes_from_the_layout(self):
        # Nobody in the outer sublane: it still does not stand there.
        neg, rider, coming, _ = self.scene()
        rider.front, rider.stream_in, rider.stream_out = 2.0, 5.0, 12.0
        stop, _ = neg.decide([rider, coming], now=0.0)
        self.assertAlmostEqual(stop["m"][0], 5.0 - rider.min_gap, places=6)

    def test_it_commits_at_the_edge_and_not_before(self):
        for front, commits in ((1.0, False), (8.0, True)):
            neg, rider, _, _ = self.scene()
            rider.front, rider.stream_in, rider.stream_out = front, 11.0, 14.0
            _, committed = neg.decide([rider], now=0.0)
            self.assertEqual("m" in committed, commits, front)

    def test_one_critical_gap_per_driver(self):
        zone = Zone(6.0, 8.0, 19.0, 21.0, "cross")

        def answers(neg, vid):
            rider = agent(vid, self.LEFT, 5.0, 0.0, "left", "S")
            out = []
            for k in range(6):
                foe = agent(f"f{k}", self.NEAR, -5.0, 8.0, "through", "N")
                out.append(neg.zone_verdict(rider, foe, zone, None, {})[0])
            return set(out)
        one = JunctionNegotiator(zmap())
        many = JunctionNegotiator(zmap(), NegotiationParams(consistent_drivers=False))
        drivers = [str(k) for k in range(40)]
        self.assertTrue(all(len(answers(one, vid)) == 1 for vid in drivers))
        self.assertEqual(len(set().union(*(answers(one, vid) for vid in drivers))), 2)
        self.assertTrue(any(len(answers(many, vid)) == 2 for vid in drivers))

    def test_a_committed_vehicle_that_a_third_one_holds_lets_others_pass(self):
        neg, _, _, _ = self.scene()
        zone = neg.zones.zones(self.LEFT, self.NEAR)[0]
        car = agent("m", self.LEFT, 5.0, 0.0, "uturn", "S", commit_time=1.0)
        rider = agent("f", self.NEAR, 2.0, 8.0, "through", "N")
        self.assertEqual(neg.order_active(car, rider, zone)[2], "committed")
        neg._holds = {"m": [(6.0, "k", "S", "left")]}         # a left turner of its own arm
        first, _, reason = neg.order_active(car, rider, zone)
        self.assertEqual((first.vid, reason), ("f", "held"))
        neg._holds = {"m": [(6.0, "k", "N", "through")]}      # the stream itself: no
        self.assertEqual(neg.order_active(car, rider, zone)[2], "committed")

    def test_a_vehicle_that_has_to_stop_anyway_leaves_the_gap(self):
        zone = Zone(6.0, 8.0, 19.0, 21.0, "cross")
        verdicts = {}
        for holds in ({}, {"f": [(15.0, "k", "S", "uturn")]}, {"f": [(15.0, "m", "S", "left")]}):
            neg = JunctionNegotiator(zmap(), NegotiationParams(logit_moto=(2.4, 0, 0, 0, -20.0)))
            neg._holds = holds
            rider = agent("m", self.LEFT, 5.0, 0.0, "left", "S")
            foe = agent("f", self.NEAR, 5.0, 6.0, "through", "N")
            verdicts[str(holds)] = neg.zone_verdict(rider, foe, zone, None, {})[0]
        self.assertEqual(list(verdicts.values()), ["block", "ok", "block"])

    def test_a_vehicle_beside_its_own_through_stream_is_not_committed(self):
        paths = dict(PATHS, **{"S_N@0:1": line((10.0, 2.0), (-10.0, -4.0))})
        for arm, movement, commits in (("S", "S_N@0:1", False), ("N", self.NEAR, True)):
            neg = JunctionNegotiator(ZoneMap(paths.__getitem__, lateral_margin=0.2),
                                     NegotiationParams(inside_commit=True))
            other = agent("f", movement, -3.0, 5.0, "through", arm)
            zone = neg.zones.zones(self.LEFT, movement)[0]
            car = agent("m", self.LEFT, max(2.0, zone.a_in + 0.5), 0.0, "left", "S",
                        stream_in=50.0, stream_out=60.0)
            self.assertEqual("m" in neg.decide([car, other], now=0.0)[1], commits, movement)

    def test_behind_a_vehicle_that_merges_the_other_one_follows(self):
        paths = {"N_S@0:1": line((0.0, 20.0), (0.0, -20.0)),
                 "E_S@0:1": polyline((12.0, -2.0), (0.0, -8.0), (0.0, -20.0))}
        stops = {}
        for switch in (True, False):
            neg = JunctionNegotiator(ZoneMap(paths.__getitem__, lateral_margin=0.2),
                                     NegotiationParams(merge_follow=switch, merge_times=switch))
            zone = neg.zones.zones("N_S@0:1", "E_S@0:1")[0]
            self.assertEqual(zone.kind, "merge")
            first = agent("u", "E_S@0:1", zone.b_in + 6.0, 4.0, "uturn", "E", commit_time=0.0)
            rider = agent("f", "N_S@0:1", zone.a_in - 4.0, 8.0, "through", "N")
            stops[switch] = neg.decide([first, rider], now=0.0)[0]["f"] + (zone, first, rider)
        target, speed, zone, first, rider = stops[True]
        self.assertAlmostEqual(target, zone.a_out - (zone.b_out - first.back) - rider.min_gap)
        self.assertEqual(speed, 4.0)
        target, speed, zone, _, rider = stops[False]
        self.assertAlmostEqual(target, zone.a_in - rider.min_gap)
        self.assertEqual(speed, 0.0)

    def test_in_a_merge_the_second_one_follows_instead_of_stopping(self):
        paths = {"N_S@0:1": line((0.0, 20.0), (0.0, -20.0)),
                 "E_S@0:1": polyline((12.0, -2.0), (0.0, -8.0), (0.0, -20.0))}
        neg = JunctionNegotiator(ZoneMap(paths.__getitem__, lateral_margin=0.2))
        zone = neg.zones.zones("N_S@0:1", "E_S@0:1")[0]

        def answer(rear, speed):
            """Stop point and speed for a rider in the merge; ``rear``: of the car, ahead of it."""
            rider = agent("f", "N_S@0:1", zone.a_in + 1.0, 4.0, "through", "N")
            y = -(rider.front - 20.0) - rear - 2.25                   # centre of the car
            car = agent("u", "E_S@0:1", zone.b_in + 1.0 + rear + 4.5, speed, "uturn", "E",
                        length=4.5, half_width=0.85, motorbike=False, commit_time=0.0,
                        xy=(0.0, y), heading=(0.0, -1.0))
            self.assertEqual(neg.order_active(car, rider, neg.zones.zones(
                "E_S@0:1", "N_S@0:1")[0])[1:], (rider, "both_in_zone"))
            target, passing = neg.decide([car, rider], now=0.0)[0]["f"]
            return target - rider.front, passing
        room, passing = answer(2.0, 5.0)
        self.assertAlmostEqual(room, 2.0 - 0.5, delta=0.5)            # behind its rear bumper
        self.assertAlmostEqual(passing, 5.0, delta=0.1)
        room, passing = answer(2.0, 0.0)                              # it stands: stop
        self.assertLess(room, 0.0)
        self.assertEqual(passing, 0.0)
        room, passing = answer(-2.0, 5.0)                             # still alongside: stop
        self.assertLess(room, 0.0)
        self.assertEqual(passing, 0.0)

    def test_the_one_stopped_by_the_body_of_the_other_lets_it_go(self):
        ahead, behind = (agent("a", self.LEFT, 10.6, 0.0, "uturn", "S", commit_time=0.0),
                         agent("b", self.NEAR, 18.4, 0.0, "through", "N"))
        for contacts, waiting in (((), "b"), ((("a", "b"),), "a"),
                                  ((("a", "b"), ("b", "a")), "b")):
            neg = JunctionNegotiator(zmap(), NegotiationParams(blocked_holder=True))
            zone = neg.zones.zones(self.LEFT, self.NEAR)[0]
            self.assertTrue(neg.in_zone(ahead, zone.a_in, zone.a_out))
            self.assertTrue(neg.in_zone(behind, zone.b_in, zone.b_out))
            stop, _ = neg.decide([ahead, behind], 1.0, contacts, contacts)
            self.assertEqual([v for v in "ab" if math.isfinite(stop[v][0])], [waiting], contacts)


class SettingsOfTheTurnersTests(unittest.TestCase):
    """The settings that the calibration on the video of 10/12/2026 needs."""

    def test_a_car_in_a_u_turn_can_need_a_longer_gap(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams(uturn_car_gap_shift=2.0))
        plain = JunctionNegotiator(zmap())
        car = agent("m", "S_W@0:1", 8.0, 0.0, "uturn", "S")
        car.motorbike = False
        self.assertAlmostEqual(neg.accept_probability(car, 3.0), plain.accept_probability(car, 1.0))
        car.turn = "left"
        self.assertEqual(neg.accept_probability(car, 3.0), plain.accept_probability(car, 3.0))
        rider = agent("r", "S_W@0:1", 8.0, 0.0, "uturn", "S")
        self.assertEqual(neg.accept_probability(rider, 3.0), plain.accept_probability(rider, 3.0))

    def test_zones_between_two_riders_have_their_own_margin(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                  negotiation_params={"zone_margin_moto": 0.05})
        plain = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        band = sim._negotiation._band_id
        left = band(sim._connectors_by_turn["NE", "left"]["id"], 9.6, 9.6, 0.35)
        through = sim._connectors_by_turn["SW", "through"]["id"]

        def total(simulator, half):          # paths are sampled every 0.5 m: many pairs
            zones = simulator._negotiation.zone_map.zones
            return sum(z.a_out - z.a_in + z.b_out - z.b_in for k in range(20)
                       for z in zones(left, band(through, 0.4 * k, 0.4 * k, half)))
        self.assertLess(total(sim, 0.35), total(plain, 0.35))
        self.assertEqual(total(sim, 0.85), total(plain, 0.85))

    def test_a_turner_that_waits_for_its_own_gap_is_not_waited_for(self):
        zone = Zone(6.0, 9.0, 12.0, 15.0, "cross")       # b_*: on the path of the other turner
        for switch, verdict in ((True, "ok"), (False, "block")):
            neg = JunctionNegotiator(zmap(), NegotiationParams(pass_waiting_minor=switch))
            m = agent("m", "S_W@0:1", 2.0, 0.0, "left", "S")
            f = agent("f", "N_E@0:1", 9.0, 0.0, "left", "N", hold_time=4.0)
            neg._minor_stops = {"f": 10.0}
            self.assertEqual(neg.zone_verdict(m, f, zone, None, {})[0], verdict)
            f.speed = 1.0                                  # it is on its way
            self.assertEqual(neg.zone_verdict(m, f, zone, None, {})[0], "block")


class BrakingTests(unittest.TestCase):
    def test_movement_never_brakes_harder_than_the_emergency_deceleration(self):
        sim = LeVanLuongSimulator(seed=3, flow_per_approach=2600.0)
        limit = sim.max_decel * DT + 1e-6
        speeds, hard = {}, 0
        for _ in range(900):
            sim.step()
            for v in sim.vehicles:
                before = speeds.get(v.creation_id)
                if before is not None and before - v.speed > limit:
                    hard += 1
            speeds = {v.creation_id: v.speed for v in sim.vehicles}
        self.assertEqual(sim.hard_brake_events, 0)
        self.assertEqual(sim.front_entries_on_red, 0)
        # What is left comes from the guards that keep bodies apart.
        self.assertLessEqual(hard, sim.guard_hard_stops + 3)
        self.assertLess(sim.guard_hard_stops, 40)

    def test_a_stop_just_past_the_line_keeps_the_sideways_position(self):
        # The approach and the left-turn connector of NW count their sublanes from
        # origins 4 m apart: a rider that braked to a stop over the line jumped sideways.
        for speed in (0.8, 1.2, 1.42):
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
            while not sim._movement_is_green("NW", "left"):
                sim.step()
            sim._create_vehicle("NW", "left", "motorbike", 14, 30)
            rider = sim.vehicles[0]
            rider.position, rider.speed = rider.approach_end - 0.03, speed
            rider.junction_entry_token = True
            plan = sim._negotiation.step

            def held(dt, plan=plan, sim=sim, rider=rider):
                out = plan(dt)
                sim._junction_stop[rider.creation_id] = (rider.approach_end - 4.0, 0.0)
                return out
            sim._negotiation.step = held

            def place():
                road, along = sim._road_state(rider)
                return sim._geometry_roads[road].pose(along, rider.current_lateral_shift)
            before = place()
            sim.step()
            after = place()
            self.assertEqual(rider.road, rider.conn_road, speed)
            self.assertLessEqual(math.hypot(after.x - before.x, after.y - before.y),
                                 speed * DT + 0.02, speed)

    def test_looking_ahead_does_not_move_a_vehicle_to_the_next_road(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("NE", "right", "motorbike", 1, 30)
        sim._create_vehicle("NE", "right", "car", 0, 30)
        rider, car = sim.vehicles
        rider.road, rider.position = rider.conn_road, rider.connector_end - 1.0
        car.road, car.position = car.out_road, car.connector_end + 8.0
        sim._body_gap(rider, car, 4.0)
        self.assertEqual(rider.road, rider.conn_road)
        self.assertEqual(rider.position, rider.connector_end - 1.0)

    @staticmethod
    def scene(rider_lane):
        """A through rider at 9 m/s, 14 m before the line; a car of its approach
        stands in its U-turn just past the line, the nose across the inner sublanes."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("NE", "through", "motorbike", rider_lane, 40)
        sim._create_vehicle("NE", "uturn", "car", 9, 30)
        rider, car = sim.vehicles
        for v, s, speed in ((rider, -14.0, 9.0), (car, 4.0, 0.0)):
            v.position, v.speed = v.approach_end + s, speed
            v.road = v.in_road if s < 0.0 else v.conn_road
        sim._box_bodies = sim._bodies_by_the_box()
        first = next((x / 20 for x in range(600) if polygons_overlap(
            footprint(sim._path_pose(rider, x / 20), "motorbike"),
            sim._body_polygons(car)[0], 0.015)), None)
        return sim, sim._body_in_the_way(rider, 30.0, 1.0), first

    def test_a_body_in_the_way_is_seen_in_time(self):
        sim, seen, first = self.scene(rider_lane=11)
        self.assertIsNotNone(first)
        self.assertAlmostEqual(seen[1], first, delta=0.1)
        self.assertEqual(seen[2], 0.0)
        self.assertGreater(seen[0], -sim.max_decel)     # comfortable: 16 m at 9 m/s
        self.assertLess(seen[0], 0.0)

    def test_a_body_beside_the_path_is_ignored(self):
        _, seen, first = self.scene(rider_lane=5)
        self.assertIsNone(first)
        self.assertIsNone(seen)

    def test_a_rider_sees_the_car_that_its_leader_just_passes(self):
        # A car stands between two sublanes; the first rider clears it by a few centimetres,
        # the second one, 7 m behind at the same speed, does not.
        for looks in (True, False):
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, dynamic_filtering=False,
                                      behavior={"look_ahead_bodies": looks})
            sim._create_vehicle("NE", "through", "car", 8, 40)
            sim._create_vehicle("NE", "through", "motorbike", 6, 40)
            sim._create_vehicle("NE", "through", "motorbike", 7, 40)
            car, first, second = sim.vehicles
            for v, s, y, speed in ((car, -60.0, 6.8, 0.0), (first, -83.0, 5.4, 11.0),
                                   (second, -90.0, 5.6, 11.0)):
                v.position, v.speed = v.approach_end + s, speed
                v.current_lateral_shift = v.start_lateral_shift = v.target_lateral_shift = y
                v.time_since_lane_change = 0.0
            hardest = 0.0
            for _ in range(40):
                car.position, car.speed = car.approach_end - 60.0, 0.0
                before = second.speed
                second.time_since_lane_change = first.time_since_lane_change = 0.0
                sim.step()
                hardest = max(hardest, (before - second.speed) / DT)
            if looks:
                self.assertLess(hardest, 4.0)
            else:                                # an emergency stop, as it was before
                self.assertGreater(hardest, sim.max_decel - 1e-6)

    def test_an_entry_grant_taken_back_too_late_does_not_stop_a_vehicle_dead(self):
        for green in (True, False):
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
            while sim._movement_is_green("NW", "left") != green:
                sim.step()
            sim._create_vehicle("NW", "left", "motorbike", 13, 40)
            rider = sim.vehicles[0]
            rider.queue_stop_offset = 0.0                      # its stop point: 0.5 m before the line
            rider.position, rider.speed = sim._stop_position(rider) - 0.05, 5.0
            sim._can_enter_lane = lambda v: False              # no entry, whatever the signal
            sim.step()
            front = rider.position + rider.length / 2.0 - rider.approach_end
            if green:                        # 0.55 m to the line, 1.7 m to stop
                self.assertAlmostEqual(rider.speed, 5.0 - sim.max_decel * DT)
                self.assertGreater(front, 0.0)
            else:
                self.assertLessEqual(front, 0.0)               # never past the line at red

    def test_unknown_or_mistyped_settings_are_refused(self):
        for bad in ({"nope": 1}, {"kerb_on_green": 1}, {"standstill_clearance": True},
                    {"exit_spread_arms": ["XX"]}, {"clearing_speed": math.inf}):
            with self.assertRaises(ValueError):
                check_behavior(bad)


class KerbTests(unittest.TestCase):
    def test_only_where_the_sublane_goes_on(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        self.assertEqual({a: sim._kerb_first(a) for a in ARMS},
                         {"NE": 0, "SW": 0, "SE": 3, "NW": 3})

    def test_open_on_green_without_right_turner(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("NE", "through", "motorbike", 4, 30)
        rider = sim.vehicles[-1]
        sim.step(5)                    # NE is green at the start
        gap = sim._stop_position(rider) - rider.position
        # The road index only exists inside the movement pass.
        sim._nearby = lambda road, low, high: [
            v for v in sim.vehicles if v.road == road and low <= v.position <= high]

        def is_open():
            return sim._kerb_open(rider, rider.in_road, rider.position, 30.0)
        self.assertTrue(is_open())
        sim._create_vehicle("NE", "right", "motorbike", 1, 30)
        turner = sim.vehicles[-1]
        turner.position = rider.position - 8.0
        self.assertFalse(is_open())
        turner.position = rider.position - 30.0
        self.assertTrue(is_open())
        while sim._movement_is_green("NE", "through"):
            sim.cycle += 1
        self.assertFalse(is_open())
        self.assertGreater(gap, 0.0)


class CorridorTests(unittest.TestCase):
    def test_left_cars_keep_to_the_inner_edge_beside_the_brt_lane(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        for arm in ("NE", "SW"):
            self.assertEqual(sim._corridor(f"{arm}_in", "car", 3, "left"), (9, 9))
        self.assertEqual(sim._corridor("SE_in", "car", 3, "left"), (12, 13))
        # Then no through rider stands on the left of a car that turns left.
        self.assertLessEqual(sim._corridor("NE_in", "motorbike", 1, "through")[1], 11)

    def test_through_cars_and_trucks_queue_in_marked_lanes(self):
        free, kept = (LeVanLuongSimulator(seed=1, flow_per_approach=0, behavior={
            "cars_in_lanes": on, "car_through_wide": True}) for on in (False, True))
        self.assertEqual(free._lane_positions("NE_in", 3, 4, 9), [4, 5, 6, 7, 8, 9])
        # Lanes of four sublanes counted from the median: 12-15 (BRT), 8-11, 4-7, 0-3.
        self.assertEqual(kept._lane_positions("NE_in", 3, 4, 9), [5, 9])
        self.assertEqual(kept._lane_positions("NE_in", 4, 4, 8), [4, 8])
        self.assertEqual(kept._lane_positions("NE_in", 1, 3, 11), list(range(3, 12)))
        self.assertEqual(kept._lane_positions("NW_in", 3, 5, 6), [5, 6])     # no lane there
        for lane in range(12):
            kept._create_vehicle("NE", "through", "car", min(lane, 9), 40)
        self.assertEqual({v.lane for v in kept.vehicles}, {5, 9})

    def test_a_car_turns_from_and_into_the_mixed_lane_beside_the_brt_lane(self):
        for inner in (False, True):
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                      behavior={"uturn_inner_lane": inner})
            for arm in ARMS:
                options = sim._uturn_options[arm, 3]
                exits = {o["e"] for o in options}
                if inner and arm in ("NE", "SW"):       # sublanes 8 to 11 from the kerb
                    self.assertTrue(exits and all(e + 3 <= 4 for e in exits), arm)
                    self.assertEqual({o["lane"] for o in options}, {9}, arm)
                else:
                    self.assertEqual(exits, {3, 4, 5}, arm)
                    self.assertEqual({o["j"] for o in options}, {2}, arm)

    def test_two_left_lanes_leave_the_rest_to_through_traffic(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                  behavior={"left_corridor_lanes": {"NW": 2}})
        self.assertEqual(sim._corridor("NW_in", "motorbike", 1, "left"), (7, 14))
        # Riders going straight on may queue in the outer one of the two, cars may not.
        self.assertEqual(sim._corridor("NW_in", "motorbike", 1, "through"), (3, 10))
        self.assertEqual(sim._corridor("NW_in", "car", 3, "through")[1], 4)
        apart = LeVanLuongSimulator(seed=1, flow_per_approach=0, behavior={
            "left_corridor_lanes": {"NW": 2}, "riders_share_left_lanes": False})
        self.assertEqual(apart._corridor("NW_in", "motorbike", 1, "through"), (3, 6))
        self.assertEqual(sim._corridor("NW_in", "car", 3, "through"), (4, 4))
        self.assertEqual(sim._corridor("SE_in", "motorbike", 1, "left"), (12, 15))
        for bad in ({"NW": 0}, {"NW": 1.5}, {"XX": 2}):
            with self.assertRaises(ValueError):
                check_behavior({"left_corridor_lanes": bad})

    def test_beside_a_truck_in_a_two_lane_turn_the_one_further_back_follows(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                  behavior={"left_corridor_lanes": {"NW": 2}})
        sim._create_vehicle("NW", "left", "heavy", 7, 30)
        sim._create_vehicle("NW", "left", "car", 11, 30)
        sim._create_vehicle("NW", "left", "car", 7, 30)
        truck, car, other = sim.vehicles

        def answer(vehicle, truck_at, car_at, other_at=-60.0):
            for v, s in ((truck, truck_at), (car, car_at), (other, other_at)):
                v.position = v.approach_end + s
                v.road = v.in_road if s < 0.0 else v.conn_road
            truck.rear_axle, truck.front_axle_s = None, math.nan
            sim._axle_cache.clear()
            sim._box_bodies = sim._bodies_by_the_box()
            return sim._heavy_turn_leader(vehicle, None, math.inf)
        self.assertEqual(answer(car, 10.0, 8.0), (None, math.inf, truck))    # alongside
        self.assertEqual(answer(car, 16.0, 8.0), (truck, 1.25, None))        # behind it
        self.assertEqual(answer(car, 6.0, 8.0), (None, math.inf, None))      # ahead of it
        self.assertEqual(answer(truck, 6.0, 8.0), (None, math.inf, car))
        self.assertEqual(answer(car, -60.0, 8.0, 10.0), (None, math.inf, None))  # two cars

    def test_truck_and_car_side_by_side_do_not_pin_each_other_in_the_turn(self):
        # Two left-turn lanes: the rear of the truck cuts into the lane of the car.
        for truck_ahead in (1.5, 0.0, -1.5):
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                      behavior={"left_corridor_lanes": {"NW": 2}})
            while not sim._movement_is_green("NW", "left"):
                sim.step()
            sim._create_vehicle("NW", "left", "heavy", 7, 30)
            sim._create_vehicle("NW", "left", "car", 11, 30)
            truck, car = sim.vehicles
            for v, s in ((truck, -6.0 + truck_ahead), (car, -6.0)):
                v.position, v.speed, v.road = v.approach_end + s, 0.0, v.in_road
            truck.rear_axle, truck.front_axle_s = None, math.nan
            for _ in range(300):
                sim.step()
                if len(sim.vehicles) == 0:
                    break
            self.assertEqual((sim.passed, sim.jam_removed), (2, 0), truck_ahead)
            self.assertEqual(sim.guard_hard_stops, 0)

    def test_inward_move_waits_for_a_faster_rider_behind(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("SW", "left", "car", 9, 30)
        sim._create_vehicle("SW", "through", "motorbike", 11, 40)
        car, rider = sim.vehicles
        car.road, car.position, car.speed = car.conn_road, car.approach_end + 3.0, 5.0
        car.current_lateral_shift = car.target_lateral_shift = 4.0
        rider.position, rider.speed = rider.approach_end - 4.0, 11.0
        nearby = [(v, sim._body_polygons(v)) for v in sim.vehicles]
        self.assertTrue(sim._closing_from_behind(car, 0.8, nearby))
        rider.speed = 4.0
        self.assertFalse(sim._closing_from_behind(car, 0.8, nearby))


class SideBySideTests(unittest.TestCase):
    """Bodies side by side: who moves over, who follows, who goes first (22/12/2026, evening).

    Before these rules the body guard stopped riders dead from 6 m/s in the box."""

    @staticmethod
    def place(sim, vehicle, s, speed=0.0, shift=None):
        vehicle.position, vehicle.speed = vehicle.approach_end + s, speed
        vehicle.road = vehicle.in_road if s < 0.0 else vehicle.conn_road
        if shift is not None:
            vehicle.current_lateral_shift = shift

    def test_a_sideways_step_past_the_line_sees_the_one_still_before_it(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        for lane in (8, 9):
            sim._create_vehicle("SW", "through", "motorbike", lane, 30)
        mover, follower = sim.vehicles
        self.assertEqual(follower.lane, mover.lane + 1)
        self.place(sim, follower, -0.8, 6.0)
        self.place(sim, mover, 0.6, 6.0, sim._continuous_seam_pose(
            "SW_in", mover.conn_road, mover.lane * SUBLANE_WIDTH)[1])
        shift = mover.current_lateral_shift
        self.assertTrue(sim._closes_on_neighbour(mover, shift + 0.08))
        self.assertFalse(sim._closes_on_neighbour(mover, shift - 0.08))      # away from it
        self.place(sim, follower, -11.0, 6.0)
        self.assertFalse(sim._closes_on_neighbour(mover, shift + 0.08))      # far behind
        # The other way round: the mover is still on the approach.
        self.place(sim, follower, -0.8, 6.0)
        self.assertTrue(sim._closes_on_neighbour(follower, follower.current_lateral_shift - 0.08))
        self.assertFalse(sim._closes_on_neighbour(follower, follower.current_lateral_shift + 0.08))

    def test_a_car_does_not_drift_into_the_left_turner_beside_it(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("SE", "through", "car", 8, 30)
        sim._create_vehicle("SE", "left", "motorbike", 12, 30)
        car, rider = sim.vehicles
        self.place(sim, car, 3.0, 4.0)
        self.place(sim, rider, 3.2, 1.0)
        def gap(shift):
            a = sim._geometry_roads[car.road].pose(3.0, shift)
            b = sim._geometry_roads[rider.road].pose(3.2, rider.current_lateral_shift)
            return math.hypot(a.x - b.x, a.y - b.y)
        base = car.current_lateral_shift
        side = 1.0 if gap(base + 0.1) < gap(base - 0.1) else -1.0            # towards the rider
        while gap(car.current_lateral_shift) > 1.27:
            car.current_lateral_shift += 0.01 * side
        self.assertTrue(sim._closes_on_neighbour(car, car.current_lateral_shift + 0.05 * side))
        self.assertFalse(sim._closes_on_neighbour(car, car.current_lateral_shift - 0.05 * side))

    def test_the_corners_of_a_car_that_steers_sideways_count(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("NW", "through", "car", 4, 30)
        car = sim.vehicles[0]
        self.place(sim, car, -40.0, 2.0)
        sim._update_body_sweep()
        self.assertEqual(car.body_sweep, 0.0)

        class Sloped:
            road, start, distance, speed = car.road, car.position - 5.0, 10.0, 2.0

            @staticmethod
            def slope(position):
                return 0.28
        car.gap_path = Sloped()
        sim._update_body_sweep()
        self.assertAlmostEqual(car.body_sweep, 2.25 * 0.28 / math.hypot(1.0, 0.28), places=6)

    def test_a_rider_on_the_inner_side_of_a_turning_truck_follows_it(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("SW", "left", "heavy", 8, 30)
        sim._create_vehicle("SW", "left", "motorbike", 12, 30)
        truck, rider = sim.vehicles

        def answer(vehicle, truck_at, rider_at, side):
            self.place(sim, truck, truck_at)
            self.place(sim, rider, rider_at, shift=truck.current_lateral_shift + side)
            truck.rear_axle, truck.front_axle_s = None, math.nan
            sim._axle_cache.clear()
            sim._box_bodies = sim._bodies_by_the_box()
            return sim._heavy_turn_leader(vehicle, None, math.inf)
        self.assertIs(answer(rider, 10.0, 8.0, 2.2)[2], truck)       # beside its rear
        self.assertIs(answer(truck, 8.0, 10.0, 2.2)[2], rider)       # the rider is ahead of it
        self.assertIsNone(answer(rider, 10.0, 8.0, -2.2)[2])         # on the outer side
        self.assertIsNone(answer(rider, 10.0, 8.0, 3.2)[2])          # out of reach
        self.assertIs(answer(rider, 16.0, 8.0, 2.2)[0], truck)       # behind it

    def test_two_cars_that_start_abreast_into_a_curve_get_away(self):
        # Each used to brake for the other one in turn: 1 m/s through the whole turn.
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                  behavior={"left_corridor_lanes": {"NW": 2}})
        for lane in (8, 10):
            sim._create_vehicle("NW", "left", "car", lane, 30)
        a, b = sim.vehicles
        for car, lane, speed in ((a, 2, 1.4), (b, 4, 0.8)):
            car.lane = lane
            shift = (lane + 1) * SUBLANE_WIDTH + (0.19 if car is b else 0.0)
            car.start_lateral_shift = car.target_lateral_shift = shift
            self.place(sim, car, 20.0 + 0.1 * (car is b), speed, shift)
            car.junction_entry_token = True
        for _ in range(25):
            sim.step()
        self.assertGreater(min(a.speed, b.speed), 3.0)

    def overtaking(self, on, beside=(), crossing=False, at=(14.0, 7.0, 8.0)):
        """(Overtaking moves, sublanes moved) of a rider 5 m behind one that rides at 2 m/s
        straight through the box."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                  negotiation_params={"overtake": on})
        for lane in (10, 10, *(10 + k for k in beside)):
            sim._create_vehicle("SW", "through", "motorbike", lane, 30)
        slow, rider, *others = sim.vehicles
        lane = rider.lane
        self.place(sim, slow, at[0], 2.0)
        self.place(sim, rider, at[1], 5.0)
        slow.desired = 2.0
        for vehicle in others:
            self.place(sim, vehicle, at[2], 5.0)
        if crossing:                        # a car that stands across all these sublanes
            sim._create_vehicle("NE", "left", "car", 8, 30)
            self.place(sim, sim.vehicles[-1], 28.0, 0.0)
            sim.vehicles[-1].desired = 0.01
        for _ in range(8):
            sim.step()
        return sim._negotiation.overtakes, rider.lane - lane

    def test_a_rider_overtakes_a_slower_one_inside_the_box(self):
        moves, sublanes = self.overtaking(True)
        self.assertEqual(moves, 1)
        self.assertIn(abs(sublanes), (1, 2, 3))
        self.assertEqual(self.overtaking(False), (0, 0))

    def test_it_does_not_overtake_where_another_rider_is_beside_it(self):
        self.assertEqual(self.overtaking(True, beside=(-3, -2, -1, 1, 2, 3))[1], 0)

    def test_a_rider_who_stops_while_steering_aside_holds_both_bands(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._create_vehicle("SW", "through", "motorbike", 10, 30)
        rider = sim.vehicles[0]
        self.place(sim, rider, 15.0, shift=4.4)
        rider.start_lateral_shift, rider.target_lateral_shift = 4.0, 5.6
        half = {}
        for speed in (2.0, 0.0):
            rider.speed, rider.evading, rider.lane_change_progress = speed, True, 0.4
            centre, half[speed] = map(float, sim._negotiation._band_path(
                rider, rider.conn_road, True).split("#")[1].split(":"))
            self.assertAlmostEqual(centre, 5.6 if speed else 5.0, delta=0.08)
        self.assertGreater(half[0.0], half[2.0] + 0.5)

    def test_it_sees_the_riders_who_have_not_crossed_the_line_yet(self):
        # Just past the line, the riders of the other sublanes 0.5 m before it.
        self.assertNotEqual(self.overtaking(True, at=(8.0, 1.5, -40.0))[1], 0)
        self.assertEqual(self.overtaking(True, beside=(-3, -2, -1, 1, 2, 3),
                                         at=(8.0, 1.5, -0.5))[1], 0)

    def test_it_does_not_overtake_towards_a_vehicle_that_crosses(self):
        self.assertEqual(self.overtaking(True, crossing=True)[0], 0)

    def crossing(self, **params):
        """A left turner that starts 2 m to the right of a through rider of its approach."""
        paths = {"S_N@1:1": line((0.0, 0.0), (0.0, 40.0)),
                 "S_W@0:1": polyline((2.0, 0.0), (2.0, 4.0), (-20.0, 20.0)),
                 "S_W@3:1": polyline((-2.0, 0.0), (-2.0, 4.0), (-24.0, 20.0))}
        return JunctionNegotiator(ZoneMap(paths.__getitem__, lateral_margin=0.2),
                                  NegotiationParams(**params))

    def test_paths_of_one_approach_that_cross_are_ordered(self):
        for left_at, through_at, waiting in ((1.4, 1.6, "m"), (3.5, 1.0, "f")):
            neg = self.crossing()
            left = agent("m", "S_W@0:1", left_at, 4.0, "left", "S")
            through = agent("f", "S_N@1:1", through_at, 4.0, "through", "S")
            zone = neg._crossing(left, through)[0]
            stop, _ = neg.decide([left, through], now=0.0)
            self.assertEqual([v for v in "mf" if math.isfinite(stop[v][0])], [waiting])
            path_in = zone.a_in if waiting == "m" else zone.b_in
            self.assertAlmostEqual(stop[waiting][0], path_in - 0.5, places=6)
        # They pass each other with room to spare: nobody waits.
        neg = self.crossing()
        left = agent("m", "S_W@0:1", -4.0, 4.0, "left", "S")
        stop, _ = neg.decide([left, through], now=0.0)
        self.assertFalse(any(math.isfinite(stop[v][0]) for v in "mf"))
        # On the left of the through rider it never meets it.
        neg = self.crossing()
        left = agent("m", "S_W@3:1", 3.0, 4.0, "left", "S")
        self.assertIsNone(neg._crossing(left, through))
        stop, _ = neg.decide([left, through], now=0.0)
        self.assertFalse(any(math.isfinite(stop[v][0]) for v in "mf"))

    def test_bodies_that_close_in_on_separating_paths_are_not_apart(self):
        neg = self.crossing()
        left = agent("m", "S_W@0:1", 5.5, 4.0, "left", "S", xy=(2.0, 4.0), heading=(0.0, 1.0))
        through = agent("f", "S_N@1:1", 6.5, 4.0, "through", "S", xy=(0.0, 5.5), heading=(0.0, 1.0))
        self.assertTrue(neg.apart_in_plane(left, through))
        self.assertTrue(neg._closing_in(left, through))
        through.front, through.xy = 14.0, (0.0, 13.0)
        self.assertFalse(neg._closing_in(left, through))


class YieldingTests(unittest.TestCase):
    """How a vehicle lets another one pass (22/12/2026, evening)."""

    def test_the_speed_at_which_it_arrives_when_the_other_one_has_left(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams(adapt_decel=4.0))
        rider = agent("f", "N_S@0:1", 0.0, 6.0, "through", "N")
        # 12 m in 2.5 s of even braking from 6 m/s: it arrives at 2 * 12 / 2.5 - 6 m/s.
        self.assertAlmostEqual(neg._passing_speed(rider, 12.0, 2.5), 3.6)
        self.assertEqual(neg._passing_speed(rider, 12.0, 5.0), 0.0)      # it has to stop
        self.assertEqual(neg._passing_speed(rider, 12.0, 1.0), 6.0)      # free by then
        self.assertEqual(neg._passing_speed(rider, 4.0, 1.0), 0.0)       # too close to stop later

    def test_it_slows_down_for_a_moving_vehicle_and_stops_for_a_standing_one(self):
        for speed, adapts in ((4.0, True), (0.0, False)):
            for switch in (True, False):
                neg = JunctionNegotiator(zmap(), NegotiationParams(adapt_speed=switch))
                zone = neg.zones.zones("S_W@0:1", "N_S@0:1")[0]
                first = agent("m", "S_W@0:1", zone.a_in + 0.3, speed, "left", "S", commit_time=0.0)
                rider = agent("f", "N_S@0:1", zone.b_in - 6.0, 6.0, "through", "N")
                target, passing = neg.decide([first, rider], now=0.0)[0]["f"]
                self.assertAlmostEqual(target, zone.b_in - rider.min_gap, places=6)
                self.assertEqual(passing > 0.0, adapts and switch)

    def test_a_left_turner_commits_at_the_edge_of_the_stream(self):
        # 5 m/s: it needs 4.2 m to stop comfortably. The through vehicle is 60 m away.
        for switch, before, commits in ((True, 3.0, True), (True, 8.0, False), (False, 3.0, False)):
            neg = JunctionNegotiator(zmap(), NegotiationParams(left_commit=switch))
            zone = neg.zones.zones("S_W@0:1", "N_S@0:1")[0]
            left = agent("m", "S_W@0:1", zone.a_in - before, 5.0, "left", "S",
                         stream_in=zone.a_in, stream_out=zone.a_out)
            left.on_junction = True
            through = agent("f", "N_S@0:1", zone.b_in - 60.0, 8.0, "through", "N")
            stop, committed = neg.decide([left, through], now=0.0)
            self.assertFalse(math.isfinite(stop["m"][0]))
            self.assertEqual("m" in committed, commits)

    def test_a_left_turner_keeps_yielding_while_the_opposing_green_goes_on(self):
        # Split plan: NW left 59-104 s (yellow to 108), SE 88-113 s.
        plan = dict(signal_plan="split_hdt", yellow=4.0, all_red=0.0)
        for window, second, yields in ((6.0, 109.0, True), (6.0, 114.0, False), (0.0, 109.0, False)):
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, **plan,
                                      negotiation_params={"clearing_new_window": window})
            sim._create_vehicle("NW", "left", "motorbike", 12, 30)
            rider = sim.vehicles[0]
            rider.position, rider.road = rider.approach_end + 15.0, rider.conn_road
            sim.cycle = round(second / DT)
            self.assertFalse(sim._movement_is_green("NW", "left"))
            self.assertEqual(sim._negotiation._still_opposed(sim, rider), yields)

    def test_the_clearing_time_uses_the_given_share_of_the_acceleration(self):
        car = agent("m", "S_W@0:1", 8.0, 0.0, "left", "S")               # 2 m/s2 from rest
        for share, seconds in ((0.5, math.sqrt(2 * 7.9 / 1.0)), (1.0, math.sqrt(2 * 7.9 / 2.0))):
            neg = JunctionNegotiator(zmap(), NegotiationParams(leave_accel_share=share))
            self.assertAlmostEqual(neg.leave(car, 14.0), seconds)        # 6 m and its own length

    def test_it_does_not_follow_into_a_body_that_lies_across_its_path(self):
        paths = {"N_S@0:1": line((0.0, 20.0), (0.0, -20.0)),
                 "E_S@0:1": polyline((12.0, -2.0), (0.0, -8.0), (0.0, -20.0))}
        neg = JunctionNegotiator(ZoneMap(paths.__getitem__, lateral_margin=0.2))
        rider = agent("f", "N_S@0:1", 20.0, 8.0, "through", "N")
        car = agent("u", "E_S@0:1", 14.0, 4.0, "uturn", "E", length=4.5, half_width=0.85,
                    motorbike=False, xy=(0.5, -8.0), heading=(-1.0, 0.0))
        s, share = neg._behind_body(rider, car, 25.0, 40.0)
        self.assertAlmostEqual(s, 28.0 - 0.85 - 0.45, delta=0.5)         # its near side
        self.assertAlmostEqual(share, 0.0)                               # it moves across
        car.xy, car.heading = (0.0, -14.0), (0.0, -1.0)
        s, share = neg._behind_body(rider, car, 25.0, 40.0)
        self.assertAlmostEqual(s, 34.0 - 2.25 - 0.45, delta=0.5)         # its rear
        self.assertAlmostEqual(share, 1.0)
        car.xy = (6.0, -8.0)
        self.assertEqual(neg._behind_body(rider, car, 25.0, 40.0)[0], INF)


class MergingTests(unittest.TestCase):
    """Two paths that end in one exit are ordered at the start of their common path."""
    PATHS = {"N_S@0:1": line((0.0, 20.0), (0.0, -20.0)),
             "E_S@0:1": polyline((12.0, -2.0), (0.0, -8.0), (0.0, -20.0))}

    def scene(self, rider_before, rider_speed, turner_before, turner_speed, **params):
        """A through rider and a committed turner so many metres before the merge."""
        neg = JunctionNegotiator(ZoneMap(self.PATHS.__getitem__, lateral_margin=0.2),
                                 NegotiationParams(**params))
        zone = neg.zones.zones("N_S@0:1", "E_S@0:1")[0]
        self.assertEqual(zone.kind, "merge")
        rider = agent("f", "N_S@0:1", zone.a_in - rider_before, rider_speed, "through", "N",
                      desired=max(rider_speed, 7.0))
        turner = agent("m", "E_S@0:1", zone.b_in - turner_before, turner_speed, "uturn", "E",
                       commit_time=0.0, desired=turner_speed)
        return neg, zone, rider, turner, neg.decide([rider, turner], now=0.0)[0]

    def test_who_passes_the_merge_well_before_the_other_does_not_stop(self):
        # It passes in 1.8 s, the turner is there in 3 s and follows it.
        for merge_times, stops in ((True, False), (False, True)):
            _, _, _, _, stop = self.scene(10.0, 7.0, 9.0, 3.0, merge_times=merge_times)
            self.assertEqual(math.isfinite(stop["f"][0]), stops)
            self.assertFalse(math.isfinite(stop["m"][0]))

    def test_it_follows_a_merging_vehicle_as_if_it_were_ahead(self):
        neg, zone, rider, turner, stop = self.scene(12.0, 7.0, 3.0, 3.0)
        target, speed = stop["f"]
        # The rear of the turner is 3 m and its own length before the merge.
        self.assertAlmostEqual(target, zone.a_in - 3.0 - turner.length - rider.min_gap)
        self.assertEqual(speed, 3.0)

    def test_nearer_to_the_merge_it_waits_before_it(self):
        neg, zone, rider, turner, stop = self.scene(2.5, 3.0, 2.0, 3.0)
        target, speed = stop["f"]
        self.assertAlmostEqual(target, zone.a_in - rider.min_gap)
        self.assertLessEqual(speed, 3.0)

    def test_a_right_turner_does_not_make_a_through_vehicle_brake(self):
        neg = JunctionNegotiator(ZoneMap(self.PATHS.__getitem__, lateral_margin=0.2))
        z = neg.zones.zones("E_S@0:1", "N_S@0:1")[0]
        turner = agent("m", "E_S@0:1", z.a_in - 1.0, 0.0, "right", "E", wait_time=60.0)
        for before, speed, verdict in ((9.0, 6.0, "block"), (60.0, 6.0, "ok")):
            rider = agent("f", "N_S@0:1", z.b_in - before, speed, "through", "N", desired=6.0)
            self.assertEqual(neg.zone_verdict(turner, rider, z, None, {})[0], verdict)
        neg.p.right_turns_force = True
        rider = agent("f", "N_S@0:1", z.b_in - 9.0, 6.0, "through", "N", desired=6.0)
        self.assertEqual(neg.zone_verdict(turner, rider, z, None, {})[0], "ok")

    def test_nobody_goes_ahead_who_would_be_caught_on_the_common_path(self):
        neg, zone, rider, turner, _ = self.scene(20.0, 10.0, 1.0, 1.0)
        z = zone.swapped()
        rider.desired = 10.0
        for speed, ahead in ((8.0, True), (1.0, False)):
            turner.speed = turner.desired = speed
            self.assertEqual(neg.goes_ahead(turner, rider, z, neg.arrival(rider, z.b_in), 0.0),
                             ahead)
        # Crossing paths: only the zone itself counts.
        cross = Zone(z.a_in, z.a_in + 2.0, z.b_in, z.b_in + 2.0, "cross")
        turner.speed = turner.desired = 3.0
        self.assertAlmostEqual(neg.gone(turner, cross.a_in, cross.a_out, "cross", 0.5),
                               (1.0 + 2.0 + turner.length) / 3.0)
        self.assertAlmostEqual(neg.gone(turner, z.a_in, z.a_out, "merge", 0.5),
                               (1.0 + 0.5 + turner.length) / 3.0)


if __name__ == "__main__":
    unittest.main()
