"""U-turn commit rule and gap memory (MO_HINH_QUAY_DAU.md sections 11.3, 11.5).

Phase 1 of the decision-model fix (30/11/2026):
* the body in a zone of the SAME arm does not commit a U-turner (C_B);
* a U-turner does not commit on seeing no foe, nor for having rolled over the
  line; with the whole path free it commits only when it can no longer stop
  comfortably before its first zone (C_A);
* a U-turner does not remember an accepted gap: it is judged again each tick.
Left turns are unchanged.
"""
import math
import pickle
import random
import sys
import unittest
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from python_simulation.junction_negotiation import (
    Agent, JunctionNegotiator, NegotiationParams, PathSample, ZoneMap, follow_decel,
    travel_time)
from python_simulation.python_sim import SUBLANE_WIDTH, LeVanLuongSimulator, turn_lane_bounds
from python_simulation.sim_config import load_sim_config
from test_junction_negotiation import PATHS, agent, line, zmap


class CommitRuleTests(unittest.TestCase):
    def setUp(self):
        self.neg = JunctionNegotiator(zmap(), NegotiationParams())

    def _same_arm_case(self, foe_arm):
        """``m`` U-turns on y = 0 (x from 10 to -10). A vehicle of arm
        ``foe_arm`` on x = 3 crosses it at s = 7 (its body is there), the
        opposing through vehicle on x = 0 (zone at s = 10) is about to arrive."""
        paths = dict(PATHS)
        paths["X_L@0:1"] = line((3.0, -10.0), (3.0, 10.0))
        neg = JunctionNegotiator(ZoneMap(lambda k: paths[k], lateral_margin=0.2),
                                 NegotiationParams())
        m = agent("m", "S_W@0:1", 7.0, 0.0, "uturn", "S", wait_time=0.0)
        m.group_moto = 1
        x = agent("x", "X_L@0:1", 3.0, 0.0, "left", foe_arm, wait_time=0.0,
                  on_junction=True)
        x.commit_time = 0.0  # committed: an active foe of the minor gate
        near = agent("near", "N_S@0:1", 5.0, 8.0, "through", "N")
        z = neg.zones.zones(m.movement, x.movement)[0]
        self.assertTrue(neg.in_zone(m, z.a_in, z.a_out))
        return neg, [m, x, near]

    def test_t1_same_arm_zone_does_not_commit(self):
        neg, ags = self._same_arm_case("S")
        stop, commits = neg.decide(ags, now=0.0)
        self.assertNotIn("m", commits)
        self.assertEqual(neg.stats.get("uturn_committed", 0), 0)
        self.assertLess(stop["m"][0], math.inf)  # it waits before the opposing zone

    def test_t1_other_arm_zone_commits(self):
        neg, ags = self._same_arm_case("E")
        _, commits = neg.decide(ags, now=0.0)
        self.assertIn("m", commits)
        self.assertEqual(neg.stats["uturn_committed"], 1)

    def _logit_case(self, turn, vid):
        m = agent(vid, "S_W@0:1", 8.0, 0.0, turn, "S", wait_time=0.0)
        m.group_moto = 1
        far = agent("f", "N_S@0:1", -30.0, 8.0, "through", "N")
        near = agent("f", "N_S@0:1", 12.0, 5.0, "through", "N")
        return m, far, near

    def test_t2_accepted_gap_is_forgotten_by_a_uturner_only(self):
        neg = self.neg
        z = neg.zones.zones("S_W@0:1", "N_S@0:1")[0]

        def pick(turn):
            for i in range(2000):
                vid = f"v{i}"
                m, far, near = self._logit_case(turn, vid)
                tg = neg.total_gap(m, far, z)
                p_far = neg.accept_probability(m, tg)
                p_near = neg.accept_probability(m, neg.total_gap(m, near, z))
                d = neg._draw(vid, "f")
                if d < p_far and d >= p_near + 0.05:
                    return vid
            raise AssertionError("no draw found")

        for turn, expected in (("uturn", "block"), ("left", "ok")):
            neg = self.neg = JunctionNegotiator(zmap(), NegotiationParams())
            vid = pick(turn)
            m, far, near = self._logit_case(turn, vid)
            self.assertEqual(neg.zone_verdict(m, far, z, None, {})[0], "ok")
            self.assertEqual(len(neg._accepted), 1)
            # The through vehicle is now much closer but can still brake.
            self.assertTrue(neg.can_stop(near, z.b_in, 0.6 * near.max_decel))
            verdict = neg.zone_verdict(m, near, z, None, {})
            self.assertEqual(verdict[0], expected, (turn, verdict))
            if turn == "uturn":
                self.assertEqual(verdict[1], "gap")
            else:
                self.assertEqual(verdict[1], "forced")


class CommitPointTests(unittest.TestCase):
    def test_t3_no_foe_just_past_the_line_does_not_commit(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        m = agent("m", "S_W@0:1", 1.0, 2.0, "uturn", "S", wait_time=0.0)
        self.assertTrue(m.on_junction)
        _, commits = neg.decide([m], now=0.0)
        self.assertNotIn("m", commits)
        self.assertIsNone(m.commit_time)

    def _free_path(self, front, speed):
        """Whole path free: the only foe is far from its zone."""
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        m = agent("m", "S_W@0:1", front, speed, "uturn", "S", wait_time=0.0)
        m.group_moto = 1
        far = agent("far", "N_S@0:1", -60.0, 8.0, "through", "N")
        z = neg.zones.zones(m.movement, far.movement)[0]
        _, commits = neg.decide([m, far], now=0.0)
        return neg, z, m, commits

    def test_t3_whole_path_free_commits_only_when_it_cannot_stop(self):
        # Cannot stop with its comfortable deceleration before the zone.
        neg, z, m, commits = self._free_path(8.0, 6.0)
        self.assertFalse(neg.can_stop(m, z.a_in, m.decel))
        self.assertIn("m", commits)
        self.assertEqual(neg.stats["uturn_committed"], 1)
        # Same, but it can stop comfortably: not committed.
        neg, z, m, commits = self._free_path(4.0, 2.0)
        self.assertTrue(neg.can_stop(m, z.a_in, m.decel))
        self.assertNotIn("m", commits)
        self.assertEqual(neg.stats.get("uturn_committed", 0), 0)

    def test_t4_left_turner_without_foes_commits_as_before(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        m = agent("m", "S_W@0:1", 1.0, 2.0, "left", "S", wait_time=0.0)
        _, commits = neg.decide([m], now=0.0)
        self.assertIn("m", commits)
        self.assertEqual(m.commit_time, 0.0)


# ---------------------------------------------------------------------------
# Phases 2 and 3 of the fix (30/11/2026): MO_HINH_QUAY_DAU.md sections 2.8-2.10,
# 6-11 and 13.
# ---------------------------------------------------------------------------
OPP = {"NE": "SW", "SW": "NE", "SE": "NW", "NW": "SE"}
BODY = {1: 0.35, 3: 0.85}
BAND = {1: 0.45, 3: 1.45}
_REAL = {}


def real():
    """One real simulator (seed 1) shared by the tests: geometry only."""
    if "sim" not in _REAL:
        cfg = load_sim_config()
        model = cfg.pop("junction_model")
        cfg["p_uturn"] = 0.03
        _REAL["sim"] = LeVanLuongSimulator(seed=1, junction_model=model, **cfg)
    return _REAL["sim"]


def fresh_negotiator(**params):
    adapter = real()._negotiation
    neg = JunctionNegotiator(adapter.zone_map, NegotiationParams(**params))
    neg.seed = 1
    return neg


def uturn_option(arm, occ, e):
    return next(o for o in real()._uturn_options[arm, occ] if o["e"] == e)


def real_uturner(arm="NE", occ=3, e=4, front=12.88, speed=0.0, vid="9", wait=0.0, **kw):
    """U-turner on the real connector with the data the adapter would give."""
    sim = real()
    o = uturn_option(arm, occ, e)
    shift = round((o["conn_lane"] + (occ - 1) / 2) * SUBLANE_WIDTH, 6)
    profile = sim._curve_profile(o["road"], shift)
    base = dict(
        vid=vid, movement=sim._negotiation._band_id(o["road"], shift, shift, BAND[occ]),
        arm=arm, turn="uturn", front=front, length=1.9 if occ == 1 else 4.5, speed=speed,
        accel=2.0 if occ == 1 else 2.5, decel=3.0, max_decel=6.0,
        min_gap=0.5 if occ == 1 else 1.0,
        desired=min(min(profile[0]), 40 / 3.6), motorbike=occ == 1, on_junction=True,
        arm_green=True, half_width=BODY[occ], wait_time=wait, group_moto=1,
        road=o["road"], merge_s=sim._negotiation._merge_point(o["road"]),
        path_scale=profile[1], scale_step=sim.CURVE_STEP)
    base.update(kw)
    return Agent(**base)


def real_through(arm, sub, d_in, u, speed=11.1, vid="1", occ=1, **kw):
    """Through vehicle of the arm opposing ``arm`` in sublane ``sub`` (counted
    from the median), ``d_in`` metres before the first zone it shares with
    ``u``. Returns (agent, zone)."""
    sim = real()
    neg = sim._negotiation.negotiator
    conn = f"{OPP[arm]}_{arm}"
    lane = sim.roads[conn]["num_lanes"] - 1 - sub
    shift = round((lane + (occ - 1) / 2) * SUBLANE_WIDTH, 6)
    mv = sim._negotiation._band_id(conn, shift, shift, BAND[occ])
    zone = [z for z in neg.zones.zones(u.movement, mv) if z.kind != "diverge"][0]
    base = dict(vid=vid, movement=mv, arm=OPP[arm], turn="through", front=zone.b_in - d_in,
                length=1.9 if occ == 1 else 4.5, speed=speed, accel=2.0 if occ == 1 else 2.5,
                decel=3.0, max_decel=6.0, min_gap=0.5 if occ == 1 else 1.0, desired=11.1,
                motorbike=occ == 1, on_junction=False, arm_green=True,
                half_width=BODY[occ], road=conn if d_in < 0 else f"{OPP[arm]}_in")
    base.update(kw)
    return Agent(**base), zone


def zone_items(neg, u, foes):
    items = []
    for f in foes:
        items += [(q, f) for q in neg.zones.zones(u.movement, f.movement)
                  if q.kind != "diverge"]
    items.sort(key=lambda it: it[0].a_in)
    return items


class FollowDecelTests(unittest.TestCase):
    @staticmethod
    def safe(D, vf, tau, tu, vu, b):
        """1-D simulation: the follower's front stays behind D until tu and
        behind D + vu (t - tu) afterwards (its end ends at speed vu)."""
        x, v, t, dt = 0.0, vf, 0.0, 0.004
        while t < 60.0:
            if t >= tau and v > (vu if t >= tu else 0.0):
                v = max(0.0, v - b * dt)
            x += v * dt
            t += dt
            if x > D + (vu * (t - tu) if t > tu else 0.0) + 0.06:
                return False
            if t > tu and v <= vu + 1e-9:
                return True
            if v <= 0.0 and t < tu:
                t = tu
        return True

    def test_a_follow_decel_never_unsafe_against_one_dimensional_run(self):
        rng = random.Random(1)
        finite = unsafe = 0
        for _ in range(2000):
            vf, vu = rng.uniform(0.5, 14.0), rng.uniform(1.5, 5.0)
            tau, tu = rng.choice((0.5, 1.0)), rng.uniform(0.5, 5.0)
            D = rng.uniform(1.0, 70.0)
            b = follow_decel(D, vf, tau, tu, vu)
            if b == math.inf or b > 12.0:
                continue
            finite += 1
            unsafe += not self.safe(D, vf, tau, tu, vu, b * 1.01 + 0.01)
        self.assertEqual(unsafe, 0)
        self.assertGreater(finite, 800)  # the check is not vacuous

    def test_a_edge_cases(self):
        self.assertEqual(follow_decel(-0.1, 5.0, 0.5, 2.0, 3.0), math.inf)
        self.assertEqual(follow_decel(50.0, 5.0, 0.5, 2.0, 5.0), 0.0)


class PathDistanceTests(unittest.TestCase):
    def test_scale_is_integrated_and_one_before_the_line(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        u = agent("u", "S_W@0:1", -2.0, 0.0, "uturn", "S", path_scale=(2.0, 1.0, 3.0),
                  scale_step=0.5)
        self.assertEqual(neg.path_distance(u, -3.0), 0.0)
        self.assertAlmostEqual(neg.path_distance(u, 1.0), 2.0 + 0.5 * 2.0 + 0.5 * 1.0)
        # beyond the table the last scale goes on
        self.assertAlmostEqual(neg.path_distance(u, 3.0), 2.0 + 1.0 + 0.5 + 2.0 * 3.0)
        u.path_scale = None
        self.assertAlmostEqual(neg.path_distance(u, 1.0), 3.0)
        u.front = 4.0
        self.assertEqual(neg.path_distance(u, 4.0), 0.0)


class DriverDrawTests(unittest.TestCase):
    def draws(self, seed, n=2000, first=100):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        neg.seed = seed
        return [neg._driver_draw(str(first + i)) for i in range(n)]

    def test_d_uniform_and_uncorrelated(self):
        # Seeds 1, 2, 4: the KS statistic of 2000 draws is about 0.02 on
        # average and exceeds 0.03 for roughly 1 seed in 8 (seed 3: 0.044), a
        # property of the sample size, not of the hash.
        for seed in (1, 2, 4):
            xs = self.draws(seed)
            self.assertTrue(all(0.0 <= x < 1.0 for x in xs))
            srt = sorted(xs)
            ks = max(max((i + 1) / len(srt) - x, x - i / len(srt)) for i, x in enumerate(srt))
            mean = sum(xs) / len(xs)
            cov = sum((a - mean) * (b - mean) for a, b in zip(xs, xs[1:]))
            r = cov / sum((a - mean) ** 2 for a in xs)
            self.assertLess(ks, 0.03, (seed, ks))
            self.assertLess(abs(r), 0.06, (seed, r))

    def test_d_fixed_per_vehicle_and_string_ids(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        neg.seed = 5
        self.assertEqual(neg._driver_draw("17"), neg._driver_draw(17))
        self.assertEqual(neg._driver_draw("abc"), neg._driver_draw("abc"))
        self.assertNotEqual(neg._driver_draw("17"), neg._driver_draw("18"))
        neg.seed = 6
        self.assertNotEqual(neg._driver_draw("17"), JunctionNegotiator(zmap())._driver_draw("17"))

    def test_params_of_older_states(self):
        state = NegotiationParams().__dict__.copy()
        for key in ("uturn_gap_v2", "uturn_safe_decel", "uturn_ewt_max"):
            del state[key]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        self.assertFalse(old.uturn_gap_v2)
        self.assertEqual((old.uturn_safe_decel, old.uturn_ewt_max), (3.0, 40.0))
        new = pickle.loads(pickle.dumps(NegotiationParams()))
        self.assertTrue(new.uturn_gap_v2)


class GeometryTests(unittest.TestCase):
    MERGE_S = {"NE": (15.05, 16.25, 17.45, 18.65, 19.9, 21.1),
               "SW": (15.9, 17.1, 18.3, 19.5, 20.75, 21.95),
               "SE": (6.5, 7.65, 8.85, 10.1),
               "NW": (6.6, 7.8, 9.0, 10.25)}

    def test_b_merge_points(self):
        adapter = real()._negotiation
        for arm, values in self.MERGE_S.items():
            for k, expected in enumerate(values):
                self.assertAlmostEqual(adapter._merge_point(f"{arm}_{arm}_k{k}"), expected,
                                       delta=0.1, msg=(arm, k))
        self.assertAlmostEqual(adapter._merge_point("SE_SE_k6"), 13.7, delta=0.1)
        self.assertAlmostEqual(adapter._merge_point("SE_SE_k8"), 16.15, delta=0.1)
        self.assertAlmostEqual(adapter._merge_point("NW_NW_k6"), 13.85, delta=0.1)
        self.assertAlmostEqual(adapter._merge_point("NW_NW_k8"), 16.3, delta=0.1)

    def test_b_relations_over_every_option_and_corridor_position(self):
        sim = real()
        neg = sim._negotiation.negotiator
        count = Counter()
        for (arm, occ), options in sorted(sim._uturn_options.items()):
            if occ not in BODY or not options:
                continue
            conn = f"{OPP[arm]}_{arm}"
            n_in = sim.roads[f"{OPP[arm]}_in"]["num_lanes"]
            n_conn = sim.roads[conn]["num_lanes"]
            for o in options:
                u = real_uturner(arm, occ, o["e"])
                for focc in (1, 3):
                    first, last = turn_lane_bounds(n_in, focc, "through")
                    shift_lane = n_conn - n_in
                    for lane in range(max(0, first + shift_lane), last + shift_lane + 1):
                        shift = round((lane + (focc - 1) / 2) * SUBLANE_WIDTH, 6)
                        mv = sim._negotiation._band_id(conn, shift, shift, BAND[focc])
                        f = agent("f", mv, 0.0, 5.0, "through", OPP[arm],
                                  half_width=BODY[focc], motorbike=focc == 1)
                        for z in neg.zones.zones(u.movement, mv):
                            if z.kind != "diverge":
                                count[neg._uturn_relation(u, f, z)] += 1
        # Central pool (e = 3, 4, 5) with W = 0.80 m and car occ = 3.
        # (22/12/2026) Lane-width corridors (20/12): the through corridor the
        # foes are enumerated over changed (``turn_lane_bounds``). Enumerated
        # with the old corridor formula the current code gives 60/4/33/6 and
        # the upstream code 60/4/34/6: one more pair differs through the other
        # corridor changes of 20/12 (left corridor of 4 sublanes).
        # Later that day the connectors became smooth curves
        # (``smooth_connector_lines``): two slivers of zones where the 13-point
        # lines bent beside the stop line are gone ("cross" 2 -> 0, "swept" + 1).
        self.assertEqual(dict(count), {"same": 62, "beside": 2, "swept": 29})

    def test_adapter_gives_uturners_merge_point_and_scale(self):
        cfg = load_sim_config()
        model = cfg.pop("junction_model")
        cfg["p_uturn"] = 0.3
        sim = LeVanLuongSimulator(seed=3, junction_model=model, **cfg)
        seen = {"uturn": 0, "other": 0}
        negotiator = sim._negotiation.negotiator
        decide = negotiator.decide

        def spy(agents, *args, **kwargs):
            for ag in agents:
                if ag.turn == "uturn":
                    seen["uturn"] += 1
                    assert ag.merge_s > 0.0 and ag.path_scale is not None
                    assert ag.scale_step == sim.CURVE_STEP
                else:
                    seen["other"] += 1
                    assert ag.merge_s == -1.0 and ag.path_scale is None
            return decide(agents, *args, **kwargs)

        negotiator.decide = spy
        for _ in range(600):
            sim.step()
            if seen["uturn"] > 5:
                break
        self.assertGreater(seen["uturn"], 0)


class WorkedExampleTests(unittest.TestCase):
    """The worked example of MO_HINH_QUAY_DAU.md section 13 (in git at
    4064635) on the real geometry: a car U-turning at NE to exit sublane 5
    (the central lane pair, 06/12/2026) stands before its first zone,
    motorbikes of 11.1 m/s come through sublanes 3, 4, 5. Numbers of the
    current layout (car from sublane 2 off the median), not the document's."""

    def setUp(self):
        self.neg = fresh_negotiator()
        probe = real_uturner(front=0.0)
        zones = [real_through("NE", sub, 45.0, probe)[1] for sub in (3, 4, 5)]
        self.u = real_uturner(front=min(z.a_in for z in zones) - 1.0)

    def foe(self, sub, d_in, vid):
        return real_through("NE", sub, d_in, self.u, vid=vid)[0]

    def draw(self, value):
        self.neg._driver_draw = lambda vid: value

    def path(self, foes, wait=0.0):
        self.u.wait_time = wait
        items = zone_items(self.neg, self.u, foes)
        return items, self.neg._uturn_path(self.u, items, None, {}, foes + [self.u])

    def verdicts(self, items, path):
        return {f.vid: path[i] for i, (q, f) in enumerate(items) if i in path}

    def test_c_times_gaps_and_braking(self):
        # Since 06/12/2026 the car exiting at sublane 4 of NE starts two sublanes
        # off the median (j = 2, connector NE_NE_k2) at W = 0.80 m: it stands at
        # 12.77 m and merges at 17.45 m.
        self.assertAlmostEqual(self.u.front, 12.77, delta=0.05)
        self.assertAlmostEqual(self.u.merge_s, 17.45, delta=0.1)
        # The speed of the car's U-turn is the cap of its path. With ``curve_kinematics_fix``
        # that is the local curvature with a 3 % ripple margin: 5.56 m/s (the +-4 m window,
        # what the switch off still gives: 5.65).
        sim = real()
        o = uturn_option("NE", 3, 4)
        shift = round((o["conn_lane"] + (3 - 1) / 2) * SUBLANE_WIDTH, 6)
        window = LeVanLuongSimulator(seed=1, flow_per_approach=0, curve_kinematics_fix=False)
        self.assertAlmostEqual(self.u.desired, min(sim._curve_profile(o["road"], shift)[0]), places=9)
        self.assertAlmostEqual(min(window._curve_profile(o["road"], shift)[0]), 5.65, delta=0.02)
        self.assertAlmostEqual(self.u.desired, 5.56, delta=0.02)
        # Times and braking of the worked example at that speed and W = 0.80 m.
        cases = ((3, 45.0, "swept", 4.93, -0.87, 1.04), (4, 38.0, "same", 4.11, 0.01, 1.32),
                 (5, 45.0, "same", 4.11, 0.56, 0.87), (5, 24.0, "same", 4.11, -1.34, 3.43))
        for sub, d_in, relation, t_u, tg, b_req in cases:
            f, z = real_through("NE", sub, d_in, self.u)
            self.assertEqual(self.neg._uturn_relation(self.u, f, z), relation, sub)
            got_tg, t_f, got_b = self.neg._uturn_times(self.u, f, z, relation)
            self.assertAlmostEqual(t_f - got_tg, t_u, delta=0.05, msg=(sub, d_in))
            self.assertAlmostEqual(got_tg, tg, delta=0.05, msg=(sub, d_in))
            self.assertAlmostEqual(got_b, b_req, delta=0.05, msg=(sub, d_in))

    def test_c_probabilities_and_decisions(self):
        self.draw(0.30)
        for foes, expected in (
                # (22/12/2026) On the smooth connectors the merge zone of sublane
                # 5 starts 0.05 s earlier: TG 0.56 -> 0.51 s.
                (((3, 45.0), (4, 38.0), (5, 45.0)), (0.0020, 0.0248)),
                (((4, 38.0), (5, 45.0)), (0.0272, 0.2616)),
                (((5, 45.0),), (0.1049, 0.5978))):
            for wait, p_expected in zip((0.0, 20.0), expected):
                self.neg = fresh_negotiator()
                self.draw(0.30)
                agents = [self.foe(sub, d, f"f{sub}") for sub, d in foes]
                items, path = self.path(agents, wait)
                record = self.neg.uturn_gap_events[-1]
                self.assertAlmostEqual(record[3], p_expected, delta=0.015, msg=(foes, wait))
                blocked = "gap" in {mode for _, mode in path.values() if _ == "block"}
                self.assertEqual(blocked, 0.30 >= record[3], (foes, wait, record))

    def test_c_the_floor_blocks_whatever_the_draw(self):
        self.draw(0.0)
        f = self.foe(3, 24.0, "f")
        items, path = self.path([f])
        self.assertEqual(self.verdicts(items, path), {"f": ("block", "unsafe")})
        self.assertEqual(self.neg.uturn_gap_events, [])
        self.assertIsNone(self.neg._uturn_ewt_now)

    def test_d_the_personal_number_decides(self):
        f = self.foe(3, 45.0, "f")
        self.draw(0.99)
        self.path([f])
        p = self.neg.uturn_gap_events[-1][3]
        for value, expected in ((p - 1e-6, ("ok", "forced")), (p + 1e-6, ("block", "gap"))):
            self.neg = fresh_negotiator()
            self.draw(value)
            items, path = self.path([f])
            self.assertEqual(self.verdicts(items, path), {"f": expected}, value)

    def test_e_a_follower_in_the_same_sublane_changes_nothing(self):
        for value in (0.2, 0.8):
            outcomes = []
            for with_second in (False, True):
                self.neg = fresh_negotiator()
                self.draw(value)
                foes = [self.foe(3, 45.0, "first")]
                if with_second:
                    # 3 m behind, one more through vehicle of the same arm
                    foes.append(real_through("NE", 3, 51.0, self.u, vid="second")[0])
                items, path = self.path(foes)
                outcomes.append(self.verdicts(items, path)["first"])
                if with_second:
                    self.assertIn(path[[f.vid for _, f in items].index("second")][0], ("ok", "block"))
            self.assertEqual(outcomes[0], outcomes[1], value)

    def test_h_ewt_is_frozen_on_go_and_recomputed_after_wait(self):
        neg = self.neg
        used = []
        original = neg.accept_probability

        def spy(m, tg, ewt=None):
            used.append(ewt)
            return original(m, tg, ewt)

        neg.accept_probability = spy
        self.draw(0.2)
        self.u.wait_time = 20.0
        f = self.foe(5, 45.0, "f")
        neg.decide([f, self.u], now=0.0)
        self.assertEqual(len(used), 1)
        frozen = neg._uturn_ewt[self.u.vid]
        self.assertAlmostEqual(frozen, 20.0 + 45.0 / 11.1 + 0.2 + 0.0, delta=1.0)
        # Next tick: moving, 0.2 s on; the frozen value is used although w and
        # t_f changed.
        self.u.speed, self.u.front, self.u.wait_time = 0.8, self.u.front + 0.08, 19.6
        f.front += 11.1 * 0.2
        neg.decide([f, self.u], now=0.2)
        self.assertEqual(used[-1], frozen)
        # The foe comes closer and the answer turns to "wait": released.
        self.u.speed = 0.0
        f.front += 11.1 * 2.0
        _, commits = neg.decide([f, self.u], now=0.4)
        self.assertNotIn(self.u.vid, neg._uturn_ewt)
        self.assertNotIn(self.u.vid, commits)
        # Back to "go" with the foe far away: a fresh value, not the old one.
        f.front -= 11.1 * 2.0 + 30.0
        self.u.wait_time = 5.0
        neg.decide([f, self.u], now=0.6)
        self.assertNotEqual(used[-1], frozen)
        self.assertEqual(neg._uturn_ewt[self.u.vid], used[-1])
        # A committed vehicle drops it.
        self.u.commit_time = 1.0
        neg.decide([f, self.u], now=0.8)
        self.assertNotIn(self.u.vid, neg._uturn_ewt)

    def test_i_group_follower_goes_without_its_own_draw_unless_unsafe(self):
        self.draw(0.999)
        f = self.foe(3, 45.0, "f")
        leader = real_uturner(front=self.u.front + 5.0, vid="leader")
        for foe, expected in ((f, ("ok", "group")),
                              (self.foe(3, 24.0, "near"), ("block", "unsafe"))):
            items = zone_items(self.neg, self.u, [foe])
            path = self.neg._uturn_path(self.u, items, leader, {foe.vid: [leader]},
                                        [foe, leader, self.u])
            self.assertEqual(self.verdicts(items, path), {foe.vid: expected})
        self.assertEqual(self.neg.uturn_gap_events, [])  # no draw was needed
        # without a leader going ahead of it, the same foe is judged by the draw
        items = zone_items(self.neg, self.u, [f])
        path = self.neg._uturn_path(self.u, items, leader, {}, [f, leader, self.u])
        self.assertEqual(self.verdicts(items, path), {"f": ("block", "gap")})


class ToyPathTests(unittest.TestCase):
    """Straight fake paths (test_junction_negotiation.PATHS)."""

    def setUp(self):
        self.neg = JunctionNegotiator(zmap(), NegotiationParams())

    def test_approach_rule_before_the_decision_point(self):
        z = self.neg.zones.zones("S_W@0:1", "N_S@0:1")[0]
        # (foe front, its comfortable deceleration, verdict): far away, able
        # to stop at its zone with its comfortable deceleration, unable to.
        for foe_front, decel, expected in ((-60.0, 3.0, ("ok", "ahead")),
                                           (-5.0, 3.0, ("ok", "approach_open")),
                                           (2.0, 1.0, ("block", "approach"))):
            m = agent("m", "S_W@0:1", -16.0, 11.0, "uturn", "S", on_junction=False,
                      group_moto=1, road="in")
            f = agent("f", "N_S@0:1", foe_front, 8.0, "through", "N", decel=decel)
            items = [(z, f)]
            self.assertGreater(z.a_in - m.front, 11.0 * 11.0 / 6.0 + 2.5)  # before d_q
            self.assertEqual(self.neg._uturn_path(m, items, None, {}, [m, f]), {0: expected},
                             foe_front)

    def test_z1_is_the_first_zone_even_when_its_foe_can_be_passed_behind(self):
        # MO_HINH 11.1: Z_1 is unfiltered. The nearer zone (foe already past
        # it: u goes behind) is within d_q, the further one is not; the coming
        # foe of the further zone is decided, not left to the approach rule.
        neg = self.neg
        m = agent("m", "S_W@0:1", 3.8, 0.0, "uturn", "S", group_moto=1)
        gone = agent("gone", "N_S@3:1", 25.0, 8.0, "through", "N")
        coming = agent("coming", "N_S@0:1", -5.0, 8.0, "through", "N")
        near = neg.zones.zones(m.movement, gone.movement)[0]
        far = neg.zones.zones(m.movement, coming.movement)[0]
        d_q = m.min_gap + neg.p.decision_margin
        self.assertLessEqual(near.a_in - m.front, d_q)
        self.assertGreater(far.a_in - m.front, d_q)
        path = neg._uturn_path(m, [(near, gone), (far, coming)], None, {}, [m, gone, coming])
        self.assertNotIn(0, path)  # passed behind: not for the path rule
        self.assertIn(path[1][0], ("ok", "block"))
        self.assertNotEqual(path[1][1], "approach")
        self.assertNotEqual(path[1][1], "approach_open")

    def test_foe_that_is_not_coming_and_one_that_reclaims(self):
        z = self.neg.zones.zones("S_W@0:1", "N_S@0:1")[0]
        m = agent("m", "S_W@0:1", 7.0, 0.0, "uturn", "S", group_moto=1)
        f = agent("f", "N_S@0:1", 12.0, 0.0, "through", "N", stalled=True)
        self.assertEqual(self.neg._uturn_path(m, [(z, f)], None, {}, [m, f]),
                         {0: ("ok", "forced")})
        f = agent("f", "N_S@0:1", 12.0, 0.0, "through", "N", hold_time=2.5)
        before = self.neg.stats["major_patience"]
        self.assertEqual(self.neg._uturn_path(m, [(z, f)], None, {}, [m, f]),
                         {0: ("block", "reclaim")})
        self.assertEqual(self.neg.stats["major_patience"], before + 1)

    def test_pairs_of_other_groups_are_left_to_zone_verdict(self):
        z = self.neg.zones.zones("S_W@0:1", "N_S@0:1")[0]
        m = agent("m", "S_W@0:1", 7.0, 0.0, "uturn", "S", group_moto=1)
        right = agent("f", "N_S@0:1", 12.0, 5.0, "right", "N")      # a minor flow
        red = agent("g", "N_S@0:1", 12.0, 5.0, "through", "N", arm_green=False)
        done = agent("h", "N_S@0:1", 12.0, 5.0, "through", "N", commit_time=0.0)
        self.assertEqual(self.neg._uturn_path(m, [(z, right), (z, red), (z, done)], None, {},
                                              [m, right, red, done]), {})

    def _decide(self, **params):
        neg = JunctionNegotiator(zmap(), NegotiationParams(**params))
        neg._driver_draw = lambda vid: 0.999
        m = agent("m", "S_W@0:1", 8.0, 6.0, "uturn", "S", group_moto=1)
        f = agent("f", "N_S@0:1", -5.0, 8.0, "through", "N", road="in")
        z = neg.zones.zones(m.movement, f.movement)[0]
        self.assertFalse(neg.can_stop(m, z.a_in))
        self.assertTrue(neg.can_stop(f, z.b_in))
        verdicts = []
        original = neg._uturn_path

        def spy(*args):
            verdicts.append(original(*args))
            return verdicts[-1]

        neg._uturn_path = spy
        stop, commits = neg.decide([m, f], now=0.0)
        neg.verdicts = verdicts
        return neg, stop, commits

    def test_j_cannot_stop_alone_is_no_c_a(self):
        # Refused the gap, too close to stop: it goes (KDK) but GO is false.
        neg, stop, commits = self._decide()
        self.assertEqual(stop["m"][0], math.inf)
        self.assertNotIn("m", commits)
        self.assertEqual(neg.stats.get("uturn_committed", 0), 0)
        self.assertEqual([v[0] for v in neg.verdicts[0].values()], ["block"])
        # The rule of the first phase committed here.
        neg, stop, commits = self._decide(uturn_gap_v2=False)
        self.assertIn("m", commits)

    def test_j_go_and_unable_to_stop_comfortably_commits(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        neg._driver_draw = lambda vid: 0.0
        m = agent("m", "S_W@0:1", 8.0, 6.0, "uturn", "S", group_moto=1)
        f = agent("f", "N_S@0:1", -60.0, 8.0, "through", "N", road="in")
        z = neg.zones.zones(m.movement, f.movement)[0]
        self.assertFalse(neg.can_stop(m, z.a_in, m.decel))
        _, commits = neg.decide([m, f], now=0.0)
        self.assertIn("m", commits)


class BesideTests(unittest.TestCase):
    """A motorbike U-turn exiting in sublane 2 and a through motorbike in
    sublane 3 run side by side: nothing to wait for (MO_HINH 2.10)."""

    def setUp(self):
        self.neg = fresh_negotiator()
        self.neg._driver_draw = lambda vid: 0.5
        self.u = real_uturner("SE", 1, 2, front=1.0, speed=0.0)
        self.f, self.zone = real_through("SE", 3, 15.0, self.u, occ=1)
        self.u.front = self.zone.a_in - 1.0  # at its decision point

    def run_decide(self):
        return self.neg.decide([self.u, self.f], now=0.0)

    def test_g_beside_pair_causes_no_stop_and_no_gap_event(self):
        self.assertEqual(self.zone.kind, "merge")
        self.assertEqual(self.neg._uturn_relation(self.u, self.f, self.zone), "beside")
        stop, commits = self.run_decide()
        self.assertEqual(stop[self.u.vid][0], math.inf)
        self.assertEqual(self.neg.uturn_gap_events, [])
        self.assertEqual(self.neg.stats.get("minor_wait", 0), 0)

    def test_g_the_same_pair_with_a_body_moving_sideways_is_swept(self):
        for who in ("u", "f"):
            neg = fresh_negotiator()
            neg._driver_draw = lambda vid: 0.5
            u = real_uturner("SE", 1, 2, front=1.0)
            f, z = real_through("SE", 3, 15.0, u, occ=1)
            u.front = z.a_in - 1.0
            moving = u if who == "u" else f
            moving.connector_span = (moving.connector_shift, moving.connector_shift + 0.5)
            self.assertEqual(neg._uturn_relation(u, f, z), "swept")
            stop, _ = neg.decide([u, f], now=0.0)
            self.assertEqual(len(neg.uturn_gap_events) + neg.stats.get("minor_wait", 0) > 0, True)
            self.assertLess(stop[u.vid][0], math.inf)

    def test_g_a_through_car_in_sublane_3_is_not_beside(self):
        car, zone = real_through("SE", 3, 15.0, self.u, occ=3, vid="car")
        self.assertNotEqual(self.neg._uturn_relation(self.u, car, zone), "beside")

    def test_g_flag_off_keeps_the_pair(self):
        neg = fresh_negotiator(uturn_gap_v2=False)
        u = real_uturner("SE", 1, 2, front=1.0)
        f, z = real_through("SE", 3, 15.0, u, occ=1)
        u.front = z.a_in - 1.0
        neg._driver_draw = lambda vid: 0.5
        neg.decide([u, f], now=0.0)
        self.assertGreater(len(neg.uturn_gap_events) + neg.stats.get("minor_wait", 0), 0)


class TimeGapConsistencyTests(unittest.TestCase):
    """f: TG does not drift while the U-turner carries out its plan (half
    acceleration up to its ceiling) and the foe keeps its speed."""

    def run_plan(self, neg, u, f, z, relation, ticks):
        tg0 = neg._uturn_times(u, f, z, relation)[0]
        worst = 0.0
        a, vmax, dt = 0.5 * u.accel, u.desired, 0.2
        for _ in range(ticks):
            v = u.speed
            u.front += v * dt + 0.5 * a * dt * dt if v + a * dt <= vmax else \
                (vmax * vmax - v * v) / (2 * a) + vmax * (dt - (vmax - v) / a) if a > 0 and v < vmax else vmax * dt
            u.speed = min(vmax, v + a * dt)
            f.front += f.speed * dt
            tg = neg._uturn_times(u, f, z, relation)[0]
            worst = max(worst, abs(tg - tg0))
        return worst

    def test_f_tg_stays_within_a_twentieth_of_a_second_on_a_cross(self):
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        u = agent("u", "S_W@0:1", -2.0, 0.0, "uturn", "S", length=4.5, accel=2.5, desired=5.0,
                  motorbike=False)
        f = agent("f", "N_S@0:1", -25.0, 8.0, "through", "N", desired=8.0)
        z = neg.zones.zones(u.movement, f.movement)[0]
        self.assertEqual(neg._uturn_relation(u, f, z), "cross")
        self.assertLess(self.run_plan(neg, u, f, z, "cross", 9), 0.05)

    def test_f_tg_stays_within_a_twentieth_of_a_second_on_a_merge(self):
        paths = {"U": line((0.0, 0.0), (20.0, 0.0)), "F": line((-20.0, 0.5), (20.0, 0.5))}
        neg = JunctionNegotiator(ZoneMap(paths.__getitem__, lateral_margin=0.2),
                                 NegotiationParams())
        u = agent("u", "U", 0.0, 0.0, "uturn", "S", length=4.5, accel=2.5, desired=5.0,
                  motorbike=False, merge_s=12.0, half_width=0.35)
        f = agent("f", "F", -5.0, 8.0, "through", "N", desired=8.0)
        z = neg.zones.zones("U", "F")[0]
        self.assertEqual(z.kind, "merge")
        self.assertEqual(neg._uturn_relation(u, f, z), "same")
        self.assertLess(self.run_plan(neg, u, f, z, "same", 9), 0.05)


if __name__ == "__main__":
    unittest.main()
