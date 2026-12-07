"""Round 9 (07/12/2026), seed 6 case 2 of the UI scenario (3,000 veh/h): two switches.

* ``blocked_holder`` ("yield only to a vehicle that can go"): when a priority rule (committed,
  stalled_foe, mutual, aged_priority) gives priority to a vehicle that is BLOCKED now (standing, and
  body-blocked or behind a standing vehicle of another corridor in a zone ahead) while the other
  vehicle is not, the order is reversed ("blocked_holder"); the concession is kept per pair until
  physics decides against it, ``blocked_holder_max`` s pass, the promoted vehicle is blocked while the
  demoted one is not, the demoted one has been free ``blocked_holder_free`` s in a row, or the pair is
  no longer evaluated.
* ``inside_commit``: a minor standing with its body in a through vehicle's zone (the through vehicle
  not in it) is committed.

The toy junction is the one of ``test_junction_negotiation`` (through ``N_S``, left turners ``S_W``
crossing it, ``S_W`` zones with ``N_S@0:1`` at s 9.25 to 10.75 and with ``N_S@3:1`` at s 6.25 to
7.75), plus a path that meets nothing (``Z_Z``, for bystanders that only stand) and a path that
diverges from ``S_W`` at the stop line (``S_T``).
"""
import pickle
import unittest

from python_simulation.junction_negotiation import (
    JunctionNegotiator, NegotiationParams, ZoneMap)
from python_simulation.python_sim import DT, LeVanLuongSimulator
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior
from test_junction_negotiation import PATHS, agent, line

SWITCHES = ("blocked_holder", "inside_commit")
BH_PATHS = dict(PATHS)
BH_PATHS["Z_Z@0:1"] = line((100.0, 100.0), (120.0, 100.0))     # meets nothing
BH_PATHS["S_T@0:1"] = line((10.0, 0.0), (-10.0, 8.0))          # diverges from S_W at the stop line


def neg_bh(**params):
    params.setdefault("blocked_holder", True)
    return JunctionNegotiator(ZoneMap(lambda m: BH_PATHS[m], lateral_margin=0.2),
                              NegotiationParams(**params))


def left(vid="x", front=8.0, speed=0.0, turn="left", **kw):
    """A left turner of the S arm on its way to the zone with ``N_S@0:1`` (s 9.25)."""
    return agent(vid, "S_W@0:1", front, speed, turn, "S", **kw)


def through(vid="y", front=10.0, speed=6.0, movement="N_S@0:1", turn="through", **kw):
    return agent(vid, movement, front, speed, turn, "N", **kw)


def bystander(vid="k", speed=0.0, front=5.0):
    """A vehicle that meets nothing: a blocker that stands (or moves) somewhere else."""
    return agent(vid, "Z_Z@0:1", front, speed, "through", "W")


class Run:
    """A negotiator whose ``order_active`` verdicts are logged, one ``decide`` at a time."""

    def __init__(self, **params):
        self.neg = neg_bh(**params)
        self.log = []
        real = self.neg.order_active

        def spy(a, b, z):
            r = real(a, b, z)
            self.log.append((r[0].vid, r[1].vid, r[2]))
            return r

        self.neg.order_active = spy

    def decide(self, agents, now=0.0, body=()):
        """Returns the verdicts of this tick: [(first vid, second vid, reason), ...]."""
        del self.log[:]
        self.stop, self.commits = self.neg.decide(agents, now=now, body_blocks=body)
        return list(self.log)


class BlockedTests(unittest.TestCase):
    """BLOCKED(x) of the current tick."""

    def blocked(self, x, agents, body_blocks=(), **params):
        neg = neg_bh(**params)
        neg._bh_begin(agents, 0.0, body_blocks)
        return neg._bh_blocked(x)

    def test_a_standing_body_blocker_blocks(self):
        x, k = left(), bystander(speed=0.0)
        self.assertTrue(self.blocked(x, [x, k], (("x", "k"),)))

    def test_a_moving_or_unknown_blocker_does_not(self):
        x = left()
        self.assertFalse(self.blocked(x, [x, bystander(speed=3.0)], (("x", "k"),)))
        self.assertFalse(self.blocked(x, [x, bystander(speed=0.5)], (("x", "k"),)))   # not < 0.5
        self.assertFalse(self.blocked(x, [x], (("x", "k"),)))                          # k unknown
        self.assertTrue(self.blocked(x, [x, bystander(speed=0.49)], (("x", "k"),)))

    def test_one_standing_blocker_among_several_is_enough(self):
        x = left()
        agents = [x, bystander("k1", speed=4.0), bystander("k2", speed=0.0)]
        self.assertTrue(self.blocked(x, agents, (("x", "k1"), ("x", "k2"))))

    def test_a_moving_vehicle_is_never_blocked(self):
        x = left(speed=1.0)
        self.assertFalse(self.blocked(x, [x, bystander()], (("x", "k"),)))

    def test_a_standing_vehicle_in_a_zone_ahead_blocks(self):
        # x at 5.0 stands before its zone with N_S@3:1 (6.25 to 7.75); h stands in its side (19.25 to 20.75).
        x = left(front=5.0)
        h = through("h", front=21.0, speed=0.0, movement="N_S@3:1")
        self.assertTrue(self.blocked(x, [x, h]))
        h.speed = 3.0
        self.assertFalse(self.blocked(x, [x, h]))                    # moving: it will be gone

    def test_zone_conditions(self):
        x = left(front=5.0)
        def h(**kw):
            base = dict(front=21.0, speed=0.0, movement="N_S@3:1")
            base.update(kw)
            return through("h", **base)
        self.assertTrue(self.blocked(x, [x, h()]))
        self.assertFalse(self.blocked(x, [x, h(front=19.0)]))        # h still before its zone
        self.assertFalse(self.blocked(x, [x, h(front=23.0)]))        # h already past it (back 21.1 >= 20.75)
        self.assertFalse(self.blocked(x, [x, h(passive=True)]))
        self.assertFalse(self.blocked(x, [x, h(movement="N_S@0:1", front=12.0)]))   # not in that zone yet
        # x already past the zone (x.back >= z.a_out): nothing to wait for.
        past = left(front=10.5)                                       # back 8.6 >= 7.75
        self.assertFalse(self.blocked(past, [past, h()]))

    def test_a_vehicle_of_the_same_corridor_does_not_block(self):
        x = left(front=5.0)
        mate = agent("h", "S_W@1:1", 21.0, 0.0, "left", "S")
        self.assertFalse(self.blocked(x, [x, mate]))

    def test_both_in_the_zone_the_one_further_through_blocks(self):
        x = left(front=7.0)                                          # in its zone 6.25 to 7.75, progress 0.22
        ahead = through("h", front=21.0, speed=0.0, movement="N_S@3:1")        # progress 0.51
        behind = through("h", front=19.8, speed=0.0, movement="N_S@3:1")       # progress 0.16
        self.assertTrue(self.blocked(x, [x, ahead]))
        self.assertFalse(self.blocked(x, [x, behind]))

    def test_a_same_arm_diverge_zone_is_car_following_and_ignored(self):
        # x on S_W before the stop line, h on S_T standing in the diverge zone (0 to 2.25).
        x = left(front=-1.0, on_junction=False, road="in")
        h = agent("h", "S_T@0:1", 1.0, 0.0, "left", "S")
        self.assertFalse(self.blocked(x, [x, h]))
        other_arm = agent("h", "S_T@0:1", 1.0, 0.0, "left", "N")
        self.assertTrue(self.blocked(x, [x, other_arm]))

    def test_the_answer_is_computed_once_per_tick(self):
        x = left(front=5.0)
        h = through("h", front=21.0, speed=0.0, movement="N_S@3:1")
        neg = neg_bh()
        neg._bh_begin([x, h], 0.0, ())
        self.assertTrue(neg._bh_blocked(x))
        h.speed = 3.0
        self.assertTrue(neg._bh_blocked(x))                         # cached for this tick
        neg._bh_begin([x, h], 0.2, ())
        self.assertFalse(neg._bh_blocked(x))

    def test_the_context_exists_only_inside_decide(self):
        neg = neg_bh()
        self.assertIsNone(neg._bh_ctx)
        neg.decide([left(), through()], now=0.0)
        self.assertIsNone(neg._bh_ctx)


def committed_scene(run, x_kw=None, y_kw=None, body=(("x", "k"),), k_speed=0.0, now=0.0):
    """x: committed left turner standing before its zone (held by k), y: through vehicle that moves."""
    x = left(commit_time=0.0, **(x_kw or {}))
    y = through(**(y_kw or {}))
    return run.decide([x, y, bystander(speed=k_speed)], now=now, body=body)


class ReversalTests(unittest.TestCase):
    def test_off_the_committed_standing_vehicle_keeps_its_priority(self):
        run = Run(blocked_holder=False)
        self.assertEqual(committed_scene(run), [("x", "y", "committed")])
        self.assertEqual(run.neg.stats["blocked_holder"], 0)
        self.assertEqual(run.neg.stats.get("blocked_holder_new", 0), 0)
        self.assertEqual(run.neg._bh_conc, {})

    def test_a_blocked_committed_vehicle_yields_to_one_that_can_go(self):
        run = Run()
        self.assertEqual(committed_scene(run), [("y", "x", "blocked_holder")])
        neg = run.neg
        self.assertEqual(neg.stats["blocked_holder"], 1)
        self.assertEqual(neg.stats["blocked_holder_new"], 1)
        self.assertEqual(neg._bh_conc[("x", "y")][0], "y")
        self.assertTrue(run.stop["x"][0] < float("inf"))     # x is held before the zone, y is free
        self.assertEqual(run.stop["y"][0], float("inf"))

    def test_each_priority_reason_is_reversed(self):
        # x is held by the standing bystander, y can go; the order of the pair comes from the rule named.
        cases = {
            "committed": ({}, {}),
            "stalled_foe": ({}, {"speed": 0.0, "hold_time": 1.0, "stalled": True}),
            "mutual": ({"commit_time": None, "turn": "through"}, {}),
            "aged_priority": ({"commit_time": None, "turn": "through", "wait_time": 5.0}, {}),
        }
        for reason, (x_kw, y_kw) in cases.items():
            for on, expect in ((False, ("x", "y", reason)), (True, ("y", "x", "blocked_holder"))):
                x = left(**{"commit_time": 0.0, **x_kw})
                y = through(**y_kw)
                run = Run(blocked_holder=on)
                got = run.decide([x, y, bystander()], body=(("x", "k"),))
                self.assertEqual(got, [expect], (reason, on))

    def test_no_reversal_when_both_are_blocked(self):
        run = Run()
        got = committed_scene(run, y_kw={"speed": 0.0}, body=(("x", "k"), ("y", "k")))
        self.assertEqual(got, [("x", "y", "committed")])
        self.assertEqual(run.neg.stats.get("blocked_holder_new", 0), 0)

    def test_no_reversal_when_the_first_is_not_blocked(self):
        self.assertEqual(committed_scene(Run(), body=()), [("x", "y", "committed")])   # nothing holds x
        self.assertEqual(committed_scene(Run(), k_speed=3.0), [("x", "y", "committed")])   # its blocker moves

    def test_a_blocker_that_is_unknown_this_tick_does_not_count(self):
        run = Run()
        got = run.decide([left(commit_time=0.0), through()], body=(("x", "gone"),))
        self.assertEqual(got, [("x", "y", "committed")])

    def test_a_standing_vehicle_in_a_zone_ahead_reverses_the_order(self):
        # x stands at 5.0 before its zone with N_S@3:1, where h stands in the through lane; x and y
        # (N_S@0:1, moving, free) meet at s 9.25 to 10.75 of x.
        run = Run()
        x = left(front=5.0, commit_time=0.0)
        y = through()
        h = through("h", front=21.0, speed=0.0, movement="N_S@3:1")
        got = run.decide([x, y, h])
        self.assertIn(("y", "x", "blocked_holder"), got)
        self.assertEqual(run.neg._bh_conc[("x", "y")][0], "y")

    def test_physical_orders_are_never_reversed(self):
        # x already in its zone with y (in_zone) while held by the standing bystander.
        run = Run()
        got = run.decide([left(front=9.8, commit_time=0.0), through(), bystander()], body=(("x", "k"),))
        self.assertEqual(got, [("x", "y", "in_zone")])
        self.assertEqual(run.neg._bh_conc, {})

    def test_order_active_outside_decide_is_the_old_one(self):
        neg = neg_bh()
        x = left(commit_time=0.0)
        y = through()
        z = neg.zones.zones(x.movement, y.movement)[0]
        first, second, reason = neg.order_active(x, y, z)
        self.assertEqual((first.vid, second.vid, reason), ("x", "y", "committed"))
        self.assertEqual(neg._bh_conc, {})


class PersistenceTests(unittest.TestCase):
    def tick(self, run, n, x_blocked=True, y_kw=None, x_kw=None, y_body=False, extra=()):
        """One decide at tick n with the pair x (committed, standing) and y; the verdict of that pair."""
        x = left(commit_time=0.0, **(x_kw or {}))
        y = through(**(y_kw or {}))
        body = ([("x", "k")] if x_blocked else []) + ([("y", "k")] if y_body else [])
        got = run.decide([x, y, bystander()] + list(extra), now=n * DT, body=tuple(body))
        pair = [g for g in got if {g[0], g[1]} == {"x", "y"}]
        self.assertLessEqual(len(pair), 1)
        return pair[0] if pair else None

    def test_the_concession_holds_when_x_is_no_longer_blocked(self):
        run = Run()
        self.assertEqual(self.tick(run, 0), ("y", "x", "blocked_holder"))
        self.assertEqual(self.tick(run, 1, x_blocked=False), ("y", "x", "blocked_holder"))
        self.assertEqual(self.tick(run, 2, x_blocked=False), ("y", "x", "blocked_holder"))
        self.assertEqual(run.neg.stats["blocked_holder_new"], 1)
        self.assertEqual(run.neg._bh_conc[("x", "y")][2], 2)       # free ticks counted

    def test_the_concession_is_dropped_when_x_has_been_free_for_blocked_holder_free(self):
        run = Run()                                                # 2.0 s at 0.2 s: 10 ticks
        self.assertEqual(run.neg.tick_length, 0.2)
        self.tick(run, 0)
        for n in range(1, 10):
            self.assertEqual(self.tick(run, n, x_blocked=False), ("y", "x", "blocked_holder"), n)
        self.assertEqual(self.tick(run, 10, x_blocked=False), ("x", "y", "committed"))
        self.assertEqual(run.neg._bh_conc, {})
        self.assertEqual(run.neg.stats["blocked_holder_drop_x_free"], 1)

    def test_the_free_counter_restarts_when_x_is_blocked_again(self):
        run = Run()
        self.tick(run, 0)
        for n in range(1, 8):
            self.tick(run, n, x_blocked=False)
        self.assertEqual(run.neg._bh_conc[("x", "y")][2], 7)
        self.assertEqual(self.tick(run, 8), ("y", "x", "blocked_holder"))           # blocked again
        self.assertEqual(run.neg._bh_conc[("x", "y")][2], 0)
        for n in range(9, 18):
            self.assertEqual(self.tick(run, n, x_blocked=False), ("y", "x", "blocked_holder"), n)
        self.assertEqual(self.tick(run, 18, x_blocked=False), ("x", "y", "committed"))

    def test_the_free_time_follows_the_tick_length_and_the_parameter(self):
        run = Run(blocked_holder_free=1.0)
        run.neg.tick_length = 0.5                                  # as the adapter sets it: 2 ticks
        self.tick(run, 0)
        self.assertEqual(self.tick(run, 1, x_blocked=False), ("y", "x", "blocked_holder"))
        self.assertEqual(self.tick(run, 2, x_blocked=False), ("x", "y", "committed"))
        run = Run(blocked_holder_free=0.0)                         # at least one tick
        self.tick(run, 0)
        self.assertEqual(self.tick(run, 1, x_blocked=False), ("x", "y", "committed"))

    def test_physics_for_the_demoted_vehicle_drops_it(self):
        run = Run()
        self.tick(run, 0)
        # x now stands in its zone with y: "in_zone" for x. The concession ends, physics decides.
        self.assertEqual(self.tick(run, 1, x_kw={"front": 9.8}), ("x", "y", "in_zone"))
        self.assertEqual(run.neg._bh_conc, {})
        self.assertEqual(run.neg.stats["blocked_holder_drop_phys"], 1)

    def test_physics_for_the_promoted_vehicle_keeps_it(self):
        run = Run()
        self.tick(run, 0)
        # y stands in its zone and x is not: "in_zone" for y; the concession stays, its free count too.
        got = self.tick(run, 1, x_blocked=False, y_kw={"front": 19.8, "speed": 0.0})
        self.assertEqual(got, ("y", "x", "in_zone"))
        self.assertEqual(run.neg._bh_conc[("x", "y")][2], 0)
        self.assertEqual(run.neg.stats.get("blocked_holder_drop_phys", 0), 0)
        self.assertEqual(run.neg.stats["blocked_holder_new"], 1)

    def test_timeout(self):
        run = Run()                                                # 8 s
        self.tick(run, 0)
        for n in range(1, 41):                                     # up to t = 8.0 included: kept (not >)
            self.assertEqual(self.tick(run, n), ("y", "x", "blocked_holder"), n)
        self.assertEqual(run.neg.stats.get("blocked_holder_drop_timeout", 0), 0)
        # t = 8.2 with x free: dropped, the ordinary order.
        self.assertEqual(self.tick(run, 41, x_blocked=False), ("x", "y", "committed"))
        self.assertEqual(run.neg.stats["blocked_holder_drop_timeout"], 1)
        self.assertEqual(run.neg._bh_conc, {})

    def test_after_the_timeout_a_pair_that_is_still_blocked_gets_a_new_concession(self):
        run = Run()
        self.tick(run, 0)
        for n in range(1, 41):
            self.tick(run, n)
        self.assertEqual(self.tick(run, 41), ("y", "x", "blocked_holder"))
        self.assertEqual(run.neg.stats["blocked_holder_drop_timeout"], 1)
        self.assertEqual(run.neg.stats["blocked_holder_new"], 2)
        self.assertAlmostEqual(run.neg._bh_conc[("x", "y")][1], 41 * DT)

    def test_the_maximum_is_a_parameter(self):
        run = Run(blocked_holder_max=1.0)
        self.tick(run, 0)
        for n in range(1, 6):
            self.assertEqual(self.tick(run, n, x_blocked=False), ("y", "x", "blocked_holder"), n)
        self.assertEqual(self.tick(run, 6, x_blocked=False), ("x", "y", "committed"))
        self.assertEqual(run.neg.stats["blocked_holder_drop_timeout"], 1)

    def test_a_promoted_vehicle_that_is_blocked_while_x_is_free_drops_it(self):
        run = Run()
        self.tick(run, 0)
        got = self.tick(run, 1, x_blocked=False, y_kw={"speed": 0.0}, y_body=True)
        self.assertEqual(got, ("x", "y", "committed"))
        self.assertEqual(run.neg.stats["blocked_holder_drop_promoted_blocked"], 1)
        self.assertEqual(run.neg._bh_conc, {})

    def test_a_pair_that_is_not_evaluated_is_forgotten(self):
        run = Run()
        self.tick(run, 0)
        self.assertIn(("x", "y"), run.neg._bh_conc)
        run.decide([left(commit_time=0.0), bystander()], now=DT)   # y has gone
        self.assertEqual(run.neg._bh_conc, {})
        self.assertEqual(run.neg.stats["blocked_holder_drop_unseen"], 1)
        # And when the paths no longer meet (x is past the zone): the pair is not evaluated.
        run = Run()
        self.tick(run, 0)
        self.assertIsNone(self.tick(run, 1, x_kw={"front": 13.0}))
        self.assertEqual(run.neg._bh_conc, {})
        self.assertEqual(run.neg.stats["blocked_holder_drop_unseen"], 1)

    def test_the_key_does_not_depend_on_the_order_of_the_agents(self):
        for order in (0, 1):
            run = Run()
            x, y = left(commit_time=0.0), through()
            agents = [x, y, bystander()] if order == 0 else [y, bystander(), x]
            self.assertEqual(run.decide(agents, body=(("x", "k"),)), [("y", "x", "blocked_holder")], order)
            self.assertEqual(list(run.neg._bh_conc), [("x", "y")], order)

    def test_a_concession_is_kept_per_pair(self):
        # x is held by the bystander, x2 (same corridor family, other sublane) is not; one through vehicle
        # on each of the two lanes they cross. Only the pairs of x are reversed, and they stay so.
        def agents():
            return [left(front=5.0, commit_time=0.0), through(),
                    agent("x2", "S_W@1:1", 5.0, 0.0, "left", "S", commit_time=0.0),
                    through("y2", front=10.0, speed=6.0, movement="N_S@3:1"), bystander()]
        run = Run()
        got = run.decide(agents(), body=(("x", "k"),))
        self.assertIn(("y", "x", "blocked_holder"), got)
        self.assertIn(("y2", "x", "blocked_holder"), got)
        self.assertFalse([g for g in got if "x2" in g[:2] and g[2] == "blocked_holder"])
        self.assertTrue([g for g in got if "x2" in g[:2]])          # its pairs were evaluated, just not reversed
        self.assertEqual(sorted(run.neg._bh_conc), [("x", "y"), ("x", "y2")])
        got = run.decide(agents(), now=DT)                          # x is free again: the concessions stay
        self.assertIn(("y", "x", "blocked_holder"), got)
        self.assertIn(("y2", "x", "blocked_holder"), got)
        self.assertEqual(sorted(run.neg._bh_conc), [("x", "y"), ("x", "y2")])


class InsideCommitTests(unittest.TestCase):
    """The criterion is ``stats["inside_commit"]``: the ordinary minor gate can commit a minor too (set its
    ``commit_time`` and report it in ``commits``) when its gap is accepted."""

    def scene(self, m_kw=None, f_kw=None, **params):
        neg = neg_bh(blocked_holder=False, inside_commit=params.pop("inside_commit", True), **params)
        # m stands with its body in the zone with N_S@0:1 (s 9.25 to 10.75), f is 9 m before its side.
        m = left("m", **{"front": 10.0, **(m_kw or {})})
        f = through("f", **{"front": 10.0, "speed": 6.0, **(f_kw or {})})
        stop, commits = neg.decide([m, f], now=1.0)
        return neg, m, f, stop, commits

    def assert_committed(self, neg, m, commits, msg=None):
        self.assertEqual(m.commit_time, 1.0, msg)
        self.assertIn("m", commits, msg)
        self.assertEqual(neg.stats["inside_commit"], 1, msg)

    def assert_not_committed(self, neg, m, msg=None, before=None):
        self.assertEqual(neg.stats.get("inside_commit", 0), 0, msg)
        if before is not None:
            self.assertEqual(m.commit_time, before, msg)

    def test_a_standing_minor_inside_a_through_zone_is_committed(self):
        neg, m, f, stop, commits = self.scene()
        self.assert_committed(neg, m, commits)
        self.assertTrue(stop["f"][0] < float("inf"))          # the through vehicle waits before the zone

    def test_the_other_minor_turns_count(self):
        for turn in ("left", "right", "uturn"):
            neg, m, f, stop, commits = self.scene(m_kw={"turn": turn})
            self.assert_committed(neg, m, commits, turn)

    def test_switch_off(self):
        neg, m, f, stop, commits = self.scene(inside_commit=False)
        self.assert_not_committed(neg, m)

    def test_not_when_the_through_vehicle_is_in_the_zone_too(self):
        neg, m, f, stop, commits = self.scene(f_kw={"front": 20.0, "speed": 0.0})
        self.assert_not_committed(neg, m)

    def test_not_when_the_minor_moves_is_off_the_junction_or_already_committed(self):
        for kw in ({"speed": 1.0}, {"speed": 0.5}):
            neg, m, f, stop, commits = self.scene(m_kw=kw)
            self.assert_not_committed(neg, m, kw)
        neg, m, f, stop, commits = self.scene(m_kw={"on_junction": False})
        self.assert_not_committed(neg, m)
        neg, m, f, stop, commits = self.scene(m_kw={"commit_time": 0.25})
        self.assert_not_committed(neg, m, before=0.25)

    def test_not_for_a_through_vehicle_that_is_not_a_through_vehicle(self):
        for kw in ({"turn": "left"}, {"passive": True}):
            neg, m, f, stop, commits = self.scene(f_kw=kw)
            self.assert_not_committed(neg, m, kw)
        neg, m, f, stop, commits = self.scene(f_kw={"movement": "S_W@1:1"})      # same corridor as m
        self.assert_not_committed(neg, m)
        neg, m, f, stop, commits = self.scene(m_kw={"turn": "through"})
        self.assert_not_committed(neg, m)                       # only minors are committed

    def test_not_for_a_passive_minor_or_when_a_vehicle_is_past_its_zone(self):
        neg, m, f, stop, commits = self.scene(m_kw={"passive": True})
        self.assert_not_committed(neg, m)
        # The zone of m ends at 10.75: its tail (front - 1.9) is still in it at 12.5, out of it at 13.0.
        neg, m, f, stop, commits = self.scene(m_kw={"front": 12.5})
        self.assert_committed(neg, m, commits)
        neg, m, f, stop, commits = self.scene(m_kw={"front": 13.0})
        self.assert_not_committed(neg, m)
        neg, m, f, stop, commits = self.scene(f_kw={"front": 23.0, "speed": 3.0})   # f is past its zone
        self.assert_not_committed(neg, m)

    def test_the_two_switches_are_independent(self):
        neg = neg_bh(blocked_holder=True, inside_commit=False)
        self.assertFalse(neg.p.inside_commit)
        neg = neg_bh(blocked_holder=False, inside_commit=True)
        m, f = left("m", front=10.0), through("f", front=10.0)
        _, commits = neg.decide([m, f], now=1.0)
        self.assertEqual(m.commit_time, 1.0)
        self.assertEqual(neg.stats["blocked_holder"], 0)
        self.assertEqual(neg.stats.get("blocked_holder_new", 0), 0)


class SwitchTests(unittest.TestCase):
    def test_defaults(self):
        p = NegotiationParams()
        self.assertIs(p.blocked_holder, False)                    # a bare params object: the old behavior
        self.assertIs(p.inside_commit, False)
        self.assertEqual(p.blocked_holder_max, 8.0)
        self.assertEqual(p.blocked_holder_free, 2.0)
        for name in SWITCHES:
            self.assertIs(DEFAULT_CONFIG[name], True, name)
        self.assertTrue(all(load_sim_config()[n] for n in SWITCHES))
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        q = sim._negotiation.negotiator.p
        for name in SWITCHES:
            self.assertIs(getattr(q, name), True, name)
            self.assertIs(getattr(sim, name), True, name)
        off = LeVanLuongSimulator(seed=1, flow_per_approach=0, **{n: False for n in SWITCHES})
        for name in SWITCHES:
            self.assertIs(getattr(off._negotiation.negotiator.p, name), False, name)
            self.assertIs(getattr(off, name), False, name)

    def test_the_keyword_decides_whatever_negotiation_params_say(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, negotiation_params={"blocked_holder": False},
                                  inside_commit=True)
        self.assertTrue(sim._negotiation.negotiator.p.blocked_holder)
        self.assertTrue(sim._negotiation.negotiator.p.inside_commit)

    def test_saved_policies_keep_the_old_behavior_and_old_pickles_load(self):
        saved = saved_driving_behavior({})
        for name in SWITCHES:
            self.assertIs(saved[name], False, name)
        p = NegotiationParams(blocked_holder=True, inside_commit=True, blocked_holder_max=3.0)
        names = SWITCHES + ("blocked_holder_max", "blocked_holder_free")
        state = {k: v for k, v in p.__dict__.items() if k not in names}
        q = NegotiationParams.__new__(NegotiationParams)
        q.__setstate__(state)
        for name in SWITCHES:
            self.assertIs(getattr(q, name), False, name)
        self.assertEqual((q.blocked_holder_max, q.blocked_holder_free), (8.0, 2.0))
        r = pickle.loads(pickle.dumps(p))
        self.assertEqual((r.blocked_holder, r.inside_commit, r.blocked_holder_max), (True, True, 3.0))

    def test_a_negotiator_without_the_new_attributes_still_decides(self):
        # A pickled negotiator of an older run has neither ``_bh_conc`` nor ``tick_length``.
        run = Run()
        for name in ("_bh_conc", "tick_length"):
            run.neg.__dict__.pop(name, None)
        self.assertEqual(run.neg.tick_length, 0.2)
        self.assertEqual(committed_scene(run), [("y", "x", "blocked_holder")])
        self.assertEqual(list(run.neg._bh_conc), [("x", "y")])

    def test_non_boolean_switch_is_rejected(self):
        for name in SWITCHES:
            with self.assertRaises(ValueError):
                LeVanLuongSimulator(seed=1, flow_per_approach=0, **{name: 1})

    def test_the_adapter_sets_the_tick_length(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        sim._negotiation.negotiator.tick_length = 9.0
        sim.step(1)
        self.assertEqual(sim._negotiation.negotiator.tick_length, DT)
        self.assertIsNone(sim._negotiation.negotiator._bh_ctx)

    def test_a_short_run_with_both_switches_on_works(self):
        sim = LeVanLuongSimulator(seed=3, flow_per_approach=1500.0)
        for _ in range(150):
            sim.step(1)
        neg = sim._negotiation.negotiator
        self.assertIsNone(neg._bh_ctx)
        self.assertTrue(all(isinstance(k, tuple) and len(k) == 2 for k in neg._bh_conc))


if __name__ == "__main__":
    unittest.main()
