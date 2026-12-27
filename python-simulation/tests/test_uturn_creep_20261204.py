"""U-turn phase 2, creeping (04/12/2026, ``uturn_creep``).

MO_HINH_QUAY_DAU.md 11.3 and docs/KE_HOACH_QUAY_DAU.md item 1. Instead of the
stop-line wait line (02/12/2026) and the whole-path rule, a U-turner

* holds only before the same-arm left-turn corridor or with its tail clear of it
  (front >= H1 = left_end + length + ``uturn_hold_margin``);
* goes when it can take every zone of the segment (the zones that start before
  H1), takes the zones beyond H1 one by one like a left turner, and stops at
  the first blocked one beyond it;
* after ``uturn_force_after`` s at its hold point on green forces the through
  vehicles that can still brake, never a left turner, another minor, a
  committed or a clearing vehicle;
* commits once its body is in a zone with a vehicle of another arm.

Synthetic layout (m is a motorbike-sized U-turner, arm S; arm N is the opposing
through stream; ``S_L`` is the same-arm left-turn corridor, which shares its
entry with m's path and separates from it after 2.25 m):

* ``S_U@0:1``: m's path, s = 10 - x along y = 0;
* ``N_S@5:1``: through foe A crossing m at x = 5.5, zone [3.75, 5.25]: inside the
  segment (H1 = 2.25 + 1.9 + 0.3 = 4.45, a_in - min_gap = 3.25 < H1);
* ``N_S@0:1``: through foe B crossing at x = 0, zone [9.25, 10.75]: beyond H1.
"""
import math
import tempfile
import unittest
from pathlib import Path

from python_simulation.demand import generate_demand
from python_simulation.junction_negotiation import JunctionNegotiator, NegotiationParams, ZoneMap
from python_simulation.python_sim import ARMS, SUBLANE_WIDTH, LeVanLuongSimulator
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior
from test_junction_negotiation import agent, line

CREEP_PATHS = {
    "S_U@0:1": line((10.0, 0.0), (-10.0, 0.0)),
    "S_L@0:1": line((10.0, 0.0), (-10.0, 8.0)),
    "N_S@5:1": line((5.5, 20.0), (5.5, -20.0)),
    "N_S@0:1": line((0.0, 20.0), (0.0, -20.0)),
    "E_W@0:1": line((-20.0, 12.0), (20.0, 12.0)),     # a stream the right turner below yields to
}
HOLD, GAP, H1 = 0.0, 0.5, 2.25 + 1.9 + 0.3


def creep_neg(corridor=True, **params):
    neg = JunctionNegotiator(ZoneMap(lambda key: CREEP_PATHS[key], lateral_margin=0.2),
                             NegotiationParams(**params))
    if corridor:
        neg.left_bands = lambda arm: ["S_L@0:1"] if arm == "S" else []
    return neg


def through(vid, movement, front, speed, **kw):
    return agent(vid, movement, front, speed, "through", "N", **kw)


def scene(foes, hold_time=0.0, front=-0.5, speed=0.0, **kw):
    """Decide one tick with the U-turner m and ``foes``; (negotiator, stop, commits, m)."""
    neg = creep_neg(**kw)
    m = agent("m", "S_U@0:1", front, speed, "uturn", "S", hold_time=hold_time)
    m.group_moto = 1
    stop, commits = neg.decide([m] + list(foes), now=0.0)
    return neg, stop, commits, m


# Foe A blocks (gap model, the logit draw is far below the acceptance of a
# 4 m/s vehicle 9 m from the zone) and can still brake for m at 0.6 of its
# emergency deceleration; foe B does the same for the zone beyond H1.
def foe_a(**kw):
    return through("fa", "N_S@5:1", 9.0, 4.0, **kw)


def foe_b(**kw):
    return through("fb", "N_S@0:1", 8.0, 3.0, **kw)


def far_a():
    return through("fa", "N_S@5:1", -40.0, 8.0)


class SwitchTests(unittest.TestCase):
    def test_defaults_and_saved_policies(self):
        p = NegotiationParams()
        self.assertEqual((p.uturn_creep, p.uturn_hold_margin, p.uturn_force_after),
                         (True, 0.3, 3.0))
        self.assertEqual((p.uturn_force_right, p.uturn_commit_entry), (False, False))
        self.assertIs(DEFAULT_CONFIG["uturn_creep"], True)
        self.assertIs(load_sim_config()["uturn_creep"], True)
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertIs(old["uturn_creep"], False)
        self.assertIs(saved_driving_behavior({})["uturn_creep"], False)
        self.assertIs(saved_driving_behavior({"uturn_creep": True})["uturn_creep"], True)

    def test_old_pickled_parameters_keep_the_old_rule(self):
        state = dict(NegotiationParams().__dict__)
        for name in ("uturn_creep", "uturn_hold_margin", "uturn_force_after",
                     "uturn_force_right", "uturn_commit_entry"):
            del state[name]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        self.assertEqual((old.uturn_creep, old.uturn_hold_margin, old.uturn_force_after,
                          old.uturn_force_right, old.uturn_commit_entry),
                         (False, 0.3, 3.0, False, False))

    def test_simulator_keyword(self):
        p = LeVanLuongSimulator(flow_per_approach=0)._negotiation.negotiator.p
        self.assertIs(p.uturn_creep, True)
        p = LeVanLuongSimulator(flow_per_approach=0, uturn_creep=False)._negotiation.negotiator.p
        self.assertIs(p.uturn_creep, False)
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, uturn_creep=bad)

    def test_wait_line_is_set_only_without_creep(self):
        # A car on SE exits on sublane 6 (uturn_exit > uturn_k): the wait line of
        # 02/12/2026 applies to it when the creeping rule is off, never when on.
        seen = {}
        for creep in (True, False):
            with tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / "d.csv"
                path.write_text(f"1,{ARMS.index('SE')},1,40,3,0\n", encoding="utf-8")
                sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0,
                                          uturn_creep=creep)
                negotiator = sim._negotiation.negotiator
                lines = set()
                original = negotiator.decide

                def spy(agents, now=0.0, body_blocks=(), contacts=(), lines=lines, original=original):
                    lines.update(ag.uturn_wait_line for ag in agents if ag.turn == "uturn")
                    return original(agents, now, body_blocks, contacts)

                negotiator.decide = spy
                sim.step(400)
            seen[creep] = lines
        self.assertEqual(seen[True], {math.inf})
        self.assertEqual(seen[False], {0.0})


class LeftEndTests(unittest.TestCase):
    """``left_end``: where the zones shared with the same-arm left-turn corridor
    end on the path of a U-turning car (measured 06/12/2026 on the UI scenario,
    seed 1, for every connector of the central exit pool)."""

    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)

    def span(self, arm, k, lane, kind="car"):
        sim, adapter = self.sim, self.sim._negotiation
        road = f"{arm}_{arm}_k{k}"
        occupied = sim._occupied[kind]
        shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
        half = sim.vehicle_params[kind]["width"] / 2.0
        if occupied > 1:
            half += adapter._sweep(road, shift, sim.vehicle_params[kind]["length"], adapter.sweep_car)
        movement = adapter._band_id(road, shift, shift, half)
        agent_ = agent("u", movement, -3.0, 0.0, "uturn", arm, motorbike=occupied == 1)
        return adapter.negotiator._left_span(agent_)

    def test_values_of_the_exit_options_of_cars(self):
        # (arm, k, option sublane of the connector): the car's own sublane.
        # (22/12/2026) NW, 2: 7.19 -> 7.67 on the smooth left-turn connectors
        # (``smooth_connector_lines``); the other values did not move by 0.1 m.
        sim = self.sim
        expected = {("NE", 1): 9.43, ("NE", 2): 9.84, ("NE", 3): 10.43,
                    ("SE", 1): 6.73, ("SE", 2): 6.95, ("SE", 3): 7.77,
                    ("SW", 1): 10.45, ("SW", 2): 11.34, ("SW", 3): 11.96,
                    ("NW", 1): 6.86, ("NW", 2): 7.67, ("NW", 3): 7.89}
        self.assertEqual(set(expected),
                         {(arm, o["k"]) for arm in ("NE", "SE", "SW", "NW")
                          for o in sim._uturn_options[arm, 3]})
        for (arm, k), end in expected.items():
            option = next(o for o in sim._uturn_options[arm, 3] if o["k"] == k)
            first, last = self.span(arm, k, option["conn_lane"])
            self.assertAlmostEqual(first, 0.0, places=6, msg=(arm, k))
            self.assertAlmostEqual(last, end, delta=0.1, msg=(arm, k))

    def test_it_does_not_depend_on_who_is_waiting(self):
        # Static: the same value with no left turner around, and cached.
        opt = next(o for o in self.sim._uturn_options["SE", 3] if o["k"] == 3)
        first = self.span("SE", 3, opt["conn_lane"])
        negotiator = self.sim._negotiation.negotiator
        self.assertEqual(self.span("SE", 3, opt["conn_lane"]), first)
        self.assertTrue(negotiator._left_spans)

    def test_corridor_bands_cover_every_sublane_of_both_types(self):
        sim, adapter = self.sim, self.sim._negotiation
        n_moto = sim._lane_count("SE_SW", "motorbike")
        n_car = sim._lane_count("SE_SW", "car")
        bands = adapter.left_corridor_bands("SE")
        self.assertEqual(len(bands), n_moto + (n_car - sim._occupied["car"] + 1))
        self.assertTrue(all(b.startswith("SE_SW#") for b in bands))


class SegmentTests(unittest.TestCase):
    def test_h1_geometry(self):
        neg = creep_neg()
        m = agent("m", "S_U@0:1", -3.0, 0.0, "uturn", "S")
        first, last = neg._left_span(m)
        self.assertAlmostEqual(first, HOLD, places=6)
        self.assertAlmostEqual(last + m.length + neg.p.uturn_hold_margin, H1, places=6)
        # Cached per movement; no corridor, no span.
        self.assertIs(neg._left_span(m), neg._left_span(m))
        self.assertIsNone(creep_neg(corridor=False)._left_span(m))

    def test_a_blocked_zone_inside_the_segment_holds_it_before_the_corridor(self):
        neg, stop, _, m = scene([foe_a()])
        z = neg.zones.zones("S_U@0:1", "N_S@5:1")[0]
        self.assertLess(z.a_in - GAP, H1)
        self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
        self.assertEqual(stop["fa"][0], math.inf)
        self.assertEqual(neg.stats["uturn_whole_path_wait"], 1)
        self.assertFalse(any(d.first == "m" for d in neg.last_decisions))

    def test_a_zone_blocked_beyond_h1_is_where_it_stops(self):
        # Zone A is free (its vehicle is far away), B beyond H1 blocks: it takes
        # A and stops before B, with its tail past the corridor.
        neg, stop, _, m = scene([foe_b(), far_a()])
        z_b = neg.zones.zones("S_U@0:1", "N_S@0:1")[0]
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        self.assertGreaterEqual(stop["m"][0], H1)
        self.assertEqual(neg.stats.get("uturn_whole_path_wait", 0), 0)

    def test_without_a_corridor_it_creeps_zone_by_zone(self):
        # (Standing 2.25 m before zone A: at its decision point.)
        neg, stop, _, m = scene([foe_a()], front=1.5, corridor=False)
        z = neg.zones.zones("S_U@0:1", "N_S@5:1")[0]
        self.assertAlmostEqual(stop["m"][0], z.a_in - GAP, places=6)
        self.assertEqual(neg.stats.get("uturn_whole_path_wait", 0), 0)

    def test_switch_off_is_the_whole_path_rule(self):
        # Zone A is free, B beyond H1 blocks. Creeping: it takes A and stops
        # before B. Whole path: it takes neither and waits before A.
        z_a = creep_neg().zones.zones("S_U@0:1", "N_S@5:1")[0]
        z_b = creep_neg().zones.zones("S_U@0:1", "N_S@0:1")[0]
        neg, stop, _, _ = scene([foe_b(), far_a()], front=1.5)
        self.assertAlmostEqual(stop["m"][0], z_b.a_in - GAP, places=6)
        neg, stop, _, _ = scene([foe_b(), far_a()], front=1.5, uturn_creep=False)
        self.assertAlmostEqual(stop["m"][0], z_a.a_in - GAP, places=6)
        self.assertEqual(neg.stats["uturn_whole_path_wait"], 1)

    def test_no_wait_line_under_creep(self):
        # An agent that carries a wait line is not held at it.
        neg = creep_neg(corridor=False)
        m = agent("m", "S_U@0:1", -3.0, 0.0, "uturn", "S", motorbike=False, on_junction=False,
                  uturn_wait_line=0.0)
        m.group_moto = 1
        stop, _ = neg.decide([m, through("fa", "N_S@5:1", 20.0, 6.0)], now=0.0)
        self.assertEqual(stop["m"][0], math.inf)

    def test_no_hold_between_the_corridor_and_h1(self):
        # Whatever the state of the U-turner and the stream, its stop target is
        # before the corridor (<= hold - min_gap) or past H1, or it is behind it.
        for front, speed in ((-6.0, 0.0), (-3.0, 2.0), (-0.5, 0.0), (0.8, 2.5), (2.0, 3.0), (3.5, 2.0)):
            for fa_front, fa_speed in ((9.0, 4.0), (6.0, 3.0), (-5.0, 8.0), (-30.0, 8.0)):
                for fb_front, fb_speed in ((8.0, 3.0), (-3.0, 7.0), (-30.0, 8.0)):
                    for hold_time in (0.0, 5.0):
                        neg, stop, _, m = scene(
                            [through("fa", "N_S@5:1", fa_front, fa_speed),
                             through("fb", "N_S@0:1", fb_front, fb_speed)],
                            hold_time=hold_time, front=front, speed=speed)
                        target = stop["m"][0]
                        msg = (front, speed, fa_front, fa_speed, fb_front, fb_speed, hold_time, target)
                        if target <= m.front + 1e-9:
                            continue   # behind the front: it just stands
                        self.assertTrue(target <= HOLD - GAP + 1e-9 or target >= H1 - 1e-9, msg)


class PatienceTests(unittest.TestCase):
    def test_it_waits_before_the_patience_runs_out_and_goes_after(self):
        neg, stop, _, _ = scene([foe_a()], hold_time=2.9)
        self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
        self.assertEqual(stop["fa"][0], math.inf)
        neg, stop, _, _ = scene([foe_a()], hold_time=3.2)
        z = neg.zones.zones("S_U@0:1", "N_S@5:1")[0]
        self.assertEqual(stop["m"][0], math.inf)
        # The through vehicle is held before the zone it has to give.
        self.assertAlmostEqual(stop["fa"][0], z.b_in - 0.5, places=6)
        self.assertIn(("m", "fa", "forced"),
                      [(d.first, d.second, d.reason) for d in neg.last_decisions])
        self.assertGreaterEqual(neg.stats["forced"], 1)

    def test_the_patience_is_a_parameter(self):
        neg, stop, _, _ = scene([foe_a()], hold_time=2.0, uturn_force_after=1.5)
        self.assertEqual(stop["m"][0], math.inf)
        neg, stop, _, _ = scene([foe_a()], hold_time=3.2, uturn_force_after=5.0)
        self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)

    def test_only_while_standing_at_the_hold_point(self):
        # Rolling, or still far from its hold point (it has not decided yet):
        # no forcing, the through vehicle is not held.
        neg, stop, _, _ = scene([foe_a()], hold_time=5.0, front=-2.0, speed=1.0)
        self.assertTrue(math.isfinite(stop["m"][0]))
        self.assertEqual(stop["fa"][0], math.inf)
        neg, stop, _, _ = scene([foe_a()], hold_time=5.0, front=-6.0)
        self.assertEqual(stop["fa"][0], math.inf)

    def test_only_a_through_vehicle_that_can_still_brake(self):
        # Too close for A to stop at 0.6 of its emergency deceleration: no
        # claim on it (it keeps going, m waits).
        near = through("fa", "N_S@5:1", 15.5, 6.0)
        neg, stop, _, _ = scene([near], hold_time=9.0)
        self.assertEqual(stop["fa"][0], math.inf)
        self.assertNotIn(("m", "fa", "forced"),
                         [(d.first, d.second, d.reason) for d in neg.last_decisions])

    def test_never_against_a_left_turner(self):
        # A committed left turner of arm N crosses m's path in zone A and has
        # not cleared it: however long m has waited, it yields (uturn_yield).
        left = agent("ln", "N_S@5:1", 17.0, 1.5, "left", "N", commit_time=0.0)
        for hold_time in (0.0, 9.0):
            neg, stop, _, _ = scene([left], hold_time=hold_time)
            self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
            self.assertEqual(stop["ln"][0], math.inf)

    def test_a_right_turner_gives_way_only_with_the_experimental_switch(self):
        # Not part of the spec (it says: never against another minor), off by
        # default: ``uturn_force_right`` lets the patience rule also hold a
        # right turner that has not committed and can still brake.
        def run(hold_time, **params):
            neg = creep_neg(**params)
            m = agent("m", "S_U@0:1", -0.5, 0.0, "uturn", "S", hold_time=hold_time)
            m.group_moto = 1
            right = agent("rt", "N_S@5:1", 9.0, 4.0, "right", "N")
            stream = agent("g", "E_W@0:1", 6.0, 8.0, "through", "E")
            stop, _ = neg.decide([m, right, stream], now=0.0)
            return neg, stop
        for params in ({}, {"uturn_force_right": False}):
            _, stop = run(9.0, **params)
            self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
        _, stop = run(2.0, uturn_force_right=True)
        self.assertAlmostEqual(stop["m"][0], HOLD - GAP, places=6)
        neg, stop = run(3.5, uturn_force_right=True)
        self.assertEqual(stop["m"][0], math.inf)
        self.assertTrue(math.isfinite(stop["rt"][0]))
        self.assertIn(("m", "rt", "forced"),
                      [(d.first, d.second, d.reason) for d in neg.last_decisions])

    def test_never_against_a_clearing_vehicle(self):
        # Left over from the previous phase (arm N no longer green, on the junction).
        leftover = through("fa", "N_S@5:1", 12.0, 4.0, arm_green=False)
        neg, stop, _, _ = scene([leftover], hold_time=9.0)
        self.assertTrue(math.isfinite(stop["m"][0]))
        self.assertEqual(stop["fa"][0], math.inf)


class CommitTests(unittest.TestCase):
    def test_commits_once_its_body_is_in_a_zone_of_another_arm(self):
        # m (front 4.5, rolling) is in zone A: it commits and crosses.
        for creep in (True, False):
            neg, stop, commits, m = scene([foe_a()], front=4.5, speed=2.0, uturn_creep=creep)
            self.assertIn("m", commits, creep)
            self.assertEqual(neg.stats["uturn_committed"], 1)
            self.assertEqual(neg.stats.get("uturn_whole_path_wait", 0), 0)

    def test_early_commit_at_the_corridor_entry_is_experimental_and_off(self):
        # Everything is free and m rolls slowly, 2 m into the corridor, able to
        # stop comfortably before zone A: no commit (C_A as before), unless
        # ``uturn_commit_entry`` asks for one past the start of the corridor.
        for flag in (False, True):
            neg, stop, commits, _ = scene([far_a()], front=2.0, speed=1.5,
                                          uturn_commit_entry=flag)
            self.assertEqual(("m" in commits), flag)
            self.assertEqual(stop["m"][0], math.inf)

    def test_it_stays_out_of_the_zone_of_a_foe_it_cannot_force_when_it_can_stop(self):
        # Standing at the hold point: no commit, no claim.
        _, stop, commits, _ = scene([foe_a()], hold_time=0.0)
        self.assertNotIn("m", commits)

    def test_past_the_last_hold_a_blocked_segment_zone_does_not_hold_it(self):
        # m rolls at 3 m/s with its front 2 m into the corridor (it can no longer
        # stop before it): the through vehicle that can brake for it yields, m
        # does not stand between the corridor and H1.
        close = through("fa", "N_S@5:1", 13.0, 4.0)
        neg, stop, _, m = scene([close], front=2.0, speed=3.0)
        self.assertEqual(stop["m"][0], math.inf)
        z = neg.zones.zones("S_U@0:1", "N_S@5:1")[0]
        self.assertTrue(math.isfinite(stop["fa"][0]))
        self.assertLessEqual(stop["fa"][0], z.b_in)


class UiScenarioCreepTests(unittest.TestCase):
    """The UI run (seed 1, 3000 veh/h per approach, observer configuration):
    no U-turner stands on the path of a waiting left turner of its arm for
    5 s (car 565 at SE stood 24.8-26.4 s on it before 02/12/2026; the wait
    line of that day moved it, and 100 vehicles, to the stop line).

    The combined U-turn mode (``uturn_creep_claim``) is the default since
    05/12/2026 and trades this for fewer long stands in the box and on the
    green stop line (4 seeds of 7,180 ticks: left turners held 5 s or more
    by a standing U-turner 38 against 18, see ``sim_config.py``). Only the
    current mode is tested (06/12/2026, the owner's choice), with a looser
    expectation; the test of the old whole-path wait was removed."""

    def run_scenario(self, demand_seed=2, **overrides):
        cfg = load_sim_config()
        jm = cfg.pop("junction_model")
        cfg.update(overrides)
        with tempfile.TemporaryDirectory() as tmp:
            demand = Path(tmp) / "d.csv"
            generate_demand(demand, seed=demand_seed, horizon=8000, flow_per_approach=3000.0,
                            heavy_ratio=cfg["heavy_ratio"], p_uturn=cfg["p_uturn"])
            sim = LeVanLuongSimulator(seed=1, demand_file=demand, junction_model=jm, **cfg)
            negotiator = sim._negotiation.negotiator
            zones = negotiator.zones
            original = negotiator.decide
            blocking, long_block = {}, set()
            worst = [0.0]

            def decide(agents, now=0.0, body_blocks=(), contacts=()):
                agents = list(agents)
                lefts = [g for g in agents if g.turn == "left" and g.speed < 0.5]
                now_blocking = set()
                for m in agents:
                    if m.turn != "uturn" or m.speed >= 0.3 or not m.on_junction:
                        continue
                    for g in lefts:
                        if g.arm == m.arm and any(
                                m.front > z.a_in and m.front - m.length < z.a_out and g.front < z.b_in
                                for z in zones.zones(m.movement, g.movement)):
                            now_blocking.add(m.vid)
                            break
                for vid in list(blocking):
                    if vid not in now_blocking:
                        del blocking[vid]
                for vid in now_blocking:
                    blocking[vid] = blocking.get(vid, 0.0) + 0.2
                    worst[0] = max(worst[0], blocking[vid])
                    if blocking[vid] >= 5.0:
                        long_block.add(vid)
                return original(agents, now, body_blocks, contacts)

            negotiator.decide = decide
            sim.step(1500)
        return sim, negotiator, worst[0], long_block

    def test_the_default_mode_keeps_the_stands_on_left_turners_short(self):
        # The combined mode (default since 05/12/2026): U-turners creep to and
        # claim their zones instead of waiting before the whole path, so one
        # can stand on a waiting left turner's path for a few seconds: in these
        # 1500 ticks cars 565 and 575 for up to 9.2 s (0 s in the old mode).
        # Bounded here, not forbidden: no more than the two of today, none for
        # 12 s, and the claims are really made.
        # (22/12/2026) Demand seeds are tried until a run holds a claim, see
        # ``test_no_uturner_stands_in_the_stream_in_the_default_mode``.
        for demand_seed in range(2, 10):
            sim, negotiator, worst, long_block = self.run_scenario(demand_seed)
            self.assertEqual(negotiator.stats.get("uturn_whole_path_wait", 0), 0)
            self.assertLess(worst, 12.0)
            self.assertLessEqual(len(long_block), 2, long_block)
            self.assertEqual(sim.jam_removed, 0)
            self.assertEqual(sim.body_guard_unresolved, 0)
            if negotiator.stats.get("uturn_claim", 0) > 0:
                break
        else:
            self.fail("no U-turn claim in eight runs")


if __name__ == "__main__":
    unittest.main()
