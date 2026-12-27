"""Round 4 (05/12/2026): the combined U-turn mode is the default, and a standing
left motorbike rides around a standing U-turner.

1. ``uturn_creep_claim`` (creeping, early gentle yield of right turners, held
   claims, no late creep, creeping into the left corridor) is on wherever a
   simulator is built from defaults: ``sim_config.DEFAULT_CONFIG`` and the
   ``LeVanLuongSimulator`` keyword (the owner's choice, 05/12/2026). The class
   attribute (pickled workers), ``saved_driving_behavior`` (saved policies) and
   the ``NegotiationParams`` default (the synthetic negotiator tests build their
   parameters directly) stay False.
2. ``NegotiationParams.uturn_left_shift`` (an option, OFF by default since the
   coordinator's decision of 05/12/2026: the 4-seed probes were worse with it
   than with the combined mode alone; it acts only under ``uturn_creep_claim``):
   a motorbike that waits to turn left, on its approach
   or just past its stop line, slower than 0.5 m/s, with a same-arm U-turner
   slower than ``uturn_creep_speed`` in a zone of its path, does not wait: it
   moves one or two sublanes sideways, inside the left-turn corridor, to the
   nearest sublane that is free of other bodies and whose left-turn path meets
   no zone with that U-turner's body (``SimulatorAdapter._left_shift``). Once
   per rider and U-turner. Cars and heavy vehicles wait. The scenes switch it
   on explicitly.

The scenes put real vehicles of the SE arm (12 sublanes, left corridor 9-11 for
a motorbike) on a real simulator and run one ``SimulatorAdapter.step``. The
U-turner of a motorbike starts on the innermost sublane (11) and uses the
connector ``SE_SE_k0``; the U-turner of a car uses ``SE_SE_k4`` from sublanes 8-9.
"""
import math
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from python_simulation.demand import generate_demand
from python_simulation.junction_negotiation import NegotiationParams, SimulatorAdapter
from python_simulation.python_sim import ARMS, DT, SUBLANE_WIDTH, LeVanLuongSimulator
from python_simulation.sim_config import (
    DEFAULT_CONFIG, load_sim_config, saved_driving_behavior)
from python_simulation.vehicle_geometry import vehicles_overlap

INF = math.inf
SUBLANE = SUBLANE_WIDTH


class Scene:
    """Hand-placed vehicles of the SE arm on one simulator, one adapter step."""

    def __init__(self, sim):
        self.sim = sim
        self.ad = sim._negotiation
        self.stats = self.ad.negotiator.stats

    def reset(self):
        sim = self.sim
        sim.vehicles[:] = []
        sim._dest_groups = {arm: [] for arm in ARMS}
        sim.phase = "HDT"          # the SE arm is green
        self.ad._left_shift_seen = set()
        self.ad.left_shift_events = []
        for key in [k for k in self.stats if k.startswith("uturn_left_shift")]:
            del self.stats[key]
        p = self.ad.negotiator.p
        p.uturn_creep_claim = True
        p.uturn_left_shift = True

    def vehicle(self, turn, kind, lane):
        self.sim._create_vehicle("SE", turn, kind, lane, 10.0)
        return self.sim.vehicles[-1]

    def uturner(self, kind="motorbike", front=2.0, speed=0.0):
        """A standing U-turner on its connector, its nose ``front`` m past the
        line (a motorbike on ``SE_SE_k0``, a car on ``SE_SE_k4``)."""
        sim = self.sim
        u = self.vehicle("uturn", kind, 15 if kind == "motorbike" else 11)
        lane = sim._mapped_lane(u, u.lane, u.in_road, u.conn_road)
        u.road = u.conn_road
        u.lane = lane
        u.current_lateral_shift = u.start_lateral_shift = u.target_lateral_shift = (
            (lane + (u.occupied - 1) / 2.0) * SUBLANE)
        u.position = u.approach_end + front - u.length / 2.0
        u.speed = speed
        u.lane_change_progress = 1.0
        u.time_since_lane_change = 5.0
        return u

    def rider(self, lane, to_line=2.0, kind="motorbike", speed=0.0, turn="left"):
        """A left turner on its approach, its nose ``to_line`` m before the line."""
        v = self.vehicle(turn, kind, lane)
        v.lane = lane
        v.current_lateral_shift = v.start_lateral_shift = v.target_lateral_shift = (
            (lane + (v.occupied - 1) / 2.0) * SUBLANE)
        v.position = v.approach_end - to_line - v.length / 2.0
        v.speed = speed
        v.lane_change_progress = 1.0
        v.time_since_lane_change = 5.0
        return v

    def rider_on_connector(self, lane, past=0.8, speed=0.0):
        """A left-turning motorbike on its connector sublane ``lane``, its centre
        ``past`` m past the line."""
        v = self.vehicle("left", "motorbike", 15)
        v.road = v.conn_road
        v.lane = lane
        v.current_lateral_shift = v.start_lateral_shift = v.target_lateral_shift = lane * SUBLANE
        v.position = v.approach_end + past
        v.speed = speed
        v.lane_change_progress = 1.0
        v.time_since_lane_change = 5.0
        return v

    def step(self):
        """One adapter step; returns the (cumulative) list of left-shift events
        and keeps the agents the rule saw in ``self.agents``."""
        ad = self.ad
        original = ad._left_shift
        seen = []

        def spy(agents, by_vid, now):
            seen[:] = agents
            return original(agents, by_vid, now)

        ad._left_shift = spy
        try:
            ad.step(DT)
        finally:
            del ad.__dict__["_left_shift"]
        self.agents = seen
        return list(self.ad.left_shift_events)

    def blocked(self, v):
        """The rider ``v`` has a same-arm slow U-turner's body in a zone of its
        path (the rule's own test, applied to the agents of the last step)."""
        g = next(a for a in self.agents if a.vid == str(v.creation_id))
        return any(self.ad._body_in_zone(m, g.movement, g.front)
                   for m in self.agents if m.turn == "uturn" and m.arm == g.arm)


class LeftShiftBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0,
                                      uturn_exit_q_moto=0.0, uturn_exit_q_car=0.0)
        cls.scene = Scene(cls.sim)

    def setUp(self):
        self.scene.reset()


class EligibleRiderTests(LeftShiftBase):
    def test_a_standing_left_motorbike_blocked_by_a_standing_u_turner_moves_to_a_free_sublane(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        events = sc.step()
        # Sublane 14 is within the path of the U-turner: move to sublane 13.
        self.assertEqual(len(events), 1)
        self.assertEqual(v.lane, 13)
        self.assertEqual(v.lane_change_from, 15)
        self.assertAlmostEqual(v.target_lateral_shift, 13 * SUBLANE, places=9)
        self.assertAlmostEqual(v.start_lateral_shift, 15 * SUBLANE, places=9)
        self.assertEqual(v.lane_change_progress, 0.0)
        self.assertGreater(v.lateral_duration, 0.4)
        _, vid, blocker, k, to_line = events[0]
        self.assertEqual((vid, k), (v.creation_id, -2))
        self.assertAlmostEqual(to_line, 2.0, places=6)
        stats = sc.stats
        self.assertEqual(stats["uturn_left_shift"], 1)
        self.assertEqual(stats["uturn_left_shift_k-2"], 1)
        self.assertNotIn("uturn_left_shift_conn", stats)

    def test_the_nearest_sublane_wins(self):
        # A rider on sublane 10 next to the U-turner's sublane: sublane 11 is
        # the U-turner's own, sublane 9 is two sublanes from its path.
        sc = self.scene
        sc.uturner()
        v = sc.rider(14)
        sc.step()
        self.assertEqual(v.lane, 13)
        self.assertEqual(sc.stats["uturn_left_shift_k-1"], 1)

    def test_a_rider_that_is_not_blocked_does_not_move(self):
        # Sublane 9 is clear of the U-turner's body: nothing holds the rider.
        sc = self.scene
        sc.uturner()
        v = sc.rider(13)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 13)
        self.assertEqual(v.lane_change_progress, 1.0)

    def test_a_u_turner_far_ahead_does_not_block(self):
        # The nose is beyond the end of the shared zone [0, 3.5] + body length.
        sc = self.scene
        sc.uturner(front=7.0)
        v = sc.rider(15)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)

    def test_the_move_is_physical_and_completes(self):
        # The existing lateral machinery moves the standing bike at the walking
        # speed of a rider (heading cone): two sublanes in about 4 s, no body
        # overlapped on the way.
        sim, sc = self.sim, self.scene
        sc.uturner()
        v = sc.rider(15)
        sc.step()
        start = v.current_lateral_shift
        for _ in range(60):
            sim.step(1)
            if v not in sim.vehicles:
                break
            if v.lane_change_progress >= 1.0:
                break
        self.assertIn(v, sim.vehicles)
        self.assertEqual(v.lane_change_progress, 1.0)
        self.assertAlmostEqual(v.current_lateral_shift, 13 * SUBLANE, places=6)
        self.assertLess(v.current_lateral_shift, start)


class RefusalTests(LeftShiftBase):
    def test_no_move_when_the_target_band_is_taken(self):
        # Sublane 9 holds a standing bike beside the rider; sublane 10 is free
        # of bodies but within the zone of the U-turner (next test).
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        sc.rider(13, to_line=2.0)
        self.assertEqual(sc.step(), [])
        self.assertTrue(sc.blocked(v))
        self.assertEqual(v.lane, 15)
        self.assertEqual(v.lane_change_progress, 1.0)

    def test_a_body_in_the_sublane_it_passes_is_in_the_way_of_a_two_sublane_move(self):
        # Sublane 9 is free but sublane 10, which the bike passes, is taken. The
        # bike on sublane 10 is blocked by the U-turner as well and is the one
        # that moves (to sublane 9, a single step); the rider on 11 stays.
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        w = sc.rider(14, to_line=2.0)
        events = sc.step()
        self.assertEqual([e[1] for e in events], [w.creation_id])
        self.assertEqual(w.lane, 13)
        self.assertEqual(v.lane, 15)
        self.assertEqual(v.lane_change_progress, 1.0)

    def test_a_body_far_ahead_or_behind_does_not_take_the_band(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15, to_line=6.0)
        sc.rider(13, to_line=0.3)          # 5.7 m ahead of the rider's nose
        sc.rider(13, to_line=13.0)         # about 6 m behind it
        self.assertEqual(len(sc.step()), 1)
        self.assertEqual(v.lane, 13)

    def test_no_move_when_the_shifted_path_still_meets_the_u_turner(self):
        # Sublane 10 is free of bodies (checked) but its path still shares a
        # zone with the standing U-turner; sublane 9 is taken.
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        sc.rider(13, to_line=2.0)
        self.assertTrue(sc.ad._side_clear(v, [14 * SUBLANE], 1.0))
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)

    def zone_only_on(self, movement):
        """The U-turner's body is in a zone of ``movement`` and of no other path."""
        def test(*args):
            # (22/12/2026) (adapter, m, band, front) in pure Python; the
            # autospec of the native (Cython) method passes (m, band, front).
            band = args[-2]
            return band == movement
        return mock.patch.object(SimulatorAdapter, "_body_in_zone", autospec=True,
                                 side_effect=test)

    def test_no_move_off_the_carriageway(self):
        # Only the rider's own path meets the U-turner (patched), so the free
        # bands are everywhere else. Sublane 11 is the last one of the 12: the
        # sublanes on the median side do not exist, those on the other side are
        # taken, and the rule does not invent one. The control: with them free
        # it moves.
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        movement = sc.ad._band_path(v, v.conn_road, False)
        self.assertEqual(v.lane + 1, self.sim.roads[v.in_road]["num_lanes"])
        with self.zone_only_on(movement):
            self.assertEqual(len(sc.step()), 1)
            self.assertEqual(v.lane, 14)
        sc.reset()
        sc.uturner()
        v = sc.rider(15)
        sc.rider(14, to_line=2.0)
        sc.rider(13, to_line=2.0)
        with self.zone_only_on(movement):
            self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)

    def test_no_move_to_a_sublane_that_is_not_for_left_turns(self):
        # The same scene moves to sublane 9 with the corridor 9-11 and does not
        # with a corridor 10-11: sublane 10 is still within the U-turner's zone.
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        with mock.patch.object(LeVanLuongSimulator, "_left_corridor",
                               staticmethod(lambda count, occupied=1: (14, 15))):
            self.assertEqual(sc.step(), [])
            self.assertEqual(v.lane, 15)
        self.assertEqual(sc.ad._left_shift_seen, set())
        v.time_since_lane_change = 5.0
        self.assertEqual(len(sc.step()), 1)
        self.assertEqual(v.lane, 13)
        # (22/12/2026) The left corridor is the innermost 3.2 m lane since
        # 20/12: sublanes 12-15 of 16 (was the last three, 13-15).
        self.assertEqual(self.sim._left_corridor(16), (12, 15))

    def test_a_car_never_moves(self):
        # A car U-turner stands with its nose 2.5 m into the box: its body is in
        # a zone of the left paths of sublanes 9 and 10 (not of 11). A car of
        # the arm on sublanes 9-10 is across it, the rule's own test sees the
        # body in a zone of its path, and the car waits for all that, with
        # sublane 11 free beside it.
        sc = self.scene
        sc.uturner(kind="car", front=2.5)
        v = sc.rider(13, kind="car")
        self.assertEqual(sc.step(), [])
        self.assertTrue(sc.blocked(v))
        self.assertEqual(v.lane, 13)
        self.assertEqual(sc.stats.get("uturn_left_shift", 0), 0)
        sc.reset()
        sc.uturner(kind="car", front=2.5)
        b = sc.rider(14)
        events = sc.step()
        self.assertTrue(sc.blocked(b))
        self.assertEqual(len(events), 1, events)
        self.assertEqual(b.lane, 15)
        self.assertEqual(sc.stats["uturn_left_shift_k+1"], 1)

    def test_a_heavy_vehicle_never_moves(self):
        sc = self.scene
        sc.uturner(kind="car", front=4.5)
        v = sc.rider(10, kind="heavy")
        lane = v.lane
        self.assertEqual(sc.step(), [])
        self.assertTrue(sc.blocked(v))
        self.assertEqual(v.lane, lane)

    def test_a_moving_u_turner_does_not_trigger_it(self):
        sc = self.scene
        creep = sc.ad.negotiator.p.uturn_creep_speed
        sc.uturner(speed=creep + 0.5)
        v = sc.rider(15)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)
        # a creeping one (below ``uturn_creep_speed``) does
        sc.reset()
        sc.uturner(speed=creep - 0.2)
        v = sc.rider(15)
        self.assertEqual(len(sc.step()), 1)

    def test_a_rider_that_rolls_does_not_move(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15, speed=0.8)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)
        sc.reset()
        sc.uturner()
        v = sc.rider(15, speed=0.4)
        self.assertEqual(len(sc.step()), 1)

    def test_only_a_u_turner_of_its_own_arm_blocks(self):
        sc = self.scene
        u = sc.uturner()
        u.arm = "NW"
        v = sc.rider(15)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)

    def test_a_through_rider_is_left_alone(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15, turn="through")
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)


class RuleOfThePairTests(LeftShiftBase):
    def test_once_per_rider_and_u_turner(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        self.assertEqual(len(sc.step()), 1)
        self.assertEqual(len(sc.ad._left_shift_seen), 1)

        def back_where_it_was():
            v.lane, v.lane_change_from = 15, -1
            v.current_lateral_shift = v.start_lateral_shift = v.target_lateral_shift = 15 * SUBLANE
            v.lane_change_progress = 1.0
            v.time_since_lane_change = 5.0

        # Back where it was (a later sideways move of the queue, say), the same
        # U-turner still across it: no second move for the same pair.
        back_where_it_was()
        self.assertEqual(len(sc.step()), 1)          # the list of events is cumulative
        self.assertEqual(v.lane, 15)
        # Another U-turner is a new pair, and the rider has to get clear of both.
        sc.uturner()
        back_where_it_was()
        self.assertEqual(len(sc.step()), 2)
        self.assertEqual(v.lane, 13)
        self.assertEqual(sc.stats["uturn_left_shift"], 2)
        self.assertEqual(len(sc.ad._left_shift_seen), 2)

    def test_an_adapter_without_the_new_bookkeeping_still_works(self):
        # A pickled adapter has neither the pair set nor the event list.
        sc = self.scene
        sc.ad.__dict__.pop("_left_shift_seen", None)
        sc.ad.__dict__.pop("left_shift_events", None)
        sc.uturner()
        v = sc.rider(15)
        sc.ad.step(DT)
        self.assertEqual(len(sc.ad.left_shift_events), 1)
        self.assertEqual(len(sc.ad._left_shift_seen), 1)
        self.assertEqual(v.lane, 13)

    def test_the_cool_down_of_other_lateral_moves_applies(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        v.time_since_lane_change = SimulatorAdapter.LEFT_SHIFT_COOLDOWN - 0.2
        self.assertEqual(sc.step(), [])
        v.time_since_lane_change = SimulatorAdapter.LEFT_SHIFT_COOLDOWN + 0.2
        self.assertEqual(len(sc.step()), 1)

    def test_a_rider_in_the_middle_of_a_lateral_move_waits(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        v.lane_change_progress = 0.5
        self.assertEqual(sc.step(), [])

    def test_a_rider_far_from_the_line_is_not_looked_at(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15, to_line=14.0)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)


class JustPastTheLineTests(LeftShiftBase):
    @staticmethod
    def own_zone_only(band_name):
        """The U-turner's body is in a zone of the path ``band_name`` only (the
        zones that hold a rider that is already on its connector are the
        ``cross`` zones of the box; the shared start of the paths, which is
        what holds the riders on the approach, is behind it)."""
        def test(*args):
            # (22/12/2026) (adapter, m, band, front) in pure Python; the
            # autospec of the native (Cython) method passes (m, band, front).
            band = args[-2]
            return band == band_name
        return mock.patch.object(SimulatorAdapter, "_body_in_zone", autospec=True,
                                 side_effect=test)

    def test_a_rider_on_its_connector_close_to_the_line_moves_too(self):
        # A car of the arm (SE_SE_k4) stands with its nose 4.5 m into the box,
        # across the left path of connector sublane 10 (approach sublane 11): a
        # cross zone that begins 5 m ahead of the rider, who has not reached it.
        sc = self.scene
        sc.uturner(kind="car", front=4.5)
        v = sc.rider_on_connector(11, past=0.8)
        events = sc.step()
        self.assertEqual(len(events), 1)
        self.assertTrue(sc.blocked(v))
        self.assertEqual(v.lane, 9)
        self.assertEqual(v.lane_change_from, 11)
        self.assertEqual(v.road, v.conn_road)
        self.assertAlmostEqual(v.target_lateral_shift, 9 * SUBLANE, places=9)
        self.assertEqual(sc.stats["uturn_left_shift_conn"], 1)
        self.assertEqual(sc.stats["uturn_left_shift_k-2"], 1)
        first, last = self.sim._left_corridor(self.sim.roads[v.in_road]["num_lanes"])
        approach_lane = int(round(self.sim._inverse_seam_shift(
            v.in_road, v.conn_road, v.target_lateral_shift) / SUBLANE))
        self.assertTrue(first <= approach_lane <= last, approach_lane)

    def test_a_rider_already_inside_the_zone_is_not_held_by_it(self):
        # The diverge zone at the start of the paths is behind a rider that is
        # 0.8 m into the box: it is not blocked by it (the left-block test of
        # the probes) and does not move.
        sc = self.scene
        sc.uturner(kind="car", front=4.5)
        v = sc.rider_on_connector(13, past=0.8)
        self.assertEqual(sc.step(), [])
        self.assertFalse(sc.blocked(v))
        self.assertEqual(v.lane, 13)

    def test_not_when_it_is_already_well_into_the_box(self):
        # The limit is the rule's own, not the zone's: with the U-turner's body
        # put into a zone of the rider's path at any depth (patched), a rider
        # 3 m past the line moves and one 6 m past does not.
        sc = self.scene
        limit = SimulatorAdapter.LEFT_SHIFT_PAST_LINE
        self.assertLess(3.0, limit)
        self.assertGreater(6.0, limit)
        sc.uturner(kind="car", front=4.5)
        near = sc.rider_on_connector(11, past=3.0)
        band = f"SE_SW#{round(11 * SUBLANE / 0.15) * 0.15:.2f}:0.45"
        with self.own_zone_only(band):
            self.assertEqual(len(sc.step()), 1)
        self.assertEqual(near.lane, 10)
        sc.reset()
        sc.uturner(kind="car", front=4.5)
        far = sc.rider_on_connector(11, past=6.0)
        with self.own_zone_only(band):
            self.assertEqual(sc.step(), [])
        self.assertEqual(far.lane, 11)
        self.assertEqual(far.lane_change_progress, 1.0)


class SwitchTests(LeftShiftBase):
    def test_off_keeps_todays_behavior(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(15)
        sc.ad.negotiator.p.uturn_left_shift = False
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 15)
        self.assertEqual(v.lane_change_progress, 1.0)
        self.assertNotIn("uturn_left_shift", sc.stats)

    def test_the_default_parameters_leave_the_rider_waiting(self):
        # The option is off by default (05/12/2026): with the negotiator's own
        # default for it the eligible rider stays where it is.
        sc = self.scene
        sc.uturner()
        v = sc.rider(11)
        sc.ad.negotiator.p.uturn_left_shift = NegotiationParams().uturn_left_shift
        self.assertIs(sc.ad.negotiator.p.uturn_left_shift, False)
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 11)
        self.assertNotIn("uturn_left_shift", sc.stats)

    def test_without_the_claim_mode_it_does_nothing(self):
        sc = self.scene
        sc.uturner()
        v = sc.rider(11)
        sc.ad.negotiator.p.uturn_creep_claim = False
        self.assertEqual(sc.step(), [])
        self.assertEqual(v.lane, 11)
        self.assertNotIn("uturn_left_shift", sc.stats)


class PlumbingAndDefaultsTests(unittest.TestCase):
    def test_the_combined_mode_is_the_default(self):
        self.assertIs(DEFAULT_CONFIG["uturn_creep_claim"], True)
        self.assertIs(load_sim_config()["uturn_creep_claim"], True)
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertIs(sim.uturn_creep_claim, True)
        p = sim._negotiation.negotiator.p
        self.assertIs(p.uturn_creep_claim, True)
        # The option is off by default (05/12/2026): the default configuration
        # is the combined mode of round 3, without the sideways moves.
        self.assertIs(p.uturn_left_shift, False)
        self.assertIs(p.uturn_creep_into_left, True)
        # ... and from the configuration file path the observer uses
        cfg = load_sim_config()
        jm = cfg.pop("junction_model")
        sim = LeVanLuongSimulator(flow_per_approach=0, junction_model=jm, **cfg)
        self.assertIs(sim.uturn_creep_claim, True)

    def test_what_keeps_the_old_behavior(self):
        # Pickled workers predate the switch, saved policies keep the behavior
        # they were trained with, the negotiator's own default stays off for
        # the synthetic negotiator tests.
        self.assertIs(LeVanLuongSimulator.uturn_creep_claim, False)
        self.assertIs(LeVanLuongSimulator.__new__(LeVanLuongSimulator).uturn_creep_claim, False)
        self.assertIs(saved_driving_behavior({})["uturn_creep_claim"], False)
        self.assertIs(saved_driving_behavior({"uturn_creep_claim": True})["uturn_creep_claim"], True)
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertIs(old["uturn_creep_claim"], False)
        self.assertIs(NegotiationParams().uturn_creep_claim, False)
        self.assertIs(NegotiationParams().uturn_left_shift, False)

    def test_the_keyword_decides(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_creep_claim=False)
        self.assertIs(sim.uturn_creep_claim, False)
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, False)
        sim = LeVanLuongSimulator(flow_per_approach=0, negotiation_params={"uturn_left_shift": True})
        self.assertIs(sim._negotiation.negotiator.p.uturn_left_shift, True)
        self.assertIs(sim._negotiation.negotiator.p.uturn_creep_claim, True)
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, uturn_creep_claim=bad)
        # The GAMA model has none of it.
        gama = LeVanLuongSimulator(flow_per_approach=0, mode="gama_2025_6_4")
        self.assertIs(gama.uturn_creep_claim, False)

    def test_old_pickled_parameters_get_the_new_field(self):
        state = dict(NegotiationParams().__dict__)
        del state["uturn_left_shift"]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        # An older worker never moved sideways: it stays off.
        self.assertIs(old.uturn_left_shift, False)


class UiScenarioTests(unittest.TestCase):
    """The observer's run (seed 1, 3000 veh/h) with the defaults and the option on."""

    @staticmethod
    def pose(sim, v):
        return sim._rigid_pose(v) if v.wheelbase > 0 else sim._route_pose(v, v.position)

    def test_the_rule_fires_in_the_observer_run_and_creates_no_overlap(self):
        # (22/12/2026) Which run holds a left shift changes with every change of the
        # model: demand seeds are tried until one does. The other assertions hold in
        # every run looked at.
        for demand_seed in range(2, 12):
            if self.run_and_check(demand_seed) > 0:
                break
        else:
            self.fail("no left shift in ten runs")

    def run_and_check(self, demand_seed):
        cfg = load_sim_config()
        jm = cfg.pop("junction_model")
        with tempfile.TemporaryDirectory() as tmp:
            demand = Path(tmp) / "d.csv"
            generate_demand(demand, seed=demand_seed, horizon=8000, flow_per_approach=3000.0,
                            heavy_ratio=cfg["heavy_ratio"], p_uturn=cfg["p_uturn"])
            sim = LeVanLuongSimulator(seed=1, demand_file=demand, junction_model=jm,
                                      negotiation_params={"uturn_left_shift": True}, **cfg)
        ad = sim._negotiation
        self.assertIs(ad.negotiator.p.uturn_left_shift, True)
        watched, overlaps, seen = {}, set(), 0
        for _ in range(3000):
            if seen and not watched:
                break                            # the riders that shifted have been watched
            sim.step(1)
            for event in ad.left_shift_events[seen:]:
                watched[event[1]] = 40           # 8 s of watching the rider
            seen = len(ad.left_shift_events)
            by_id = {v.creation_id: v for v in sim.vehicles}
            for vid in list(watched):
                v = by_id.get(vid)
                if v is None or watched[vid] <= 0:
                    del watched[vid]
                    continue
                watched[vid] -= 1
                pv = self.pose(sim, v)
                for o in sim.vehicles:
                    if (o is not v and o.road == v.road and
                            abs(o.position - v.position) < 12.0 and
                            vehicles_overlap(pv, self.pose(sim, o), v.kind, o.kind)):
                        overlaps.add((vid, o.creation_id))
        self.assertEqual(ad.negotiator.stats.get("uturn_left_shift", 0), len(ad.left_shift_events))
        self.assertEqual(overlaps, set())
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)
        # The round-3 connector variant is unchanged and counted apart.
        self.assertEqual(len(ad.evade_events_left_uturn),
                         ad.negotiator.stats.get("uturn_left_evade", 0))
        return len(ad.left_shift_events)


if __name__ == "__main__":
    unittest.main()
