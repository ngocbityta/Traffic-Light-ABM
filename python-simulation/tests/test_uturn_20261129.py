"""U-turns at the junction (29/11/2026).

Layout (build_layout.py): two connectors per arm whose sublanes are
concentric half circles around the median nose: ``{arm}_{arm}_m`` for
motorbikes (k = 0, into the innermost exit sublane) and ``{arm}_{arm}`` for
cars, ending ``k`` sublanes into the exit so that a car (AASHTO P, 6.4 m) fits
with the nearest exit lane. Behaviour: U-turns are minor movements below every
other one (SUMO), use the Vu & Shimizu (2010) gap acceptance logit with a
clearing time that respects the curve speed, wait for their whole path, cross
as committed vehicles once inside, and heavy vehicles turn left instead.
See CHUNG_MINH_QUAY_DAU.md.
"""
import math
import tempfile
import unittest
from pathlib import Path

from python_simulation.demand import (OCCUPIED, generate_demand, read_demand)
from python_simulation.junction_negotiation import JunctionNegotiator, NegotiationParams, ZoneMap
from python_simulation.sim_config import load_sim_config
from python_simulation.python_sim import (ARMS, DEFAULT_UTURN_RATIO, SUBLANE_WIDTH,
                                          LeVanLuongSimulator, road_lengths,
                                          turn_lane_bounds, uturn_connector_id)
from test_junction_negotiation import PATHS, agent, line, zmap

# Sublanes of each U-turn connector, {(arm, occupied sublanes): n}: the car
# one has min(n_in, n_out - k) (k: NE 1, SE 4, SW 1, NW 4), the motorbike one
# min(n_in, n_out) (k = 0).
CONNECTOR_LANES = {("NE", 2): 11, ("SE", 2): 4, ("SW", 2): 10, ("NW", 2): 5,
                   ("NE", 1): 12, ("SE", 1): 8, ("SW", 1): 11, ("NW", 1): 9}
# Approach lane each type turns from: motorbikes the innermost sublane, cars
# n_in - 2 - j with j = 1 (NE, SW) or 2 (SE, NW).
UTURN_LANE = {("NE", 1): 11, ("NE", 2): 9, ("SE", 1): 11, ("SE", 2): 8,
              ("SW", 1): 11, ("SW", 2): 9, ("NW", 1): 10, ("NW", 2): 7}
# Radius (m) of the innermost motorbike sublane: med / 2 + W / 2.
MOTO_RADIUS = {"NE": 4.425, "SE": 1.775, "SW": 4.475, "NW": 1.825}
# Demand digests of the three-movement generator (before U-turns existed).
THREE_MOVEMENT_DIGESTS = {
    (12, 200): "dfc013fc10633a90c26571227c06258a19a44b4fe8469a21fa5ecc14e09af4bc",
    (1001, 3000): "3f8799643598c7d34215541466471b65ba6aa603a47bc6e46deeb79ee4827ce2",
}
# The simulator's curve-speed tracking lets turning vehicles exceed the cap
# of their position by up to ~0.8 m/s (left and right turns alike).
CAP_TOLERANCE = 0.8


def single_run(arm, code, ticks=1500, **kwargs):
    """Run one U-turn request (vehicle type ``code``) from ``arm``."""
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "d.csv"
        path.write_text(f"1,{ARMS.index(arm)},{code},40,3,0\n", encoding="utf-8")
        sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0, **kwargs)
        roads, excess = [], -math.inf
        for _ in range(ticks):
            sim.step(1)
            for v in sim.vehicles:
                if not roads or roads[-1] != v.road:
                    roads.append(v.road)
                if v.road == v.conn_road:
                    excess = max(excess, v.speed - sim._curve_speed_cap(v))
            if sim.passed:
                break
        return sim, roads, excess


class LayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)

    def test_two_uturn_connectors_per_arm(self):
        for (arm, occupied), n in CONNECTOR_LANES.items():
            road = self.sim.roads[uturn_connector_id(arm, occupied)]
            self.assertEqual((road["kind"], road["turn"], road["arm"], road["to_arm"]),
                             ("connector", "uturn", arm, arm))
            self.assertEqual(road["num_lanes"], n)
        self.assertEqual(uturn_connector_id("NE", 1), "NE_NE_m")
        self.assertEqual(uturn_connector_id("NE", 2), "NE_NE")
        self.assertEqual(sum(r.get("turn") == "uturn" for r in self.sim.roads.values()), 8)

    def test_uturn_lanes(self):
        self.assertEqual(self.sim._uturn_lane, UTURN_LANE)

    def test_seams_are_continuous(self):
        sim = self.sim
        for (arm, occupied), lane in UTURN_LANE.items():
            conn = uturn_connector_id(arm, occupied)
            in_shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
            prog_in, conn_shift = sim._continuous_seam_pose(f"{arm}_in", conn, in_shift)
            prog_out, out_shift = sim._continuous_seam_pose(conn, f"{arm}_out", conn_shift)
            self.assertLess(abs(prog_in), 0.05)
            self.assertLess(abs(prog_out), 0.05)
            # The connector's sublanes coincide with the exit's: no lateral jump.
            self.assertAlmostEqual(out_shift, conn_shift, delta=0.01)

    def test_radii(self):
        sim = self.sim
        for arm in ARMS:
            n = CONNECTOR_LANES[arm, 1]
            moto = sim._path_min_radius(uturn_connector_id(arm, 1), (n - 1) * SUBLANE_WIDTH)
            self.assertAlmostEqual(moto, MOTO_RADIUS[arm], delta=0.1)
            n = CONNECTOR_LANES[arm, 2]
            car_lane = UTURN_LANE[arm, 2] - (sim.roads[f"{arm}_in"]["num_lanes"] - n)
            car = sim._path_min_radius(uturn_connector_id(arm, 2), (car_lane + 0.5) * SUBLANE_WIDTH)
            self.assertGreaterEqual(car, sim.vehicle_params["car"]["min_turn_radius"] - 0.05)

    def test_car_path_runs_outside_the_motorbike_path(self):
        # Same arm: the wide car U-turn and the tight motorbike U-turn never
        # come closer than their half widths (no conflict zone between them).
        zones = self.sim._negotiation.zone_map
        for arm in ARMS:
            moto = f"{uturn_connector_id(arm, 1)}@{CONNECTOR_LANES[arm, 1] - 1}:1"
            car_lane = UTURN_LANE[arm, 2] - (self.sim.roads[f"{arm}_in"]["num_lanes"]
                                             - CONNECTOR_LANES[arm, 2])
            car = f"{uturn_connector_id(arm, 2)}@{car_lane}:2"
            self.assertEqual(zones.zones(moto, car), (), arm)

    def test_lane_mapping_through_exit_seam(self):
        sim = self.sim
        sim._create_vehicle("SE", "uturn", "car", 0, 40)
        v = sim.vehicles[-1]
        self.assertEqual(v.lane, UTURN_LANE["SE", 2])
        conn_lane = sim._mapped_lane(v, v.lane, v.in_road, v.conn_road)
        # Connector and exit sublanes coincide (not aligned at the median).
        self.assertEqual(sim._mapped_lane(v, conn_lane, v.conn_road, v.out_road), conn_lane)
        # Held back from the exit onto its connector: the inverse mapping.
        for arm in ARMS:
            sim._create_vehicle(arm, "uturn", "motorbike", 0, 40)
            u = sim.vehicles[-1]
            n_conn = sim.roads[u.conn_road]["num_lanes"]
            for lane in range(n_conn):
                exit_lane = sim._mapped_lane(u, lane, u.conn_road, u.out_road)
                self.assertEqual(sim._mapped_lane(u, exit_lane, u.out_road, u.conn_road), lane)
        sim.vehicles.clear()


class DemandTests(unittest.TestCase):
    def test_three_movement_stream_is_unchanged_at_zero(self):
        with tempfile.TemporaryDirectory() as tmp:
            for (seed, horizon), digest in THREE_MOVEMENT_DIGESTS.items():
                path = Path(tmp) / f"{seed}.csv"
                self.assertEqual(generate_demand(path, seed, horizon, p_uturn=0.0), digest)
                self.assertNotIn(3, {row[4] for row in read_demand(path)})

    def test_default_share_and_corridor(self):
        self.assertEqual(DEFAULT_UTURN_RATIO, 0.03)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            generate_demand(path, seed=5, horizon=8000)
            rows = read_demand(path)
        uturns = [row for row in rows if row[4] == 3]
        self.assertTrue(0.02 < len(uturns) / len(rows) < 0.04, len(uturns) / len(rows))
        roads = road_lengths()
        for _, origin, kind, _, _, lane in uturns:
            occupied = OCCUPIED[("motorbike", "car", "heavy")[kind]]
            lo, hi = turn_lane_bounds(roads[f"{ARMS[origin]}_in"]["num_lanes"], occupied, "left")
            self.assertTrue(lo <= lane <= hi)

    def test_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                generate_demand(Path(tmp) / "x.csv", 1, 10, p_left=0.5, p_right=0.4, p_uturn=0.2)
            bad = Path(tmp) / "bad.csv"
            bad.write_text("1,0,0,40,4,0\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                read_demand(bad)
            with self.assertRaises(ValueError):
                LeVanLuongSimulator(p_left=0.5, p_right=0.4, p_uturn=0.2)


class SimulatorTests(unittest.TestCase):
    def test_motorbikes_and_cars_uturn_on_every_arm(self):
        for code in (0, 1):
            for arm in ARMS:
                sim, roads, excess = single_run(arm, code)
                self.assertEqual(sim.passed, 1, (arm, code))
                self.assertEqual(roads, [f"{arm}_in", uturn_connector_id(arm, code + 1), f"{arm}_out"])
                self.assertLess(excess, CAP_TOLERANCE, (arm, code))
                self.assertEqual(sim.uturns_rerouted, 0)

    def test_heavy_vehicles_turn_left_instead(self):
        sim, roads, _ = single_run("NE", 2)
        self.assertEqual(sim.passed, 1)
        self.assertEqual(roads, ["NE_in", "NE_SE", "SE_out"])
        self.assertEqual(sim.uturns_rerouted, 1)
        self.assertEqual(sim.snapshot()["uturns_rerouted"], 1)

    def test_random_arrivals(self):
        none = LeVanLuongSimulator(seed=3, p_uturn=0.0)
        some = LeVanLuongSimulator(seed=3)
        self.assertEqual(some.p_uturn, DEFAULT_UTURN_RATIO)
        seen_none, seen_some = set(), set()
        for _ in range(600):
            none.step(1)
            some.step(1)
            seen_none.update(v.maneuver for v in none.vehicles)
            seen_some.update(v.maneuver for v in some.vehicles)
        self.assertNotIn("uturn", seen_none)
        self.assertIn("uturn", seen_some)

    def test_gama_mode_has_no_uturns(self):
        sim = LeVanLuongSimulator(mode="gama_2025_6_4")
        self.assertEqual(sim.p_uturn, 0.0)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            path.write_text("1,0,0,40,3,0\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                LeVanLuongSimulator(demand_file=path, mode="gama_2025_6_4")

    def test_uturners_filter_and_are_evaded(self):
        """Lach (U-turning motorbikes move outwards) and ne (through vehicles
        cut the tail of / run in front of U-turners) happen, safely."""
        sim = LeVanLuongSimulator(seed=3, p_uturn=0.3)
        sim.step(1500)
        ad = sim._negotiation
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)
        self.assertGreater(ad.filter_moves_uturn + len(ad.evade_events_uturn), 0)
        self.assertGreater(ad.filter_moves_uturn, 0)
        self.assertGreater(len(ad.evade_events_uturn), 0)
        self.assertTrue(all(1 <= e[4] <= 3 for e in ad.evade_events_uturn))

    def test_uturn_evasion_records_are_kept_apart(self):
        # No left turners at all (heavy vehicles, which would turn left
        # instead of U-turning, removed too): every evasion is around a
        # U-turner and must not reach the left-turn statistics.
        sim = LeVanLuongSimulator(seed=3, p_left=0.0, p_uturn=0.3, heavy_ratio=0.0)
        sim.step(1500)
        ad = sim._negotiation
        self.assertEqual(ad.evade_events, [])
        self.assertEqual(sum(ad.evade_gap_events.values()), 0)
        self.assertGreater(len(ad.evade_events_uturn), 0)
        # Through riders move sideways too (stalled lach, through rows): every
        # move is by a U-turner or a through rider, none by a left turner.
        self.assertEqual(ad.filter_moves, ad.filter_moves_uturn + ad.filter_moves_through)

    def test_clearing_time_uses_curve_speed(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "d.csv"
            path.write_text("1,0,0,40,3,0\n", encoding="utf-8")
            sim = LeVanLuongSimulator(seed=1, demand_file=path, flow_per_approach=0)
            negotiator = sim._negotiation.negotiator
            seen = []
            original = negotiator.decide

            def spy(agents, now=0.0, body_blocks=()):
                seen.extend(ag for ag in agents if ag.turn == "uturn")
                return original(agents, now, body_blocks)

            negotiator.decide = spy
            for _ in range(800):
                sim.step(1)
                if sim.passed:
                    break
        self.assertTrue(seen)
        cap = min(sim._curve_profile("NE_NE_m", (CONNECTOR_LANES["NE", 1] - 1) * SUBLANE_WIDTH)[0])
        self.assertLess(cap, 40.0 / 3.6)
        for ag in seen:
            self.assertLessEqual(ag.desired, cap + 0.05)


class NegotiationTests(unittest.TestCase):
    def setUp(self):
        self.neg = JunctionNegotiator(zmap(), NegotiationParams())

    def test_uturn_is_minor(self):
        self.assertTrue(self.neg.is_minor(agent("u", "S_W@0:1", 8.0, 0.0, "uturn", "S")))

    def test_uturn_yields_to_any_other_minor(self):
        u = agent("u", "S_W@0:1", 8.0, 2.0, "uturn", "S")
        f = agent("f", "N_S@0:1", 17.0, 2.0, "left", "N")
        z = self.neg.zones.zones(u.movement, f.movement)[0]
        self.assertEqual(self.neg.zone_verdict(u, f, z, None, {}), ("block", "uturn_yield"))
        # The other minor does not wait for an uncommitted U-turn because of
        # its rank (it applies the first-come rule).
        self.assertNotEqual(self.neg.zone_verdict(f, u, z.swapped(), None, {})[1], "uturn_yield")

    def _two_zone_case(self, turn, whole_path=True):
        """``m`` crosses x = 3 (zone 1, foe far away) then x = 0 (zone 2,
        foe about to arrive). Returns (stop target of m, zone 1, zone 2,
        stop of the far foe)."""
        neg = JunctionNegotiator(zmap(), NegotiationParams(uturn_whole_path=whole_path))
        m = agent("m", "S_W@0:1", 4.0, 0.0, turn, "S", wait_time=0.0)
        m.group_moto = 1
        far = agent("far", "N_S@3:1", -60.0, 8.0, "through", "N")
        near = agent("near", "N_S@0:1", -5.0, 8.0, "through", "N")
        z1 = neg.zones.zones(m.movement, far.movement)[0]
        z2 = neg.zones.zones(m.movement, near.movement)[0]
        stop, _ = neg.decide([m, far, near], now=0.0)
        return stop["m"][0], z1, z2, stop["far"][0], neg

    def test_uturn_waits_for_its_whole_path(self):
        # Zone 1 is free, zone 2 is not: the U-turn takes neither and waits
        # before zone 1; the far foe is not held for it.
        s_m, z1, z2, s_far, neg = self._two_zone_case("uturn")
        self.assertLess(z1.a_in, z2.a_in)
        self.assertAlmostEqual(s_m, z1.a_in - 0.5, places=6)
        self.assertEqual(s_far, math.inf)
        self.assertEqual(neg.stats["uturn_whole_path_wait"], 1)
        self.assertFalse(any(d.first == "m" for d in neg.last_decisions))
        # A left turner (and a U-turn with the rule off) creeps into zone 1.
        for turn, whole in (("left", True), ("uturn", False)):
            s_m, z1, z2, _, _ = self._two_zone_case(turn, whole)
            self.assertAlmostEqual(s_m, z2.a_in - 0.5, places=6)

    def test_uturn_commits_once_inside(self):
        # Already in zone 1, shared with another arm: it crosses as a
        # committed vehicle, it does not wait there for zone 2.
        neg = JunctionNegotiator(zmap(), NegotiationParams())
        m = agent("m", "S_W@0:1", 7.5, 2.0, "uturn", "S", wait_time=0.0)
        far = agent("far", "N_S@3:1", -60.0, 8.0, "through", "N")
        near = agent("near", "N_S@0:1", -5.0, 8.0, "through", "N")
        z1 = neg.zones.zones(m.movement, far.movement)[0]
        self.assertTrue(neg.in_zone(m, z1.a_in, z1.a_out))
        _, commits = neg.decide([m, far, near], now=0.0)
        self.assertIn("m", commits)
        self.assertEqual(neg.stats["uturn_committed"], 1)
        self.assertEqual(neg.stats.get("uturn_whole_path_wait", 0), 0)

    def test_no_commit_behind_a_diverging_leader(self):
        # m stands in zone x (another arm) behind a same-arm left turner
        # whose path separates from its own (``diverge``). Committing it
        # there made the through vehicles wait for it while it waited for the
        # leader and the leader for them, a cycle ``_break_cycles`` cannot see
        # (seed 2: the SE box locked for 2 min, 29/11/2026). It waits for its
        # path ahead and keeps its claim on the zone its body is in.
        paths = dict(PATHS)
        paths["S_L@0:1"] = line((10.0, 0.0), (-10.0, 8.0))   # same start, separates
        paths["E_W@0:1"] = line((8.0, 20.0), (8.0, -20.0))   # crosses m at s = 2
        zones = ZoneMap(lambda key: paths[key], lateral_margin=0.2)
        for with_leader in (True, False):
            neg = JunctionNegotiator(zones, NegotiationParams())
            m = agent("m", "S_W@0:1", 3.0, 0.0, "uturn", "S", wait_time=0.0)
            m.group_moto = 1
            x = agent("x", "E_W@0:1", -40.0, 8.0, "through", "E")
            near = agent("near", "N_S@0:1", -5.0, 8.0, "through", "N")
            ags = [m, x, near]
            if with_leader:
                ags.append(agent("lead", "S_L@0:1", 3.5, 0.0, "left", "S", wait_time=0.0))
            stop, commits = neg.decide(ags, now=0.0)
            reasons = {(d.first, d.second): d.reason for d in neg.last_decisions}
            self.assertEqual(reasons.get(("m", "x")), "in_zone")
            if with_leader:
                self.assertEqual(reasons.get(("lead", "m")), "diverge")
                self.assertNotIn("m", commits)
                self.assertEqual(neg.stats["uturn_whole_path_wait"], 1)
            else:
                self.assertIn("m", commits)

    def test_uturn_uses_the_logit_and_its_own_records(self):
        u = agent("u", "S_W@0:1", 8.0, 0.0, "uturn", "S", wait_time=0.0)
        u.group_moto = 1
        f = agent("f", "N_S@0:1", -10.0, 8.0, "through", "N")
        z = self.neg.zones.zones(u.movement, f.movement)[0]
        self.neg.zone_verdict(u, f, z, None, {})
        self.assertEqual(len(self.neg.uturn_gap_events), 1)
        self.assertEqual(self.neg.gap_events, [])


class UiScenarioTests(unittest.TestCase):
    """The run the user watched (29/11/2026): seed 1, 3000 veh/h per
    approach, the configuration of the observer UI (sim_config.toml)."""

    def test_no_uturner_stands_in_the_stream(self):
        cfg = load_sim_config()
        jm = cfg.pop("junction_model")
        with tempfile.TemporaryDirectory() as tmp:
            demand = Path(tmp) / "d.csv"
            generate_demand(demand, seed=1, horizon=8000, flow_per_approach=3000.0,
                            heavy_ratio=cfg["heavy_ratio"], p_uturn=cfg["p_uturn"])
            sim = LeVanLuongSimulator(seed=1, demand_file=demand, junction_model=jm, **cfg)
            worst, blocking, standing, long_stand = 0.0, {}, {}, set()
            for _ in range(1500):
                sim.step(1)
                firsts = {d.first for d in sim._negotiation.negotiator.last_decisions
                          if d.reason == "in_zone"}
                for v in sim.vehicles:
                    vid = str(v.creation_id)
                    still = v.road == v.conn_road and v.speed < 0.3
                    if still and v.maneuver == "uturn" and vid in firsts:
                        blocking[vid] = blocking.get(vid, 0.0) + 0.2
                        worst = max(worst, blocking[vid])
                    else:
                        blocking.pop(vid, None)
                    if still:
                        standing[vid] = standing.get(vid, 0.0) + 0.2
                        if standing[vid] >= 20.0:
                            long_stand.add(vid)
                    else:
                        standing.pop(vid, None)
        # Without the whole-path rule a car U-turning at SE stood 15,6 s in
        # the NW->SE stream holding it, and 3 vehicles stood >= 20 s in the box.
        self.assertGreater(sim._negotiation.negotiator.stats.get("uturn_whole_path_wait", 0), 0)
        self.assertLess(worst, 5.0)
        self.assertEqual(long_stand, set())
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)


if __name__ == "__main__":
    unittest.main()
