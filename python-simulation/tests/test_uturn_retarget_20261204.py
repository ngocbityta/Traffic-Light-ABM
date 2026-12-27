"""U-turn step 2, switching to a nearer exit (04/12/2026, ``uturn_retarget``).

MO_HINH_QUAY_DAU.md 4.5 and docs/KE_HOACH_QUAY_DAU.md item 1, step 2. A U-turner
has two exit lanes: the wanted one e* (drawn at creation, unchanged) and the
target ê (starts equal to e*). Standing at its first hold point on green for
``uturn_retarget_after`` s on its approach road, it switches to the next option
nearer the median with the SAME start sublane j0: the existing connectors with a
smaller k (motorbikes and cars), then the swing connectors
``{arm}_{arm}_k{k}_s{delta}`` of cars, which open the turn to the right inside
the junction (an S-curve of length d, then the arc of connector k on sublane
j' = j0 + delta). On the exit road it returns gradually to e* (phase 3).

* layout: the 8 swing connectors, their radius and paved-area checks, the old
  features untouched;
* ladders and the unchanged draw of e*;
* the negotiator's request (green, hold point, ``uturn_retarget_after``, still
  on the approach road) and the adapter / simulator applying it;
* phase 3 on the exit road;
* the switch (defaults, old pickles, keyword, configuration);
* the UI scenario: every retarget of a run obeys the rule.
"""
import hashlib
import json
import math
import sys
import tempfile
import types
import unittest
from pathlib import Path

from python_simulation.demand import generate_demand
from python_simulation.junction_negotiation import JunctionNegotiator, NegotiationParams, ZoneMap
from python_simulation.python_sim import (ARMS, ROOT, SUBLANE_WIDTH, LeVanLuongSimulator,
                                          uturn_connector_id)
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior
from test_junction_negotiation import agent
from test_uturn_creep_20261204 import creep_neg, foe_a, through

MOTORBIKE, CAR = 1, 3
R_P = 6.4          # design radius of the swing connectors (scripts/build_layout.py)
# The 12 swing connectors (arm, k, delta): (j0, e).
SWING = {"NE_NE_k2_s1": ("NE", 2, 1, 0, 3),
         "NE_NE_k0_s2": ("NE", 0, 2, 0, 2),
         "NE_NE_k0_s1": ("NE", 0, 1, 1, 2),
         "SE_SE_k6_s1": ("SE", 6, 1, 1, 8),
         "SE_SE_k4_s2": ("SE", 4, 2, 1, 7),
         "SE_SE_k4_s1": ("SE", 4, 1, 2, 7),
         "SE_SE_k2_s2": ("SE", 2, 2, 2, 6),
         "SW_SW_k1_s1": ("SW", 1, 1, 0, 2),
         "NW_NW_k6_s1": ("NW", 6, 1, 1, 8),
         "NW_NW_k4_s2": ("NW", 4, 2, 1, 7),
         "NW_NW_k4_s1": ("NW", 4, 1, 2, 7),
         "NW_NW_k2_s2": ("NW", 2, 2, 2, 6)}
# Retarget ladder of every (arm, type, start sublane j0): connector ids from the
# farthest exit to the nearest.
LADDERS = {
    ("NE", MOTORBIKE, 0): ["k3", "k2", "k1", "k0"],
    ("NE", CAR, 2): ["k3", "k2", "k1"],
    ("SE", MOTORBIKE, 0): ["k3", "k2", "k1", "k0"],
    ("SE", CAR, 2): ["k3", "k2", "k1"],
    ("SW", MOTORBIKE, 0): ["k3", "k2", "k1", "k0"],
    ("SW", CAR, 2): ["k3", "k2", "k1"],
    ("NW", MOTORBIKE, 0): ["k3", "k2", "k1", "k0"],
    ("NW", CAR, 2): ["k3", "k2", "k1"],
}
# SHA-256 of the 44 features of roads.geojson that are not swing connectors (the
# 20 original ones and the 24 connectors), sorted keys.
BASE_ROADS_DIGEST = "cdd664df96b25cdcf6a8a237098edf73c122a571dc4d8ecf24891c7b6ff1c3ba"
SCRIPTS = ROOT.parents[1] / "scripts"


def road_id(arm, tail):
    return f"{arm}_{arm}_{tail}"


def make_uturner(sim, arm, kind, option):
    """A U-turner of ``kind`` on exactly ``option`` (the draw has one choice)."""
    occupied = sim._occupied[kind]
    saved = sim._uturn_options[arm, occupied]
    sim._uturn_options[arm, occupied] = [option]
    try:
        sim._create_vehicle(arm, "uturn", kind, 0, 40)
    finally:
        sim._uturn_options[arm, occupied] = saved
    v = sim.vehicles[-1]
    # (A vehicle is born with the connector of its k: a swing option is only ever
    # reached by a retarget, which sets the road; do the same here.)
    v.conn_road = option["road"]
    return v


class SwitchTests(unittest.TestCase):
    def test_defaults_and_saved_policies(self):
        p = NegotiationParams()
        # Off by default since 04/12/2026 (it made the probes worse); the switch stays.
        self.assertEqual((p.uturn_retarget, p.uturn_retarget_after), (False, 2.0))
        self.assertIs(DEFAULT_CONFIG["uturn_retarget"], False)
        self.assertIs(load_sim_config()["uturn_retarget"], False)
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertIs(old["uturn_retarget"], False)
        self.assertIs(saved_driving_behavior({})["uturn_retarget"], False)
        self.assertIs(saved_driving_behavior({"uturn_retarget": True})["uturn_retarget"], True)

    def test_old_pickled_parameters_do_not_retarget(self):
        state = dict(NegotiationParams().__dict__)
        for name in ("uturn_retarget", "uturn_retarget_after"):
            del state[name]
        old = NegotiationParams.__new__(NegotiationParams)
        old.__setstate__(state)
        self.assertEqual((old.uturn_retarget, old.uturn_retarget_after), (False, 2.0))

    def test_simulator_keyword(self):
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertIs(sim._negotiation.negotiator.p.uturn_retarget, False)
        self.assertIs(sim.uturn_retarget, False)
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_retarget=True)
        self.assertIs(sim._negotiation.negotiator.p.uturn_retarget, True)
        self.assertIs(sim.uturn_retarget, True)
        # Phase 3 (a simulator rule) needs the creeping rule as well.
        sim = LeVanLuongSimulator(flow_per_approach=0, uturn_retarget=True, uturn_creep=False)
        self.assertIs(sim.uturn_retarget, False)
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, uturn_retarget=bad)


class LayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        text = (ROOT / "includes" / "roads.geojson").read_text(encoding="utf-8")
        cls.features = json.loads(text)["features"]

    def test_old_features_are_untouched(self):
        old = [f for f in self.features if "swing" not in f["properties"]]
        self.assertEqual(len(old), 44)
        digest = hashlib.sha256(json.dumps(old, ensure_ascii=False, sort_keys=True).encode()).hexdigest()
        self.assertEqual(digest, BASE_ROADS_DIGEST)
        # ... and the new properties ``k`` and ``swing`` are only on connectors.
        self.assertTrue(all(f["properties"].get("turn") == "uturn"
                            for f in self.features if "swing" in f["properties"]))

    def test_the_8_swing_connectors(self):
        swings = {f["properties"]["id"]: f["properties"] for f in self.features
                  if "swing" in f["properties"]}
        self.assertEqual(set(swings), set(SWING))
        sim = LeVanLuongSimulator(flow_per_approach=0)
        for ident, (arm, k, delta, j0, e) in SWING.items():
            props = swings[ident]
            self.assertEqual((props["kind"], props["turn"], props["arm"], props["to_arm"],
                              props["k"], props["swing"], props["j0"]),
                             ("connector", "uturn", arm, arm, k, delta, j0))
            # A narrow road made for cars: three sublanes, the car in its only lane.
            self.assertEqual((props["num_lanes"], props["width"]), (3, 2.4), ident)
            road = sim.roads[ident]
            self.assertEqual((sim._lane_count(ident, "motorbike"), road["swing"], road["j0"]), (3, delta, j0))
            self.assertEqual(uturn_connector_id(arm, k), ident.rsplit("_s", 1)[0])
            # The car: sublane j' = j0 + delta of the arc of connector k, exit e = j' + k.
            self.assertEqual(j0 + delta + k, e, ident)

    def test_build_layout_checks(self):
        sys.path.insert(0, str(SCRIPTS))
        try:
            import build_layout
        except ImportError as error:   # shapely / pyproj are layout-only dependencies
            self.skipTest(f"build_layout needs shapely and pyproj: {error}")
        finally:
            sys.path.remove(str(SCRIPTS))
        build_layout.build()
        info = build_layout.SWING_INFO
        self.assertEqual(set(info), set(SWING))
        W = build_layout.SUBLANE_W
        for ident, (arm, k, delta, j0, e) in SWING.items():
            i = info[ident]
            self.assertEqual((i["arm"], i["k"], i["delta"], i["j0"], i["e"]), (arm, k, delta, j0, e), ident)
            self.assertEqual(i["j"], j0 + delta)
            # Formula (22a) plus the margin of the layout.
            self.assertGreaterEqual(i["d"], math.sqrt(6 * delta * W * R_P) + 0.49, ident)
            # Car-centre radius of the arc and along the whole swing path.
            self.assertGreaterEqual(i["radius"], R_P, ident)
            self.assertGreaterEqual(i["min_radius"], R_P - 0.05, ident)
            # The body stays on the paved area (all positions of a 4.5 x 1.7 m car).
            self.assertEqual(i["off_road"], 0, ident)
            # The arc is d metres deeper into the junction than the normal one.
            self.assertAlmostEqual(i["deepest_normal_s"] - i["deepest_s"], i["d"], delta=0.3, msg=ident)
        # No swing option is dropped.
        for arm in ARMS:
            self.assertEqual(len(build_layout.uturn_swing_options(arm)),
                             sum(v[0] == arm for v in SWING.values()), arm)


class LadderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)

    def tearDown(self):
        self.sim.vehicles.clear()

    def test_ladders(self):
        sim = self.sim
        seen = set()
        for (arm, occupied), ladders in sim._uturn_ladders.items():
            for j0, rungs in ladders.items():
                seen.add((arm, occupied, j0))
                ids = [o["road"].split("_", 2)[2] for o in rungs]
                self.assertEqual(ids, LADDERS[arm, occupied, j0], (arm, occupied, j0))
                exits = [o["e"] for o in rungs]
                self.assertEqual(exits, sorted(set(exits), reverse=True), (arm, occupied, j0))
                for o in rungs:
                    self.assertEqual(o["j"], j0)
                    kind = "motorbike" if occupied == 1 else "car"
                    self.assertEqual(o["lane"], sim._lane_count(f"{arm}_in", kind) - occupied - j0)
                    self.assertEqual(o.get("swing", 0), int(sim.roads[o["road"]].get("swing", 0)))
                    if "swing" in o:
                        self.assertEqual(int(sim.roads[o["road"]]["j0"]), j0)
        self.assertEqual(seen, set(LADDERS))

    def test_the_draw_of_the_wanted_exit_ignores_the_swing_options(self):
        sim = self.sim
        for (arm, occupied), options in sim._uturn_options.items():
            self.assertFalse([o for o in options if "swing" in o], (arm, occupied))
            ladders = sim._uturn_ladders[arm, occupied]
            # The draw options are the first rungs of the ladders (same objects).
            for o in options:
                self.assertIs(ladders[o["j"]][[r["e"] for r in ladders[o["j"]]].index(o["e"])], o)
        # Exits of the draw (swing options excluded): SE cars use the pool.
        self.assertEqual([o["e"] for o in sim._uturn_options["SE", CAR]], [3, 4, 5])

    def test_same_draws_with_and_without_the_switch(self):
        draws = []
        for retarget in (True, False):
            sim = LeVanLuongSimulator(seed=5, flow_per_approach=0, uturn_retarget=retarget)
            draws.append([(arm, kind, sim._draw_uturn_option(arm, kind, sim._uturn_options[arm, occupied])["e"])
                          for _ in range(40) for arm in ARMS
                          for kind, occupied in (("motorbike", MOTORBIKE), ("car", CAR))
                          if (arm, occupied) in sim._uturn_options])
        self.assertEqual(draws[0], draws[1])
        self.assertGreater(len(draws[0]), 100)

    def test_lane_mapping_through_both_seams(self):
        # The approach lane of the start sublane j0 meets the connector's lane at
        # the stop line without a lateral jump, and the connector's lane meets the
        # exit sublane e = j0 + delta + k at the exit seam.
        sim = self.sim
        for (arm, occupied), ladders in sim._uturn_ladders.items():
            kind = "motorbike" if occupied == 1 else "car"
            for rungs in ladders.values():
                for o in rungs:
                    v = make_uturner(sim, arm, kind, o)
                    sim.vehicles.clear()
                    self.assertEqual((v.conn_road, v.uturn_k, v.uturn_exit, v.lane),
                                     (o["road"], o["k"], o["e"], o["lane"]))
                    n_conn = sim._lane_count(o["road"], kind)
                    n_out = sim._lane_count(v.out_road, kind)
                    if "swing" in o:
                        self.assertEqual(o["conn_lane"], n_conn - occupied)   # alone in its road
                    else:
                        self.assertEqual(o["conn_lane"], n_out - occupied - o["e"])
                    self.assertEqual(sim._mapped_lane(v, v.lane, v.in_road, v.conn_road), o["conn_lane"])
                    # The exit sublane counted from the median is e = j + delta + k.
                    exit_lane = sim._mapped_lane(v, o["conn_lane"], v.conn_road, v.out_road)
                    self.assertEqual(n_out - occupied - exit_lane, o["e"], o["road"])
                    in_shift = (o["lane"] + (occupied - 1) / 2.0) * SUBLANE_WIDTH
                    progress, conn_shift = sim._continuous_seam_pose(f"{arm}_in", o["road"], in_shift)
                    self.assertLess(abs(progress), 0.05, o["road"])
                    self.assertAlmostEqual(conn_shift, (o["conn_lane"] + (occupied - 1) / 2.0) * SUBLANE_WIDTH,
                                           delta=0.01, msg=o["road"])
                    progress, out_shift = sim._continuous_seam_pose(o["road"], f"{arm}_out", conn_shift)
                    self.assertLess(abs(progress), 0.05, o["road"])
                    self.assertAlmostEqual(out_shift, (exit_lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH,
                                           delta=0.01, msg=o["road"])

    def test_measured_radius_of_every_rung(self):
        # Cars have no minimum turning radius since 06/12/2026; the measured
        # curvature of each rung still caps the speed, so it must be positive.
        sim = self.sim
        for (arm, occupied), ladders in sim._uturn_ladders.items():
            for rungs in ladders.values():
                for o in rungs:
                    shift = (o["conn_lane"] + (occupied - 1) / 2.0) * SUBLANE_WIDTH
                    radius = sim._path_min_radius(o["road"], shift)
                    self.assertGreater(radius, 0.5, o["road"])


    def test_swing_paths_stay_inside_the_path_scale_clamp(self):
        # The simulator measures progress on the road's reference line and
        # converts with a physical-length-per-progress scale clamped to [0.5, 1.6]
        # (``_curve_profile``). A swing connector whose reference line lay far from
        # the car (full width, left edge inside the median: scale 5 on the arc)
        # made cars run 3 times faster than their speed on the arc; the narrow
        # 2-sublane road keeps the reference line one sublane from the car.
        sim = self.sim
        for rungs in sim._uturn_ladders["SE", CAR].values():
            for o in rungs:
                if "swing" not in o:
                    continue
                shift = (o["conn_lane"] + (CAR - 1) / 2.0) * SUBLANE_WIDTH
                caps, scales = sim._curve_profile(o["road"], shift)
                self.assertLess(max(scales), 1.3, o["road"])
                self.assertGreater(min(scales), 0.8, o["road"])
                # The speed cap is that of the minimum radius, sqrt(a_lat * R). With
                # ``curve_kinematics_fix`` it is the cap of the sharpest sample of the path with a
                # 3 % margin on the curvature (``CURVE_RIPPLE``), and the polyline of the layout
                # makes that sample up to about 8 % sharper than R_P (4.15 m/s against 4.31 from
                # the +-4 m window): the radius it implies, cap^2 * ripple / a_lat, stays
                # within 10 % of the car's minimum.
                implied = min(caps) ** 2 * sim.CURVE_RIPPLE / sim.curve_lat_accel
                self.assertGreaterEqual(implied, 0.9 * (R_P - 0.05), o["road"])


class RetargetTests(unittest.TestCase):
    """The simulator side: ``_retarget_uturn`` and the adapter that calls it."""

    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, uturn_retarget=True)

    def tearDown(self):
        self.sim.vehicles.clear()
        self.sim._negotiation.negotiator.stats.clear()

    def new(self, arm, kind, tail):
        sim = self.sim
        occupied = sim._occupied[kind]
        option = next(o for rungs in sim._uturn_ladders[arm, occupied].values() for o in rungs
                      if o["road"] == road_id(arm, tail))
        return make_uturner(sim, arm, kind, option)

    def test_se_car_k3_then_k2_then_k1_and_no_further(self):
        sim = self.sim
        v = self.new("SE", "car", "k3")
        lane, position = v.lane, v.position
        self.assertEqual((v.uturn_exit, v.uturn_want), (5, 5))
        expected = (("SE_SE_k2", 2, 4), ("SE_SE_k1", 1, 3))
        for conn, k, e in expected:
            option = sim._retarget_uturn(v)
            self.assertEqual(option["road"], conn)
            self.assertEqual((v.conn_road, v.uturn_k, v.uturn_exit), (conn, k, e))
            # The wanted exit is kept, the start sublane never changes.
            self.assertEqual((v.uturn_want, v.lane, v.position, v.road), (5, lane, position, "SE_in"))
            self.assertEqual(v.connector_end, v.approach_end + sim.roads[conn]["length"])
            self.assertEqual(v.route_end, v.connector_end + sim.roads[v.out_road]["length"])
            self.assertEqual(sim._uturn_option(v), option)
        self.assertIsNone(sim._retarget_uturn(v))      # the nearest option: nothing beyond
        self.assertEqual(v.conn_road, "SE_SE_k1")

    def test_motorbike_goes_to_a_smaller_k(self):
        sim = self.sim
        v = self.new("SE", "motorbike", "k3")
        lane = v.lane
        for k in (2, 1, 0):
            option = sim._retarget_uturn(v)
            self.assertEqual((option["k"], v.uturn_k, v.uturn_exit, v.conn_road),
                             (k, k, k, road_id("SE", f"k{k}")))
            self.assertEqual((v.lane, v.uturn_want), (lane, 3))
        self.assertIsNone(sim._retarget_uturn(v))

    def test_each_car_ladder_stops_at_its_nearest_option(self):
        sim = self.sim
        for (arm, occupied, j0), tails in LADDERS.items():
            if occupied != CAR:
                continue
            v = self.new(arm, "car", tails[0])
            for tail in tails[1:]:
                self.assertEqual(sim._retarget_uturn(v)["road"], road_id(arm, tail), (arm, j0))
            self.assertIsNone(sim._retarget_uturn(v), (arm, j0))
            sim.vehicles.clear()

    def test_never_after_entering_the_connector_or_for_another_maneuver(self):
        sim = self.sim
        v = self.new("SE", "car", "k2")
        v.position = v.approach_end + 0.5
        self.assertIsNone(sim._retarget_uturn(v))
        v.position = 3.0
        v.road = v.conn_road
        self.assertIsNone(sim._retarget_uturn(v))
        v.road = v.in_road
        self.assertEqual(sim._retarget_uturn(v)["road"], "SE_SE_k1")
        v.maneuver = "left"
        self.assertIsNone(sim._retarget_uturn(v))

    def test_the_adapter_applies_the_requests_and_counts_them(self):
        sim = self.sim
        adapter = sim._negotiation
        v = self.new("SE", "car", "k2")
        w = self.new("SE", "motorbike", "k3")
        adapter.hold[v.creation_id] = adapter.hold[w.creation_id] = 2.4
        neg = adapter.negotiator
        neg.retarget_requests = {str(v.creation_id), str(w.creation_id), "999"}   # (999: gone)
        adapter._retarget({str(v.creation_id): v, str(w.creation_id): w})
        self.assertEqual((v.conn_road, w.conn_road), ("SE_SE_k1", "SE_SE_k2"))
        # The hold clock restarts: the next retarget and the forcing count from now.
        self.assertEqual((adapter.hold[v.creation_id], adapter.hold[w.creation_id]), (0.0, 0.0))
        self.assertEqual(neg.stats["uturn_retarget"], 2)
        self.assertEqual(neg.stats["uturn_retarget_to_SE_SE_k1"], 1)
        self.assertEqual(neg.stats["uturn_retarget_to_SE_SE_k2"], 1)
        # A vehicle with nothing nearer is neither changed nor counted nor restarted.
        for _ in range(2):
            neg.retarget_requests = {str(v.creation_id)}
            adapter.hold[v.creation_id] = 2.4
            adapter._retarget({str(v.creation_id): v})
        self.assertEqual(v.conn_road, "SE_SE_k1")
        self.assertEqual(neg.stats["uturn_retarget"], 2)
        self.assertEqual(adapter.hold[v.creation_id], 2.4)

    def test_the_negotiator_sees_the_new_band(self):
        # The movement id of the agent (its band on the connector) is computed
        # every tick from ``conn_road``: after the retarget it is the nearer
        # connector's, so the zones and the corridor span of that band are what
        # the negotiator uses from the next tick on.
        sim = self.sim
        adapter = sim._negotiation
        v = self.new("SE", "car", "k2")
        before = adapter._band_path(v, v.conn_road, False)
        self.assertTrue(before.startswith("SE_SE_k2#"), before)
        sim._retarget_uturn(v)
        after = adapter._band_path(v, v.conn_road, False)
        self.assertTrue(after.startswith("SE_SE_k1#"), after)


def retarget_scene(hold_time, arm_green=True, road="S_in", front=-0.5, speed=0.0, foes=None, **params):
    """One decision with the U-turner m at hold point 1 (synthetic layout of
    test_uturn_creep_20261204: through foe A blocks the segment). The forcing
    patience is long so that the retarget rule is seen alone."""
    params.setdefault("uturn_force_after", 99.0)
    params.setdefault("uturn_retarget", True)       # off by default since 04/12/2026
    neg = creep_neg(**params)
    m = agent("m", "S_U@0:1", front, speed, "uturn", "S", hold_time=hold_time, arm_green=arm_green,
              road=road, on_junction=road != "S_in")
    m.group_moto = 1
    neg.decide([m] + list([foe_a()] if foes is None else foes), now=0.0)
    return neg


class RequestTests(unittest.TestCase):
    """When the negotiator asks for a retarget."""

    def test_after_the_patience_on_green_at_the_hold_point(self):
        self.assertEqual(retarget_scene(2.0).retarget_requests, {"m"})
        self.assertEqual(retarget_scene(7.0).retarget_requests, {"m"})
        self.assertEqual(retarget_scene(1.9).retarget_requests, set())
        self.assertEqual(retarget_scene(0.0).retarget_requests, set())

    def test_the_wait_is_a_parameter(self):
        self.assertEqual(retarget_scene(2.5, uturn_retarget_after=3.0).retarget_requests, set())
        self.assertEqual(retarget_scene(3.0, uturn_retarget_after=3.0).retarget_requests, {"m"})
        self.assertEqual(retarget_scene(1.2, uturn_retarget_after=1.0).retarget_requests, {"m"})

    def test_not_on_red_or_yellow(self):
        # (the adapter passes ``arm_green`` False on red and on yellow)
        self.assertEqual(retarget_scene(9.0, arm_green=False).retarget_requests, set())

    def test_not_once_on_the_connector(self):
        self.assertEqual(retarget_scene(9.0, road="S_S_k4", front=1.0).retarget_requests, set())

    def test_only_standing_at_the_hold_point(self):
        self.assertEqual(retarget_scene(9.0, speed=1.0).retarget_requests, set())          # rolling
        self.assertEqual(retarget_scene(9.0, front=-6.0).retarget_requests, set())         # not there yet
        # Nothing to wait for (zone A free): it goes, it is not held.
        far = through("fa", "N_S@5:1", -40.0, 8.0)
        self.assertEqual(retarget_scene(9.0, foes=[far]).retarget_requests, set())

    def test_forcing_takes_over_when_it_comes_first(self):
        # Held for as long as the forcing patience (3 s) and longer than a
        # retarget patience beyond it (4 s): it forces the through vehicle, it is
        # not held, hence not retargeted. (With the defaults the retarget, at 2 s,
        # comes first and restarts the hold clock.)
        neg = retarget_scene(4.5, uturn_force_after=3.0, uturn_retarget_after=4.0)
        self.assertEqual(neg.retarget_requests, set())
        self.assertGreaterEqual(neg.stats["forced"], 1)
        self.assertEqual(retarget_scene(2.5, uturn_force_after=3.0).retarget_requests, {"m"})

    def test_off_switches(self):
        self.assertEqual(retarget_scene(9.0, uturn_retarget=False).retarget_requests, set())
        self.assertEqual(retarget_scene(9.0, uturn_creep=False).retarget_requests, set())

    def test_the_requests_are_those_of_the_last_decision(self):
        neg = creep_neg(uturn_force_after=99.0, uturn_retarget=True)
        m = agent("m", "S_U@0:1", -0.5, 0.0, "uturn", "S", hold_time=3.0, road="S_in")
        m.group_moto = 1
        neg.decide([m, foe_a()], now=0.0)
        self.assertEqual(neg.retarget_requests, {"m"})
        m.hold_time = 0.0
        neg.decide([m, foe_a()], now=0.2)
        self.assertEqual(neg.retarget_requests, set())


class PhaseThreeTests(unittest.TestCase):
    """After the turn, on the exit road, the vehicle goes back towards e*."""

    def run_car(self, retarget, want):
        with tempfile.TemporaryDirectory():
            sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, uturn_retarget=retarget)
            option = sim._uturn_ladders["SE", CAR][2][-1]           # k1: exit e = 3
            v = make_uturner(sim, "SE", "car", option)
            v.uturn_want = want
            n_out = sim.roads["SE_out"]["num_lanes"]
            lanes, first = [], None
            for _ in range(3000):
                sim.step(1)
                if v.road == v.conn_road:
                    first = sim._mapped_lane(v, v.lane, v.conn_road, v.out_road)
                elif v.road == v.out_road:
                    lanes.append(v.lane)
                if sim.passed:
                    break
            return sim, v, n_out, first, lanes

    def test_it_moves_towards_its_wanted_lane(self):
        sim, v, n_out, first, lanes = self.run_car(True, 9)
        self.assertEqual(first, n_out - CAR - v.uturn_exit)            # it leaves the connector on e = 3
        wanted = n_out - CAR - 9                                       # sublane index of e = 9
        self.assertEqual(wanted, 0)
        self.assertGreater(len(lanes), 5)
        self.assertEqual(lanes[-1], wanted, lanes)
        # Gradually and only that way (one sublane at a time, never back).
        self.assertTrue(all(a - b in (0, 1) for a, b in zip(lanes, lanes[1:])), lanes)
        self.assertEqual(sim.passed, 1)

    def test_without_the_switch_it_keeps_its_lane(self):
        sim, v, n_out, first, lanes = self.run_car(False, 9)
        self.assertEqual(set(lanes), {first})

    def test_nothing_to_do_when_it_already_has_its_wanted_exit(self):
        sim, v, n_out, first, lanes = self.run_car(True, 3)
        self.assertEqual(set(lanes), {first})

    def test_a_blocked_move_is_never_forced(self):
        # An unwanted-exit vehicle held by the one ahead of it on the exit road does
        # not claim a lane: ``_choose_lane`` only changes lane through the
        # ordinary gap checks, and a lane that does not exist keeps the current one.
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, uturn_retarget=True)
        option = sim._uturn_ladders["SE", CAR][2][-1]
        v = make_uturner(sim, "SE", "car", option)
        v.uturn_want = 99          # no such exit: want clamps to sublane 0
        v.road, v.position, v.lane = "SE_out", 30.0, 0
        sim.step(1)
        self.assertEqual(v.lane, 0)


class ObserverYawTests(unittest.TestCase):
    """R5: the observer draws a car tangent to its path.

    ``Observer._update_yaw`` derives the body yaw from the displacement between
    two snapshots against the path tangent: on the tightest central connector
    (SE k0, the innermost exit of the pool) it must stay inside the cone the
    observer allows, as it did on the normal connectors before 06/12/2026."""

    @staticmethod
    def observer_class():
        scripts = str(ROOT.parents[2] / "scripts")
        sys.path.insert(0, scripts)
        try:
            from lvl_observer_server import Observer
        except ImportError as error:
            raise unittest.SkipTest(f"observer server not importable: {error}")
        finally:
            sys.path.remove(scripts)
        return Observer

    def max_yaw(self, sim, tail):
        Observer = self.observer_class()
        shell = types.SimpleNamespace(sim=sim, YAW_LIMIT=Observer.YAW_LIMIT, _yaw={})
        option = next(o for rungs in sim._uturn_ladders["SE", CAR].values() for o in rungs
                      if o["road"] == road_id("SE", tail))
        v = make_uturner(sim, "SE", "car", option)
        worst, seen, drawn = 0.0, set(), 0
        for _ in range(3000):
            sim.step(1)
            yaws = Observer._update_yaw(shell)
            if v.road == v.conn_road:
                seen.add(v.road)
                worst = max(worst, abs(yaws[v.creation_id]))
                drawn += 1
            if sim.passed:
                break
        self.assertEqual(seen, {road_id("SE", tail)})
        self.assertGreater(drawn, 20)
        return worst

    def test_yaw_on_the_tightest_connector_is_small(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, uturn_retarget=True)
        tight = self.max_yaw(sim, "k1")
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, uturn_retarget=True)
        normal = self.max_yaw(sim, "k3")
        self.assertLess(tight, 0.3)           # inside the cone the observer allows a car
        self.assertLess(tight, normal + 0.1)


class UiScenarioRetargetTests(unittest.TestCase):
    """The UI run (seed 1, 3000 veh/h per approach): every retarget obeys the rule."""

    def run_scenario(self, claim, demand_seed=1):
        cfg = load_sim_config()
        cfg["uturn_retarget"] = True             # off by default since 04/12/2026
        cfg["uturn_creep_claim"] = claim
        jm = cfg.pop("junction_model")
        events, steps = [], []
        with tempfile.TemporaryDirectory() as tmp:
            demand = Path(tmp) / "d.csv"
            generate_demand(demand, seed=demand_seed, horizon=8000, flow_per_approach=3000.0,
                            heavy_ratio=cfg["heavy_ratio"], p_uturn=cfg["p_uturn"])
            sim = LeVanLuongSimulator(seed=1, demand_file=demand, junction_model=jm, **cfg)
            original = sim._retarget_uturn

            def spy(vehicle):
                before = (vehicle.road, vehicle.lane, vehicle.position, vehicle.speed,
                          sim._green_for(vehicle), vehicle.uturn_exit, vehicle.uturn_want,
                          sim._negotiation.hold.get(vehicle.creation_id, 0.0),
                          sim._uturn_option(vehicle))
                option = original(vehicle)
                if option is not None:
                    events.append((vehicle.arm, vehicle.occupied, before, option, vehicle.lane,
                                   vehicle.uturn_exit, vehicle.uturn_want, vehicle.conn_road))
                return option

            sim._retarget_uturn = spy
            sim.step(1500)
            stats = sim._negotiation.negotiator.stats
        return sim, events, stats

    def check_events(self, sim, events, stats):
        self.assertEqual(stats.get("uturn_retarget", 0), len(events))
        for arm, occupied, before, option, lane, exit_, want, conn in events:
            road, lane0, position, speed, green, exit0, want0, held, old = before
            self.assertEqual(road, f"{arm}_in")
            self.assertTrue(green, (arm, before))
            self.assertLess(speed, 0.5)
            self.assertGreaterEqual(held, 1.99)          # NegotiationParams.uturn_retarget_after
            self.assertEqual(lane, lane0)                # the start lane never changes
            self.assertEqual(old["j"], option["j"])
            self.assertLess(option["e"], old["e"])       # nearer the median
            self.assertEqual((exit_, want, conn), (option["e"], want0, option["road"]))
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)

    def test_every_retarget_is_held_on_green_on_the_approach(self):
        # The mode without the combined U-turn mode (the default until
        # 05/12/2026) is pinned: the scene has retargets only there, because a
        # U-turner has to be held on the approach for 2 s on green.
        # (22/12/2026) Demand seeds are tried until a run holds a retarget.
        for demand_seed in range(1, 9):
            sim, events, stats = self.run_scenario(claim=False, demand_seed=demand_seed)
            self.check_events(sim, events, stats)
            if events:
                break
        else:
            self.fail("no retarget in eight runs")

    def test_every_retarget_obeys_the_rule_in_the_default_mode(self):
        # With the combined mode (the default since 05/12/2026) the U-turners
        # creep and claim instead of waiting on the approach: the same 1500
        # ticks hold no retarget (the count is not asserted), and whatever
        # retarget happens obeys every rule of the test above.
        sim, events, stats = self.run_scenario(claim=True)
        self.check_events(sim, events, stats)


if __name__ == "__main__":
    unittest.main()
