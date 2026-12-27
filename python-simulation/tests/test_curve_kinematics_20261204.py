"""Curve kinematics fixes (04/12/2026, simulator keyword ``curve_kinematics_fix``).

Three defects found with the kinematics trace of the U-turn work:

1. ``_curve_profile`` clamped the path scale (physical metres per metre of
   progress on the connector's reference line) to [0.5, 1.6]. On a U-turn
   connector the reference line is the median-side edge and the true ratio of
   the outer sublanes is 1.9 to 9 (SE car on SE_SE_k4 1.94, NW car on NW_NW_k4
   2.24): U-turners moved up to 1.9 times their own speed. The scale is now the
   local ratio of each interval, integrated over the step.
2. The speed cap of a U-turn connector used the net heading change over +-4 m:
   it saw R = 2.55 m on the 1.86 m arc of a motorbike, and nothing on the S of
   a swing connector (left and right turning cancel). It now uses the local
   curvature. So do right-turn connectors: their window cap averages the arc with
   its straight lead-in and run-out, and with the exact path scale vehicles at that
   cap turned at up to 4.2 m/s^2 (limit 3.0). Left and through connectors keep the
   window (left turns already hold, and their layout polylines have 5-10 deg
   vertices that the local curvature would read as R = 1 m).
3. The heading cone is measured in physical metres rolled (``rolled * scale``).

With the keyword False the old behavior stays, bit for bit.

Separate switch ``moto_shuffle_standing_only`` (default False): the shuffle term of
the heading cone (a rider's bike walked sideways) is added at every speed by default,
which makes it a speed-dependent cone (47 deg at 1 m/s, 34 deg at 5 m/s) that matches
field data of slow riders. With the switch on only a standing rider may do that.
"""
import math
import types
import unittest

from python_simulation.junction_negotiation import NegotiationParams
from python_simulation.python_sim import (
    DT, MOTO_HEADING_SLOPE, MOTO_SHUFFLE_MAX_SPEED, MOTO_SHUFFLE_SPEED, SUBLANE_WIDTH,
    LeVanLuongSimulator, Vehicle)
from python_simulation.sim_config import DEFAULT_CONFIG, load_sim_config, saved_driving_behavior

from test_merge_cone_20261201 import _standing_merger

CAR, MOTORBIKE = 3, 1


def probe(**fields):
    """A real ``Vehicle`` carrying only the fields ``_path_scale`` reads.

    (22/12/2026) The native (Cython) build types the argument and rejects a
    ``types.SimpleNamespace`` (TypeError); the pure-Python run accepted it."""
    v = Vehicle(arm="SE", to_arm="SE", maneuver="through", lane=0, occupied=1, length=1.9,
                desired=10.0, accel=2.0, decel=3.0, gap=0.3, headway=0.6,
                approach_end=fields["approach_end"], connector_end=fields["connector_end"],
                route_end=fields["connector_end"] + 50.0)
    for name, value in fields.items():
        setattr(v, name, value)
    return v


def sublane_shifts(lanes, occupied):
    return [(lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH for lane in range(lanes - occupied + 1)]


def arc_ratio(geometry, index, lateral, step=0.5, parts=10):
    """Physical length of the path at ``lateral`` over interval ``index`` per metre of progress."""
    a, b = index * step, min(geometry.length, (index + 1) * step)
    poses = [geometry.pose(a + (b - a) * k / parts, lateral) for k in range(parts + 1)]
    return sum(math.hypot(q.x - p.x, q.y - p.y) for p, q in zip(poses, poses[1:])) / (b - a)


def menger(a, b, c):
    ab, bc, ac = (math.hypot(q.x - p.x, q.y - p.y) for p, q in ((a, b), (b, c), (a, c)))
    if ab * bc * ac < 1e-12:
        return 0.0
    return 2.0 * abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / (ab * bc * ac)


class Sims(unittest.TestCase):
    """One simulator with the fix and one without, shared by the geometry tests."""

    @classmethod
    def setUpClass(cls):
        cls.on = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        cls.off = LeVanLuongSimulator(seed=1, flow_per_approach=0, curve_kinematics_fix=False)

    def connectors(self, turn=None):
        return [(road, props) for road, props in self.on.roads.items()
                if props.get("kind") == "connector" and (turn is None or props.get("turn") == turn)]


class SwitchTests(unittest.TestCase):
    def test_default_on_and_saved_policies_off(self):
        self.assertIs(DEFAULT_CONFIG["curve_kinematics_fix"], True)
        self.assertIs(load_sim_config()["curve_kinematics_fix"], True)
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertIs(old["curve_kinematics_fix"], False)
        self.assertIs(saved_driving_behavior({})["curve_kinematics_fix"], False)
        self.assertIs(saved_driving_behavior({"curve_kinematics_fix": True})["curve_kinematics_fix"], True)

    def test_simulator_keyword(self):
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0).curve_kinematics_fix, True)
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0, curve_kinematics_fix=False)
                      .curve_kinematics_fix, False)
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, curve_kinematics_fix=bad)

    def test_pickled_simulators_and_gama_mode_do_not_use_it(self):
        # Pickled workers predate the keyword and bypass __init__; the GAMA mode has no curves.
        self.assertIs(LeVanLuongSimulator.__new__(LeVanLuongSimulator).curve_kinematics_fix, False)
        gama = LeVanLuongSimulator(flow_per_approach=0, mode="gama_2025_6_4")
        self.assertIs(gama.curve_kinematics_fix, False)

    def test_shuffle_switch_is_off_by_default_and_in_saved_policies(self):
        self.assertIs(DEFAULT_CONFIG["moto_shuffle_standing_only"], False)
        self.assertIs(load_sim_config()["moto_shuffle_standing_only"], False)
        self.assertIs(saved_driving_behavior({})["moto_shuffle_standing_only"], False)
        self.assertIs(saved_driving_behavior({"moto_shuffle_standing_only": True})
                      ["moto_shuffle_standing_only"], True)
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertIs(sim.moto_shuffle_standing_only, False)
        self.assertIs(LeVanLuongSimulator(flow_per_approach=0, moto_shuffle_standing_only=True)
                      .moto_shuffle_standing_only, True)
        for bad in (1, 0, "yes", None):
            with self.assertRaises(ValueError, msg=bad):
                LeVanLuongSimulator(flow_per_approach=0, moto_shuffle_standing_only=bad)
        # Pickled workers bypass __init__; the GAMA mode has no shuffle rule.
        self.assertIs(LeVanLuongSimulator.__new__(LeVanLuongSimulator)
                      .moto_shuffle_standing_only, False)
        gama = LeVanLuongSimulator(flow_per_approach=0, mode="gama_2025_6_4",
                                   moto_shuffle_standing_only=True)
        self.assertIs(gama.moto_shuffle_standing_only, False)

    def test_u_turn_retargeting_is_off_by_default(self):
        # Step 2 made the probes worse: off in the parameters, the configuration and the keyword.
        self.assertIs(NegotiationParams().uturn_retarget, False)
        self.assertIs(DEFAULT_CONFIG["uturn_retarget"], False)
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertIs(sim.uturn_retarget, False)
        self.assertIs(sim._negotiation.negotiator.p.uturn_retarget, False)

    def test_off_keeps_the_old_clamp_and_step_scale(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, curve_kinematics_fix=False)
        for road, props in sim.roads.items():
            if props.get("kind") != "connector":
                continue
            for shift in sublane_shifts(props["num_lanes"], MOTORBIKE):
                scales = sim._curve_profile(road, shift)[1]
                self.assertTrue(0.5 <= min(scales) and max(scales) <= 1.6, (road, shift))
        vehicle = probe(
            conn_road="SE_SE_k3", approach_end=100.0, connector_end=113.5, position=100.0,
            current_lateral_shift=(CAR - 1) / 2.0 * SUBLANE_WIDTH, speed=3.0)
        scales = sim._curve_profile("SE_SE_k3", (CAR - 1) / 2.0 * SUBLANE_WIDTH)[1]
        for distance in (0.1, 0.6, 3.0):
            self.assertEqual(sim._path_scale(vehicle, distance), scales[0])


class ScaleTests(Sims):
    def test_scale_is_the_geometric_ratio_on_u_turn_connectors(self):
        # Every sublane position of a motorbike and of a car, every interval of
        # the profile; where the true ratio is inside the safety bounds, the scale is it.
        worst = (0.0, None)
        for road, props in self.connectors("uturn"):
            geometry = self.on._geometry_roads[road]
            for occupied in (MOTORBIKE, CAR):
                for shift in sublane_shifts(props["num_lanes"], occupied):
                    scales = self.on._curve_profile(road, shift)[1]
                    for index in range(len(scales) - 1):
                        if (index + 1) * 0.5 > geometry.length:
                            continue
                        truth = arc_ratio(geometry, index, shift)
                        self.assertGreater(truth, self.on.CURVE_SCALE_MIN, (road, shift, index))
                        self.assertLess(truth, self.on.CURVE_SCALE_MAX, (road, shift, index))
                        error = abs(scales[index] / truth - 1.0)
                        if error > worst[0]:
                            worst = (error, (road, shift, index, scales[index], truth))
        self.assertLess(worst[0], 0.03, worst)

    def test_scale_is_the_geometric_ratio_on_the_other_connectors(self):
        # Only the first and last sublane of each type; the tightest right-turn
        # sublane (true ratio 0.42 at the very first interval of SE_NE) sits on the floor.
        for road, props in self.connectors():
            if props["turn"] == "uturn":
                continue
            geometry = self.on._geometry_roads[road]
            for occupied in (MOTORBIKE, CAR):
                shifts = sublane_shifts(props["num_lanes"], occupied)
                for shift in (shifts[0], shifts[-1]):
                    bin_ = (self.on.CURVE_FINE_BIN if props["turn"] in self.on.CURVE_LOCAL_TURNS
                            else self.on.CURVE_SHIFT_BIN)
                    lateral = round(shift / bin_) * bin_
                    scales = self.on._curve_profile(road, shift)[1]
                    for index in range(len(scales) - 1):
                        if (index + 1) * 0.5 > geometry.length:
                            continue
                        truth = arc_ratio(geometry, index, lateral)
                        if truth < self.on.CURVE_SCALE_MIN + 0.1:
                            self.assertGreaterEqual(scales[index], self.on.CURVE_SCALE_MIN)
                            continue
                        self.assertAlmostEqual(scales[index] / truth, 1.0, delta=0.03,
                                               msg=(road, shift, index))

    def test_the_ceiling_of_1_6_is_gone(self):
        # The cases of the trace at 0.80 m sublanes: SE car on SE_SE_k3 3.455,
        # NW car on NW_NW_k6 1.978 and the riders on the inner arc of SE_SE_k0.
        for road, occupied, lane, expected in (("SE_SE_k3", CAR, 0, 3.455), ("NW_NW_k6", CAR, 0, 1.978),
                                               ("SE_SE_k0", MOTORBIKE, 1, 7.731)):
            shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
            on = max(self.on._curve_profile(road, shift)[1])
            off = max(self.off._curve_profile(road, shift)[1])
            self.assertAlmostEqual(on, expected, delta=0.1 * expected, msg=road)
            self.assertAlmostEqual(off, 1.6, places=6, msg=road)

    def test_the_floor_stays(self):
        # A shift beyond the inner edge of a tight curve makes the offset path fold
        # back: the scale never goes below the floor, however far out the shift is.
        for road, props in self.connectors("right"):
            for shift in (-3 * SUBLANE_WIDTH, -1.5, -0.5):
                self.assertGreaterEqual(min(self.on._curve_profile(road, shift)[1]),
                                        self.on.CURVE_SCALE_MIN)

    def test_a_step_moves_the_vehicle_its_physical_distance(self):
        # Advancing the progress by distance / scale(step) moves the pose by that
        # distance along the path, also across the entry of an arc where the scale
        # rises from 1 to 2 within a metre (the scale of the first interval alone
        # moved a U-turner up to 26 % too far). The scale is one number per interval
        # of 0.5 m, so the interval that holds the entry or the exit of the arc is
        # still off by up to 25 % for a step that starts in it: rare (one interval in
        # twenty), and the trace of whole runs stays within 4 %.
        errors = []
        for road, props in self.connectors("uturn"):
            if not road.endswith(("_k0", "_k2", "_k4")):
                continue
            geometry = self.on._geometry_roads[road]
            length = geometry.length
            for occupied in (MOTORBIKE, CAR):
                shifts = sublane_shifts(props["num_lanes"], occupied)
                for rank, shift in enumerate(shifts):
                    for distance in (0.3, 0.8):
                        start = 0.0
                        while start < length - 3.0:
                            vehicle = probe(
                                conn_road=road, approach_end=50.0, connector_end=50.0 + length,
                                position=50.0 + start, current_lateral_shift=shift, speed=distance / DT)
                            advance = distance / self.on._path_scale(vehicle, distance)
                            parts = 40
                            poses = [geometry.pose(start + advance * k / parts, shift)
                                     for k in range(parts + 1)]
                            walked = sum(math.hypot(q.x - p.x, q.y - p.y)
                                         for p, q in zip(poses, poses[1:]))
                            errors.append((abs(walked / distance - 1.0), rank >= len(shifts) - 3,
                                           (road, shift, distance, round(start, 2))))
                            start += 0.37
        errors.sort(key=lambda e: e[0])
        self.assertLess(errors[len(errors) // 2][0], 0.005)
        self.assertLess(errors[int(0.95 * len(errors))][0], 0.05)
        near_median = [e for e in errors if e[1]]          # the three sublanes U-turners drive
        # On 0.80 m sublanes, the 0.5 m arc-entry bin at SW_SW_k0 (5.60 m) is 16.6%
        # (within the ~25% bin discretization documented above).
        self.assertLess(near_median[-1][0], 0.20, near_median[-1])

    def test_the_old_scale_of_the_first_interval_was_wrong_at_an_arc_entry(self):
        # Where the scale rises quickly, the integrated step differs from the scale
        # of the interval the step starts in (this is why the step is integrated).
        road, shift = "SE_SE_k3", (CAR - 1) / 2.0 * SUBLANE_WIDTH
        scales = self.on._curve_profile(road, shift)[1]
        index = next(i for i in range(len(scales) - 3) if scales[i + 2] > scales[i] * 1.3)
        vehicle = probe(
            conn_road=road, approach_end=0.0, connector_end=13.5, position=(index + 0.9) * 0.5,
            current_lateral_shift=shift, speed=4.0)
        self.assertGreater(self.on._path_scale(vehicle, 1.2), scales[index] * 1.1)


class CapTests(Sims):
    def lat_accel_ratio(self, sim, road, shift, kappa_chord=True):
        """Worst a_lat / lat_accel of driving at the cap: the heading change between
        the chords of two successive ticks (one tick at the cap) at any phase."""
        geometry = sim._geometry_roads[road]
        caps, scales = sim._curve_profile(road, shift)[:2]
        worst = 0.0
        phase = 1.0
        while phase < geometry.length - 1.0:
            index = int(phase / 0.5)
            if caps[index] <= 8.0:
                half = max(0.15, caps[index] * DT) / scales[index]     # physical chord -> progress
                if phase - half >= 0.0 and phase + half <= geometry.length:
                    a, b, c = (geometry.pose(x, shift) for x in (phase - half, phase, phase + half))
                    worst = max(worst, caps[index] ** 2 * menger(a, b, c) / sim.curve_lat_accel)
            phase += 0.0625
        return worst

    def worst_ratio(self, sim, turn):
        worst = (0.0, None)
        for road, props in self.connectors(turn):
            for occupied in (MOTORBIKE, CAR):
                for shift in sublane_shifts(props["num_lanes"], occupied):
                    ratio = self.lat_accel_ratio(sim, road, shift)
                    if ratio > worst[0]:
                        worst = (ratio, (road, occupied, shift))
        return worst

    def test_driving_at_the_cap_respects_lat_accel_on_every_u_turn_connector(self):
        worst = self.worst_ratio(self.on, "uturn")
        self.assertLessEqual(worst[0], 1.05, worst)

    def test_driving_at_the_cap_respects_lat_accel_on_every_right_turn_connector(self):
        # The window cap of the old code gave 1.5 (4.5 m/s^2) on SW_SE: with the exact path
        # scale vehicles really turned at that rate (p95 4.1 in the lateral-acceleration test).
        worst = self.worst_ratio(self.on, "right")
        self.assertLessEqual(worst[0], 1.05, worst)
        self.assertGreater(self.worst_ratio(self.off, "right")[0], 1.25)

    def test_the_old_cap_did_not(self):
        # Same measure on the old caps: short arcs (the window includes the straight lead)
        # and the S of the swing connectors (net heading change zero) exceeded it.
        for road, shift in (("SE_SE_k0", (self.on._lane_count("SE_SE_k0", "motorbike") - 1) * SUBLANE_WIDTH),
                            ("NW_NW_k2_s2", 0.0), ("SE_SE_k4_s1", 0.0), ("SW_SE", 0.0)):
            self.assertGreater(self.lat_accel_ratio(self.off, road, shift), 1.25, road)
            self.assertLessEqual(self.lat_accel_ratio(self.on, road, shift), 1.05, road)

    def test_short_arc_of_a_motorbike(self):
        # SE_SE_k0, the sublane next to the reference edge: the arc has R = 1.86 m, cap
        # sqrt(3 * 1.86) = 2.36 m/s. Nowhere on the arc may the cap be above it.
        road, shift = "SE_SE_k0", (self.on._lane_count("SE_SE_k0", "motorbike") - 1) * SUBLANE_WIDTH
        radius = self.on._path_min_radius(road, shift)
        self.assertAlmostEqual(radius, 1.74, delta=0.05)
        analytic = math.sqrt(self.on.curve_lat_accel * radius)
        caps = self.on._curve_profile(road, shift)[0]
        old = self.off._curve_profile(road, shift)[0]
        geometry = self.on._geometry_roads[road]
        # The intervals that turn: 180 deg in 4 m, heading 147 to -38 deg.
        on_arc = [i for i in range(len(caps) - 1)
                  if abs(math.remainder(geometry.pose((i + 1) * 0.5, shift).heading
                                        - geometry.pose(i * 0.5, shift).heading, 2 * math.pi)) > 0.2]
        self.assertGreaterEqual(len(on_arc), 6)
        self.assertLessEqual(max(caps[i] for i in on_arc), analytic + 0.02)
        self.assertGreater(max(old[i] for i in on_arc), analytic + 0.3)    # the old window: 2.77

    def test_s_curve_of_a_swing_connector(self):
        # Left and right turning cancel in the +-4 m window: the old cap at the start of
        # the S was 6.7 to 8 m/s on a curve of R = 7 to 10 m (lateral acceleration 5.4 to 6.4).
        for road in ("NW_NW_k2_s2", "SE_SE_k4_s1", "NE_NE_k2_s1"):
            for shift in sublane_shifts(3, MOTORBIKE) + sublane_shifts(3, CAR):
                caps = self.on._curve_profile(road, shift)[0]
                old = self.off._curve_profile(road, shift)[0]
                self.assertLessEqual(max(caps[:3]), 5.75, (road, shift))   # the start of the S: R = 8-11 m
                self.assertGreater(max(old[:4]), 6.5, (road, shift))

    def test_left_and_through_connectors_keep_their_calibrated_cap(self):
        for road, props in self.connectors():
            if props["turn"] not in ("left", "through"):
                continue
            for occupied in (MOTORBIKE, CAR):
                for shift in sublane_shifts(props["num_lanes"], occupied):
                    self.assertEqual(self.on._curve_profile(road, shift)[0],
                                     self.off._curve_profile(road, shift)[0], (road, shift))

    def test_right_turn_caps_are_tighter_where_the_arc_is_short(self):
        # The cap of a right turn is the local one: nowhere far above the old cap, and well
        # below it on the sharpest part (SW_SE inner sublane: 6.9 m/s at 23.5 m before).
        for road, props in self.connectors("right"):
            for occupied in (MOTORBIKE, CAR):
                for shift in sublane_shifts(props["num_lanes"], occupied):
                    new = self.on._curve_profile(road, shift)[0]
                    old = self.off._curve_profile(road, shift)[0]
                    self.assertLess(min(new), min(old), (road, shift))
        new = self.on._curve_profile("SW_SE", 0.0)[0]
        old = self.off._curve_profile("SW_SE", 0.0)[0]
        idx = min(range(len(new)), key=new.__getitem__)
        self.assertLess(new[idx], 0.8 * old[idx])

    def test_every_sublane_has_its_own_profile_on_u_turn_connectors(self):
        # Cached per tenth of a sublane, so a rider half-way through a sideways move
        # does not use the cap of a path 0.17 m away (9 % of R on the 1.86 m arc).
        road = "SE_SE_k0"
        a = self.on._curve_profile(road, 6 * SUBLANE_WIDTH)[0]
        b = self.on._curve_profile(road, 6 * SUBLANE_WIDTH + 0.12)[0]
        self.assertNotEqual(a, b)
        self.assertEqual(self.on._curve_profile(road, 6 * SUBLANE_WIDTH + 0.02)[0], a)


class ShuffleTests(unittest.TestCase):
    def moving_rider(self, speed, **switches):
        """A rider rolling at ``speed`` on SE_in asked to change one sublane at once;
        returns (sideways step, distance rolled, speed) of every tick."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, **switches)
        lanes = sim.roads["SE_in"]["num_lanes"]
        sim._create_vehicle("SE", "through", "motorbike", lanes // 2, 30)
        bike = sim.vehicles[-1]
        bike.position, bike.speed, bike.desired = 30.0, speed, speed
        start = bike.current_lateral_shift
        bike.start_lateral_shift = start
        bike.target_lateral_shift = start + SUBLANE_WIDTH
        bike.lane_change_from = bike.lane
        bike.lane_change_progress = 0.0
        bike.lateral_duration = 0.6
        steps = []
        for _ in range(20):
            position, shift = bike.position, bike.current_lateral_shift
            sim.step(1)
            if bike not in sim.vehicles:
                break
            steps.append((abs(bike.current_lateral_shift - shift), bike.position - position, bike.speed))
        return steps

    def test_with_the_switch_a_moving_rider_stays_inside_the_cone(self):
        for speed in (0.5, 1.0, 2.0):
            steps = self.moving_rider(speed, moto_shuffle_standing_only=True)
            self.assertGreater(sum(s[0] for s in steps), 0.2)           # it does change sublane
            for sideways, rolled, v in steps:
                self.assertLessEqual(sideways, MOTO_HEADING_SLOPE * rolled + 1e-9, (speed, steps[:3]))

    def test_the_default_keeps_the_old_shuffle(self):
        # Default (moto_shuffle_standing_only False, curve_kinematics_fix True): the shuffle
        # is added at every speed, so a moving rider slides outside the 30 deg cone, up to
        # 47 deg at 1 m/s, atan(tan 30 deg + 0.5 / v) as in field data of slow riders.
        steps = self.moving_rider(1.0)
        self.assertTrue(any(s[0] > MOTO_HEADING_SLOPE * s[1] + 0.05 for s in steps), steps[:3])
        angles = [math.degrees(math.atan2(s[0], s[1])) for s in steps if s[1] > 0.01]
        self.assertGreater(max(angles), 40.0)
        self.assertLess(max(angles), 50.0)
        self.assertGreater(MOTO_SHUFFLE_SPEED * DT, 0.0)
        # The only thing the switch changes is that term: with it a moving rider keeps to 30.
        for sideways, rolled, _ in self.moving_rider(1.0, moto_shuffle_standing_only=True):
            self.assertLessEqual(sideways, MOTO_HEADING_SLOPE * rolled + 1e-9)

    def test_a_standing_rider_still_walks_the_bike_sideways(self):
        for standing_only in (True, False):
            sim, bike = _standing_merger("motorbike")
            sim.moto_shuffle_standing_only = standing_only
            walked, used = 0.0, False
            for _ in range(60):
                position, shift = bike.position, bike.current_lateral_shift
                sim.step(1)
                if bike not in sim.vehicles:
                    break
                step = abs(bike.current_lateral_shift - shift)
                rolled = max(0.0, bike.position - position)
                self.assertLessEqual(step, MOTO_HEADING_SLOPE * rolled + MOTO_SHUFFLE_SPEED * DT + 1e-9)
                used = used or step > MOTO_HEADING_SLOPE * rolled + 1e-9
                walked += step
            self.assertGreater(walked, 0.0, standing_only)
            self.assertTrue(used, standing_only)     # the shuffle term is what moved it

    def test_the_threshold_is_below_a_crawl(self):
        self.assertLess(MOTO_SHUFFLE_MAX_SPEED, 0.5)
        self.assertGreater(MOTO_SHUFFLE_MAX_SPEED * DT, 0.0)


def trace(**switches):
    """Seed 1, 700 ticks of the simulator with ``switches``: for every vehicle on a connector, the
    distance moved and DT * speed of the U-turners and the heading of the riders relative to the path."""
    sim = LeVanLuongSimulator(seed=1, **switches)
    prev, steps, heading = {}, [], []
    for _ in range(700):
        sim.step()
        cur = {}
        for v in sim.vehicles:
            road, progress = sim._road_state(v)
            pose = sim._geometry_roads[road].pose(progress, v.current_lateral_shift)
            cur[v.creation_id] = (road, pose.x, pose.y, v.speed, v.current_lateral_shift)
            old = prev.get(v.creation_id)
            if (old is None or not road.startswith(v.arm) or road.endswith(("_in", "_out"))
                    or old[0] != road):
                continue
            moved = math.hypot(pose.x - old[1], pose.y - old[2])
            if moved < 0.05:
                continue
            # A sideways step inside the 30 deg cone adds up to 15 % to the distance rolled.
            sideways = abs(v.current_lateral_shift - old[4]) > 1e-6
            if v.maneuver == "uturn" and moved / DT > 1.0 and not sideways:
                steps.append((moved, DT * max(0.1, 0.5 * (old[3] + v.speed))))
            if v.kind == "motorbike" and min(old[3], v.speed) >= 0.5:
                rel = math.atan2(pose.y - old[2], pose.x - old[1]) - math.atan2(pose.ty, pose.tx)
                heading.append(abs(math.degrees((rel + math.pi) % (2 * math.pi) - math.pi)))
        prev = cur
    return steps, heading


class TraceTests(unittest.TestCase):
    """The kinematics trace in miniature: seed 1, 700 ticks, connectors of the default simulator."""

    @classmethod
    def setUpClass(cls):
        cls.steps, cls.default_heading = trace()
        # Only a standing rider shuffles: the heading of moving riders stays in the cone.
        cls.heading = trace(moto_shuffle_standing_only=True)[1]

    def test_u_turners_do_not_outrun_their_speed(self):
        self.assertGreater(len(self.steps), 50)
        # At most 6 % too far. A slow vehicle where the scale of its path changes fastest may
        # exceed that by up to 3 cm in a step (22/12/2026: 0.265 m instead of 0.243 m).
        for moved, rolled in self.steps:
            self.assertLessEqual(moved, max(1.06 * rolled, rolled + 0.03))

    def test_with_the_switch_moving_riders_stay_near_their_path(self):
        self.assertGreater(len(self.heading), 1000)
        # The cone is 30 deg; the turn of the path inside the tick and the scale at the new
        # shift add a few (33.4 at worst here); the shuffle at every speed gave 53 deg.
        self.assertLessEqual(max(self.heading), 34.0)

    def test_by_default_slow_riders_turn_beyond_the_cone(self):
        # The speed-dependent cone of the shuffle (47 deg at 1 m/s): the default keeps it.
        self.assertGreater(len(self.default_heading), 1000)
        self.assertGreater(max(self.default_heading), max(self.heading))


if __name__ == "__main__":
    unittest.main()
