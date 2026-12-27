"""Standstill clock by displacement and knot escape (28/11/2026)."""
import math
import unittest

try:
    from python_simulation.python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator, turn_lane_bounds
except ImportError:  # flat layout
    from python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator, turn_lane_bounds


def _put_on_connector(sim, vehicle, progress):
    vehicle.road = vehicle.conn_road
    vehicle.position = vehicle.approach_end + progress
    vehicle.speed = 0.0
    vehicle.lane_change_progress = 1.0


class StandstillClockTests(unittest.TestCase):
    def _sim_with_bike(self, **kw):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe", **kw)
        lo, hi = turn_lane_bounds(sim.roads["SW_in"]["num_lanes"], 1, "through")
        sim._create_vehicle("SW", "through", "motorbike", (lo + hi) // 2, 30)
        bike = sim.vehicles[-1]
        _put_on_connector(sim, bike, 10.0)
        return sim, bike

    def test_creeping_counts_as_standing(self):
        """A body that the guards put back each tick (reported speed > 0,
        a few cm of progress) stands still all the same (1624, seed 42000406)."""
        sim, bike = self._sim_with_bike()
        bike.speed = 0.4
        sim._update_standstill()
        for _ in range(25):
            bike.position += 0.01
            sim._update_standstill()
        self.assertAlmostEqual(bike.junction_standstill, 25 * DT, places=6)
        bike.position += 0.5
        sim._update_standstill()
        self.assertEqual(bike.junction_standstill, 0.0)

    def test_jam_timeout_reads_the_displacement_clock(self):
        sim, bike = self._sim_with_bike(jam_timeout=1.0)
        bike.speed = 0.4
        sim._update_standstill()
        for _ in range(int(1.0 / DT) + 2):
            sim._update_standstill()
        self.assertEqual(sim.jam_removed, 1)
        self.assertNotIn(bike, sim.vehicles)
        self.assertEqual(sim.removed_this_tick.get(bike.creation_id), "jam_timeout")


class KnotEscapeTests(unittest.TestCase):
    def _nose_to_nose(self, blocker_speed=0.0):
        """A through motorbike with a standing left-turning motorbike across
        its path about 0.1 m in front of its nose."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe")
        lo, hi = turn_lane_bounds(sim.roads["SW_in"]["num_lanes"], 1, "through")
        sim._create_vehicle("SW", "through", "motorbike", (lo + hi) // 2, 30)
        bike = sim.vehicles[-1]
        left_lo, _ = turn_lane_bounds(sim.roads["SE_in"]["num_lanes"], 1, "left")
        sim._create_vehicle("SE", "left", "motorbike", left_lo, 30)
        other = sim.vehicles[-1]
        # Where the two sublane paths cross (path coordinates on each).
        ra = sim._geometry_roads[bike.conn_road]
        rb = sim._geometry_roads[other.conn_road]
        best = None
        for i in range(int(ra.length / 0.2)):
            pa = ra.pose(i * 0.2, bike.current_lateral_shift)
            for j in range(int(rb.length / 0.2)):
                pb = rb.pose(j * 0.2, other.current_lateral_shift)
                d = math.hypot(pa.x - pb.x, pa.y - pb.y)
                if best is None or d < best[0]:
                    best = (d, i * 0.2, j * 0.2)
        self.assertLess(best[0], 0.2)
        # The left turner stands with its rear part over the crossing (as
        # 1540 in front of 1524, seed 42000406); the bike's nose is 0.15 m
        # short of the left turner's flank.
        # (22/12/2026) At 0.80 m sublanes the escape may offset at most one
        # sublane (0.70 m in 0.175 m steps); with the centre 0.75 m past the
        # crossing (rear 0.20 m over it, the 1.05 m layout) no offset within
        # one sublane gets past, so the test of the moving blocker below
        # passed vacuously. The rear end now reaches 5 cm over the crossing.
        _put_on_connector(sim, other, best[2] + other.length / 2.0 - 0.05)
        # Bring the bike up until its body would touch, then 0.1 m back.
        polys = [(other, sim._body_polygons(other))]
        progress = best[1] - 4.0
        _put_on_connector(sim, bike, progress)
        while not sim._free_advance(bike, bike.current_lateral_shift, polys, 0.0, 0.0)[1]:
            progress += 0.05
            _put_on_connector(sim, bike, progress)
        _put_on_connector(sim, bike, progress - 0.1)
        other.speed = blocker_speed
        bike.junction_standstill = sim.knot_after
        sim._still_ref = {v.creation_id: (v.road, v.position, v.current_lateral_shift)
                          for v in sim.vehicles}
        return sim, bike, other

    def test_bike_sidesteps_a_standing_body_across_its_path(self):
        sim, bike, other = self._nose_to_nose()
        start = bike.current_lateral_shift
        sim._escape_knots()
        self.assertEqual(sim.knot_escapes, 1)
        self.assertNotAlmostEqual(bike.target_lateral_shift, start, places=3)
        self.assertLessEqual(abs(bike.target_lateral_shift - start), SUBLANE_WIDTH + 1e-9)
        self.assertLess(bike.lane_change_progress, 1.0)

    def test_no_escape_from_a_moving_body_or_before_the_wait(self):
        sim, bike, other = self._nose_to_nose(blocker_speed=1.0)
        sim._escape_knots()
        self.assertEqual(sim.knot_escapes, 0)
        sim, bike, other = self._nose_to_nose()
        bike.junction_standstill = sim.knot_after - DT
        sim._escape_knots()
        self.assertEqual(sim.knot_escapes, 0)

    def test_knot_after_zero_disables_it(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe", knot_after=0)
        self.assertEqual(sim.knot_after, 0.0)
        with self.assertRaises(ValueError):
            LeVanLuongSimulator(seed=1, flow_per_approach=0, knot_after=-1)


if __name__ == "__main__":
    unittest.main()
