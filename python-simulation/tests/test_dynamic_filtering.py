"""Safe-mode motorcycle oblique gap following on approach roads."""
import unittest

from python_simulation.python_sim import LeVanLuongSimulator, SUBLANE_WIDTH
from python_simulation.vehicle_geometry import LATERAL_CLEARANCE


class DynamicFilteringTests(unittest.TestCase):
    def _scene(self, enabled=True, outlet=False, moving_edge=False):
        sim = LeVanLuongSimulator(seed=41, flow_per_approach=0,
                                  mode="safe", dynamic_filtering=enabled)
        arm, road = "SE", "SE_in"
        lane_count = sim.roads[road]["num_lanes"]
        first = lane_count // 4
        lo, hi = sim._corridor(road, "motorbike", 1, "through")
        assert lo <= first - 1 and first + 2 <= hi, (lo, hi, first)
        # Ego in its legal through corridor. Two vehicles bound an oblique
        # opening at the same longitudinal station, with an asymmetric gap.
        specs = [(first, 40.0, 8.0), (first-1, 41.0, 8.0),
                 (first+2, 41.0, 8.0)]
        if outlet:
            specs.append((first, 43.0, 0.0))
        for lane, position, speed in specs:
            sim._create_vehicle(arm, "through", "motorbike", lane, 40)
            v = sim.vehicles[-1]
            # (22/12/2026) Since 20/12 a through request is spread over the
            # through corridor in safe mode (requested 4 -> 5 on SE_in); the
            # scene pins the sublanes it was built for (all in the corridor).
            v.lane = lane
            v.position, v.speed, v.road = position, speed, road
            v.current_lateral_shift = v.start_lateral_shift = v.target_lateral_shift = lane * SUBLANE_WIDTH
            v.lane_change_progress = 1.0
        ego = sim.vehicles[0]
        ego.time_since_lane_change = 5.0
        if moving_edge:
            edge = sim.vehicles[2]
            edge.start_lateral_shift = edge.current_lateral_shift
            edge.target_lateral_shift = (first + 1) * SUBLANE_WIDTH
            edge.lane_change_progress = 0.0
            edge.lateral_duration = 0.4
        return sim, ego

    def _exit_seam_scene(self, returning):
        """Build the same seam positions with an illegal return or legal path."""
        sim = LeVanLuongSimulator(seed=73, flow_per_approach=0,
                                  mode="safe", dynamic_filtering=True)
        sim._create_vehicle("NE", "through", "heavy", 3, 30)
        truck = sim.vehicles[-1]
        sim._create_vehicle("NE", "through", "motorbike", 3, 30)
        rider = sim.vehicles[-1]
        truck.road = truck.conn_road
        truck.position = truck.connector_end - 2.0
        truck.speed = 4.0
        _, projected_shift = sim._continuous_seam_pose(
            truck.conn_road, truck.out_road, truck.current_lateral_shift)
        rider.road = rider.out_road
        rider.position = rider.connector_end + 3.0
        rider.speed = 4.0
        if returning:
            rider.current_lateral_shift = -0.3  # projected just outside exit band
            rider.start_lateral_shift = rider.current_lateral_shift
            rider.target_lateral_shift = projected_shift
        else:
            rider.current_lateral_shift = projected_shift
            rider.start_lateral_shift = projected_shift
            rider.target_lateral_shift = projected_shift + 0.1
        rider.lane_change_progress = 0.5
        rider.lane_change_from = -1
        sim._road_index = {}
        sim._new_road_lanes(rider.out_road)
        sim._road_index[rider.out_road].add((
            rider.position - rider.connector_end, rider.creation_id, rider))
        return sim, truck, rider

    @staticmethod
    def _body_clearance(a, b):
        """Distance between axis aligned body envelopes in road coordinates."""
        dx = abs(a.position - b.position) - (a.length + b.length) / 2.0
        dy = abs(a.current_lateral_shift - b.current_lateral_shift) - (
            a.half_width + b.half_width)
        return (max(0.0, dx) ** 2 + max(0.0, dy) ** 2) ** 0.5

    def test_paired_opening_produces_repeatable_partial_offset(self):
        outcomes = []
        for _ in range(2):
            sim, ego = self._scene()
            sim.step(1)
            outcomes.append((ego.lane, ego.target_lateral_shift,
                             ego.lane_change_progress, ego.current_lateral_shift,
                             ego.lateral_duration))
        self.assertEqual(outcomes[0], outcomes[1])
        lane, target, progress, actual, duration = outcomes[0]
        self.assertEqual(lane, sim.roads["SE_in"]["num_lanes"] // 4)
        self.assertNotEqual(target, ego.lane * SUBLANE_WIDTH)
        self.assertGreater(progress, 0.0)
        self.assertGreater(actual, lane * SUBLANE_WIDTH)
        self.assertGreater(duration, 0.0)
        self.assertLess(duration, 2.0)

    def test_open_gap_passes_both_slow_leaders_with_clearance(self):
        sim, ego = self._scene()
        ego.speed = 10.0
        flanks = sim.vehicles[1:3]
        for leader in flanks:
            leader.speed = 5.0
        min_clearance = float("inf")
        passed = False
        for _ in range(8):
            sim.step(1)
            min_clearance = min(min_clearance,
                                *(self._body_clearance(ego, leader) for leader in flanks))
            passed = all(ego.position - ego.length / 2.0 >
                         leader.position + leader.length / 2.0 for leader in flanks)
            if passed:
                break
        self.assertTrue(passed, "rider should clear both slower flanking leaders")
        # At 0.80 m sublanes the nominal adjacent motorbike gap is 0.10 m.
        self.assertGreater(min_clearance, LATERAL_CLEARANCE)
        self.assertNotEqual(ego.current_lateral_shift, ego.lane * SUBLANE_WIDTH)

    def test_same_initial_gap_closing_boundary_defers_lateral_entry(self):
        sim, ego = self._scene(moving_edge=True)
        ego.speed = 10.0
        flanks = sim.vehicles[1:3]
        for leader in flanks:
            leader.speed = 5.0
        base = ego.lane * SUBLANE_WIDTH
        min_clearance = float("inf")
        # Initial positions match the open-gap run. The right boundary starts
        # moving inward, so the rider waits through the closing interval.
        for _ in range(3):
            sim.step(1)
            min_clearance = min(min_clearance,
                                *(self._body_clearance(ego, leader) for leader in flanks))
            self.assertAlmostEqual(ego.current_lateral_shift, base, places=6)
            self.assertAlmostEqual(ego.target_lateral_shift, base, places=6)
        # At 0.80 m sublanes the nominal adjacent motorbike gap is 0.10 m.
        self.assertGreater(min_clearance, LATERAL_CLEARANCE)

    def test_disabled_flag_and_blocked_outlet_keep_lane_centre(self):
        for enabled, outlet in ((False, False), (True, True)):
            sim, ego = self._scene(enabled=enabled, outlet=outlet)
            base = ego.lane * SUBLANE_WIDTH
            sim.step(1)
            self.assertEqual(ego.target_lateral_shift, base)
            self.assertEqual(ego.lane_change_progress, 1.0)

    def test_closing_flanker_aborts_partial_move_back_toward_lane_centre(self):
        sim, ego = self._scene()
        sim.step(1)
        self.assertGreater(ego.lane_change_progress, 0.0)
        # Once the right boundary closes into the gap, the next lane-choice
        # pass replans from the current partial pose toward the legal centre.
        ego.current_lateral_shift = ego.target_lateral_shift - 0.12
        ego.lane_change_progress = 0.35
        edge = sim.vehicles[2]
        edge.current_lateral_shift = ego.current_lateral_shift + 0.2
        edge.target_lateral_shift = edge.current_lateral_shift
        sim._neighbor_road_state[id(edge)] = (edge.road, edge.position)
        sim.step(1)
        self.assertLess(abs(ego.target_lateral_shift - ego.lane * SUBLANE_WIDTH), 0.05)
        self.assertGreaterEqual(ego.lane_change_progress, 0.0)

    def test_faster_flanking_vehicles_pulling_away_keep_rider_centered(self):
        sim, ego = self._scene()
        base = ego.lane * SUBLANE_WIDTH
        ego.speed = 8.0
        flanks = sim.vehicles[1:3]
        for leader in flanks:
            leader.position = ego.position + 5.0
            leader.speed = 10.0
        for _ in range(4):
            sim.step(1)
            self.assertAlmostEqual(ego.current_lateral_shift, base, places=6)
            self.assertAlmostEqual(ego.target_lateral_shift, base, places=6)
            self.assertFalse(ego.dynamic_lateral)

    def test_active_offset_recenters_before_stop_line_approach_limit(self):
        sim, ego = self._scene()
        base = ego.lane * SUBLANE_WIDTH
        ego.position = sim._stop_position(ego) - 34.0
        ego.speed = 5.0
        ego.dynamic_lateral = True
        ego.current_lateral_shift = base + 0.3
        ego.start_lateral_shift = ego.target_lateral_shift = ego.current_lateral_shift
        ego.lane_change_progress = 1.0
        sim.step(1)
        self.assertAlmostEqual(ego.target_lateral_shift, base, places=6)
        self.assertFalse(ego.dynamic_lateral)
        self.assertLess(ego.current_lateral_shift, base + 0.3)

    def test_exit_projection_follows_returning_rider_but_not_legal_parallel_body(self):
        returning_sim, truck, returning = self._exit_seam_scene(True)
        legal_sim, legal_truck, legal = self._exit_seam_scene(False)
        # Both controls share the exact truck and rider longitudinal positions;
        # the legal case changes only the rider's lateral trajectory.
        self.assertEqual(truck.position, legal_truck.position)
        self.assertEqual(returning.position, legal.position)
        found, exit_gap = returning_sim._exit_rejoining_leader(truck, 100.0)
        self.assertIs(found, returning)
        self.assertLess(exit_gap, 100.0)
        ignored, unchanged_gap = legal_sim._exit_rejoining_leader(legal_truck, 100.0)
        self.assertIsNone(ignored)
        self.assertEqual(unchanged_gap, 100.0)


if __name__ == "__main__":
    unittest.main()
