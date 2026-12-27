"""Riders fill the width instead of waiting in single file (28/11/2026).

- Approach queue (``gap_seek``): a slow or standing motorbike held by a slow
  leader moves one or two sublanes into clearly more free road ahead, only
  inside its route corridor.
- Left turners waiting in the junction (``left_row_width``): rows reach the
  configured number of sublanes from the inner edge of the connector and
  never leave that band.
"""
import unittest

from python_simulation.python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator
from python_simulation.vehicle_geometry import vehicles_overlap


def place_at_line(sim, arm, turn, kind, lane, back):
    """Standing approach vehicle whose stop point is ``back`` m ahead."""
    sim._create_vehicle(arm, turn, kind, lane, 30)
    v = sim.vehicles[-1]
    # (22/12/2026) Since 20/12 safe mode spreads a through request over the
    # through corridor (a car asked for 5 on SE_in got 6); the scenes here are
    # built sublane by sublane, so the requested sublane is pinned.
    v.lane = lane
    v.current_lateral_shift = v.start_lateral_shift = v.target_lateral_shift = (
        (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH)
    v.queue_stop_offset = 0.0
    v.position = sim._stop_position(v) - back
    v.speed = 0.0
    v.time_since_lane_change = 10.0
    return v


def place_in_junction(sim, arm, turn, kind, lane, front):
    sim._create_vehicle(arm, turn, kind, 9, 30)
    v = sim.vehicles[-1]
    v.position = v.approach_end + front - v.length / 2
    v.road = v.conn_road if v.position > v.approach_end else v.in_road
    v.speed = 0.0
    v.time_since_lane_change = 10.0
    v.lane = lane
    shift = (lane + (v.occupied - 1) / 2) * SUBLANE_WIDTH
    v.current_lateral_shift = v.target_lateral_shift = v.start_lateral_shift = shift
    return v


def lanes_of(v):
    low = int(round(v.current_lateral_shift / SUBLANE_WIDTH - (v.occupied - 1) / 2))
    return set(range(low, low + v.occupied))


def front(v):
    return v.position + v.length / 2


class GapSeekTests(unittest.TestCase):
    def test_standing_rider_moves_up_beside_its_leader_at_red(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        self.assertFalse(sim._arm_is_green("SE"))
        leader = place_at_line(sim, "SE", "through", "motorbike", 5, 0.0)
        rider = place_at_line(sim, "SE", "through", "motorbike", 5, 2.2)
        sim.step(25)
        self.assertIn(rider.lane, (4, 6))
        self.assertEqual(rider.lane_change_progress, 1.0)
        self.assertLess(abs(front(leader) - front(rider)), 0.6)
        self.assertGreaterEqual(sim.gap_seek_moves, 1)

    def test_without_gap_seek_the_rider_stays_in_single_file(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, gap_seek=False)
        leader = place_at_line(sim, "SE", "through", "motorbike", 5, 0.0)
        rider = place_at_line(sim, "SE", "through", "motorbike", 5, 2.2)
        sim.step(25)
        self.assertEqual(rider.lane, 5)
        self.assertAlmostEqual(front(leader) - front(rider), 2.2, delta=0.1)
        self.assertEqual(sim.gap_seek_moves, 0)

    def test_rider_never_seeks_into_the_right_turn_corridor(self):
        # Sublane 3 is the curb-side edge of the through corridor (12
        # sublanes); 2 belongs to the right turns. Sublane 4 is taken.
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        place_at_line(sim, "SE", "through", "motorbike", 3, 0.0)
        rider = place_at_line(sim, "SE", "through", "motorbike", 3, 2.2)
        place_at_line(sim, "SE", "through", "motorbike", 4, 0.0)
        place_at_line(sim, "SE", "through", "motorbike", 4, 2.2)
        for _ in range(25):
            sim.step(1)
            self.assertGreaterEqual(min(lanes_of(rider)), 3)
        self.assertEqual(rider.lane, 3)

    def test_cars_do_not_seek(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        place_at_line(sim, "SE", "through", "car", 5, 0.0)
        car = place_at_line(sim, "SE", "through", "car", 5, 5.5)
        sim.step(25)
        self.assertEqual(car.lane, 5)
        self.assertEqual(sim.gap_seek_moves, 0)


class SwitchTests(unittest.TestCase):
    def test_switches_default_on_and_saved_policies_keep_the_old_rules(self):
        from python_simulation.sim_config import load_sim_config
        names = ("gap_seek", "left_rows", "through_rows")
        self.assertTrue(all(load_sim_config()[name] for name in names))
        old = load_sim_config(config={"training_config": {"simulation_config": {}}})
        self.assertTrue(all(old[name] is False for name in names))
        sim = LeVanLuongSimulator(flow_per_approach=0, gap_seek=False,
                                  left_rows=False, through_rows=False)
        p = sim._negotiation.negotiator.p
        self.assertEqual((sim.gap_seek, p.left_row_width, p.through_rows), (False, 0, False))
        default = LeVanLuongSimulator(flow_per_approach=0)
        p = default._negotiation.negotiator.p
        self.assertEqual((default.gap_seek, p.left_row_width, p.through_rows), (True, 5, True))
        with self.assertRaises(ValueError):
            LeVanLuongSimulator(gap_seek="yes")


class LeftTurnRowTests(unittest.TestCase):
    def run_column(self, width):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, green_lvl=100,
                                  negotiation_params={"left_row_width": width})
        bikes = [place_in_junction(sim, "NE", "left", "motorbike", 8, f)
                 for f in (22.0, 19.8, 17.6, 15.4, 13.2, 11.0, 8.8)]
        # A dense opposing through stream holds them for several seconds.
        for lane in (3, 6, 9):
            for i in range(12):
                place_in_junction(sim, "SW", "through", "car", lane,
                                  23.0 - 5.7 * i - (lane % 2) * 2.0)
        widths, low = [], 99
        for _ in range(100):
            sim.step(1)
            waiting = [b for b in bikes if b.road == b.conn_road]
            if waiting:
                top = max(front(b) for b in waiting)
                row = set()
                for b in waiting:
                    low = min(low, min(lanes_of(b)))
                    if front(b) >= top - 3.0:
                        row |= lanes_of(b)
                widths.append(len(row))
            for i, a in enumerate(bikes):
                for b in bikes[i + 1:]:
                    if a.road == b.road:
                        self.assertFalse(vehicles_overlap(
                            sim._route_pose(a, a.position), sim._route_pose(b, b.position),
                            a.kind, b.kind))
        while sim.cycle < 900 and any(b.road != b.out_road for b in bikes):
            sim.step(1)
        self.assertTrue(all(b.road == b.out_road for b in bikes))
        self.assertEqual(sim.jam_removed, 0)
        return max(widths), low, sim

    def test_column_spreads_into_a_row_of_five_inside_the_band(self):
        widest, low, sim = self.run_column(5)
        self.assertEqual(widest, 5)
        # NE_SE has 12 sublanes: the band is sublanes 7..11.
        self.assertEqual(sim.roads["NE_SE"]["num_lanes"], 12)
        self.assertGreaterEqual(low, 7)
        self.assertGreater(sim._negotiation.row_moves, 0)

    def test_width_zero_keeps_the_previous_rule(self):
        _, _, sim = self.run_column(0)
        self.assertEqual(sim._negotiation.row_moves, 0)

    def test_rows_of_opposing_left_turns_never_meet_with_width_five(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)
        adapter = sim._negotiation
        half = 0.35 + adapter.sweep_moto
        width = adapter.negotiator.p.left_row_width
        for a, b in (("NE_SE", "SW_NW"), ("SE_SW", "NW_NE")):
            na, nb = sim.roads[a]["num_lanes"], sim.roads[b]["num_lanes"]
            for la in range(na - width, na):
                for lb in range(nb - width, nb):
                    band_a = adapter._band_id(a, la * SUBLANE_WIDTH, la * SUBLANE_WIDTH, half)
                    band_b = adapter._band_id(b, lb * SUBLANE_WIDTH, lb * SUBLANE_WIDTH, half)
                    self.assertEqual(adapter.zone_map.zones(band_a, band_b), (), (a, la, b, lb))


if __name__ == "__main__":
    unittest.main()
