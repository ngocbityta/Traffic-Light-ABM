import unittest

from python_simulation.junction_negotiation import Agent, JunctionNegotiator, ZoneMap
from test_junction_negotiation import line
from python_simulation.python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator
from python_simulation.vehicle_geometry import vehicles_overlap


class LeftTurnGroupTests(unittest.TestCase):
    def setUp(self):
        self.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, green_lvl=100)

    def place(self, arm, turn, kind, lane, front):
        self.sim._create_vehicle(arm, turn, kind, 9, 30)
        vehicle = self.sim.vehicles[-1]
        vehicle.position = vehicle.approach_end + front - vehicle.length / 2
        vehicle.road = vehicle.conn_road if vehicle.position > vehicle.approach_end else vehicle.in_road
        vehicle.speed = 0.0
        vehicle.time_since_lane_change = 10.0
        vehicle.lane = lane
        shift = (lane + (vehicle.occupied - 1) / 2) * SUBLANE_WIDTH
        vehicle.current_lateral_shift = vehicle.target_lateral_shift = vehicle.start_lateral_shift = shift
        return vehicle

    def test_queue_forms_a_row_then_departs_from_the_exposed_side(self):
        bikes = [self.place("NE", "left", "motorbike", 9, front)
                 for front in (23.5, 20.4, 17.3)]       # before the edge of the stream
        for i in range(8):           # a moving column: nobody waits for one that stands
            self.place("SW", "through", "car", 5, 23.0 - 9.0 * i)
            self.sim.vehicles[-1].speed = 7.0
        self.sim.step(35)
        row = sorted(bikes, key=lambda b: b.current_lateral_shift)
        for a, b in zip(row, row[1:]):
            self.assertGreater(b.current_lateral_shift - a.current_lateral_shift,
                               a.half_width + b.half_width)
        self.assertLess(max(b.position for b in bikes) - min(b.position for b in bikes), 0.6)
        self.assertTrue(all(b.speed < 0.1 for b in bikes))

        # On NE_SE the opposing SW_NE stream meets the low-shift side first.
        # The rider on that side arrived last in the original single file.
        self.assertIs(row[0], bikes[-1])
        starts = {}
        while self.sim.cycle < 220 and any(b.road == b.conn_road for b in bikes):
            self.sim.step(1)
            for b in bikes:
                if b.speed > 0.1:
                    starts.setdefault(b.creation_id, self.sim.cycle * DT)
            for a, b in zip(row, row[1:]):
                self.assertFalse(vehicles_overlap(self.sim._route_pose(a, a.position),
                                                  self.sim._route_pose(b, b.position),
                                                  a.kind, b.kind))
        first, second, third = (starts[b.creation_id] for b in row)
        # Since 22/12/2026 they judge the whole stream at its edge and cross abreast.
        self.assertLessEqual(first, second)
        self.assertLessEqual(second, third)
        self.assertLess(third - first, 1.0)
        self.assertTrue(all(b.road == b.out_road for b in bikes))
        self.assertEqual(self.sim.jam_removed, 0)

    def test_occupied_pockets_and_intervening_bodies_prevent_weaving(self):
        self.place("NE", "left", "motorbike", 4, 22.0)
        follower = self.place("NE", "left", "motorbike", 4, 19.0)
        for lane in (3, 5):
            self.place("NE", "left", "motorbike", lane, 19.0)
        self.sim.step(1)
        self.assertEqual(follower.lane, 4)
        self.assertEqual(follower.lane_change_progress, 1.0)

    def test_car_uses_a_pocket_wide_enough_for_its_body(self):
        # Two 3-sublane cars need 6 sublanes side-by-side (kept at 5 globally
        # so opposing SE_SW / NW_NE left-turn rows stay conflict-free).
        self.sim._negotiation.negotiator.p.left_row_width = 6
        self.place("NE", "left", "car", 9, 19.0)
        follower = self.place("NE", "left", "car", 9, 13.0)
        self.sim.step(1)
        self.assertGreaterEqual(abs(follower.lane - 9), follower.occupied)
        self.assertLess(follower.lane_change_progress, 1.0)

    def test_stopped_approach_queue_uses_the_legal_width_at_red(self):
        bikes = []
        for distance in (0, 3, 6):
            self.sim._create_vehicle("SE", "left", "motorbike", 14, 30)
            bike = self.sim.vehicles[-1]
            bike.position = self.sim._stop_position(bike) - distance
            bike.speed = 0.0
            bike.time_since_lane_change = 10.0
            bikes.append(bike)
        self.sim.step(35)
        self.assertEqual({b.lane for b in bikes}, {13, 14, 15})
        for b in bikes:
            self.assertEqual(b.road, b.in_road)
            self.assertAlmostEqual(b.position, self.sim._stop_position(b), delta=0.2)


class GroupReactionTests(unittest.TestCase):
    def test_wide_row_observes_the_starter_and_rechecks_a_closing_gap(self):
        # Equal front positions on five parallel paths. Vehicle IDs and input
        # order deliberately run opposite to the direction of the through car.
        paths = {"N_S": line((0, 20), (0, -20))}
        row = []
        for i in range(5):
            movement = f"S_W@{i}"
            paths[movement] = line((10, i * SUBLANE_WIDTH), (-10, i * SUBLANE_WIDTH))
            row.append(Agent(str(i), movement, "S", "left", 8.6, 1.9, 0,
                             2, 3, 6, 0.5, 10, True, True, True,
                             connector_shift=i * SUBLANE_WIDTH))
        negotiator = JunctionNegotiator(ZoneMap(paths.__getitem__))
        foe = Agent("foe", "N_S", "N", "through", 21, 7, 0, 2, 3, 6,
                    0.5, 10, False, True, True)
        stop, _ = negotiator.decide(row + [foe])
        self.assertTrue(all(stop[g.vid][0] < 10 for g in row))
        _, commits = negotiator.decide(row, now=DT)
        self.assertEqual(commits, {row[-1].vid})
        # Permission alone does not make the adjacent riders move.
        _, commits = negotiator.decide(row, now=2 * DT)
        self.assertFalse(commits)
        row[-1].front += 0.25
        # A new crossing vehicle occupies the space the neighbours want.
        stop, commits = negotiator.decide(row + [foe], now=3 * DT)
        self.assertFalse(commits)
        self.assertTrue(all(stop[g.vid][0] < 10 for g in row[:-1]))
