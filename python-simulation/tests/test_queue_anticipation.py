"""Trajectory checks for safe-mode motorcycle queue anticipation."""

import bisect
import unittest

from python_simulation.python_sim import DT, LeVanLuongSimulator


class QueueAnticipationTests(unittest.TestCase):
    @staticmethod
    def _scenario(enabled, *, queue_lane_offset=0, queue_speed=0.0):
        sim = LeVanLuongSimulator(seed=17, flow_per_approach=0,
                                  queue_anticipation=enabled,
                                  dynamic_filtering=False,
                                  reactive_startup=False)
        # NE is green at startup. Keep the three vehicles well upstream of
        # signal and junction control so this isolates ordinary car following.
        sim._create_vehicle("NE", "through", False, 5, 40)
        queue = sim.vehicles[-1]
        sim._create_vehicle("NE", "through", False,
                            5 + queue_lane_offset, 40)
        leader = sim.vehicles[-1]
        sim._create_vehicle("NE", "through", False, 5, 40)
        bike = sim.vehicles[-1]
        queue.position = queue.approach_end - 28.0
        leader.position = queue.position - 5.0
        bike.position = leader.position - 20.0
        queue.speed = queue_speed
        leader.speed = 9.0
        bike.speed = 10.0
        for vehicle in (bike, leader, queue):
            vehicle.time_since_lane_change = 20.0
        return sim, bike, leader, queue

    @staticmethod
    def _first_brake(sim, bike, limit=100):
        # The first deceleration above 1 m/s^2. (22/12/2026: any loss of speed
        # counted before; with the jam distance of the movement guard in the
        # car-following law both bikes ease off by 0.01 m/s in the first tick.)
        for tick in range(1, limit + 1):
            speed = bike.speed
            sim.step(1)
            if bike.speed < speed - 1.0 * DT:
                return tick * DT, speed, bike.speed
        return None

    def test_enabled_bike_brakes_earlier_for_stopped_queue(self):
        on, bike_on, _, _ = self._scenario(True)
        off, bike_off, _, _ = self._scenario(False)
        on_brake = self._first_brake(on, bike_on)
        off_brake = self._first_brake(off, bike_off)
        self.assertIsNotNone(on_brake)
        self.assertIsNotNone(off_brake)
        self.assertLess(on_brake[0], off_brake[0])
        self.assertLess(on_brake[2], on_brake[1])

    def test_adjacent_queue_does_not_change_trajectory(self):
        on, bike_on, _, _ = self._scenario(True, queue_lane_offset=3)
        off, bike_off, _, _ = self._scenario(False, queue_lane_offset=3)
        for _ in range(30):
            on.step(1)
            off.step(1)
            self.assertAlmostEqual(bike_on.position, bike_off.position, places=10)
            self.assertAlmostEqual(bike_on.speed, bike_off.speed, places=10)

    def test_switch_off_preserves_trajectory(self):
        on, bike_on, leader_on, queue_on = self._scenario(True, queue_speed=12.0)
        off, bike_off, leader_off, queue_off = self._scenario(False, queue_speed=12.0)
        initial_gap = (leader_on.position - bike_on.position -
                       (leader_on.length + bike_on.length) / 2.0)
        self.assertGreater(queue_on.speed, leader_on.speed)
        self.assertGreater(bike_on.speed, leader_on.speed)
        self.assertLess(initial_gap, bike_on.speed ** 2 /
                        (2.0 * bike_on.decel) + bike_on.speed * bike_on.headway)
        self.assertAlmostEqual(leader_on.speed, leader_off.speed)
        self.assertAlmostEqual(queue_on.speed, queue_off.speed)
        for _ in range(30):
            on.step(1)
            off.step(1)
            self.assertAlmostEqual(bike_on.position, bike_off.position, places=10)
            self.assertAlmostEqual(bike_on.speed, bike_off.speed, places=10)

    def test_queue_response_only_uses_same_approach_physical_leader(self):
        sim, bike, leader, queue = self._scenario(True)
        queue.current_lateral_shift += 4.0
        queue.merge_claim_shift = leader.current_lateral_shift
        road = "NE_in"
        lane_map = [[] for _ in range(sim.roads[road]["num_lanes"])]
        sim._neighbor_road_state = {
            id(vehicle): (road, vehicle.position) for vehicle in sim.vehicles}
        for vehicle in sim.vehicles:
            entry = (vehicle.position, vehicle.creation_id, vehicle)
            for sublane in sim._footprint(vehicle):
                bisect.insort(lane_map[sublane], entry)
        _, gap, _, _ = sim._neighbors(bike, bike.lane, {road: lane_map})
        baseline = sim._idm(bike, gap, leader.speed)
        same_approach = sim._queue_anticipation_acceleration(
            bike, leader, gap, 1.0, {road: lane_map}, road, True, baseline)
        self.assertEqual(same_approach, baseline)

        # A neighbor found on the approach index but known to have crossed
        # onto a connector is not an approach queue leader.
        sim._neighbor_road_state[id(queue)] = (queue.conn_road, 0.0)
        connector = sim._queue_anticipation_acceleration(
            bike, leader, gap, 1.0, {road: lane_map}, road, True, baseline)
        self.assertEqual(connector, baseline)


if __name__ == "__main__":
    unittest.main()
