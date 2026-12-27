"""Lane changes that froze half-way and the right turns they blocked (28/11/2026)."""
import unittest

try:
    from python_simulation.python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator, turn_lane_bounds
except ImportError:  # flat layout
    from python_sim import DT, SUBLANE_WIDTH, LeVanLuongSimulator, turn_lane_bounds


def _centre(lane, occupied=1):
    return (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH


def _place(vehicle, position, lane, shift=None, speed=0.0):
    vehicle.position = position
    vehicle.lane = lane
    vehicle.speed = speed
    vehicle.current_lateral_shift = _centre(lane, vehicle.occupied) if shift is None else shift
    vehicle.start_lateral_shift = vehicle.current_lateral_shift
    vehicle.target_lateral_shift = vehicle.current_lateral_shift
    vehicle.lane_change_progress = 1.0
    vehicle.lane_change_from = -1


def _start_change(vehicle, from_lane, progress, shift):
    vehicle.lane_change_from = from_lane
    vehicle.start_lateral_shift = _centre(from_lane, vehicle.occupied)
    vehicle.current_lateral_shift = shift
    vehicle.lane_change_progress = progress


class TargetLaneLeaderTests(unittest.TestCase):
    def test_change_under_way_stops_behind_the_body_in_the_target_lane(self):
        """Seed 42000306 x1.1: a through motorbike whose change into the
        through corridor was held back by a motorbike standing ahead in that
        sublane rode on in the right-turn corridor, stopped beside it and
        stayed half-way across for the whole red.

        Gap seeking (28/11/2026) is off here: once the change is over the
        rider would otherwise move up beside the standing body, a new change
        this test is not about."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe", gap_seek=False)
        arm = "SE"   # red at the start (phase LVL)
        self.assertFalse(sim._arm_is_green(arm))
        lanes = sim.roads[f"{arm}_in"]["num_lanes"]
        first, _ = turn_lane_bounds(lanes, 1, "through")
        sim._create_vehicle(arm, "through", "motorbike", first, 30)
        ahead = sim.vehicles[-1]
        stop = sim._stop_position(ahead)
        _place(ahead, stop, first)
        sim._create_vehicle(arm, "through", "motorbike", first, 30)
        ego = sim.vehicles[-1]
        _place(ego, stop - 15.0, first, speed=8.0)
        # Frozen at 19 % of a change from the corridor sublane next to it.
        _start_change(ego, first - 1, 0.19, _centre(first - 1) + 0.1)
        ego.lateral_duration = 2.0
        pair = (ego.length + ahead.length) / 2
        for _ in range(int(12.0 / DT)):
            sim.step(1)
            # Never alongside the standing body (it would block the change).
            self.assertLessEqual(ego.position, ahead.position - pair + 1e-6)
        self.assertEqual(ego.lane_change_progress, 1.0)
        self.assertAlmostEqual(ego.current_lateral_shift, _centre(first), places=6)


class CorridorPassTests(unittest.TestCase):
    def _straddle(self):  # noqa: D401
        """A right-turning motorbike standing 1 m behind a through car that
        is stuck half-way out of the right-turn corridor at its red line
        (a motorbike beside the car keeps the change from finishing)."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe")
        arm = "SE"
        self.assertFalse(sim._arm_is_green(arm))
        lanes = sim.roads[f"{arm}_in"]["num_lanes"]
        first, _ = turn_lane_bounds(lanes, 2, "through")
        _, right_last = turn_lane_bounds(lanes, 1, "right")
        self.assertGreaterEqual(right_last, 1)
        sim._create_vehicle(arm, "through", "car", first, 30)
        car = sim.vehicles[-1]
        stop = sim._stop_position(car)
        _place(car, stop, first)
        target = _centre(first, 2)
        _start_change(car, first - 1, 0.3, target - 0.35)
        car.target_lateral_shift = target
        # A motorbike standing beside the car, 0.95 m from its target: the
        # car cannot finish the change while it stands there.
        sim._create_vehicle(arm, "through", "motorbike", first + 1, 30)
        beside = sim.vehicles[-1]
        _place(beside, stop, first + 1, shift=target + 0.95)
        sim._create_vehicle(arm, "right", "motorbike", right_last, 30)
        bike = sim.vehicles[-1]
        _place(bike, stop - (car.length + bike.length) / 2 - 1.0, right_last)
        return sim, car, bike

    def test_right_turner_passes_inside_its_corridor(self):
        sim, car, bike = self._straddle()
        start_lane = bike.lane
        passed = False
        for _ in range(int(15.0 / DT)):
            sim.step(1)
            self.assertFalse(sim._arm_is_green(car.arm))
            if bike not in sim.vehicles or bike.road != bike.in_road:
                passed = True
                break
        # The car is still half-way across: the right turner went round it.
        self.assertLess(car.lane_change_progress, 1.0)
        self.assertTrue(passed, "the right turner should have passed the straddling car")
        self.assertLess(bike.lane, start_lane)


class HeavyMergeRollTests(unittest.TestCase):
    def test_truck_stuck_beside_a_car_rolls_on_to_steer_over(self):
        """Seed 42000401 x1.3 fixed time: a through truck merging out of the
        left sublanes stood past its merge hold point; turning in place it
        swings its rear overhang into a car standing beside its tail, so the
        body guard put it back every tick and the hold point kept it from
        rolling. The approach locked for good (no deletion)."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe", heavy_ratio=0.1)
        arm = "NW"   # red at the start (phase LVL)
        self.assertFalse(sim._arm_is_green(arm))
        lanes = sim.roads[f"{arm}_in"]["num_lanes"]
        car_occ = sim._occupied["car"]
        heavy_occ = sim._occupied["heavy"]
        # (22/12/2026) Lane-width corridors (0.80 m sublanes): the heavy
        # through corridor of NW_in now ends where the car left corridor
        # starts, so cars at its first sublane overlapped the merging truck
        # from the first tick (an invalid scene: 54 unresolved contacts). The
        # cars queue at the innermost left sublane, 0.45 m beside the truck.
        car_lane = turn_lane_bounds(lanes, car_occ, "left")[1]
        car_shift = _centre(car_lane, car_occ)
        sim._create_vehicle(arm, "left", "car", car_lane, 30)
        lead = sim.vehicles[-1]
        stop = sim._stop_position(lead)
        cars = []
        for k in range(3):
            if k:
                sim._create_vehicle(arm, "left", "car", car_lane, 30)
            car = sim.vehicles[-1]
            _place(car, stop - 5.5 * k, car_lane, shift=car_shift)
            cars.append(car)
        tail = cars[-1]
        through_last = turn_lane_bounds(lanes, heavy_occ, "through")[1]
        truck_lane = through_last + 1
        sim._create_vehicle(arm, "through", "heavy", truck_lane, 30)
        truck = sim.vehicles[-1]
        self.assertEqual(truck.occupied, heavy_occ)
        self.assertGreater(truck.wheelbase, 0.0)
        self.assertLess(through_last, truck_lane)
        truck_shift = _centre(truck_lane + 1, heavy_occ) + 0.65 * (
            _centre(truck_lane, heavy_occ) - _centre(truck_lane + 1, heavy_occ))
        _place(truck, tail.position + 3.24, truck_lane, shift=truck_shift)
        truck.rear_axle = None
        truck.front_axle_s = float("nan")
        sim._commit_axles()
        _start_change(truck, truck_lane + 1, 0.35, truck_shift)
        truck.start_lateral_shift = _centre(truck_lane + 1, heavy_occ)
        truck.target_lateral_shift = _centre(truck_lane, heavy_occ)
        truck.lateral_duration = 2.3
        truck.merge_wait = 20.0
        start = truck.position
        for _ in range(int(10.0 / DT)):
            sim.step(1)
        self.assertEqual(sim.jam_removed, 0)
        self.assertEqual(sim.body_guard_unresolved, 0)
        self.assertGreater(truck.position, start + 1.0)

    def test_truck_still_unmerged_at_the_stop_line_goes_on_from_its_sublanes(self):
        """Seed 42000403 x1.3 max pressure: a through truck that rolled up to
        the stop line still in the right-turn sublanes stood there for
        664 s (it cannot steer standing, the stop line kept it from rolling)
        and the approach behind it locked. After 3 x MERGE_PATIENCE it now
        goes on from the sublanes it is in."""
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, mode="safe", heavy_ratio=0.1)
        arm = "SW"   # green at the start (phase LVL)
        self.assertTrue(sim._arm_is_green(arm))
        lanes = sim.roads[f"{arm}_in"]["num_lanes"]
        self.assertGreater(turn_lane_bounds(lanes, 3, "through")[0], 0)
        sim._create_vehicle(arm, "through", "heavy", 0, 30)
        truck = sim.vehicles[-1]
        stop = sim._stop_position(truck)
        _place(truck, stop - 0.5, 0)
        truck.rear_axle = None
        truck.front_axle_s = float("nan")
        sim._commit_axles()
        self.assertNotEqual(sim._route_target_lane(truck), truck.lane)
        truck.merge_wait = 30.0
        sim.step(1)
        self.assertIn(truck.creation_id, sim._merge_given_up)
        self.assertEqual(sim._route_target_lane(truck), truck.lane)
        for _ in range(int(20.0 / DT)):
            sim.step(1)
            if truck not in sim.vehicles or truck.road != truck.in_road:
                break
        self.assertTrue(truck not in sim.vehicles or truck.road != truck.in_road)
        self.assertEqual(sim.jam_removed, 0)


if __name__ == "__main__":
    unittest.main()
