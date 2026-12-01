import unittest

from python_simulation.safe_startup import SafeStartupScheduler, StartupVehicle
from python_simulation.python_sim import LeVanLuongSimulator, turn_lane_bounds


def v(identifier, lane, position, *, speed=0.0, occupied=1, length=4.5,
      lateral_shift=None, half_width=None, acceleration=2.0,
      standstill_gap=1.0, deceleration=3.0, signal_queued=True):
    return StartupVehicle(identifier, "R", lane, position, speed, 100.0,
                          False, occupied, length, lateral_shift, half_width,
                          acceleration, standstill_gap, deceleration,
                          signal_queued)


class ReactiveStartupTests(unittest.TestCase):
    def test_motorbike_uses_single_opening_while_car_waits_for_both(self):
        scheduler = SafeStartupScheduler(seed=7, reaction_delay=0.0,
                                         discharge_headway=0.8, reactive=True)
        bike = v("bike", 0, 90.0)
        car = v("car", 1, 90.0, occupied=2, length=4.5)
        # The bike and car use separate footprints. One leader blocks the bike
        # while two others block the car's two required sublanes.
        left = v("left", 0, 94.0, speed=2.0)
        right = v("right", 1, 94.0, speed=2.0)
        far = v("far", 2, 94.0, speed=2.0)
        released = scheduler.update(0.0, True, [bike, car, left, right, far])
        self.assertNotIn("bike", released)
        self.assertNotIn("car", released)

        left = v("left", 0, 101.0, speed=2.0)
        released = scheduler.update(0.2, True,
                                    [bike, car, left, right, far])
        self.assertIn("bike", released)
        self.assertNotIn("car", released)

        right = v("right", 1, 101.0, speed=2.0)
        released = scheduler.update(0.4, True, [bike, car, right, far])
        self.assertNotIn("car", released)
        far = v("far", 2, 101.0, speed=2.0)
        released = scheduler.update(0.6, True, [bike, car, right, far])
        self.assertIn("car", released)

    def test_reaction_delay_and_removed_blocker_are_live(self):
        scheduler = SafeStartupScheduler(seed=1, reaction_delay=0.6,
                                         reactive=True)
        follower = v("follower", 0, 90.0)
        leader = v("leader", 0, 94.0, speed=2.0)
        self.assertNotIn("follower", scheduler.update(0, True, [follower, leader]))
        # Once the leader has departed the snapshot, it cannot hold the queue.
        opening_time = 1.0
        released = scheduler.update(opening_time, True, [follower])
        expected_release = opening_time + scheduler._reaction("follower")
        self.assertGreater(expected_release, opening_time)
        self.assertEqual(scheduler.release_time("follower"), expected_release)
        self.assertNotIn("follower", released)
        released = scheduler.update(expected_release, True, [follower])
        self.assertIn("follower", released)
        self.assertTrue(scheduler.released("follower"))

    def test_opening_must_last_until_the_rider_reacts(self):
        scheduler = SafeStartupScheduler(seed=1, reaction_delay=1.0, reactive=True)
        rider = v("rider", 0, 90.0)
        blocker = v("blocker", 0, 94.0, speed=2.0)
        scheduler.update(0.0, True, [rider])
        delay = scheduler.release_time("rider")
        self.assertGreater(delay, 0.0)
        self.assertNotIn("rider", scheduler.update(delay / 2, True, [rider, blocker]))
        self.assertNotIn("rider", scheduler.update(delay, True, [rider]))
        self.assertIn("rider", scheduler.update(2 * delay, True, [rider]))

    def test_continuous_lateral_overlap_blocks_then_opens(self):
        scheduler = SafeStartupScheduler(seed=2, reaction_delay=0.0,
                                         discharge_headway=0.0, reactive=True)
        follower = v("follower", 0, 90.0, lateral_shift=0.0, half_width=0.35)
        # Nominally in lane 1, this body intrudes into lane 0 by 5 cm.
        leader = v("leader", 1, 94.0, speed=2.0,
                   lateral_shift=0.65, half_width=0.35)
        self.assertNotIn("follower", scheduler.update(0.0, True,
                                                       [follower, leader]))
        # Once its measured lateral body clears, the scheduler sees the opening
        # even though its nominal lane key is unchanged.
        leader = v("leader", 1, 94.0, speed=2.0,
                   lateral_shift=1.0, half_width=0.35)
        self.assertIn("follower", scheduler.update(0.2, True,
                                                   [follower, leader]))

    def test_discharge_headway_increases_required_open_space(self):
        follower = v("follower", 0, 90.0)
        # From rest at 2 m/s², a 1.4 m bumper gap permits a 0.1 s
        # launch but cannot cover a 0.8 s launch plus the standing gap.
        leader = v("leader", 0, 95.9, speed=2.0)
        short = SafeStartupScheduler(reaction_delay=0.0,
                                     discharge_headway=0.1, reactive=True)
        long = SafeStartupScheduler(reaction_delay=0.0,
                                    discharge_headway=0.8, reactive=True)
        self.assertIn("follower", short.update(0.0, True,
                                               [follower, leader]))
        self.assertNotIn("follower", long.update(0.0, True,
                                                 [follower, leader]))

    def test_configured_acceleration_changes_launch_clearance(self):
        # Keep the same 1.5 m bumper space and headway. The low-acceleration
        # rider can use the opening; the higher-acceleration launch needs more
        # room because it travels farther and needs more braking distance.
        leader = v("leader", 0, 96.0, speed=2.0)
        low_accel = v("low", 0, 90.0, acceleration=1.0)
        high_accel = v("high", 0, 90.0, acceleration=4.0)
        low = SafeStartupScheduler(reaction_delay=0.0,
                                   discharge_headway=0.8, reactive=True)
        high = SafeStartupScheduler(reaction_delay=0.0,
                                    discharge_headway=0.8, reactive=True)
        self.assertIn("low", low.update(0.0, True, [low_accel, leader]))
        self.assertNotIn("high", high.update(0.0, True, [high_accel, leader]))

    def test_signal_exempt_right_turn_is_not_delayed_but_still_blocks(self):
        scheduler = SafeStartupScheduler(reaction_delay=0.0,
                                         discharge_headway=0.8, reactive=True)
        follower = v("follower", 0, 90.0)
        right_turn = v("right-turn", 0, 94.0, signal_queued=False)

        released = scheduler.update(0.0, True, [follower, right_turn])
        self.assertIn("right-turn", released)
        self.assertIsNone(scheduler.release_time("right-turn"))
        self.assertNotIn("follower", released)

        right_turn = v("right-turn", 0, 101.0, signal_queued=False)
        released = scheduler.update(0.2, True, [follower, right_turn])
        self.assertIn("right-turn", released)
        self.assertIn("follower", released)

    def test_first_motion_is_separate_from_stop_line_crossing(self):
        sim = LeVanLuongSimulator(seed=1, flow_per_approach=0.0,
                                  green_lvl=50, green_hdt=40, all_red=3)
        sim.reactive_startup = True
        for scheduler in sim._startup_schedulers.values():
            scheduler.reaction_delay = 0.0
        lane = turn_lane_bounds(sim.roads["SE_in"]["num_lanes"], 1,
                                "through")[0]
        sim._create_vehicle("SE", "through", False, lane, 40)
        vehicle = sim.vehicles[0]
        stop = sim._stop_position(vehicle)
        vehicle.position = stop - 8.0
        vehicle.speed = 0.0
        sim.cycle = 265
        sim.phase = "none"

        sim.step(1)
        self.assertGreater(vehicle.position, stop - 8.0)
        self.assertLess(vehicle.position, vehicle.approach_end)
        self.assertEqual(sim.stopline_crossings["SE"], 0)


if __name__ == "__main__":
    unittest.main()
