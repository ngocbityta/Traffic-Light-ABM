"""U-turning cars start two sublanes off the median and use the central pool
(06/12/2026).

Every arm now starts a car from sublane j = 2 counted from the median
(``UTURN_CAR_MIN_START``). The exit sublane e is drawn uniformly from the
central pool, so the connector is k = e - 2. There is no minimum turning
radius for the car (the old AASHTO P value belonged to a larger design
vehicle); motorbikes are unchanged.
"""
import unittest

from python_simulation.python_sim import (UTURN_CAR_MIN_START, LeVanLuongSimulator,
                                          uturn_car_exit_pool)

CAR, MOTO = 3, 1
N_OUT = {"NE": 12, "SE": 12, "SW": 12, "NW": 12}
CAR_OPTIONS = {"NE": [(3, 2, 1), (4, 2, 2), (5, 2, 3)],
               "SE": [(3, 2, 1), (4, 2, 2), (5, 2, 3)],
               "SW": [(3, 2, 1), (4, 2, 2), (5, 2, 3)],
               "NW": [(3, 2, 1), (4, 2, 2), (5, 2, 3)]}


class StartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)

    def tearDown(self):
        self.sim.vehicles.clear()

    def test_every_arm_starts_two_sublanes_off_the_median(self):
        self.assertEqual(UTURN_CAR_MIN_START,
                         {"NE": 2, "SE": 2, "SW": 2, "NW": 2})
        for arm in ("NE", "SE", "SW", "NW"):
            options = self.sim._uturn_options[arm, CAR]
            self.assertEqual([(o["e"], o["j"], o["k"]) for o in options],
                             CAR_OPTIONS[arm], arm)
            n_in = self.sim.roads[f"{arm}_in"]["num_lanes"]
            for o in options:
                self.assertEqual(o["road"], f"{arm}_{arm}_k{o['k']}")
                # Approach sublanes counted from the curb: the car takes the
                # 3rd and 4th from the median.
                self.assertEqual(o["lane"], n_in - CAR - 2)

    def test_car_has_no_minimum_turning_radius_and_uses_the_pool(self):
        self.assertNotIn("min_turn_radius", self.sim.vehicle_params["car"])
        for arm in ("NE", "SE", "SW", "NW"):
            options = self.sim._uturn_options[arm, CAR]
            self.assertEqual([o["e"] for o in options],
                             uturn_car_exit_pool(N_OUT[arm], CAR), arm)

    def test_motorbikes_are_unchanged(self):
        def key(arm, occ):
            return [(o["e"], o["j"], o["k"]) for o in self.sim._uturn_options[arm, occ]]
        for arm in ("NE", "SE", "SW", "NW"):
            self.assertEqual(key(arm, MOTO), [(e, 0, e) for e in range(4)], arm)

    def test_a_created_car_stands_on_its_start_sublane(self):
        sim = self.sim
        for arm in ("NE", "SE", "SW", "NW"):
            for o in sim._uturn_options[arm, CAR]:
                saved = sim._uturn_options[arm, CAR]
                sim._uturn_options[arm, CAR] = [o]
                try:
                    sim._create_vehicle(arm, "uturn", "car", 0, 40)
                finally:
                    sim._uturn_options[arm, CAR] = saved
                v = sim.vehicles[-1]
                self.assertEqual((v.lane, v.uturn_k, v.uturn_exit, v.conn_road),
                                 (o["lane"], o["k"], o["e"], o["road"]))


if __name__ == "__main__":
    unittest.main()
