"""U-turning cars at NE and SW start two sublanes off the median (06/12/2026).

The owner's choice: on the wide medians of NE and SW (about 7.8 m) a U-turning
car starts from sublane j = 2 counted from the median (``UTURN_CAR_MIN_START``)
instead of the smallest j its turning radius allows (before: 1, 0, 0, 0 for the
exits 2, 3, 4, 5). The exit sublane e is kept, so the connector is k = e - 2.
SE and NW (narrow medians, cars already from j = 1 or 2) and motorbikes are
unchanged.
"""
import unittest

from python_simulation.python_sim import UTURN_CAR_MIN_START, LeVanLuongSimulator

CAR, MOTO = 2, 1


class StartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = LeVanLuongSimulator(seed=1, flow_per_approach=0)

    def tearDown(self):
        self.sim.vehicles.clear()

    def test_cars_at_ne_and_sw_start_two_sublanes_off_the_median(self):
        self.assertEqual(UTURN_CAR_MIN_START, {"NE": 2, "SW": 2})
        for arm in ("NE", "SW"):
            options = self.sim._uturn_options[arm, CAR]
            self.assertEqual([(o["e"], o["j"], o["k"]) for o in options],
                             [(2, 2, 0), (3, 2, 1), (4, 2, 2), (5, 2, 3)], arm)
            n_in = self.sim.roads[f"{arm}_in"]["num_lanes"]
            for o in options:
                self.assertEqual(o["road"], f"{arm}_{arm}_k{o['k']}")
                # Approach sublanes counted from the curb: the car takes the
                # 3rd and 4th from the median.
                self.assertEqual(o["lane"], n_in - CAR - 2)

    def test_radius_still_allows_a_car(self):
        radius = self.sim.vehicle_params["car"]["min_turn_radius"]
        for arm in ("NE", "SW"):
            for o in self.sim._uturn_options[arm, CAR]:
                shift = (o["conn_lane"] + 0.5) * 1.05
                r = self.sim._path_min_radius(o["road"], shift)
                self.assertGreaterEqual(r, radius - 0.05, (arm, o))
                self.assertGreater(r, 7.0, (arm, o))

    def test_other_arms_and_motorbikes_are_unchanged(self):
        def key(arm, occ):
            return [(o["e"], o["j"], o["k"]) for o in self.sim._uturn_options[arm, occ]]
        self.assertEqual(key("SE", CAR), [(6, 2, 4)])
        self.assertEqual(key("NW", CAR), [(6, 2, 4), (7, 1, 6)])
        for arm in ("NE", "SE", "SW", "NW"):
            self.assertEqual(key(arm, MOTO), [(e, 0, e) for e in range(4)], arm)

    def test_a_created_car_stands_on_its_start_sublane(self):
        sim = self.sim
        for arm in ("NE", "SW"):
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
