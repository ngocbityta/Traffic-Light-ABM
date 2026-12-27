"""Box speed limits (17/12/2026): one for Le Van Luong, optionally one for Hoang Dao Thuy."""
import unittest

from python_simulation.python_sim import LeVanLuongSimulator


class JunctionSpeedTests(unittest.TestCase):
    def test_default_is_one_limit(self):
        sim = LeVanLuongSimulator(seed=1)
        self.assertAlmostEqual(sim.junction_speed, 40.0 / 3.6)
        self.assertIsNone(sim.junction_speed_hdt)
        for arm in ("NE", "SW", "NW", "SE"):
            self.assertAlmostEqual(sim._box_speed(arm), 40.0 / 3.6)

    def test_hdt_limit_applies_to_nw_and_se_only(self):
        sim = LeVanLuongSimulator(seed=1, junction_speed_kmh=30.0, junction_speed_hdt_kmh=20.0)
        self.assertAlmostEqual(sim._box_speed("NE"), 30.0 / 3.6)
        self.assertAlmostEqual(sim._box_speed("SW"), 30.0 / 3.6)
        self.assertAlmostEqual(sim._box_speed("NW"), 20.0 / 3.6)
        self.assertAlmostEqual(sim._box_speed("SE"), 20.0 / 3.6)

    def test_invalid_hdt_limit_is_rejected(self):
        for bad in (0.0, -5.0, float("nan"), True, "20"):
            with self.assertRaises(ValueError):
                LeVanLuongSimulator(seed=1, junction_speed_hdt_kmh=bad)

    def test_hdt_limit_caps_crossing_speed(self):
        sim = LeVanLuongSimulator(seed=3, junction_speed_kmh=30.0, junction_speed_hdt_kmh=15.0)
        top = {"HDT": 0.0, "LVL": 0.0}
        for _ in range(1500):
            sim.step()
            for v in sim.vehicles:
                if v.approach_end + 2.0 <= v.position < v.connector_end:
                    axis = "HDT" if v.arm in ("NW", "SE") else "LVL"
                    top[axis] = max(top[axis], v.speed)
        self.assertLessEqual(top["HDT"], 15.0 / 3.6 + 0.3)
        self.assertGreater(top["LVL"], 15.0 / 3.6 + 0.3)


if __name__ == "__main__":
    unittest.main()
