"""Fixed plan split: 45/45 (30/11/2026), 43/47 without all-red since
01/12/2026; configurable."""
import unittest

from python_simulation.python_sim import (DT, FIXED_ALL_RED, FIXED_GREEN_HDT,
                                          FIXED_GREEN_LVL, LeVanLuongSimulator)
from python_simulation.sim_config import load_sim_config


class FixedSplitTests(unittest.TestCase):
    def test_default_plan_gives_hdt_more_green_without_all_red(self):
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertEqual((sim.green_lvl, sim.green_hdt, sim.all_red), (43.0, 47.0, 0.0))
        self.assertEqual((FIXED_GREEN_LVL, FIXED_GREEN_HDT, FIXED_ALL_RED), (43.0, 47.0, 0.0))
        self.assertEqual(load_sim_config()["all_red"], 0.0)
        # LVL: 39 s green + 4 s yellow; HDT green from 43 s: 43 s green +
        # 4 s yellow; next LVL from 90 s.
        self.assertEqual(sim._signal(1 + int(round(38.8 / DT))), ("LVL", None))
        self.assertEqual(sim._signal(1 + int(round(39.2 / DT))), ("none", "LVL"))
        self.assertEqual(sim._signal(1 + int(round(43.2 / DT))), ("HDT", None))
        self.assertEqual(sim._signal(1 + int(round(85.8 / DT))), ("HDT", None))
        self.assertEqual(sim._signal(1 + int(round(86.2 / DT))), ("none", "HDT"))
        self.assertEqual(sim._signal(1 + int(round(90.2 / DT))), ("LVL", None))

    def test_an_all_red_can_be_configured(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, **load_sim_config(config={"all_red": 3.0}))
        self.assertEqual(sim.all_red, 3.0)
        self.assertEqual(sim._signal(1 + int(round(43.2 / DT))), ("none", None))
        self.assertEqual(sim._signal(1 + int(round(46.2 / DT))), ("HDT", None))

    def test_the_old_plan_can_be_configured(self):
        config = load_sim_config(config={"green_lvl": 50.0, "green_hdt": 40.0,
                                         "all_red": 0.0})
        self.assertNotIn("green_lvl", load_sim_config())
        sim = LeVanLuongSimulator(flow_per_approach=0, **config)
        self.assertEqual((sim.green_lvl, sim.green_hdt, sim.all_red), (50.0, 40.0, 0.0))


if __name__ == "__main__":
    unittest.main()
