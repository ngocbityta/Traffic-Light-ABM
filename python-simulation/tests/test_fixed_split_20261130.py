"""Fixed plan split (30/11/2026): 45/45 by default, configurable."""
import unittest

from python_simulation.python_sim import (DT, FIXED_GREEN_HDT, FIXED_GREEN_LVL,
                                          LeVanLuongSimulator)
from python_simulation.sim_config import load_sim_config


class FixedSplitTests(unittest.TestCase):
    def test_default_plan_is_even(self):
        sim = LeVanLuongSimulator(flow_per_approach=0)
        self.assertEqual((sim.green_lvl, sim.green_hdt), (45.0, 45.0))
        self.assertEqual((FIXED_GREEN_LVL, FIXED_GREEN_HDT), (45.0, 45.0))
        # 41 s green + 4 s yellow each, HDT green from 45 s.
        self.assertEqual(sim._signal(1 + int(round(40.8 / DT))), ("LVL", None))
        self.assertEqual(sim._signal(1 + int(round(41.2 / DT))), ("none", "LVL"))
        self.assertEqual(sim._signal(1 + int(round(45.2 / DT))), ("HDT", None))
        self.assertEqual(sim._signal(1 + int(round(86.2 / DT))), ("none", "HDT"))
        self.assertEqual(sim._signal(1 + int(round(90.2 / DT))), ("LVL", None))

    def test_the_old_plan_can_be_configured(self):
        config = load_sim_config(config={"green_lvl": 50.0, "green_hdt": 40.0})
        self.assertNotIn("green_lvl", load_sim_config())
        sim = LeVanLuongSimulator(flow_per_approach=0, **config)
        self.assertEqual((sim.green_lvl, sim.green_hdt), (50.0, 40.0))


if __name__ == "__main__":
    unittest.main()
