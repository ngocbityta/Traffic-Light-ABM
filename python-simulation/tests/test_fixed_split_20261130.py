"""Fixed plan split: 45/45 (30/11/2026), 43/47 without all-red (01/12/2026),
47/43 two-phase (17/12/2026), and video-observed split-HDT plan (17/12/2026).
"""
import unittest

from python_simulation.python_sim import (DT, FIXED_ALL_RED, FIXED_GREEN_HDT,
                                          FIXED_GREEN_LVL, LeVanLuongSimulator)
from python_simulation.sim_config import load_sim_config


class FixedSplitTests(unittest.TestCase):
    def test_default_plan_is_video_split_hdt(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, yellow=4.0)
        self.assertEqual(sim.signal_plan, "split_hdt")
        # Cycle: LVL (55 + 4 = 59 s), then HDT:
        #   NW through 25 s + 4 s yellow (59..88)
        #   NW left/U-turn 45 s + 4 s yellow (59..108)
        #   SE through/left/U-turn 25 s + 4 s yellow starting at 59 + 29 = 88 (88..117)
        # t = 54.8 s: LVL green
        sim.cycle = 1 + int(round(54.8 / DT))
        self.assertEqual(sim._signal(), ("LVL", None))
        self.assertTrue(sim._movement_is_green("NE", "through"))
        self.assertTrue(sim._movement_is_green("SW", "left"))
        self.assertFalse(sim._movement_is_green("NW", "through"))
        # t = 55.2 s: LVL yellow
        sim.cycle = 1 + int(round(55.2 / DT))
        self.assertEqual(sim._signal(), ("none", "LVL"))
        self.assertTrue(sim._movement_is_yellow("NE", "through"))
        # t = 59.2 s (u = 0.2 s): NW through & NW left/U-turn green, SE red
        sim.cycle = 1 + int(round(59.2 / DT))
        self.assertEqual(sim._signal(), ("HDT", None))
        self.assertTrue(sim._movement_is_green("NW", "through"))
        self.assertTrue(sim._movement_is_green("NW", "left"))
        self.assertTrue(sim._movement_is_green("NW", "uturn"))
        self.assertFalse(sim._movement_is_green("SE", "through"))
        # t = 84.2 s (u = 25.2 s): NW through yellow, NW left/U-turn green, SE still red
        sim.cycle = 1 + int(round(84.2 / DT))
        self.assertTrue(sim._movement_is_yellow("NW", "through"))
        self.assertFalse(sim._movement_is_green("NW", "through"))
        self.assertTrue(sim._movement_is_green("NW", "left"))
        self.assertTrue(sim._movement_is_green("NW", "uturn"))
        self.assertFalse(sim._movement_is_green("SE", "through"))
        # t = 88.2 s (u = 29.2 s): NW through red, NW left/U-turn AND SE green together
        sim.cycle = 1 + int(round(88.2 / DT))
        self.assertFalse(sim._movement_is_green("NW", "through"))
        self.assertFalse(sim._movement_is_yellow("NW", "through"))
        self.assertTrue(sim._movement_is_green("NW", "left"))
        self.assertTrue(sim._movement_is_green("NW", "uturn"))
        self.assertTrue(sim._movement_is_green("SE", "through"))
        self.assertTrue(sim._movement_is_green("SE", "left"))
        # t = 104.2 s (u = 45.2 s): NW left/U-turn yellow, SE still green
        sim.cycle = 1 + int(round(104.2 / DT))
        self.assertTrue(sim._movement_is_yellow("NW", "left"))
        self.assertTrue(sim._movement_is_green("SE", "through"))
        # t = 113.2 s (u = 54.2 s): SE yellow, NW red
        sim.cycle = 1 + int(round(113.2 / DT))
        self.assertEqual(sim._signal(), ("none", "HDT"))
        self.assertTrue(sim._movement_is_yellow("SE", "through"))
        self.assertFalse(sim._movement_is_green("NW", "left"))
        # t = 117.2 s: wraps back to LVL green
        sim.cycle = 1 + int(round(117.2 / DT))
        self.assertEqual(sim._signal(), ("LVL", None))
        self.assertTrue(sim._movement_is_green("NE", "through"))

    def test_split_hdt_vehicle_green_and_yellow_go_lapse(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, yellow=4.0, signal_plan="split_hdt")
        sim._create_vehicle("NW", "through", False, 4, 40)
        nw_t = sim.vehicles[-1]
        sim._create_vehicle("NW", "left", False, 9, 40)
        nw_l = sim.vehicles[-1]
        sim._create_vehicle("NW", "uturn", False, 9, 40)
        nw_u = sim.vehicles[-1]
        sim._create_vehicle("NW", "right", False, 0, 40)
        nw_r = sim.vehicles[-1]

        # At u = 25.2 s (t = 84.2 s), NW through enters yellow while NW left/uturn stay green.
        sim.cycle = 1 + int(round(84.2 / DT))
        sim.phase, sim.yellow_phase = sim._signal()
        nw_t.position = sim._stop_position(nw_t) - 5.0
        nw_t.speed = 9.0  # forced go on yellow
        self.assertTrue(sim._green_for(nw_t))
        self.assertTrue(nw_t.yellow_go)
        self.assertTrue(sim._green_for(nw_l))
        self.assertTrue(sim._green_for(nw_u))
        self.assertTrue(sim._green_for(nw_r))

        # At u = 29.2 s (t = 88.2 s), NW through turns red & SE turns green: yellow_go must lapse.
        sim.cycle = 1 + int(round(88.2 / DT))
        sim.phase, sim.yellow_phase = sim._signal()
        sim._lapse_yellow_go()
        self.assertFalse(nw_t.yellow_go)
        self.assertFalse(sim._green_for(nw_t))
        self.assertTrue(sim._green_for(nw_l))
        self.assertTrue(sim._green_for(nw_u))
        self.assertTrue(sim._green_for(nw_r))

        snap = sim.signal_snapshot()
        self.assertEqual(snap["NW"]["through"], "red")
        self.assertEqual(snap["NW"]["left"], "green")
        self.assertEqual(snap["NW"]["uturn"], "green")
        self.assertEqual(snap["SE"]["through"], "green")

    def test_two_phase_47_43_split_still_works(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, signal_plan="two_phase")
        self.assertEqual((sim.green_lvl, sim.green_hdt, sim.all_red), (47.0, 43.0, 0.0))
        self.assertEqual((FIXED_GREEN_LVL, FIXED_GREEN_HDT, FIXED_ALL_RED), (47.0, 43.0, 0.0))
        self.assertEqual(load_sim_config()["all_red"], 0.0)
        self.assertEqual(sim._signal(1 + int(round(42.8 / DT))), ("LVL", None))
        self.assertEqual(sim._signal(1 + int(round(43.2 / DT))), ("none", "LVL"))
        self.assertEqual(sim._signal(1 + int(round(47.2 / DT))), ("HDT", None))
        self.assertEqual(sim._signal(1 + int(round(85.8 / DT))), ("HDT", None))
        self.assertEqual(sim._signal(1 + int(round(86.2 / DT))), ("none", "HDT"))
        self.assertEqual(sim._signal(1 + int(round(90.2 / DT))), ("LVL", None))

    def test_an_all_red_can_be_configured(self):
        sim = LeVanLuongSimulator(flow_per_approach=0, signal_plan="two_phase",
                                  **load_sim_config(config={"all_red": 3.0}))
        self.assertEqual(sim.all_red, 3.0)
        self.assertEqual(sim._signal(1 + int(round(47.2 / DT))), ("none", None))
        self.assertEqual(sim._signal(1 + int(round(50.2 / DT))), ("HDT", None))

    def test_the_old_plan_can_be_configured(self):
        config = load_sim_config(config={"green_lvl": 50.0, "green_hdt": 40.0,
                                         "all_red": 0.0})
        self.assertNotIn("green_lvl", load_sim_config())
        sim = LeVanLuongSimulator(flow_per_approach=0, **config)
        self.assertEqual(sim.signal_plan, "two_phase")
        self.assertEqual((sim.green_lvl, sim.green_hdt, sim.all_red), (50.0, 40.0, 0.0))


if __name__ == "__main__":
    unittest.main()
