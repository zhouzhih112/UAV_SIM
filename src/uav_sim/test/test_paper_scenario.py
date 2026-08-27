#!/usr/bin/env python3

import os
import unittest

import yaml

from uav_sim.paper_scenario import (
    fault_profiles,
    parse_controller_mode,
    schedule_state,
    validate_scenario_config,
)


class PaperScenarioTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        with open(
            os.path.join(package_root, "config", "paper_scenarios.yaml"),
            encoding="utf-8",
        ) as stream:
            cls.config = validate_scenario_config(yaml.safe_load(stream))

    def test_controller_mode_names_and_numbers(self):
        self.assertEqual(
            self.config["experiment"]["evaluation_start_time"], 8.0
        )
        self.assertEqual(parse_controller_mode("feedforward"), 0)
        self.assertEqual(parse_controller_mode("cooperative"), 1)
        self.assertEqual(parse_controller_mode("resilient"), 2)
        self.assertEqual(parse_controller_mode("2"), 2)

    def test_all_nine_documented_dos_events_use_half_open_windows(self):
        self.assertEqual(len(self.config["dos_events"]), 9)
        before = schedule_state(self.config, "combined", 14.999)
        at_start = schedule_state(self.config, "combined", 15.0)
        before_end = schedule_state(self.config, "combined", 21.999)
        at_end = schedule_state(self.config, "combined", 22.0)
        # a02 is a real virtual Leader->UAV2 gate.  It must not disable a12.
        self.assertTrue(before["leader_links"][1])
        self.assertFalse(at_start["leader_links"][1])
        self.assertFalse(before_end["leader_links"][1])
        self.assertTrue(at_end["leader_links"][1])
        self.assertTrue(at_start["links"][0][1])
        self.assertTrue(at_start["dos_flags"][1])

    def test_receiver_flags_match_the_documented_dos_mapping(self):
        self.assertEqual(
            schedule_state(self.config, "dos_only", 12.0)["dos_flags"],
            [True, False, False, False],
        )
        self.assertEqual(
            schedule_state(self.config, "dos_only", 52.0)["dos_flags"],
            [False, True, False, False],
        )
        self.assertEqual(
            schedule_state(self.config, "dos_only", 83.0)["dos_flags"],
            [False, False, True, False],
        )

    def test_documented_faults_are_persistent_and_uav4_is_healthy(self):
        rho, bias = fault_profiles(self.config)
        self.assertEqual(rho[0], (0.9, 0.7, 0.8))
        self.assertEqual(bias[1], (-0.35, -0.10, -0.25))
        self.assertEqual(rho[3], (1.0, 1.0, 1.0))
        self.assertEqual(bias[3], (0.0, 0.0, 0.0))
        self.assertEqual(
            schedule_state(self.config, "fault_only", 54.0)["fault_flags"],
            [True, True, False, False],
        )
        self.assertEqual(
            schedule_state(self.config, "combined", 55.0)["fault_flags"],
            [True, True, True, False],
        )
        self.assertEqual(
            schedule_state(self.config, "combined", 90.0)["fault_flags"],
            [False, False, False, False],
        )

    def test_nominal_scenario_disables_all_injections(self):
        state = schedule_state(self.config, "nominal", 45.0)
        self.assertFalse(any(state["fault_flags"]))
        self.assertFalse(any(state["dos_flags"]))
        self.assertTrue(state["leader_links"][1])
        self.assertTrue(state["leader_links"][2])


if __name__ == "__main__":
    unittest.main()
