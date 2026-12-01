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
        self.assertEqual(parse_controller_mode("thrust_identification"), 3)

    def test_all_excel_dos_events_use_half_open_windows(self):
        self.assertEqual(len(self.config["dos_events"]), 7)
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
            schedule_state(self.config, "dos_only", 68.0)["dos_flags"],
            [False, False, True, False],
        )

    def test_authoritative_four_uav_fault_profiles(self):
        rho, bias = fault_profiles(self.config)
        self.assertFalse(self.config["fault"]["enabled"])
        self.assertIsNone(self.config["fault"]["uav_id"])
        self.assertEqual(rho, (
            (0.85, 0.75, 0.80),
            (0.75, 0.85, 0.70),
            (0.80, 0.85, 0.75),
            (0.70, 0.80, 0.90),
        ))
        self.assertEqual(bias, (
            (-0.15, -0.05, -0.20),
            (-0.25, -0.10, -0.20),
            (-0.20, -0.15, -0.15),
            (-0.30, -0.20, -0.25),
        ))

    def test_exact_source_persistent_fault_schedule_and_profiles(self):
        rho, bias = fault_profiles(
            self.config, "actuator_fault_source_exact"
        )
        self.assertEqual(rho, (
            (0.9, 0.7, 0.8),
            (0.7, 0.9, 0.6),
            (0.8, 0.9, 0.7),
            (1.0, 1.0, 1.0),
        ))
        self.assertEqual(bias, (
            (-0.15, -0.05, -0.25),
            (-0.35, -0.10, -0.25),
            (-0.30, -0.20, -0.15),
            (0.0, 0.0, 0.0),
        ))
        self.assertEqual(
            schedule_state(self.config, "actuator_fault_source_exact", 30.0)[
                "fault_flags"
            ],
            [False, False, False, False],
        )
        self.assertEqual(
            schedule_state(self.config, "actuator_fault_source_exact", 30.001)[
                "fault_flags"
            ],
            [True, False, False, False],
        )
        self.assertEqual(
            schedule_state(self.config, "actuator_fault_source_exact", 45.0)[
                "fault_flags"
            ],
            [True, False, False, False],
        )
        self.assertEqual(
            schedule_state(self.config, "actuator_fault_source_exact", 55.001)[
                "fault_flags"
            ],
            [True, True, True, False],
        )

    def test_recoverable_demo_persistent_fault_schedule_and_profiles(self):
        rho, bias = fault_profiles(
            self.config, "actuator_fault_recoverable_demo"
        )
        self.assertEqual(rho[0], (0.9, 0.8, 0.8))
        self.assertEqual(bias[1], (-0.1, -0.06, -0.1))
        self.assertEqual(
            schedule_state(
                self.config, "actuator_fault_recoverable_demo", 30.0
            )["fault_flags"],
            [False, False, False, False],
        )
        self.assertEqual(
            schedule_state(
                self.config, "actuator_fault_recoverable_demo", 55.001
            )["fault_flags"],
            [True, True, True, False],
        )

    def test_single_fault_scenario_only(self):
        candidate = dict(self.config)
        candidate.pop("fault_events", None)
        candidate["fault"] = {
            "enabled": True, "uav_id": 3, "channel": 2,
            "start_time": 30.0, "end_time": 34.0,
            "mode": "effectiveness_loss", "effectiveness": 0.8, "bias": 0.0,
        }
        candidate = validate_scenario_config(candidate)
        state = schedule_state(candidate, "combined", 31.0)
        self.assertEqual(state["fault_flags"], [False, False, True, False])
        self.assertEqual(sum(state["fault_flags"]), 1)

    def test_overlapping_fault_events_are_rejected(self):
        invalid = dict(self.config)
        invalid["fault_events"] = [
            {"id": "f1", "uav": "uav1", "start": 30.0, "end": 34.0,
             "rho": [0.8, 0.8, 0.8], "bias": [0.0, 0.0, 0.0]},
            {"id": "f2", "uav": "uav2", "start": 33.0, "end": 35.0,
             "rho": [0.8, 0.8, 0.8], "bias": [0.0, 0.0, 0.0]},
        ]
        with self.assertRaisesRegex(ValueError, "overlap"):
            validate_scenario_config(invalid)

    def test_maximum_simultaneous_fault_count_is_one(self):
        maximum = max(
            sum(schedule_state(self.config, "combined", time_value)["fault_flags"])
            for time_value in (0.0, 29.999, 30.0, 45.0, 60.0, 89.999, 90.0)
        )
        self.assertEqual(maximum, 1)

    def test_fault_windows_are_half_open_and_isolated(self):
        windows = (
            (0, 30.0, 34.0),
            (1, 45.0, 49.0),
            (2, 60.0, 64.0),
            (3, 75.0, 79.0),
        )
        for index, start, end in windows:
            for time_value in (start - 0.02, end):
                self.assertFalse(any(schedule_state(
                    self.config, "fault_only", time_value
                )["fault_flags"]))
            for time_value in (start, end - 0.02):
                flags = schedule_state(
                    self.config, "fault_only", time_value
                )["fault_flags"]
                self.assertEqual(flags[index], True)
                self.assertEqual(sum(flags), 1)

    def test_nominal_scenario_disables_all_injections(self):
        state = schedule_state(self.config, "nominal", 45.0)
        self.assertFalse(any(state["fault_flags"]))
        self.assertFalse(any(state["dos_flags"]))
        self.assertTrue(state["leader_links"][1])
        self.assertTrue(state["leader_links"][2])


if __name__ == "__main__":
    unittest.main()
