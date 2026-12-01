#!/usr/bin/env python3

import importlib.util
import math
import os
import tempfile
import unittest


os.environ.setdefault("MPLCONFIGDIR", "/tmp/uav_sim_test_mpl")
PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))


def load_script(module_name, filename):
    path = os.path.join(PACKAGE_ROOT, "scripts", filename)
    specification = importlib.util.spec_from_file_location(module_name, path)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


ANALYZE = load_script("paper_analyze_test", "paper_analyze.py")
AGGREGATE = load_script("paper_aggregate_test", "paper_aggregate.py")


class PaperAnalysisTest(unittest.TestCase):
    def test_active_event_windows_support_four_uav_fault_profile(self):
        config = {
            "scenarios": {"fault_only": {"dos_enabled": False,
                                           "faults_enabled": True}},
            "fault_events": [
                {"id": "f1", "uav": "uav1", "start": 30.0, "end": 34.0},
                {"id": "f4", "uav": "uav4", "start": 75.0, "end": 79.0},
            ],
            "fault": {"enabled": False},
        }
        dos, faults = ANALYZE.active_event_windows(config, "fault_only")
        self.assertEqual(dos, [])
        self.assertEqual(len(faults), 2)
        self.assertEqual(faults[0]["label"], "UAV1 effective-channel fault")
        self.assertEqual((faults[1]["start"], faults[1]["end"]), (75.0, 79.0))

    def test_summary_uses_independent_nominal_reference_errors(self):
        actual = {}
        for index, name in enumerate(("UAV1", "UAV2", "UAV3", "UAV4")):
            actual[name] = [
                {
                    "Time": 0.0,
                    "x": float(index * 20), "y": 0.0, "h": 50.0,
                    "tracking_error": 99.0, "formation_error": 88.0,
                    "tracking_error_reference": 1.0,
                    "formation_error_reference": 2.0,
                },
                {
                    "Time": 1.0,
                    "x": float(index * 20), "y": 0.0, "h": 50.0,
                    "tracking_error": 99.0, "formation_error": 88.0,
                    "tracking_error_reference": 3.0,
                    "formation_error_reference": 4.0,
                },
            ]
        with tempfile.TemporaryDirectory(prefix="uav_sim_analysis_") as directory:
            summary = ANALYZE.summarize(directory, actual)
            self.assertTrue(os.path.isfile(os.path.join(directory, "analysis_summary.csv")))
            self.assertAlmostEqual(
                summary["aircraft"]["UAV1"]["tracking_rmse_m"], math.sqrt(5.0)
            )
            self.assertAlmostEqual(summary["minimum_pairwise_separation_m"], 20.0)

    def test_aggregate_reports_group_mean_and_standard_deviation(self):
        runs = [
            {
                "scenario": "combined", "controller_mode": 2,
                "controller_name": "resilient", "tracking_rmse_m": 2.0,
                "formation_rmse_m": 3.0, "minimum_separation_m": 25.0,
            },
            {
                "scenario": "combined", "controller_mode": 2,
                "controller_name": "resilient", "tracking_rmse_m": 4.0,
                "formation_rmse_m": 5.0, "minimum_separation_m": 23.0,
            },
        ]
        _groups, rows = AGGREGATE.aggregate(runs)
        self.assertEqual(rows[0]["runs"], 2)
        self.assertAlmostEqual(rows[0]["tracking_rmse_m_mean"], 3.0)
        self.assertGreater(rows[0]["tracking_rmse_m_std"], 0.0)


if __name__ == "__main__":
    unittest.main()
