#!/usr/bin/env python3

import copy
import math
import unittest

from uav_sim.tracking_start import (
    TrackingStartConfig, TrackingStartManager, synchronization_speed_correction,
)


def references():
    offsets = ((0, -40), (-12, 0), (-24, 40), (-36, 80))
    return [dict(x=x, y=y, h=50.0, V=14.0, chi=0.0, gamma=0.0)
            for x, y in offsets]


def states(along=-10.0, speed=14.0, heading=0.0, gamma=0.0,
           cross=0.0, per_uav_along=None):
    answer = []
    for index, row in enumerate(references()):
        horizontal = speed * math.cos(gamma)
        own_along = along if per_uav_along is None else per_uav_along[index]
        answer.append({
            "position": (row["x"] + own_along, row["y"] + cross, row["h"]),
            "velocity": (horizontal * math.cos(heading),
                         horizontal * math.sin(heading), speed * math.sin(gamma)),
        })
    return answer


class TrackingStartTest(unittest.TestCase):
    def setUp(self):
        self.config = TrackingStartConfig({
            "speed_tolerance": 0.8, "along_speed_tolerance": 0.8,
            "altitude_tolerance": 1.5, "heading_tolerance": 0.15,
            "gamma_tolerance": 0.08, "cross_track_tolerance": 2.0,
            "along_sync_tolerance": 2.0, "formation_tolerance": 2.0,
            "crossing_sync_window": 0.15, "stable_duration": 0.5,
            "timeout": 180.0,
        })
        self.manager = TrackingStartManager(references(), self.config)

    def arm(self):
        self.manager.evaluate(1.0, states(-10.0))
        result = self.manager.evaluate(1.5, states(-3.0))
        self.assertTrue(result["start_armed"])

    def cross(self, offsets=(-0.1, -0.1, -0.1, -0.1)):
        self.arm()
        self.manager.evaluate(1.6, states(per_uav_along=list(offsets)))
        return self.manager.evaluate(1.62, states(per_uav_along=[0.18] * 4))

    def test_position_not_required_for_stable_duration(self):
        self.manager.evaluate(1.0, states(-100.0))
        result = self.manager.evaluate(1.5, states(-93.0))
        self.assertTrue(result["kinematic_stable"])
        self.assertGreater(result["aircraft"][0]["errors"]["position"], 90.0)

    def test_no_start_before_start_plane(self):
        self.arm()
        self.assertFalse(self.manager.experiment_active)
        self.assertFalse(self.manager.evaluate(1.6, states(-1.0))["start_valid"])

    def test_crossing_detected_negative_to_positive(self):
        result = self.cross()
        self.assertTrue(result["start_valid"])
        self.assertEqual(len([x for x in result["crossings"] if x]), 4)

    def test_crossing_interpolation(self):
        self.arm(); self.manager.evaluate(2.0, states(-0.2))
        result = self.manager.evaluate(2.1, states(0.3))
        self.assertAlmostEqual(result["crossings"][0]["time"], 2.04)
        self.assertEqual(result["crossings"][0]["along_interpolated_error"], 0.0)

    def test_cross_track_gate(self):
        self.arm(); self.manager.evaluate(2.0, states(-0.1, cross=3.0))
        result = self.manager.evaluate(2.02, states(0.18, cross=3.0))
        self.assertFalse(result["start_valid"])

    def test_kinematic_stability_required_before_crossing(self):
        self.manager.evaluate(1.0, states(-1.0, speed=16.5))
        result = self.manager.evaluate(1.1, states(0.4, speed=16.5))
        self.assertFalse(result["start_valid"]); self.assertTrue(result["approach_abort"])

    def test_stability_loss_disarms_start(self):
        self.arm()
        result = self.manager.evaluate(1.6, states(-1.0, heading=0.3))
        self.assertFalse(result["start_armed"])

    def test_one_uav_early_does_not_start(self):
        self.manager.evaluate(1.0, states(per_uav_along=[-0.1, -4, -4, -4]))
        result = self.manager.evaluate(1.1, states(per_uav_along=[0.2, -3, -3, -3]))
        self.assertFalse(result["start_valid"]); self.assertEqual(result["early_crossing_uavs"], (1,))

    def test_group_progress_preserves_offsets(self):
        rows = self.manager.pretrack_references(-123.0)
        for index in range(1, 4):
            self.assertEqual(rows[index]["x"] - rows[0]["x"],
                             references()[index]["x"] - references()[0]["x"])
            self.assertEqual(rows[index]["y"] - rows[0]["y"],
                             references()[index]["y"] - references()[0]["y"])

    def test_pretrack_reference_connects_exactly_to_excel_row0(self):
        self.assertEqual(self.manager.pretrack_references(0.0), tuple(references()))

    def test_pretrack_reference_does_not_modify_excel(self):
        original = copy.deepcopy(self.manager.references)
        self.manager.pretrack_references(-40.0)
        self.assertEqual(self.manager.references, original)

    def test_global_t0_once_only(self):
        self.cross(); result = self.manager.latch_global_start(1.64, states(0.46))
        first = self.manager.experiment_start_time
        self.manager.latch_global_start(9.0, states(100.0))
        self.assertEqual(self.manager.experiment_start_time, first)
        self.assertAlmostEqual(first, result["group_crossing_time"])

    def test_all_uav_crossing_time_spread_logged(self):
        result = self.cross(offsets=(-0.2, -0.15, -0.1, -0.05))
        self.assertIsNotNone(result["crossing_time_spread"])
        self.assertLessEqual(result["crossing_time_spread"], self.config.crossing_sync_window)

    def test_valid_interpolated_crossings_are_not_rejected_by_late_sample(self):
        """Current plane distance must not supersede valid crossing evidence.

        At 14 m/s a legal 0.15 s crossing spread is 2.1 m, slightly larger
        than the 2.0 m instantaneous approach tolerance.  This reproduces the
        Phase 3.16A race without changing either configured safety limit.
        """
        self.arm()
        self.manager.evaluate(
            2.000,
            states(per_uav_along=[-0.05, -0.65, -1.25, -1.75]),
        )
        result = self.manager.evaluate(
            2.140,
            states(per_uav_along=[2.05, 1.45, 0.85, 0.35]),
        )
        self.assertLessEqual(
            result["crossing_time_spread"], self.config.crossing_sync_window)
        self.assertLessEqual(
            result["formation_error"], self.config.formation_tolerance)
        self.assertFalse(result["current_along_synchronized"])
        self.assertTrue(result["start_valid"])

    def test_excessive_crossing_spread_aborts_approach(self):
        self.arm(); self.manager.evaluate(2.0, states(per_uav_along=[0.1, -1, -1, -1]))
        self.manager.evaluate(2.2, states(per_uav_along=[2.9, 0.1, -1, -1]))
        result = self.manager.evaluate(2.4, states(per_uav_along=[5.7, 2.9, 0.1, 0.1]))
        self.assertFalse(result["start_valid"])
        self.assertTrue(result["approach_abort"])

    def test_no_dos_fault_clock_prestart(self):
        self.arm(); self.assertFalse(self.manager.dos_fault_clock_active)

    def test_excel_time_zero_at_global_t0(self):
        self.cross(); self.manager.latch_global_start(1.64, states(0.46))
        self.assertEqual(self.manager.reference_index, 0)
        self.assertEqual(self.manager.experiment_time(self.manager.experiment_start_time), 0.0)

    def test_sync_speed_correction_sign_and_bound(self):
        self.assertGreater(synchronization_speed_correction(2.0, 0.1, 0.3), 0.0)
        self.assertLess(synchronization_speed_correction(-2.0, 0.1, 0.3), 0.0)
        self.assertEqual(synchronization_speed_correction(10.0, 0.1, 0.3), 0.3)


if __name__ == "__main__":
    unittest.main()
