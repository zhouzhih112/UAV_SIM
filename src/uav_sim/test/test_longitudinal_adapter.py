#!/usr/bin/env python3
import unittest

from uav_sim.longitudinal_adapter import (
    govern_acceleration, identified_inverse, interpolate_map, legacy_linear,
    refined_identified,
)


class LongitudinalAdapterTest(unittest.TestCase):
    def test_legacy_mapping_and_limit(self):
        self.assertAlmostEqual(legacy_linear(1.0, .369, .028, (.08, .70))["thrust"], .397)
        self.assertTrue(legacy_linear(100.0, .369, .028, (.08, .70))["limited"])

    def test_identified_inverse_recovers_trim(self):
        model = {"a0": .014, "b_u": 6.8, "b_V": -.3,
                 "b_pitch": -11., "b_gamma": 2.1, "T_trim": .369,
                 "V_trim": 19., "pitch_trim": -.01, "gamma_trim": 0.}
        result = identified_inverse(.014, 19., -.01, 0., model, (.329, .430))
        self.assertAlmostEqual(result["thrust"], .369)
        self.assertFalse(result["limited"])

    def test_governor_reports_limited_authority(self):
        result = govern_acceleration(2.0, 0.0, .02, -.3, .4, .5)
        self.assertAlmostEqual(result["achievable"], .01)
        self.assertTrue(result["limited"])

    def test_piecewise_map_is_bounded_and_interpolated(self):
        points = [[14.0, .245], [16.0, .28], [18.0, .33]]
        self.assertAlmostEqual(interpolate_map(15.0, points), .2625)
        self.assertAlmostEqual(interpolate_map(10.0, points), .245)
        self.assertAlmostEqual(interpolate_map(25.0, points), .33)

    def test_refined_inverse_does_not_double_count_speed_drag(self):
        model = {
            "u_trim_points": [[14.0, .245], [18.0, .33]],
            "b_u_points": [[14.0, 10.0], [18.0, 8.0]],
            "b_pitch": 0.0, "b_gamma": 0.0,
            "pitch_trim": 0.0, "gamma_trim": 0.0,
        }
        result = refined_identified(
            0.8, 18.0, 18.0, 0.0, 0.0, model, (.245, .43))
        self.assertAlmostEqual(result["u_trim"], .33)
        self.assertAlmostEqual(result["b_u"], 8.0)
        self.assertAlmostEqual(result["raw_thrust"], .43)
        self.assertEqual(result["limit_reason"], "none")

    def test_refined_inverse_reports_envelope_and_rate_limit(self):
        model = {"T_trim": .3, "b_u": 10.0, "b_pitch": 0.0,
                 "b_gamma": 0.0, "thrust_rate_limit_per_s": .5}
        result = refined_identified(
            2.0, 16.0, 16.0, 0.0, 0.0, model, (.245, .43),
            previous_thrust=.3, dt=.02)
        self.assertAlmostEqual(result["thrust"], .31)
        self.assertTrue(result["model_envelope_limited"])
        self.assertTrue(result["rate_limited"])
        self.assertEqual(result["limit_reason"], "rate_limit_positive")


if __name__ == "__main__":
    unittest.main()
