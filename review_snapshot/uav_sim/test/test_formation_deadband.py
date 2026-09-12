import unittest

from uav_sim.resilient_control import smooth_deadband


class SmoothDeadbandTest(unittest.TestCase):
    def test_inner_band_is_zero(self):
        for value in (0.0, 0.049, -0.049, 0.05, -0.05):
            self.assertEqual(smooth_deadband(value, 0.05, 0.10), 0.0)

    def test_transition_preserves_sign_and_is_continuous(self):
        positive = smooth_deadband(0.075, 0.05, 0.10)
        negative = smooth_deadband(-0.075, 0.05, 0.10)
        self.assertGreater(positive, 0.0)
        self.assertLess(negative, 0.0)
        self.assertAlmostEqual(positive, -negative)
        self.assertAlmostEqual(smooth_deadband(0.05, 0.05, 0.10), 0.0)
        self.assertAlmostEqual(smooth_deadband(0.10, 0.05, 0.10), 0.10)

    def test_outer_band_restores_original_value(self):
        for value in (0.101, -0.101, 1.0, -1.0):
            self.assertAlmostEqual(
                smooth_deadband(value, 0.05, 0.10), value)

    def test_invalid_bounds(self):
        with self.assertRaises(ValueError):
            smooth_deadband(0.1, 0.1, 0.1)


if __name__ == "__main__":
    unittest.main()
