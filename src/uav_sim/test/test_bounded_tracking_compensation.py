import math
import unittest

from uav_sim_hil.bounded_tracking_compensation import (
    BoundedTrackingErrorCompensator,
)


class BoundedTrackingCompensationTest(unittest.TestCase):
    def test_zero_before_detector_confirmation(self):
        c = BoundedTrackingErrorCompensator()
        result = c.step(
            0.02, False, 0.5, 0.0, 0.2, 0.0,
            0.3, 0.1, 0.0, 0.0)
        self.assertEqual(result["alpha_comp"], 0.0)
        self.assertEqual(result["delta_roll"], 0.0)
        self.assertEqual(result["delta_pitch"], 0.0)

    def test_activation_ramp_and_hard_bounds(self):
        c = BoundedTrackingErrorCompensator()
        result = None
        for _ in range(10):
            result = c.step(
                0.02, True, math.pi, 0.0, 2.0, -2.0,
                1.0, 1.0, -1.0, -1.0)
        self.assertAlmostEqual(result["alpha_comp"], 1.0)
        self.assertLessEqual(abs(result["delta_roll"]), 1.5 * math.pi / 180.0)
        self.assertLessEqual(abs(result["delta_pitch"]), 0.75 * math.pi / 180.0)

    def test_recovery_and_slew(self):
        c = BoundedTrackingErrorCompensator()
        for _ in range(20):
            c.step(0.02, True, 0.5, 0.0, 0.2, 0.0, 0.3, 0.1, 0.0, 0.0)
        active = c.step(0.02, True, 0.5, 0.0, 0.2, 0.0, 0.3, 0.1, 0.0, 0.0)
        released = c.step(0.02, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertGreater(abs(active["delta_roll"]), 0.0)
        self.assertLessEqual(abs(released["delta_roll"] - active["delta_roll"]),
                             6.0 * math.pi / 180.0 * 0.02 + 1.0e-12)
        for _ in range(30):
            released = c.step(0.02, False, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(released["alpha_comp"], 0.0)
        self.assertAlmostEqual(released["delta_roll"], 0.0, places=12)
        self.assertAlmostEqual(released["delta_pitch"], 0.0, places=12)


if __name__ == "__main__":
    unittest.main()
