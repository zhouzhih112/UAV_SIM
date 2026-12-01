import unittest

import numpy as np

from phase315b_common import GRID, interpolate_guarded, mavros_imu_to_frd, previous_hold


class Phase315BAlignmentTest(unittest.TestCase):
    def test_grid_is_50_hz_and_monotonic(self):
        self.assertEqual(len(GRID), 4500)
        self.assertTrue(np.all(np.diff(GRID) > 0.0))
        self.assertAlmostEqual(GRID[1] - GRID[0], 0.02)

    def test_previous_hold_does_not_use_future_command(self):
        value, age = previous_hold([0.0, 0.04], [1.0, 2.0], [0.0, 0.02, 0.04])
        self.assertEqual(value.tolist(), [1.0, 1.0, 2.0])
        self.assertAlmostEqual(age[1], 0.02)

    def test_state_gap_guard(self):
        value, age = interpolate_guarded([0.0, 0.1], [0.0, 1.0], [0.05], 0.06)
        self.assertTrue(np.isnan(value[0]))
        value, age = interpolate_guarded([0.0, 0.04], [0.0, 1.0], [0.02], 0.06)
        self.assertAlmostEqual(value[0], 0.5)

    def test_frd_sign_convention(self):
        self.assertEqual(mavros_imu_to_frd(1.0, 2.0, -3.0), (1.0, -2.0, 3.0))


if __name__ == "__main__":
    unittest.main()
