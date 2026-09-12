import unittest

from uav_sim_hil.fault_estimator import fault_estimator_step


class FaultEstimatorTest(unittest.TestCase):
    def test_identity_channel_has_zero_initial_residual(self):
        lam, bias, effective, residual = fault_estimator_step(
            (1.0, 1.0, 1.0), (0.0, 0.0, 0.0),
            (2.0, 0.1, -0.2), (2.0, 0.1, -0.2),
            (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), 0.01)
        self.assertEqual(effective, (2.0, 0.1, -0.2))
        self.assertEqual(residual, (0.0, 0.0, 0.0))
        self.assertEqual(lam, (1.0, 1.0, 1.0))
        self.assertEqual(bias, (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
