import unittest

from uav_sim_hil.fixed_time import sigpow, update_link_weight, wrap_to_pi


class FixedTimeTest(unittest.TestCase):
    def test_signed_power_and_wrap(self):
        self.assertGreater(sigpow(2.0, 0.65), 0.0)
        self.assertLess(sigpow(-2.0, 0.65), 0.0)
        self.assertAlmostEqual(wrap_to_pi(3.0 * 3.141592653589793), -3.141592653589793)

    def test_link_estimator_moves_toward_actual_link(self):
        self.assertGreater(update_link_weight(0.0, 1.0, 0.01), 0.0)
        self.assertLess(update_link_weight(1.0, 0.0, 0.01), 1.0)


if __name__ == "__main__":
    unittest.main()
