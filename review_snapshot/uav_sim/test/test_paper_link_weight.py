#!/usr/bin/env python3

import math
import unittest

from uav_sim.paper_rftcc.link_weight import (
    PaperLinkWeightEstimator,
    fixed_time_bound,
    update_fixed_time_link_weight,
)


class PaperLinkWeightTest(unittest.TestCase):
    def test_nominal_link_converges_to_one_then_dos_to_zero(self):
        estimator = PaperLinkWeightEstimator(initial=0.0)
        for _ in range(1000):
            ahat, _ = estimator.update(1.0, 0.02)
        self.assertAlmostEqual(ahat, 1.0, places=12)
        for _ in range(1000):
            ahat, _ = estimator.update(0.0, 0.02)
        self.assertAlmostEqual(ahat, 0.0, places=12)

    def test_derivative_is_exact_eq19(self):
        next_value, derivative = update_fixed_time_link_weight(
            0.25, 1.0, 0.01, c1=0.6, c2=0.4, p=1.4, q=0.6
        )
        error = -0.75
        expected = -0.6 * math.copysign(abs(error) ** 1.4, error)
        expected -= 0.4 * math.copysign(abs(error) ** 0.6, error)
        self.assertAlmostEqual(derivative, expected)
        self.assertAlmostEqual(next_value, 0.25 + 0.01 * expected)

    def test_paper_fixed_time_bound(self):
        self.assertAlmostEqual(
            fixed_time_bound(), math.pi * 2.5 / (2.0 * math.sqrt(0.6 * 0.4))
        )


if __name__ == "__main__":
    unittest.main()
