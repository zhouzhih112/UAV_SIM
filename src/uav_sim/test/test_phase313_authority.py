import importlib.util
from pathlib import Path
import unittest

import numpy as np


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "audit_phase313_authority.py"
SPEC = importlib.util.spec_from_file_location("audit_phase313_authority", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class Phase313AuthorityTest(unittest.TestCase):
    def test_episode_statistics_counts_and_longest_interval(self):
        result = MODULE.episode_statistics(
            np.array([False, True, True, False, True, False]), dt=0.02)
        self.assertEqual(result["episodes"], 2)
        self.assertEqual(result["longest_continuous_s"], 0.04)
        self.assertAlmostEqual(result["percentage"], 50.0)

    def test_polynomial_uses_high_to_low_coefficients(self):
        values = MODULE.polynomial([2.0, -1.0], np.array([1.0, 3.0]))
        self.assertTrue(np.allclose(values, [1.0, 5.0]))


if __name__ == "__main__":
    unittest.main()
