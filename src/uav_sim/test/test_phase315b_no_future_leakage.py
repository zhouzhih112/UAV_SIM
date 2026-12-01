import unittest

from phase315b_common import previous_hold


class Phase315BNoFutureLeakageTest(unittest.TestCase):
    def test_future_command_is_not_interpolated(self):
        values, _ = previous_hold([0.0, 0.04], [1.0, 2.0], [0.02])
        self.assertEqual(values[0], 1.0)
        self.assertNotEqual(values[0], 1.5)
        self.assertNotEqual(values[0], 2.0)


if __name__ == "__main__":
    unittest.main()
