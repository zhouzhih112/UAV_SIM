import unittest

from uav_sim_hil.lstm_residual import lstm_step


class LSTMTest(unittest.TestCase):
    def test_zero_weights_are_deterministic(self):
        hidden = 2
        matrix = [[0.0] * 5 for _ in range(hidden)]
        h, c = lstm_step([1.0, 2.0, 3.0], [0.0, 0.0], [0.0, 0.0],
                          matrix, [0.0, 0.0], matrix, [0.0, 0.0],
                          matrix, [0.0, 0.0], matrix, [0.0, 0.0])
        self.assertEqual(h, [0.0, 0.0])
        self.assertEqual(c, [0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
