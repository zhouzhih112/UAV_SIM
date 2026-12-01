import unittest

import numpy as np

from phase315b_common import feature_names, make_features, one_step_dataset, wrap_pi


def sample_data(n=5):
    data = {key: np.linspace(0.1, 0.2, n) for key in
            ("p", "q", "r", "roll_actual", "pitch_actual", "roll_cmd",
             "pitch_cmd", "V", "gamma")}
    data.update({"time": np.arange(n) * 0.02, "valid_state": np.ones(n, dtype=bool),
                 "valid_command": np.ones(n, dtype=bool)})
    return data


class Phase315BFeaturesTest(unittest.TestCase):
    def test_a_feature_dimensions(self):
        data = sample_data()
        self.assertEqual(make_features(data, "A0")[0].shape[1], 7)
        self.assertEqual(make_features(data, "A1")[0].shape[1], 11)
        self.assertEqual(make_features(data, "A2")[0].shape[1], 13)

    def test_wrap_pi_and_command_error(self):
        self.assertAlmostEqual(wrap_pi(np.asarray([3.5 * np.pi]))[0], -0.5 * np.pi)
        x, names = make_features(sample_data(), "A1")
        self.assertIn("roll_error", names)
        self.assertIn("d_roll_cmd", names)

    def test_b_formal_path_is_not_fabricated(self):
        self.assertEqual(feature_names("A0")[0], "p")

    def test_one_step_target_alignment(self):
        data = sample_data(5)
        x, y, t, valid, _ = one_step_dataset(data, "A0")
        self.assertEqual(len(x), 4)
        self.assertEqual(len(y), 4)
        self.assertAlmostEqual(y[0, 0], data["p"][1])
        self.assertAlmostEqual(t[0], data["time"][0])


if __name__ == "__main__":
    unittest.main()
