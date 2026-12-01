import tempfile
import unittest

import numpy as np

from phase315b_common import fit_ridge, load_model, predict_saved, save_model


class Phase315BModelIOTest(unittest.TestCase):
    def test_train_only_scaler_and_model_round_trip(self):
        x = np.column_stack((np.linspace(0, 1, 20), np.ones(20)))
        y = np.column_stack((2.0 * x[:, 0], -x[:, 0], x[:, 0] + 1.0))
        mask = np.arange(20) < 12
        fit = fit_ridge(x, y, mask, 1.0e-3)
        self.assertFalse(np.isnan(fit["mean"]).any())
        self.assertGreaterEqual(fit["condition_number"], 1.0)
        with tempfile.TemporaryDirectory() as directory:
            path = directory + "/model.npz"
            save_model(path, fit, ("x", "constant"), 1, "A0", "MEASURED", "NOT_AVAILABLE")
            loaded = load_model(path)
            prediction = predict_saved(loaded, x)
            self.assertTrue(np.all(np.isfinite(prediction)))
            self.assertEqual(float(loaded["ridge_lambda"]), 1.0e-3)


if __name__ == "__main__":
    unittest.main()
