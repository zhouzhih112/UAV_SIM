import unittest

import numpy as np

from phase316_id_analyze import (
    DT, build_fir_dataset, fit_ridge_causal, interval_mask,
)


class Phase316IdAnalysisTest(unittest.TestCase):
    def make_data(self, n=5000):
        t = np.arange(n, dtype=float) * DT
        signal = np.sin(2.0 * np.pi * 0.34 * t)
        aligned = {
            "time": t,
            "delta_roll_applied": signal,
            "delta_pitch_applied": np.cos(2.0 * np.pi * 0.42 * t),
            "actual_p": np.r_[0.0, signal[:-1] * 0.4],
            "actual_r": np.r_[0.0, signal[:-1] * -0.2],
        }
        nominal = np.zeros((n, 3))
        return aligned, nominal

    def test_fir_uses_only_past_samples(self):
        aligned, nominal = self.make_data()
        x, y, valid = build_fir_dataset(aligned, nominal, delay=1, memory=20)
        self.assertEqual(x.shape, (len(aligned["time"]), 40))
        # At k, the first roll regressor is u[k-1], never u[k] or u[k+1].
        self.assertAlmostEqual(x[100, 0], aligned["delta_roll_applied"][99])
        self.assertTrue(valid[100])

    def test_scaler_is_fitted_on_train_only(self):
        aligned, nominal = self.make_data()
        x, y, valid = build_fir_dataset(aligned, nominal, delay=1, memory=20)
        train = valid & interval_mask(aligned["time"], (15.0, 45.0))
        model = fit_ridge_causal(x, y, train, 1e-3)
        self.assertTrue(np.allclose(model["mean"], np.mean(x[train], axis=0)))
        self.assertTrue(np.allclose(model["std"], np.where(
            np.std(x[train], axis=0) < 1e-10, 1.0, np.std(x[train], axis=0))))


if __name__ == "__main__":
    unittest.main()
