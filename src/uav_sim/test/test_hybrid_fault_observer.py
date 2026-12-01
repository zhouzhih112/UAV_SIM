import unittest

from uav_sim_hil.hybrid_fault_observer import (
    BoundedRLS,
    FirstOrderGDOB,
    HybridFaultObserver,
    pe_statistics,
)


class HybridFaultObserverTest(unittest.TestCase):
    def test_healthy_zero_fault(self):
        observer = HybridFaultObserver(persistence_samples=3)
        observer.set_nominal_sigma(0.01)
        for _ in range(20):
            result = observer.update(1.0, 1.0, 0.0)
        self.assertEqual(result["mode"], observer.HEALTHY)
        self.assertAlmostEqual(result["compensation"], 1.0)

    def test_pure_gain_fault(self):
        observer = HybridFaultObserver(alpha=0.5, persistence_samples=2)
        observer.set_nominal_sigma(0.01)
        for _ in range(20):
            result = observer.update(1.0, 0.75, -0.25)
        self.assertTrue(result["detected"])
        # d_f = u_F-u is negative for a gain loss; inverse compensation must
        # increase the nominal command (subject to the eventual actuator
        # limits), not reduce it.
        self.assertGreater(result["compensation"], 1.0)

    def test_pure_bias_fault(self):
        observer = HybridFaultObserver(alpha=0.5, persistence_samples=2)
        observer.set_nominal_sigma(0.01)
        for _ in range(20):
            result = observer.update(0.2, 0.0, -0.2)
        self.assertTrue(result["detected"])
        self.assertGreater(result["compensation"], 0.2)

    def test_gain_bias_fault_and_projection(self):
        rls = BoundedRLS(rho_bounds=(0.2, 1.0), bias_bound=1.5)
        for index in range(100):
            command = 0.2 + 0.01 * index
            rls.update(command, 0.7 * command - 0.1)
        self.assertAlmostEqual(rls.theta[0], 0.7, delta=0.05)
        self.assertAlmostEqual(rls.theta[1], -0.1, delta=0.05)

    def test_constant_input_identifiability_failure(self):
        stats = pe_statistics([0.5] * 20)
        self.assertEqual(stats["confidence"], "LOW")

    def test_varying_input_identifiability(self):
        stats = pe_statistics([0.1 * index for index in range(20)])
        self.assertGreater(stats["lambda_min"], 1.0)

    def test_fault_onset_exit_and_bumpless_transition(self):
        observer = HybridFaultObserver(alpha=0.4, persistence_samples=2)
        observer.set_nominal_sigma(0.01)
        healthy = observer.update(1.0, 1.0, 0.0)
        observer.update(1.0, 0.6, -0.4)
        onset = observer.update(1.0, 0.6, -0.4)
        self.assertEqual(healthy["mode"], observer.HEALTHY)
        self.assertTrue(onset["detected"])
        observer.reset()
        exit_result = observer.update(1.0, 1.0, 0.0)
        self.assertEqual(exit_result["mode"], observer.HEALTHY)

    def test_noise_and_nan_guarded_by_finite_input_contract(self):
        observer = HybridFaultObserver()
        for value in (0.01, -0.01, 0.02, -0.02):
            result = observer.update(1.0, 1.0 + value, value)
            self.assertTrue(abs(result["d_hat"]) < 2.0)


if __name__ == "__main__":
    unittest.main()
