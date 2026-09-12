import unittest

from uav_sim_hil.reference_types import INCOMING_SOURCES
from uav_sim_hil.shadow_metrics import ShadowValidationMetrics


FAULT = {
    "enabled": True, "uav_id": 1, "channel": 1,
    "start_time": 30.0, "end_time": 90.0,
    "mode": "effectiveness_loss",
}


def state(x=0.0, y=0.0, h=50.0):
    return (x, y, h, 14.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def result(index, ahat_value=1.0):
    return {
        "ahat": {source: ahat_value for source in INCOMING_SOURCES[index]},
        "neighbor_dt": {source: state()[:6] for source in INCOMING_SOURCES[index]},
        "leader_dt": state()[:6],
        "graph_error": (0.0, 0.0, 0.0),
        "lstm_residual": (0.0, 0.0, 0.0),
        "lambda_hat": (1.0, 1.0, 1.0),
        "bias_hat": (0.0, 0.0, 0.0),
        "u_eff_cmd": (0.0, 0.0, 0.0),
        "u_nom": (0.0, 0.0, 0.0),
    }


class ShadowMetricsTest(unittest.TestCase):
    def test_short_run_does_not_claim_windows_or_fault_logic(self):
        metrics = ShadowValidationMetrics(0.02, FAULT)
        rows = [
            {"x": 0.0, "y": 0.0, "h": 50.0, "Fault_Flag": 0.0}
            for _ in range(4)
        ]
        links = [{source: True for source in range(4) if source != receiver}
                 for receiver in range(4)]
        metrics.update_cycle(
            0.0, [state()] * 4, rows, state()[:6],
            [result(index) for index in range(4)], links,
            [False, True, True, False])
        metrics.update_timing(None, 0.02, 0.001, False)
        summary = metrics.summary(0.0, "completed", "temporary_python", "TEMPORARY_ZERO")
        self.assertFalse(summary["pass"])
        self.assertFalse(summary["pass_conditions"]["physical_dos_windows_correct"])
        self.assertFalse(summary["pass_conditions"]["leader_dos_windows_correct"])
        self.assertEqual(summary["fault_event_logic"], "PENDING")
        self.assertEqual(summary["physical_actuator_fault"], "NOT INJECTED")
        self.assertEqual(summary["fault_compensation"], "NOT YET VALIDATED")
        self.assertEqual(summary["max_simultaneous_fault_uavs"], 0)
        self.assertEqual(summary["matlab_lstm_parameter_parity"], "PENDING")
        self.assertFalse(summary["setpoint_published"])

    def test_channel_and_timing_statistics_are_emitted(self):
        metrics = ShadowValidationMetrics(0.02, FAULT)
        metrics.update_timing(0.02, 0.02, 0.003, False)
        summary = metrics.summary(0.0, "shutdown", "temporary_python", "TEMPORARY_ZERO")
        self.assertAlmostEqual(summary["mean_frequency"], 50.0)
        self.assertAlmostEqual(summary["computation_time_p95"], 0.003)
        self.assertEqual(summary["deadline_misses"], 0)

    def test_two_simultaneous_fault_flags_raise(self):
        metrics = ShadowValidationMetrics(0.02, FAULT)
        rows = [
            {"x": 0.0, "y": 0.0, "h": 50.0,
             "Fault_Flag": 1.0 if index < 2 else 0.0}
            for index in range(4)
        ]
        links = [{source: True for source in range(4) if source != receiver}
                 for receiver in range(4)]
        with self.assertRaisesRegex(AssertionError, "multiple simultaneous"):
            metrics.update_cycle(
                30.0, [state()] * 4, rows, state()[:6],
                [result(index) for index in range(4)], links,
                [False, True, True, False])


if __name__ == "__main__":
    unittest.main()
