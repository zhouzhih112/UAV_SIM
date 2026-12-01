import unittest

from uav_sim_hil.attitude_id_excitation import AttitudeIdExcitation


class Phase316IdCausalityTest(unittest.TestCase):
    def test_future_samples_do_not_change_current_command(self):
        config = {"enabled": True, "uav_id": 1, "scale": 1.0}
        first = AttitudeIdExcitation(config, dt=0.02)
        second = AttitudeIdExcitation(config, dt=0.02)
        a = first.step(20.0, 0.02, -0.01, active=True, selected_uav=True)
        # A different future query must not retroactively alter the already
        # returned sample or require knowledge of the future waveform.
        first.step(20.02, 0.02, -0.01, active=True, selected_uav=True)
        b = second.step(20.0, 0.02, -0.01, active=True, selected_uav=True)
        self.assertAlmostEqual(a["delta_roll_applied"], b["delta_roll_applied"])
        self.assertAlmostEqual(a["delta_pitch_applied"], b["delta_pitch_applied"])

    def test_nonmonotonic_time_does_not_create_future_lookahead(self):
        exc = AttitudeIdExcitation({"enabled": True}, dt=0.02)
        result = exc.step(20.0, 0.0, 0.0, active=True, selected_uav=True)
        repeat = exc.step(19.0, 0.0, 0.0, active=True, selected_uav=True)
        self.assertTrue(abs(repeat["delta_roll_applied"]) <= 12.0 * 0.02 + 1e-9)
        self.assertTrue(abs(repeat["delta_pitch_applied"]) <= 6.0 * 0.02 + 1e-9)
        self.assertTrue(result["enabled"])


if __name__ == "__main__":
    unittest.main()
