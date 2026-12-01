import math
import unittest

from uav_sim_hil.attitude_id_excitation import AttitudeIdExcitation, DEG


class AttitudeIdExcitationTest(unittest.TestCase):
    def make(self, **overrides):
        config = {"enabled": True, "uav_id": 1, "scale": 1.0}
        config.update(overrides)
        return AttitudeIdExcitation(config, dt=0.02, roll_limit=0.45, pitch_limit=0.65)

    def test_disabled_wrong_uav_and_preformal_are_zero(self):
        disabled = AttitudeIdExcitation({"enabled": False})
        self.assertEqual(disabled.step(20.0, 0.1, 0.1, active=True, selected_uav=True)["delta_roll_applied"], 0.0)
        wrong = self.make()
        self.assertEqual(wrong.step(20.0, 0.1, 0.1, active=True, selected_uav=False)["delta_pitch_applied"], 0.0)
        pre = self.make()
        self.assertEqual(pre.step(9.0, 0.1, 0.1, active=True, selected_uav=True)["envelope"], 0.0)

    def test_envelope_continuity_and_bounds(self):
        exc = self.make()
        left = exc.step(10.0, 0.0, 0.0, active=True, selected_uav=True)
        mid = exc.step(12.5, 0.0, 0.0, active=True, selected_uav=True)
        right = exc.step(15.0, 0.0, 0.0, active=True, selected_uav=True)
        self.assertAlmostEqual(left["envelope"], 0.0, places=8)
        self.assertAlmostEqual(mid["envelope"], 0.5, places=8)
        self.assertAlmostEqual(right["envelope"], 1.0, places=8)
        for t in (15.0, 30.0, 74.99, 75.0, 77.5, 80.0):
            result = exc.step(t, 0.0, 0.0, active=True, selected_uav=True)
            self.assertLessEqual(abs(result["delta_roll_requested"]), 2.50 * DEG + 1.0e-9)
            self.assertLessEqual(abs(result["delta_pitch_requested"]), 1.25 * DEG + 1.0e-9)

    def test_rate_limits_and_safe_ramp_out(self):
        exc = self.make()
        previous = exc.step(15.0, 0.0, 0.0, active=True, selected_uav=True)
        current = exc.step(15.02, 0.0, 0.0, active=True, selected_uav=True)
        self.assertLessEqual(abs(current["delta_roll_applied"] - previous["delta_roll_applied"]), 12.0 * DEG * .02 + 1e-8)
        self.assertLessEqual(abs(current["delta_pitch_applied"] - previous["delta_pitch_applied"]), 6.0 * DEG * .02 + 1e-8)
        ramp = exc.step(15.04, 0.0, 0.0, active=False, selected_uav=True)
        self.assertLessEqual(abs(ramp["delta_roll_applied"]), abs(current["delta_roll_applied"]) + 1e-8)

    def test_frequency_groups_are_separated_and_deterministic(self):
        a = self.make(); b = self.make()
        self.assertEqual(a.roll_frequencies, (0.18, 0.34, 0.50, 0.66))
        self.assertEqual(a.pitch_frequencies, (0.26, 0.42, 0.58, 0.74))
        self.assertEqual(a.roll_phases, b.roll_phases)
        self.assertEqual(a.pitch_phases, b.pitch_phases)
        self.assertFalse(set(a.roll_frequencies) & set(a.pitch_frequencies))

    def test_pretest_profile_uses_short_envelope(self):
        exc = self.make(profile="pretest_30s")
        self.assertAlmostEqual(exc.schedule[0], 5.0)
        self.assertAlmostEqual(exc.schedule[1], 8.0)
        self.assertAlmostEqual(exc.schedule[2], 22.0)
        self.assertAlmostEqual(exc.schedule[3], 25.0)

    def test_nonselected_calls_do_not_reset_selected_slew_state(self):
        exc = self.make()
        selected = exc.step(20.0, 0.0, 0.0, active=True, selected_uav=True)
        exc.step(20.0, 0.0, 0.0, active=True, selected_uav=False)
        next_selected = exc.step(20.02, 0.0, 0.0, active=True, selected_uav=True)
        self.assertLessEqual(
            abs(next_selected["delta_roll_applied"] - selected["delta_roll_applied"]),
            12.0 * DEG * 0.02 + 1e-8)

    def test_attitude_id_noop_before_experiment(self):
        exc = self.make(profile="pretest_30s")
        for t in (0.0, 7.25, 20.0, 1234.5):
            result = exc.step(
                t, 0.13, -0.21, active=False, selected_uav=True)
            self.assertEqual(result["delta_roll_requested"], 0.0)
            self.assertEqual(result["delta_pitch_requested"], 0.0)
            self.assertEqual(result["delta_roll_applied"], 0.0)
            self.assertEqual(result["delta_pitch_applied"], 0.0)
            self.assertEqual(result["roll_cmd_applied"], 0.13)
            self.assertEqual(result["pitch_cmd_applied"], -0.21)

    def test_disabled_and_enabled_scale_zero_commands_are_identical(self):
        disabled = AttitudeIdExcitation({"enabled": False}, dt=0.02)
        zero_scale = self.make(scale=0.0, profile="pretest_30s")
        thrust_stream = (0.31, 0.42, 0.57, 0.49, 0.36)
        for index, thrust in enumerate(thrust_stream):
            t = 5.0 + index * 4.0
            nominal_roll = 0.07 * math.sin(t)
            nominal_pitch = -0.04 * math.cos(t)
            left = disabled.step(
                t, nominal_roll, nominal_pitch,
                active=True, selected_uav=True)
            right = zero_scale.step(
                t, nominal_roll, nominal_pitch,
                active=True, selected_uav=True)
            disabled_command = (
                left["roll_cmd_applied"], left["pitch_cmd_applied"], thrust)
            zero_scale_command = (
                right["roll_cmd_applied"], right["pitch_cmd_applied"], thrust)
            # Excitation has no thrust input or output, so the controller's
            # existing thrust value is the third, exactly pass-through field.
            self.assertEqual(disabled_command, zero_scale_command)


if __name__ == "__main__":
    unittest.main()
