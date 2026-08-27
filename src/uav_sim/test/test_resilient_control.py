#!/usr/bin/env python3

import unittest

from uav_sim.resilient_control import (
    FAULT_BIAS,
    FAULT_RHO,
    apply_actuator_fault,
    compensate_known_fault,
    coordinated_bank_from_acceleration,
    cooperative_velocity_command,
    guidance_bank_to_px4_roll,
    limited_acceleration_preview,
    predict_position,
)


class ResilientControlMathTest(unittest.TestCase):
    def test_acceleration_preview_is_bounded_before_it_enters_guidance(self):
        preview, limited = limited_acceleration_preview(
            velocity=(20.0, 0.0, 0.0),
            acceleration=(6.0, 8.0, 0.0),
            preview_time=0.5,
            maximum_acceleration=4.0,
        )
        for actual, expected in zip(limited, (2.4, 3.2, 0.0)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(preview, (21.2, 1.6, 0.0)):
            self.assertAlmostEqual(actual, expected)

    def test_left_turn_acceleration_produces_positive_guidance_bank(self):
        bank = coordinated_bank_from_acceleration(
            velocity=(20.0, 0.0, 0.0),
            acceleration=(0.0, 2.0, 0.0),
        )
        self.assertGreater(bank, 0.0)

    def test_enu_left_turn_bank_becomes_negative_px4_roll(self):
        self.assertAlmostEqual(guidance_bank_to_px4_roll(0.20), -0.20)
        self.assertAlmostEqual(guidance_bank_to_px4_roll(-0.15), 0.15)
        self.assertAlmostEqual(guidance_bank_to_px4_roll(0.0), 0.0)

    def test_position_feedback_has_the_correct_sign(self):
        command, tracking_error, formation_error = cooperative_velocity_command(
            reference_position=(10.0, 0.0, 50.0),
            reference_velocity=(20.0, 0.0, 0.0),
            actual_position=(0.0, 0.0, 50.0),
            actual_velocity=(20.0, 0.0, 0.0),
            neighbors=[],
            position_gain=0.2,
            velocity_gain=0.0,
            formation_gain=0.0,
            minimum_speed=10.0,
            maximum_speed=30.0,
        )
        self.assertGreater(command[0], 20.0)
        self.assertAlmostEqual(tracking_error, 10.0)
        self.assertAlmostEqual(formation_error, 0.0)

    def test_known_fault_precompensation_recovers_nominal_control(self):
        nominal = (28.0, 0.01, 0.08)
        rho = FAULT_RHO[0]
        bias = FAULT_BIAS[0]
        uncompensated = apply_actuator_fault(nominal, rho, bias, active=True)
        self.assertNotEqual(uncompensated, nominal)

        before_fault = compensate_known_fault(
            nominal, rho, bias, active=True
        )
        applied = apply_actuator_fault(
            before_fault, rho, bias, active=True
        )
        for actual, expected in zip(applied, nominal):
            self.assertAlmostEqual(actual, expected, places=12)

    def test_dos_predictor_advances_the_last_neighbor_state(self):
        held = predict_position(
            (10.0, 2.0, 50.0),
            (20.0, 1.0, 0.0),
            age=2.0,
            use_predictor=False,
        )
        predicted = predict_position(
            (10.0, 2.0, 50.0),
            (20.0, 1.0, 0.0),
            age=2.0,
            use_predictor=True,
        )
        self.assertEqual(held, (10.0, 2.0, 50.0))
        self.assertEqual(predicted, (50.0, 4.0, 50.0))


if __name__ == "__main__":
    unittest.main()
