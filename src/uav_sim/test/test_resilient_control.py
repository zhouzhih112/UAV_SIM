#!/usr/bin/env python3

import math
import unittest

from uav_sim.resilient_control import (
    FAULT_BIAS,
    FAULT_RHO,
    apply_actuator_fault,
    compensate_known_fault,
    coordinated_bank_from_acceleration,
    cooperative_velocity_command,
    effective_channel_command,
    effective_lateral_to_alpha_bank,
    guidance_bank_to_px4_roll,
    limit_effective_command,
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

    def test_formation_scale_only_relaxes_neighbor_correction(self):
        common = dict(
            reference_position=(10.0, 0.0, 50.0),
            reference_velocity=(20.0, 0.0, 0.0),
            actual_position=(9.0, 2.0, 50.0),
            actual_velocity=(20.0, 0.0, 0.0),
            neighbors=[((5.0, 0.0, 50.0), (0.0, 0.0, 50.0), 1.0)],
            position_gain=0.2, velocity_gain=0.0, formation_gain=0.3,
            minimum_speed=0.0, maximum_speed=100.0,
        )
        full, tracking_full, formation_full = cooperative_velocity_command(
            formation_scale=1.0, **common
        )
        relaxed, tracking_relaxed, formation_relaxed = cooperative_velocity_command(
            formation_scale=0.0, **common
        )
        self.assertEqual(tracking_full, tracking_relaxed)
        self.assertEqual(formation_full, formation_relaxed)
        self.assertNotEqual(full, relaxed)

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

    def test_oracle_limit_preserves_unsaturated_inverse(self):
        nominal = (28.0, -0.04, 0.0)
        rho = (0.9, 0.7, 0.8)
        bias = (-0.15, -0.05, -0.25)
        raw = compensate_known_fault(nominal, rho, bias, True)
        limited, saturated = limit_effective_command(raw)
        self.assertEqual(saturated, (False, False, False))
        faulted = apply_actuator_fault(limited, rho, bias, True)
        for actual, expected in zip(faulted, nominal):
            self.assertAlmostEqual(actual, expected, places=12)

    def test_oracle_limit_reports_physical_saturation(self):
        limited, saturated = limit_effective_command(
            (100.0, 1.0, -1.0),
            longitudinal_limits=(1.0, 80.0),
            alpha_limit=0.35,
            bank_limit=0.45,
        )
        self.assertEqual(limited[0], 80.0)
        self.assertTrue(all(saturated))
        alpha, bank = effective_lateral_to_alpha_bank(limited[1], limited[2])
        self.assertLessEqual(abs(alpha), 0.35 + 1.0e-12)
        self.assertLessEqual(abs(bank), 0.45 + 1.0e-12)

    def test_authoritative_fault_is_elementwise_in_effective_channel_order(self):
        command = (2.0, 0.10, -0.20)
        faulted = apply_actuator_fault(
            command, FAULT_RHO[3], FAULT_BIAS[3], active=True
        )
        self.assertEqual(FAULT_RHO[3], (0.70, 0.80, 0.90))
        self.assertEqual(FAULT_BIAS[3], (-0.30, -0.20, -0.25))
        self.assertAlmostEqual(faulted[0], 0.70 * 2.0 - 0.30)
        self.assertAlmostEqual(faulted[1], 0.80 * 0.10 - 0.20)
        self.assertAlmostEqual(faulted[2], 0.90 * -0.20 - 0.25)

    def test_convention_a_removes_excel_trim_before_fault_boundary(self):
        command = effective_channel_command(
            28.6, 28.0, 0.10, 0.08, convention_a=True
        )
        self.assertAlmostEqual(command[0], 0.6)
        self.assertEqual(command[1:], (0.10, 0.08))
        faulted = apply_actuator_fault(
            command, (0.75, 0.85, 0.70), (-0.25, -0.10, -0.20), True
        )
        self.assertAlmostEqual(faulted[0], 0.75 * 0.6 - 0.25)

    def test_negative_psi3_fault_preserves_effective_vector_quadrant(self):
        psi2, psi3 = -0.05, -0.14
        alpha, bank = effective_lateral_to_alpha_bank(psi2, psi3)
        self.assertLess(alpha, 0.0)
        self.assertLess(abs(bank), math.pi / 2.0)
        self.assertAlmostEqual(alpha * math.sin(bank), psi2)
        self.assertAlmostEqual(alpha * math.cos(bank), psi3)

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
