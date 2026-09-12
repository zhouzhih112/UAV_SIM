import math
import unittest

from uav_sim_hil.fixed_time import wrap_to_pi
from uav_sim_hil.position_to_x2 import (
    TANGENT_SPEED,
    VECTOR_NORM,
    decompose_correction,
    position_to_x2,
    trajectory_frame,
)


def scaled(vector, scale):
    return tuple(scale * value for value in vector)


class PositionToX2MappingTest(unittest.TestCase):
    def test_zero_correction(self):
        result = position_to_x2(17.0, 0.4, 0.08, (0.0, 0.0, 0.0))
        self.assertAlmostEqual(result["desired_x2"][0], 17.0)
        self.assertAlmostEqual(wrap_to_pi(result["desired_x2"][1] - 0.4), 0.0)
        self.assertAlmostEqual(result["desired_x2"][2], 0.08)

    def test_pure_positive_and_negative_along(self):
        e_t, _, _ = trajectory_frame(0.4, 0.08)
        for amount in (2.0, -2.0):
            correction = scaled(e_t, amount)
            for mode in (VECTOR_NORM, TANGENT_SPEED):
                result = position_to_x2(
                    17.0, 0.4, 0.08, correction, mode=mode
                )
                self.assertAlmostEqual(result["desired_x2"][0], 17.0 + amount)

    def test_pure_lateral_changes_direction_not_tangent_speed(self):
        _, e_cross, _ = trajectory_frame(0.0, 0.0)
        correction = scaled(e_cross, 3.0)
        vector = position_to_x2(17.0, 0.0, 0.0, correction, VECTOR_NORM)
        tangent = position_to_x2(17.0, 0.0, 0.0, correction, TANGENT_SPEED)
        self.assertGreater(vector["desired_x2"][0], 17.0)
        self.assertAlmostEqual(tangent["desired_x2"][0], 17.0)
        self.assertGreater(tangent["desired_x2"][1], 0.0)

    def test_pure_normal_changes_direction_not_tangent_speed(self):
        _, _, e_normal = trajectory_frame(0.0, 0.0)
        correction = scaled(e_normal, 2.0)
        vector = position_to_x2(17.0, 0.0, 0.0, correction, VECTOR_NORM)
        tangent = position_to_x2(17.0, 0.0, 0.0, correction, TANGENT_SPEED)
        self.assertGreater(vector["desired_x2"][0], 17.0)
        self.assertAlmostEqual(tangent["desired_x2"][0], 17.0)
        self.assertGreater(tangent["desired_x2"][2], 0.0)

    def test_mixed_scalar_speed_uses_only_along_component(self):
        e_t, e_cross, e_normal = trajectory_frame(0.3, 0.06)
        correction = tuple(
            1.2 * e_t[i] + 4.0 * e_cross[i] - 2.0 * e_normal[i]
            for i in range(3)
        )
        result = position_to_x2(17.0, 0.3, 0.06, correction, TANGENT_SPEED)
        self.assertAlmostEqual(result["desired_x2"][0], 18.2)

    def test_vector_norm_reproduces_full_vector_formula(self):
        v_ref, chi, gamma = 17.0, -0.8, 0.11
        correction = (1.3, -2.1, 0.7)
        result = position_to_x2(
            v_ref, chi, gamma, correction, VECTOR_NORM
        )
        e_t, _, _ = trajectory_frame(chi, gamma)
        full = tuple(
            v_ref * e_t[index] + correction[index] for index in range(3)
        )
        expected_speed = math.sqrt(sum(value * value for value in full))
        expected_chi = math.atan2(full[1], full[0])
        expected_gamma = math.atan2(full[2], math.hypot(full[0], full[1]))
        self.assertAlmostEqual(result["desired_x2"][0], expected_speed)
        self.assertAlmostEqual(result["desired_x2"][1], expected_chi)
        self.assertAlmostEqual(result["desired_x2"][2], expected_gamma)

    def test_heading_wrap_near_pi(self):
        for chi in (math.pi - 1.0e-8, -math.pi + 1.0e-8):
            result = position_to_x2(17.0, chi, 0.0, (0.0, 0.0, 0.0))
            self.assertAlmostEqual(
                wrap_to_pi(result["desired_x2"][1] - chi), 0.0
            )

    def test_nonzero_gamma_frame_is_orthonormal_and_reconstructs(self):
        frame = trajectory_frame(1.1, 0.17)
        for left in range(3):
            for right in range(3):
                dot = sum(a * b for a, b in zip(frame[left], frame[right]))
                self.assertAlmostEqual(dot, 1.0 if left == right else 0.0)
        correction = (1.2, -3.4, 2.1)
        result = decompose_correction(correction, 1.1, 0.17)
        for actual, reconstructed in zip(correction, result["reconstructed"]):
            self.assertAlmostEqual(actual, reconstructed)


if __name__ == "__main__":
    unittest.main()
