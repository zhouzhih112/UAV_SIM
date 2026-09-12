#!/usr/bin/env python3
import math
import unittest

from uav_sim.r11_state_resampler import (
    TimestampAwareStateResampler,
    TimestampedState,
)


def sample(stamp, position, seq):
    return TimestampedState(
        stamp=stamp,
        position=(position, 0.0, 0.0),
        velocity=(10.0, 0.0, 0.0),
        quaternion=(0.0, 0.0, 0.0, 1.0),
        seq=seq,
        receive_time=stamp + 0.012,
    )


class TimestampAwareStateResamplerTest(unittest.TestCase):
    def test_midpoint_is_causal_and_interpolates_atomic_state(self):
        resampler = TimestampAwareStateResampler(history_size=4, delay_s=0.010)
        resampler.push(sample(0.000, 0.0, 1))
        resampler.push(sample(0.020, 0.2, 2))
        result = resampler.sample()
        self.assertTrue(result.used_interpolation)
        self.assertAlmostEqual(result.target_stamp, 0.010, places=9)
        self.assertAlmostEqual(result.state.position[0], 0.1, places=9)
        self.assertAlmostEqual(result.state.velocity[0], 10.0, places=9)
        self.assertEqual(result.lower_seq, 1)
        self.assertEqual(result.upper_seq, 2)

    def test_duplicate_and_late_stamps_do_not_create_samples(self):
        resampler = TimestampAwareStateResampler(history_size=4, delay_s=0.005)
        resampler.push(sample(1.0, 1.0, 1))
        resampler.push(sample(1.0, 2.0, 2))
        resampler.push(sample(0.9, 9.0, 3))
        self.assertEqual(len(resampler.history), 1)
        self.assertAlmostEqual(resampler.history[0].position[0], 2.0)

    def test_interpolated_quaternion_is_normalized(self):
        resampler = TimestampAwareStateResampler(history_size=4, delay_s=0.010)
        resampler.push(TimestampedState(
            0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 2.0), 1, 0.0))
        resampler.push(TimestampedState(
            0.020, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
            (0.0, 0.0, 2.0, 0.0), 2, 0.020))
        result = resampler.sample()
        norm = math.sqrt(sum(value * value for value in result.state.quaternion))
        self.assertAlmostEqual(norm, 1.0, places=9)


if __name__ == "__main__":
    unittest.main()
