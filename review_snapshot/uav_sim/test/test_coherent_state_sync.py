#!/usr/bin/env python3

import math
import unittest
from dataclasses import dataclass

from uav_sim.coherent_state_sync import (
    CoherentStateSynchronizer,
    slerp_quaternion,
)


@dataclass(frozen=True)
class Sample:
    stamp: float
    value: float


def interpolate(left, right, alpha, stamp):
    return Sample(stamp, left.value + alpha * (right.value - left.value))


class CoherentStateSynchronizerTest(unittest.TestCase):
    def make_sync(self, history=6, wait=0.020, bracket=0.020):
        return CoherentStateSynchronizer(
            4, history, wait, bracket, lambda sample: sample.stamp,
            interpolate)

    def push_round(self, sync, stamps, generated=None):
        result = None
        for index, stamp in enumerate(stamps):
            candidate = sync.push(index, Sample(stamp, 10.0 * index + stamp),
                                  stamp if generated is None else generated)
            result = candidate or result
        return result

    def assert_coherent(self, group):
        self.assertIsNotNone(group)
        self.assertTrue(all(abs(sample.stamp - group.t_sync) < 1.0e-12
                            for sample in group.snapshots))
        self.assertAlmostEqual(group.post_sync_skew, 0.0)

    def test_four_in_phase_streams(self):
        sync = self.make_sync()
        group = self.push_round(sync, [1.0] * 4, generated=1.01)
        self.assert_coherent(group)
        self.assertAlmostEqual(group.pre_sync_skew, 0.0)

    def test_four_80hz_streams_with_phase_offsets(self):
        sync = self.make_sync()
        self.push_round(sync, [1.000, 1.002, 1.004, 1.006], generated=1.006)
        group = self.push_round(sync, [1.0125, 1.0145, 1.0165, 1.0185],
                                generated=1.0185)
        self.assert_coherent(group)
        self.assertAlmostEqual(group.t_sync, 1.0125)
        self.assertGreater(group.alphas[1], 0.0)

    def test_one_stream_delayed_four_ms(self):
        sync = self.make_sync()
        self.push_round(sync, [1.000, 1.000, 1.000, 0.996], generated=1.004)
        group = self.push_round(sync, [1.0125, 1.0125, 1.0125, 1.0085],
                                generated=1.0125)
        self.assert_coherent(group)
        self.assertAlmostEqual(group.t_sync, 1.0085)

    def test_missing_sample_does_not_fabricate_group(self):
        sync = self.make_sync()
        for index in range(3):
            self.assertIsNone(sync.push(index, Sample(1.0, 0.0), 1.0))
        self.assertIsNone(sync.push(0, Sample(1.0125, 0.0), 1.0125))

    def test_insufficient_history_rejects_unbracketed_stream(self):
        sync = self.make_sync(history=2)
        self.push_round(sync, [1.000, 1.005, 1.005, 1.005], generated=1.005)
        self.assertIsNone(sync.push(0, Sample(1.020, 0.0), 1.020))

    def test_quaternion_slerp(self):
        half = slerp_quaternion((0.0, 0.0, 0.0, 1.0),
                                (0.0, 0.0, 1.0, 0.0), 0.5)
        self.assertAlmostEqual(half[2], math.sqrt(0.5), places=7)
        self.assertAlmostEqual(half[3], math.sqrt(0.5), places=7)

    def test_duplicate_t_sync_is_not_generated_twice(self):
        sync = self.make_sync()
        first = self.push_round(sync, [1.0] * 4, generated=1.01)
        self.assert_coherent(first)
        self.assertIsNone(sync.push(1, Sample(1.005, 2.0), 1.01))


if __name__ == "__main__":
    unittest.main()
