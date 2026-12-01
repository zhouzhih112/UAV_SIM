import math
import unittest

from uav_sim.hil_atomic_frame import (
    FRAME_SIZE, body_to_local_velocity, causal_align, decode, encode,
)


class HilAtomicFrameTest(unittest.TestCase):
    def test_round_trip_and_missing_link(self):
        record = {
            "source_stamp": 10.0, "source_seq": 7,
            "position": (1.0, 2.0, 3.0),
            "velocity": (4.0, 5.0, 6.0),
            "quaternion": (0.0, 0.0, 0.0, 1.0),
        }
        values = encode(12, 10.02, [record, None, record, None])
        self.assertEqual(len(values), FRAME_SIZE)
        frame = decode(values)
        self.assertEqual(frame["epoch"], 12)
        self.assertEqual(frame["target_stamp"], 10.02)
        self.assertIsNone(frame["records"][1])
        self.assertEqual(frame["records"][2]["source_seq"], 7)

    def test_causal_alignment_is_bounded(self):
        self.assertEqual(
            causal_align((1, 2, 3), (2, 0, -2), 4.0, 4.2, 0.05),
            (1.1, 2.0, 2.9))
        self.assertEqual(
            causal_align((1, 2, 3), (2, 0, -2), 5.0, 4.2, 0.05),
            (1.0, 2.0, 3.0))

    def test_body_to_local_velocity(self):
        half = math.sqrt(0.5)
        rotated = body_to_local_velocity((1, 0, 0), (0, 0, half, half))
        self.assertAlmostEqual(rotated[0], 0.0, places=12)
        self.assertAlmostEqual(rotated[1], 1.0, places=12)
        self.assertAlmostEqual(rotated[2], 0.0, places=12)


if __name__ == "__main__":
    unittest.main()
