#!/usr/bin/env python3

import math
import unittest

from aco_swarm_bridge.task_protocol import (
    TaskProtocolError,
    normalize_message,
    normalize_task,
)


class TaskProtocolTest(unittest.TestCase):
    def test_normalizes_one_task(self):
        task = normalize_task(
            {"uav_id": 0, "waypoints": [[1, 2, 30], [3.5, 4, 30]]}, 8)
        self.assertEqual(task["frame_id"], "map")
        self.assertEqual(task["waypoints"][1], [3.5, 4.0, 30.0])

    def test_accepts_aggregate_message(self):
        tasks = normalize_message({"paths": [
            {"uav_id": 0, "waypoints": [[1, 2, 3]]},
            {"uav_id": 7, "waypoints": [[4, 5, 6]]},
        ]}, 8)
        self.assertEqual([task["uav_id"] for task in tasks], [0, 7])

    def test_rejects_out_of_range_uav(self):
        with self.assertRaises(TaskProtocolError):
            normalize_task({"uav_id": 8, "waypoints": [[1, 2, 3]]}, 8)

    def test_rejects_fractional_uav_id(self):
        with self.assertRaises(TaskProtocolError):
            normalize_task({"uav_id": 1.5, "waypoints": [[1, 2, 3]]}, 8)

    def test_rejects_non_finite_coordinate(self):
        with self.assertRaises(TaskProtocolError):
            normalize_task(
                {"uav_id": 1, "waypoints": [[math.nan, 2, 3]]}, 8)

    def test_rejects_duplicate_uav_in_aggregate(self):
        with self.assertRaises(TaskProtocolError):
            normalize_message({"paths": [
                {"uav_id": 2, "waypoints": [[1, 2, 3]]},
                {"uav_id": 2, "waypoints": [[4, 5, 6]]},
            ]}, 8)


if __name__ == "__main__":
    unittest.main()
