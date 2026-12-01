#!/usr/bin/env python3
import os
import unittest
import yaml

from uav_sim.thrust_identification import scheduled_thrust, validate_thrust_identification


class ThrustIdentificationTest(unittest.TestCase):
    def setUp(self):
        path = os.path.join(os.path.dirname(os.path.dirname(__file__)), "config", "thrust_identification.yaml")
        with open(path, encoding="utf-8") as stream:
            self.config = validate_thrust_identification(yaml.safe_load(stream))

    def test_half_open_schedule_and_safe_bounds(self):
        self.assertEqual(scheduled_thrust(self.config, 7.999)[1], "settle_trim")
        self.assertEqual(scheduled_thrust(self.config, 8.0)[1], "sweep_033")
        for segment in self.config["segments"]:
            self.assertGreaterEqual(segment["thrust"], 0.30)
            self.assertLessEqual(segment["thrust"], 0.45)

    def test_four_steps_return_to_trim(self):
        steps = [x for x in self.config["segments"] if x["kind"] == "step"]
        self.assertEqual([round(x["thrust"] - self.config["trim"], 3) for x in steps],
                         [0.02, -0.02, 0.04, -0.04])


if __name__ == "__main__":
    unittest.main()
