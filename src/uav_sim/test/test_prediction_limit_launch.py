#!/usr/bin/env python3

import os
import unittest
import xml.etree.ElementTree as ET


class PredictionLimitLaunchTest(unittest.TestCase):
    def setUp(self):
        self.package_root = os.path.dirname(
            os.path.dirname(os.path.realpath(__file__))
        )

    def _root(self, name):
        return ET.parse(
            os.path.join(self.package_root, "launch", name)
        ).getroot()

    def test_backend_keeps_legacy_default_and_wires_controller_parameter(self):
        root = self._root("fixed_wing_backend.launch")
        arguments = {item.attrib["name"]: item for item in root.findall("arg")}
        self.assertEqual(arguments["prediction_limit"].attrib["default"], "5.0")
        controller = next(
            node for node in root.findall("node")
            if node.attrib.get("name") == "resilient_trajectory_controller"
        )
        parameters = {
            item.attrib["name"]: item.attrib["value"]
            for item in controller.findall("param")
        }
        self.assertEqual(parameters["prediction_limit"], "$(arg prediction_limit)")

    def test_paper_launch_forwards_candidate_override(self):
        root = self._root("paper_experiment.launch")
        arguments = {item.attrib["name"]: item for item in root.findall("arg")}
        self.assertEqual(arguments["prediction_limit"].attrib["default"], "5.0")
        backend = next(
            item for item in root.findall("include")
            if item.attrib["file"].endswith("/fixed_wing_backend.launch")
        )
        forwarded = {
            item.attrib["name"]: item.attrib["value"]
            for item in backend.findall("arg")
        }
        self.assertEqual(forwarded["prediction_limit"], "$(arg prediction_limit)")
        self.assertEqual(
            forwarded["fault_compensation_mode"],
            "$(arg fault_compensation_mode)",
        )


if __name__ == "__main__":
    unittest.main()
