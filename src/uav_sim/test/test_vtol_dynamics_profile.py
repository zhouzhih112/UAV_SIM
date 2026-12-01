#!/usr/bin/env python3

import os
import unittest
import xml.etree.ElementTree as ET

from uav_sim.vtol_dynamics_profile import apply_profile_to_sdf, load_profiles


class VtolDynamicsProfileTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        workspace_src = os.path.dirname(package_root)
        cls.sdf_path = os.path.join(
            workspace_src,
            "models",
            "models",
            "standard_vtol_gimbal",
            "vtol_0.sdf",
        )
        cls.profile_path = os.path.join(
            package_root, "config", "vtol_dynamics_profiles.yaml"
        )
        cls.profiles = load_profiles(cls.profile_path)

    def test_standard_profile_does_not_change_parameters(self):
        xml, report = apply_profile_to_sdf(
            self.sdf_path, "standard", self.profiles
        )
        root = ET.fromstring(xml)
        self.assertFalse(report["modified"])
        self.assertEqual(
            float(root.findtext("model/link[@name='base_link']/inertial/mass")),
            5.0,
        )

    def test_matlab_25kg_profile_scales_the_complete_plant(self):
        xml, report = apply_profile_to_sdf(
            self.sdf_path, "matlab_25kg_scaled", self.profiles
        )
        root = ET.fromstring(xml)
        self.assertTrue(report["modified"])
        self.assertEqual(report["lift_plugin_count"], 4)
        self.assertEqual(report["motor_plugin_count"], 5)
        self.assertAlmostEqual(
            float(root.findtext("model/link[@name='base_link']/inertial/mass")),
            25.0,
        )
        self.assertAlmostEqual(
            float(root.findtext(
                "model/link[@name='base_link']/inertial/inertia/ixx"
            )),
            5.0 * 0.477708333333,
        )

        lift_plugins = [
            plugin for plugin in root.findall(".//plugin")
            if plugin.attrib.get("filename") == "libLiftDragPlugin.so"
        ]
        self.assertEqual(
            [float(plugin.findtext("area")) for plugin in lift_plugins],
            [2.5, 2.5, 0.05, 0.1],
        )
        self.assertTrue(all(
            float(plugin.findtext("air_density")) == 1.225
            and float(plugin.findtext("cla")) == 5.0
            for plugin in lift_plugins
        ))

        motor_plugins = [
            plugin for plugin in root.findall(".//plugin")
            if plugin.attrib.get("filename") == "libgazebo_motor_model.so"
        ]
        motor_constants = [
            float(plugin.findtext("motorConstant")) for plugin in motor_plugins
        ]
        self.assertEqual(motor_constants[:4], [1.0e-4] * 4)
        self.assertAlmostEqual(motor_constants[4], 5.0 * 8.54858e-6)

        # Four lift motors retain the stock model's approximately 3.67:1
        # maximum static thrust-to-weight ratio after fivefold scaling.
        maximum_vertical_thrust = 4.0 * motor_constants[0] * 1500.0 ** 2
        self.assertGreater(maximum_vertical_thrust / (25.0 * 9.81), 3.5)

    def test_unknown_profile_is_rejected(self):
        with self.assertRaises(ValueError):
            apply_profile_to_sdf(self.sdf_path, "not_a_profile", self.profiles)


if __name__ == "__main__":
    unittest.main()

