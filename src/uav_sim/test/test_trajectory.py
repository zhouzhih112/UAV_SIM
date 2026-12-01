#!/usr/bin/env python3

import math
import os
import unittest
import xml.etree.ElementTree as ET

from uav_sim.excel_workbook import (
    COLUMNS, DEFAULT_WORKBOOK, LINK_NAMES, UAV_NAMES,
    load_communication_links, load_workbook,
)
from uav_sim.model_sdf import prepare_px4_vtol_sdf
from uav_sim.vtol_transition_profile import resolve_transition_speed_profile
from uav_sim.trajectory import (
    SmoothedTrajectoryDifferentiator,
    causal_align_position,
    make_vtol_takeoff_profile,
    mission_frame_offset,
    row_to_body_rates,
    row_to_body_velocity,
    row_to_rpy,
    sample_takeoff,
)


def kinematic_row(time_value, x, chi=0.0, speed=0.0):
    return {
        "Time": float(time_value),
        "x": float(x),
        "y": 0.0,
        "h": 50.0,
        "V": float(speed),
        "chi": float(chi),
        "gamma": 0.0,
        "mu": 0.0,
        "alpha": 0.0,
        "beta": 0.0,
    }


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def matrix_vector(matrix, vector):
    return tuple(sum(matrix[row][column] * vector[column] for column in range(3)) for row in range(3))


class WorkbookTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        cls.workbook_path = os.path.join(package_root, "data", DEFAULT_WORKBOOK)
        cls.data = load_workbook(cls.workbook_path)
        cls.communication_data = load_communication_links(cls.workbook_path)

    def test_four_vehicle_sheets_and_sampling(self):
        self.assertEqual(tuple(self.data), UAV_NAMES)
        for name in UAV_NAMES:
            rows = self.data[name]
            self.assertEqual(len(rows), 18001)
            self.assertAlmostEqual(rows[0]["Time"], 0.0)
            self.assertAlmostEqual(rows[1]["Time"] - rows[0]["Time"], 0.005)
            self.assertAlmostEqual(rows[-1]["Time"], 90.0)
            self.assertEqual(tuple(rows[0]), COLUMNS)
            self.assertTrue(all(
                row["Fault_Flag"] in (0.0, 1.0)
                and row["DoS_Flag"] in (0.0, 1.0)
                for row in rows
            ))

    def test_causal_state_alignment_projects_and_bounds_pose_age(self):
        projected = causal_align_position(
            (1.0, 2.0, 3.0), (10.0, -2.0, 1.0), 5.0, 5.02, 0.05
        )
        for actual, expected in zip(projected, (1.2, 1.96, 3.02)):
            self.assertAlmostEqual(actual, expected)
        bounded = causal_align_position(
            (1.0, 2.0, 3.0), (10.0, -2.0, 1.0), 5.0, 6.0, 0.05
        )
        for actual, expected in zip(bounded, (1.5, 1.9, 3.05)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(
            causal_align_position(
                (1.0, 2.0, 3.0), (10.0, -2.0, 1.0), 6.0, 5.0, 0.05
            ),
            (1.0, 2.0, 3.0),
        )


    def test_communication_matrix_matches_all_physical_dos_intervals(self):
        rows = self.communication_data
        self.assertEqual(len(rows), 18001)
        self.assertEqual(tuple(name for name in rows[0] if name != "Time"), LINK_NAMES)
        expected_initial = {
            "a12": 1.0, "a13": 1.0, "a14": 0.0,
            "a21": 0.0, "a23": 0.0, "a24": 1.0,
            "a31": 1.0, "a32": 0.0, "a34": 1.0,
            "a41": 1.0, "a42": 1.0, "a43": 0.0,
        }
        self.assertEqual(
            {name: rows[0][name] for name in LINK_NAMES}, expected_initial)
        expected = {
            "a41": (10.0, 17.0), "a13": (20.0, 28.0),
            "a24": (35.0, 42.0), "a31": (40.0, 48.0),
            "a42": (50.0, 57.0),
        }
        for link, (start, end) in expected.items():
            self.assertEqual(rows[int(start / 0.005)][link], 0.0)
            self.assertEqual(rows[int(end / 0.005)][link], 1.0)

    def test_receiver_dos_flags_match_excel_events(self):
        expected = {
            "UAV1": ((10.0, 17.0), (40.0, 48.0)),
            "UAV2": ((15.0, 22.0), (50.0, 57.0)),
            "UAV3": ((20.0, 28.0), (65.0, 71.0)),
            "UAV4": ((35.0, 42.0),),
        }
        for name, windows in expected.items():
            rows = self.data[name]
            for start, end in windows:
                self.assertEqual(rows[int(start / 0.005)]["DoS_Flag"], 1.0)
                self.assertEqual(rows[int(end / 0.005)]["DoS_Flag"], 0.0)

    def test_smooth_reference_keeps_faults_out_of_the_exported_state(self):
        rows = self.data["UAV1"]
        self.assertAlmostEqual(rows[0]["V"], 14.0, places=9)
        self.assertAlmostEqual(rows[0]["chi"], 0.0, places=9)
        self.assertAlmostEqual(rows[0]["h"], 50.0, places=9)
        dos_row = rows[int(22.0 / 0.005)]
        nominal_heading = 0.16 * math.sin(2.0 * math.pi * 22.0 / 60.0)
        self.assertAlmostEqual(dos_row["chi"], nominal_heading, places=9)

        before_event = rows[int(29.995 / 0.005)]
        event_time = rows[int(30.0 / 0.005)]
        self.assertLess(abs(before_event["T"] - event_time["T"]), 0.01)
        nominal_height = 50.0 + 1.5 * math.sin(2.0 * math.pi * 33.0 / 45.0)
        self.assertAlmostEqual(
            rows[int(33.0 / 0.005)]["h"], nominal_height, places=9
        )

    def test_attitude_and_velocity_mapping_reproduce_flight_path(self):
        row = self.data["UAV1"][9000]
        rotation = rpy_matrix(*row_to_rpy(row))
        world_velocity = matrix_vector(rotation, row_to_body_velocity(row))
        expected = (
            row["V"] * math.cos(row["gamma"]) * math.cos(row["chi"]),
            row["V"] * math.cos(row["gamma"]) * math.sin(row["chi"]),
            row["V"] * math.sin(row["gamma"]),
        )
        for actual, wanted in zip(world_velocity, expected):
            self.assertAlmostEqual(actual, wanted, places=9)

    def test_gazebo_pitch_and_body_rate_signs(self):
        row = {
            "mu": 0.0, "gamma": -0.03, "alpha": 0.08,
            "beta": 0.0, "chi": 0.4, "p": 0.1, "q": 0.2, "r": -0.3,
        }
        roll, pitch, yaw = row_to_rpy(row)
        self.assertAlmostEqual(roll, 0.0)
        self.assertAlmostEqual(pitch, -0.05)
        self.assertAlmostEqual(yaw, 0.4)
        self.assertEqual(row_to_body_rates(row), (0.1, -0.2, 0.3))

    def test_vtol_takeoff_is_vertical_at_first_xy_to_50_metres(self):
        row = self.data["UAV1"][0]
        profile = make_vtol_takeoff_profile(row, 1.0, 50.0, 8.0)
        start = sample_takeoff(profile, 0.0)
        middle = sample_takeoff(profile, 0.5)
        finish = sample_takeoff(profile, 1.0)
        self.assertAlmostEqual(start[0], row["x"])
        self.assertAlmostEqual(start[1], row["y"])
        self.assertAlmostEqual(start[2], 1.0)
        self.assertAlmostEqual(middle[0], row["x"])
        self.assertAlmostEqual(middle[1], row["y"])
        self.assertAlmostEqual(middle[2], 25.5)
        self.assertEqual(middle[3:5], (0.0, 0.0))
        self.assertAlmostEqual(finish[0], row["x"])
        self.assertAlmostEqual(finish[1], row["y"])
        self.assertAlmostEqual(finish[2], 50.0)

    def test_transition_corridor_can_exceed_px4_transition_airspeed(self):
        package_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        launch_root = ET.parse(
            os.path.join(package_root, "launch", "fixed_wing_backend.launch")
        ).getroot()
        controller = next(
            node
            for node in launch_root.findall("node")
            if node.attrib.get("name") == "vtol_takeoff_controller"
        )
        raw_parameters = {
            parameter.attrib["name"]: parameter.attrib["value"]
            for parameter in controller.findall("param")
        }
        numeric_names = (
            "transition_speed_lead", "pretransition_cruise_speed",
            "pretransition_velocity_limit", "pretransition_speed_margin",
            "maximum_handoff_speed", "airspeedless_transition",
            "open_loop_transition_time", "transition_timeout",
            "fixed_wing_settle_time",
        )
        parameters = {name: float(raw_parameters[name]) for name in numeric_names}
        handoff_speeds = [self.data[name][0]["V"] for name in UAV_NAMES]
        profile = resolve_transition_speed_profile(
            handoff_speeds, mode=raw_parameters["pretransition_speed_mode"],
            speed_lead=parameters["transition_speed_lead"],
            cruise_floor=parameters["pretransition_cruise_speed"],
            velocity_floor=parameters["pretransition_velocity_limit"],
            speed_margin=parameters["pretransition_speed_margin"],
            maximum_handoff=parameters["maximum_handoff_speed"],
        )
        parameters["pretransition_cruise_speed"] = profile["cruise_speed"]
        parameters["pretransition_velocity_limit"] = profile["velocity_limit"]
        self.assertTrue(all(speed > 10.0 for speed in handoff_speeds))
        self.assertGreater(
            parameters["pretransition_velocity_limit"],
            max(handoff_speeds),
        )
        request_speeds = [
            speed - parameters["transition_speed_lead"]
            for speed in handoff_speeds
        ]
        self.assertGreaterEqual(
            parameters["pretransition_cruise_speed"],
            max(request_speeds),
        )
        self.assertLessEqual(
            parameters["pretransition_cruise_speed"],
            parameters["pretransition_velocity_limit"],
        )
        self.assertEqual(parameters["airspeedless_transition"], 1.0)
        self.assertGreaterEqual(parameters["open_loop_transition_time"], 1.0)
        self.assertLess(
            parameters["open_loop_transition_time"],
            parameters["transition_timeout"],
        )
        self.assertEqual(parameters["fixed_wing_settle_time"], 5.0)
        self.assertGreater(parameters["transition_speed_lead"], 0.0)
        self.assertTrue(
            all(
                speed - parameters["transition_speed_lead"] > 10.0
                for speed in handoff_speeds
            )
        )

    def test_mission_frame_origin(self):
        local_handoff = (312.0, -8.0, 49.6)
        excel_start = (0.0, -40.0, 50.0)
        offset = mission_frame_offset(local_handoff, excel_start)
        mapped = tuple(
            local + correction
            for local, correction in zip(local_handoff, offset)
        )
        self.assertEqual(mapped, excel_start)

    def test_prepared_px4_vtol_has_only_valid_local_joints(self):
        sdf_path = os.path.expanduser(
            "~/PX4-Autopilot/Tools/simulation/gazebo-classic/"
            "sitl_gazebo-classic/models/standard_vtol/standard_vtol.sdf"
        )
        if not os.path.isfile(sdf_path):
            self.skipTest("PX4 Standard VTOL model is not installed")
        root = ET.fromstring(prepare_px4_vtol_sdf(sdf_path))
        plugins = root.findall(".//plugin")
        self.assertEqual(len(plugins), 5)
        self.assertTrue(all(
            plugin.attrib.get("filename") == "libgazebo_motor_model.so"
            for plugin in plugins
        ))
        self.assertEqual(root.findall(".//include"), [])
        model = root.find("model")
        links = {link.attrib["name"] for link in model.findall("link")}
        for joint in model.findall("joint"):
            self.assertIn(joint.findtext("parent"), links)
            self.assertIn(joint.findtext("child"), links)
        for link in model.findall("link"):
            self.assertEqual(link.findtext("gravity"), "false")
            expected = "true" if link.attrib["name"] == "base_link" else "false"
            self.assertEqual(link.findtext("kinematic"), expected)
            if link.attrib["name"].startswith("rotor_"):
                self.assertEqual(link.findall("collision"), [])


class TrajectoryDifferentiatorTest(unittest.TestCase):
    @staticmethod
    def unfiltered_differentiator(maximum_gap=2.0):
        return SmoothedTrajectoryDifferentiator(
            velocity_time_constant=0.0,
            acceleration_time_constant=0.0,
            angular_rate_time_constant=0.0,
            angular_acceleration_time_constant=0.0,
            maximum_gap=maximum_gap,
        )

    def test_first_and_second_differences_for_position_and_attitude(self):
        differentiator = self.unfiltered_differentiator()
        differentiator.update(kinematic_row(0.0, 0.0, 0.0))
        differentiator.update(kinematic_row(1.0, 1.0, 0.1))
        sample = differentiator.update(kinematic_row(2.0, 4.0, 0.4))

        self.assertAlmostEqual(sample["velocity"][0], 3.0)
        self.assertAlmostEqual(sample["acceleration"][0], 2.0)
        self.assertAlmostEqual(sample["angular_rate"][2], 0.3)
        self.assertAlmostEqual(sample["angular_acceleration"][2], 0.2)

    def test_yaw_is_unwrapped_before_differentiation(self):
        differentiator = self.unfiltered_differentiator()
        differentiator.update(
            kinematic_row(0.0, 0.0, math.pi - 0.01)
        )
        sample = differentiator.update(
            kinematic_row(1.0, 0.0, -math.pi + 0.01)
        )
        self.assertAlmostEqual(sample["angular_rate"][2], 0.02)

    def test_long_dos_gap_resets_derivatives_without_an_impulse(self):
        differentiator = self.unfiltered_differentiator(maximum_gap=0.25)
        differentiator.update(kinematic_row(0.0, 0.0, speed=12.0))
        differentiator.update(kinematic_row(0.1, 1.0, speed=12.0))
        sample = differentiator.update(kinematic_row(2.0, 100.0, speed=15.0))

        self.assertEqual(sample["velocity"], (15.0, 0.0, 0.0))
        self.assertEqual(sample["acceleration"], (0.0, 0.0, 0.0))
        self.assertEqual(sample["angular_acceleration"], (0.0, 0.0, 0.0))

    def test_low_pass_connects_adjacent_derivatives_smoothly(self):
        differentiator = SmoothedTrajectoryDifferentiator(
            velocity_time_constant=0.5,
            acceleration_time_constant=0.5,
            angular_rate_time_constant=0.5,
            angular_acceleration_time_constant=0.5,
            maximum_gap=2.0,
        )
        differentiator.update(kinematic_row(0.0, 0.0))
        first = differentiator.update(kinematic_row(1.0, 1.0))
        second = differentiator.update(kinematic_row(2.0, 4.0))

        self.assertGreater(first["velocity"][0], 0.0)
        self.assertLess(first["velocity"][0], 1.0)
        self.assertGreater(second["velocity"][0], first["velocity"][0])
        self.assertLess(second["velocity"][0], 3.0)
        self.assertGreater(second["acceleration"][0], 0.0)
        self.assertLess(second["acceleration"][0], 2.0)


if __name__ == "__main__":
    unittest.main()
