#!/usr/bin/env python3

import importlib.util
import os
import tempfile
import unittest
from unittest import mock


os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("MPLCONFIGDIR", "/tmp/uav_sim_test_mpl")

from PyQt5.QtWidgets import QApplication


PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
GUI_PATH = os.path.join(PACKAGE_ROOT, "scripts", "uav_excel_sim_gui.py")
SPEC = importlib.util.spec_from_file_location("uav_excel_sim_gui_test", GUI_PATH)
GUI_MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GUI_MODULE)

OFFLINE_CLIENT_PATH = os.path.join(PACKAGE_ROOT, "scripts", "offline_gzclient.py")
OFFLINE_SPEC = importlib.util.spec_from_file_location(
    "offline_gzclient_test", OFFLINE_CLIENT_PATH
)
OFFLINE_MODULE = importlib.util.module_from_spec(OFFLINE_SPEC)
OFFLINE_SPEC.loader.exec_module(OFFLINE_MODULE)


class GuiStructureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_fixed_wing_gcs_window_constructs(self):
        def fake_get_param(name, default=None):
            if name == "~excel_path":
                return "/tmp/nonexistent-uav-workbook.xlsx"
            return default

        with mock.patch.object(GUI_MODULE.rospy, "Publisher"), mock.patch.object(
            GUI_MODULE.rospy, "Subscriber"
        ), mock.patch.object(GUI_MODULE.rospy, "get_param", side_effect=fake_get_param):
            window = GUI_MODULE.UavExcelSimGui()

        self.assertEqual(window.tabs.count(), 3)
        self.assertEqual(window.tabs.tabText(0), "飞行控制")
        self.assertEqual(window.tabs.tabText(1), "轨迹曲线")
        self.assertEqual(window.tabs.tabText(2), "实验结果")
        self.assertEqual(window.status_table.rowCount(), 4)
        self.assertEqual(window.communication_table.rowCount(), 4)
        self.assertEqual(window.communication_table.columnCount(), 4)
        self.assertEqual(window.communication_table.item(0, 0).text(), "—")
        self.assertEqual(window.communication_table.item(0, 1).text(), "N/A")
        self.assertFalse(window.communication_topology.isHidden())
        self.assertEqual(
            window.communication_topology.labels,
            ("Leader", "UAV1", "UAV2", "UAV3", "UAV4"),
        )
        self.assertFalse(window.communication_table.isVisible())
        self.assertEqual(window.world_combo.count(), 1)
        self.assertEqual(window.world_combo.currentText(), "村庄侦察 - Task Planning")
        self.assertTrue(
            GUI_MODULE.WORLD_OPTIONS[window.world_combo.currentText()].endswith(
                "worlds/village_recon.sdf"
            )
        )
        self.assertEqual(window.takeoff_height_edit.text(), "50.0")
        self.assertTrue(window.takeoff_height_edit.isReadOnly())
        self.assertEqual(window.ground_z_edit.text(), "0.0")
        self.assertEqual(window.takeoff_duration_edit.text(), "PX4 OFFBOARD")
        self.assertTrue(window.takeoff_duration_edit.isReadOnly())
        self.assertEqual(window.takeoff_mode_edit.text(), "原地垂直起降 (VTOL)")
        self.assertEqual(window.model_profile_combo.count(), 2)
        self.assertEqual(window.model_profile_combo.currentData(), "standard")
        self.assertIn("VTOL", window.windowTitle())
        self.assertEqual(
            GUI_MODULE.PHYSICAL_MODEL_NAMES,
            tuple("standard_vtol_%d" % index for index in range(4)),
        )
        self.assertEqual(
            tuple(field for field, _label in GUI_MODULE.DISTURBANCE_PLOT_FIELDS),
            ("V", "chi", "h", "tracking_error", "formation_error"),
        )
        self.assertEqual(window.x_axis.get_ylabel(), "V ref / actual")
        self.assertEqual(window.velocity_axis.get_ylabel(), "tracking error (m)")
        self.assertEqual(window.velocity_axis.get_ylim(), (0.0, 20.0))
        self.assertEqual(window.controller_mode_combo.count(), 3)
        self.assertEqual(window.controller_mode_combo.currentData(), 2)
        self.assertEqual(window.paper_scenario_combo.count(), 4)
        self.assertEqual(window.paper_scenario_combo.currentData(), "combined")
        self.assertEqual(window.result_table.rowCount(), 4)
        self.assertEqual(window.result_table.columnCount(), 8)
        schedule_at_16 = window._paper_schedule_at(16.0)
        self.assertFalse(schedule_at_16["links"][3][0])
        self.assertFalse(schedule_at_16["leader_links"][1])
        self.assertTrue(schedule_at_16["dos_flags"][0])
        self.assertTrue(schedule_at_16["dos_flags"][1])
        schedule_at_56 = window._paper_schedule_at(56.0)
        self.assertFalse(schedule_at_56["links"][3][1])
        self.assertEqual(schedule_at_56["fault_flags"], [False, False, False, False])

        window.result_accumulators["UAV1"].update(
            samples=4,
            tracking_sum_sq=4.0,
            tracking_max=1.5,
            height_sum_sq=0.64,
            height_max_abs=0.6,
            height_signed_sum=0.4,
            formation_sum_sq=1.0,
            formation_max=0.75,
        )
        window.minimum_separation = 20.5
        window.sim_time = 16.0
        window._update_result_page(force=True)
        self.assertEqual(window.result_table.item(0, 2).text(), "1.000")
        self.assertEqual(window.result_table.item(0, 4).text(), "0.400")
        self.assertEqual(window.result_table.item(0, 6).text(), "0.500")
        self.assertEqual(window.result_tracking_label.text(), "1.000 m")
        self.assertEqual(window.result_height_label.text(), "0.400 m")
        self.assertEqual(window.result_separation_label.text(), "20.500 m")
        self.assertIn("dos01_a41", window.result_event_label.text())
        self.assertFalse(window.takeoff_button.isEnabled())
        self.assertEqual(window.backend_badge.text(), "BACKEND  OFFLINE")
        self.assertEqual(window.takeoff_progress_bar.value(), 0)
        self.assertEqual(len(window.workflow_step_labels), 3)
        self.assertEqual(
            tuple(label.property("stepState") for label in window.workflow_step_labels),
            ("pending", "pending", "pending"),
        )
        self.assertEqual(window.status_table.item(0, 0).text(), "UAV 01")
        self.assertIn("#0F111A", window.styleSheet())

        window.playback_timer.stop()
        window._closing = True
        window.close()
        self.app.processEvents()

    def test_disturbance_windows_are_extracted_from_flags(self):
        rows = [
            {"Time": 0.0, "Fault_Flag": 0.0},
            {"Time": 1.0, "Fault_Flag": 1.0},
            {"Time": 2.0, "Fault_Flag": 1.0},
            {"Time": 3.0, "Fault_Flag": 0.0},
        ]
        self.assertEqual(
            GUI_MODULE.UavExcelSimGui._active_windows(rows, "Fault_Flag"),
            [(1.0, 3.0)],
        )

    def test_communication_matrix_updates_from_excel_time(self):
        def fake_get_param(name, default=None):
            if name == "~excel_path":
                return "/tmp/nonexistent-uav-workbook.xlsx"
            if name == "~paper_mode":
                return False
            return default

        with mock.patch.object(GUI_MODULE.rospy, "Publisher"), mock.patch.object(
            GUI_MODULE.rospy, "Subscriber"
        ), mock.patch.object(GUI_MODULE.rospy, "get_param", side_effect=fake_get_param):
            window = GUI_MODULE.UavExcelSimGui()

        window.communication_data = [
            {
                "Time": 0.0,
                **{
                    "a%d%d" % (sender, receiver): 1.0
                    for sender in range(1, 5)
                    for receiver in range(1, 5)
                    if sender != receiver
                },
            },
            {
                "Time": 2.0,
                **{
                    "a%d%d" % (sender, receiver): (
                        0.0 if (sender, receiver) == (2, 1) else 1.0
                    )
                    for sender in range(1, 5)
                    for receiver in range(1, 5)
                    if sender != receiver
                },
            },
        ]
        window.communication_times = [0.0, 2.0]
        window.base_link_matrix = [
            [sender != receiver for receiver in range(4)]
            for sender in range(4)
        ]
        window.sim_time = 2.5
        window._update_communication_matrix(force=True)
        self.assertEqual(window.communication_table.item(1, 0).text(), "DoS")
        self.assertEqual(window.communication_table.item(0, 1).text(), "ON")
        self.assertFalse(window.communication_topology.live)
        self.assertFalse(window.communication_topology.current_links[2][1])
        self.assertTrue(window.communication_topology.current_links[1][2])

        leader_at_16 = window._leader_links_at(16.0)
        leader_at_66 = window._leader_links_at(66.0)
        self.assertFalse(leader_at_16[1])
        self.assertTrue(leader_at_16[2])
        self.assertTrue(leader_at_66[1])
        self.assertFalse(leader_at_66[2])

        window.playback_timer.stop()
        window._closing = True
        window.close()
        self.app.processEvents()

    def test_gzclient_uses_empty_fuel_server_lists(self):
        with tempfile.TemporaryDirectory(prefix="uav_sim_gzclient_test_") as home_path:
            prepared_home, cache_path = OFFLINE_MODULE.prepare_offline_home(home_path)
            self.assertEqual(prepared_home, home_path)
            self.assertTrue(os.path.isdir(cache_path))
            for relative_path in OFFLINE_MODULE.CONFIG_RELATIVE_PATHS:
                config_path = os.path.join(home_path, relative_path)
                with open(config_path, encoding="utf-8") as stream:
                    contents = stream.read()
                self.assertIn("servers: []", contents)
                self.assertIn(cache_path, contents)

            environment, environment_home = (
                OFFLINE_MODULE.prepare_offline_environment(
                    home_path,
                    {
                        "HTTPS_PROXY": "http://proxy.invalid",
                        "GAZEBO_MASTER_URI": "http://127.0.0.1:11345",
                    },
                )
            )
            self.assertEqual(environment_home, home_path)
            self.assertEqual(environment["HOME"], home_path)
            self.assertEqual(environment["IGN_FUEL_CACHE_PATH"], cache_path)
            self.assertEqual(environment["GAZEBO_MODEL_DATABASE_URI"], "")
            self.assertNotIn("HTTPS_PROXY", environment)


if __name__ == "__main__":
    unittest.main()
