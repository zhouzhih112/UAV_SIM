#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Headless, reproducible four-VTOL paper experiment orchestrator."""

import copy
import csv
import datetime
import hashlib
import json
import math
import os
import platform
import re
import signal
import subprocess
import sys
import threading
import time
from bisect import bisect_left

import rospy
import rospkg
import yaml
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, Float64MultiArray, String, UInt8
from tf.transformations import quaternion_from_euler

from uav_sim.excel_workbook import (
    COLUMNS,
    DEFAULT_WORKBOOK,
    LINK_NAMES,
    UAV_NAMES,
    load_workbook,
    write_numeric_workbook,
)
from uav_sim.paper_scenario import (
    MODE_NAMES,
    fault_profiles,
    parse_controller_mode,
    schedule_state,
    validate_scenario_config,
)
from uav_sim.trajectory import row_to_body_rates, row_to_body_velocity, row_to_rpy


ACTUAL_MESSAGE_COLUMNS = (
    "Time", "x", "y", "h", "V", "chi", "gamma", "mu", "alpha", "beta",
    "tracking_error", "formation_error", "controller_mode",
)
ACTUAL_CSV_COLUMNS = ACTUAL_MESSAGE_COLUMNS + (
    "tracking_error_reference", "formation_error_reference",
    "horizontal_error_reference", "height_error_reference",
)
CONTROL_COLUMNS = ("Time", "T", "psi2", "psi3")
SAFE_RUN_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def command_output(command, cwd=None):
    try:
        return subprocess.check_output(
            command,
            cwd=cwd,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3.0,
        ).strip()
    except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired):
        return "unavailable"


def make_reference_odom(name, row):
    roll, pitch, yaw = row_to_rpy(row)
    quaternion = quaternion_from_euler(roll, pitch, yaw)
    message = Odometry()
    message.header.stamp = rospy.Time.now()
    message.header.frame_id = "world"
    message.child_frame_id = "%s/base_link" % name.lower()
    message.pose.pose.position.x = float(row["x"])
    message.pose.pose.position.y = float(row["y"])
    message.pose.pose.position.z = float(row["h"])
    message.pose.pose.orientation = Quaternion(*quaternion)
    linear = row_to_body_velocity(row)
    angular = row_to_body_rates(row)
    message.twist.twist.linear.x = linear[0]
    message.twist.twist.linear.y = linear[1]
    message.twist.twist.linear.z = linear[2]
    message.twist.twist.angular.x = angular[0]
    message.twist.twist.angular.y = angular[1]
    message.twist.twist.angular.z = angular[2]
    return message


class PaperExperiment:
    def __init__(self):
        package_root = rospkg.RosPack().get_path("uav_sim")
        self.package_root = package_root
        self.config_path = os.path.abspath(
            os.path.expanduser(
                rospy.get_param(
                    "~scenario_config",
                    os.path.join(package_root, "config", "paper_scenarios.yaml"),
                )
            )
        )
        config_param = str(rospy.get_param("~scenario_config_param", "/uav_sim/paper"))
        raw_config = rospy.get_param(config_param, None)
        if raw_config is None:
            with open(self.config_path, encoding="utf-8") as stream:
                raw_config = yaml.safe_load(stream)
        self.config = validate_scenario_config(raw_config)
        self.scenario = str(rospy.get_param("~scenario", "combined")).strip().lower()
        # schedule_state performs the canonical scenario-name validation.
        schedule_state(self.config, self.scenario, 0.0)
        self.controller_mode = parse_controller_mode(
            rospy.get_param("~controller_mode", "resilient")
        )
        self.seed = int(rospy.get_param("~seed", 1))
        self.excel_path = os.path.abspath(
            os.path.expanduser(
                rospy.get_param(
                    "~excel_path",
                    os.path.join(package_root, "data", DEFAULT_WORKBOOK),
                )
            )
        )
        self.results_root = os.path.abspath(
            os.path.expanduser(rospy.get_param("~results_root", "~/uav_sim_results"))
        )
        self.run_id = str(rospy.get_param("~run_id", "manual_run")).strip()
        if not SAFE_RUN_ID.match(self.run_id):
            raise ValueError(
                "run_id must begin with a letter or digit and contain only A-Z, a-z, 0-9, _, ., -"
            )
        self.run_dir = os.path.join(self.results_root, self.run_id)
        os.makedirs(self.run_dir, exist_ok=True)
        self.manifest_path = os.path.join(self.run_dir, "manifest.yaml")
        if os.path.exists(self.manifest_path):
            raise ValueError(
                "run directory already contains manifest.yaml; choose a new run_id: %s"
                % self.run_dir
            )

        self.publish_rate = float(
            rospy.get_param(
                "~publish_rate", self.config["experiment"]["publish_rate"]
            )
        )
        self.duration = float(self.config["experiment"]["duration"])
        self.takeoff_height = float(self.config["experiment"]["takeoff_height"])
        self.hover_settle_time = float(
            rospy.get_param(
                "~hover_settle_time",
                self.config["experiment"].get("hover_settle_time", 3.0),
            )
        )
        self.evaluation_start_time = float(
            self.config["experiment"].get("evaluation_start_time", 0.0)
        )
        self.backend_timeout = float(rospy.get_param("~backend_timeout", 180.0))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 180.0))
        self.transition_timeout = float(rospy.get_param("~transition_timeout", 45.0))
        self.return_timeout = float(rospy.get_param("~return_timeout", 45.0))
        self.record_bag = bool(rospy.get_param("~record_bag", True))
        self.archive_workbook = bool(rospy.get_param("~archive_workbook", False))
        self.px4_work_root = os.path.abspath(
            os.path.expanduser(
                rospy.get_param(
                    "~px4_work_root", os.path.join(self.run_dir, "px4")
                )
            )
        )
        self.model_profile = str(rospy.get_param("~model_profile", "standard"))

        rospy.loginfo("Loading paper reference workbook: %s", self.excel_path)
        self.workbook = load_workbook(self.excel_path)
        self.reference_times = [
            float(row["Time"]) for row in self.workbook[UAV_NAMES[0]]
        ]
        end_times = [rows[-1]["Time"] for rows in self.workbook.values()]
        if min(end_times) + 1e-9 < self.duration:
            raise ValueError(
                "workbook ends at %.3f s but scenario requires %.3f s"
                % (min(end_times), self.duration)
            )

        self.lock = threading.RLock()
        self.takeoff_complete = False
        self.fixed_wing_ready = False
        self.flight_phase = "unknown"
        self.last_actual_positions = [None] * len(UAV_NAMES)
        self.minimum_separation = float("inf")
        self.metrics = [
            {
                "samples": 0,
                "tracking_sum_sq": 0.0,
                "tracking_max": 0.0,
                "formation_sum_sq": 0.0,
                "formation_max": 0.0,
                "horizontal_sum_sq": 0.0,
                "horizontal_max": 0.0,
                "height_sum_sq": 0.0,
                "height_max_abs": 0.0,
                "height_signed_sum": 0.0,
            }
            for _ in UAV_NAMES
        ]
        self.last_schedule_signature = None
        self.bag_process = None
        self.finalized = False
        self.csv_streams = []
        self.reference_writers = []
        self.actual_writers = []
        self.gazebo_actual_writers = []
        self.control_writers = {}
        self.gazebo_actual_rows = [[] for _ in UAV_NAMES]
        self.latest_body_rates = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.latest_applied_controls = [None for _ in UAV_NAMES]
        self.run_started_utc = datetime.datetime.now(datetime.timezone.utc)
        self.run_started_epoch = time.time()
        self._open_csv_files()
        self._write_initial_manifest()

        self.reference_publishers = []
        self.odom_publishers = []
        self.state_publishers = []
        self.fault_publishers = []
        self.dos_publishers = []
        leader_indices = {
            int(name[-1]) - 1 for name in self.config.get("leader_receivers", [])
        }
        for index, name in enumerate(UAV_NAMES):
            lower = name.lower()
            self.reference_publishers.append(
                rospy.Publisher("/%s/reference" % lower, Odometry, queue_size=50)
            )
            self.odom_publishers.append(
                rospy.Publisher("/%s/odom" % lower, Odometry, queue_size=50)
            )
            state_topic = (
                "/uav_sim/leader/%s/state_raw" % lower
                if index in leader_indices
                else "/%s/state" % lower
            )
            self.state_publishers.append(
                rospy.Publisher(state_topic, Float64MultiArray, queue_size=50)
            )
            self.fault_publishers.append(
                rospy.Publisher("/%s/fault_flag" % lower, Bool, queue_size=10)
            )
            self.dos_publishers.append(
                rospy.Publisher("/%s/dos_flag" % lower, Bool, queue_size=10)
            )
            rospy.Subscriber(
                "/%s/actual_state" % lower,
                Float64MultiArray,
                self._actual_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/plane_%d/mavros/imu/data" % index,
                Imu,
                self._imu_callback,
                callback_args=index,
                queue_size=100,
            )
            for kind in ("nominal", "precompensated", "applied"):
                rospy.Subscriber(
                    "/%s/control/%s" % (lower, kind),
                    Float64MultiArray,
                    self._control_callback,
                    callback_args=(index, kind),
                    queue_size=100,
                )

        self.takeoff_publisher = rospy.Publisher(
            "/uav_sim/takeoff_height", Float64, queue_size=1
        )
        self.replay_publisher = rospy.Publisher(
            "/uav_sim/replay_active", Bool, queue_size=1, latch=True
        )
        self.sim_time_publisher = rospy.Publisher(
            "/uav_sim/sim_time", Float64, queue_size=10
        )
        self.link_publisher = rospy.Publisher(
            "/uav_sim/link_status", Float64MultiArray, queue_size=1, latch=True
        )
        self.leader_link_publisher = rospy.Publisher(
            "/uav_sim/leader_link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )
        self.mode_publisher = rospy.Publisher(
            "/uav_sim/controller_mode", UInt8, queue_size=1, latch=True
        )
        self.status_publisher = rospy.Publisher(
            "/uav_sim/experiment/status", String, queue_size=1, latch=True
        )
        self.scenario_publisher = rospy.Publisher(
            "/uav_sim/experiment/scenario", String, queue_size=1, latch=True
        )
        self.run_id_publisher = rospy.Publisher(
            "/uav_sim/experiment/run_id", String, queue_size=1, latch=True
        )
        self.event_publisher = rospy.Publisher(
            "/uav_sim/experiment/event_state", String, queue_size=10, latch=True
        )
        self.complete_publisher = rospy.Publisher(
            "/uav_sim/experiment/complete", Bool, queue_size=1, latch=True
        )
        rospy.Subscriber(
            "/uav_sim/takeoff_complete", Bool, self._takeoff_callback, queue_size=1
        )
        rospy.Subscriber(
            "/uav_sim/fixed_wing_ready", Bool, self._fixed_wing_callback, queue_size=1
        )
        rospy.Subscriber(
            "/uav_sim/flight_phase", String, self._flight_phase_callback, queue_size=1
        )
        self.replay_publisher.publish(Bool(data=False))
        self.complete_publisher.publish(Bool(data=False))
        self.mode_publisher.publish(UInt8(data=self.controller_mode))
        self.scenario_publisher.publish(String(data=self.scenario))
        self.run_id_publisher.publish(String(data=self.run_id))
        rospy.on_shutdown(self.shutdown)

    def _open_csv(self, filename, columns):
        stream = open(
            os.path.join(self.run_dir, filename), "w", newline="", encoding="utf-8"
        )
        writer = csv.writer(stream)
        writer.writerow(columns)
        self.csv_streams.append(stream)
        return writer

    def _open_csv_files(self):
        for name in UAV_NAMES:
            lower = name.lower()
            self.reference_writers.append(
                self._open_csv("%s_reference.csv" % lower, COLUMNS)
            )
            self.actual_writers.append(
                self._open_csv("%s_actual.csv" % lower, ACTUAL_CSV_COLUMNS)
            )
            self.gazebo_actual_writers.append(
                self._open_csv("%s_gazebo_actual.csv" % lower, COLUMNS)
            )
            for kind in ("nominal", "precompensated", "applied"):
                self.control_writers[(len(self.reference_writers) - 1, kind)] = (
                    self._open_csv("%s_control_%s.csv" % (lower, kind), CONTROL_COLUMNS)
                )
        self.events_writer = self._open_csv(
            "events.csv", ("Time", "active_dos", "active_faults")
        )

    def _write_yaml(self, path, data):
        temporary = path + ".tmp"
        with open(temporary, "w", encoding="utf-8") as stream:
            yaml.safe_dump(data, stream, allow_unicode=True, sort_keys=False)
        os.replace(temporary, path)

    def _write_initial_manifest(self):
        px4_root = os.path.abspath(
            os.path.expanduser(rospy.get_param("~px4_root", "~/PX4-Autopilot"))
        )
        manifest = {
            "schema_version": 1,
            "status": "initializing",
            "run_id": self.run_id,
            "scenario": self.scenario,
            "controller_mode": self.controller_mode,
            "controller_name": MODE_NAMES[self.controller_mode],
            "evaluation_start_time_s": self.evaluation_start_time,
            "gazebo_seed": self.seed,
            "started_utc": self.run_started_utc.isoformat(),
            "workbook": {
                "path": self.excel_path,
                "size_bytes": os.path.getsize(self.excel_path),
                "sha256": sha256_file(self.excel_path),
            },
            "scenario_config": {
                "path": self.config_path,
                "sha256": sha256_file(self.config_path),
            },
            "results_directory": self.run_dir,
            "px4_work_directory": self.px4_work_root,
            "vtol_dynamics_profile": self.model_profile,
            "software": {
                "ros_distro": os.environ.get("ROS_DISTRO", "unknown"),
                "python": platform.python_version(),
                "platform": platform.platform(),
                "uav_sim_git_commit": command_output(
                    ["git", "rev-parse", "HEAD"], cwd=self.package_root
                ),
                "px4_git_commit": command_output(
                    ["git", "rev-parse", "HEAD"], cwd=px4_root
                ),
                "gazebo": command_output(["gazebo", "--version"]),
            },
        }
        self.manifest = manifest
        self._write_yaml(self.manifest_path, manifest)
        self._write_yaml(os.path.join(self.run_dir, "scenario_resolved.yaml"), self.config)
        if self.archive_workbook:
            import shutil
            shutil.copy2(self.excel_path, os.path.join(self.run_dir, os.path.basename(self.excel_path)))

    def _set_status(self, status):
        rospy.loginfo("Paper experiment state: %s", status)
        self.status_publisher.publish(String(data=status))
        self.manifest["status"] = status
        self._write_yaml(self.manifest_path, self.manifest)

    def _takeoff_callback(self, message):
        with self.lock:
            self.takeoff_complete = bool(message.data)

    def _fixed_wing_callback(self, message):
        with self.lock:
            self.fixed_wing_ready = bool(message.data)

    def _flight_phase_callback(self, message):
        with self.lock:
            self.flight_phase = str(message.data)

    def _actual_callback(self, message, index):
        if self.finalized:
            return
        if len(message.data) != len(ACTUAL_MESSAGE_COLUMNS):
            rospy.logwarn_throttle(
                2.0,
                "UAV%d actual_state has %d values; expected %d",
                index + 1,
                len(message.data),
                len(ACTUAL_MESSAGE_COLUMNS),
            )
            return
        values = [float(value) for value in message.data]
        with self.lock:
            reference_index = bisect_left(self.reference_times, values[0])
            reference_index = max(
                0, min(reference_index, len(self.reference_times) - 1)
            )
            if (
                reference_index > 0
                and abs(self.reference_times[reference_index - 1] - values[0])
                < abs(self.reference_times[reference_index] - values[0])
            ):
                reference_index -= 1
            reference = self.workbook[UAV_NAMES[index]][reference_index]
            actual_position = (values[1], values[2], values[3])
            desired_position = (reference["x"], reference["y"], reference["h"])
            tracking = math.sqrt(
                sum(
                    (actual - desired) ** 2
                    for actual, desired in zip(actual_position, desired_position)
                )
            )
            horizontal = math.hypot(
                actual_position[0] - desired_position[0],
                actual_position[1] - desired_position[1],
            )
            height_error = actual_position[2] - desired_position[2]
            applied = self.latest_applied_controls[index]
            if applied is None:
                applied = (
                    float(reference["T"]),
                    float(reference["psi2"]),
                    float(reference["psi3"]),
                )
            body_rates = self.latest_body_rates[index]
            event_state = schedule_state(self.config, self.scenario, values[0])
            gazebo_row = (
                values[0],
                values[1],
                values[2],
                values[3],
                values[4],
                values[5],
                values[6],
                -values[7],
                values[8],
                values[9],
                body_rates[0],
                body_rates[1],
                body_rates[2],
                applied[0],
                applied[1],
                applied[2],
                1.0 if event_state["fault_flags"][index] else 0.0,
                1.0 if event_state["dos_flags"][index] else 0.0,
            )
            self.gazebo_actual_writers[index].writerow(gazebo_row)
            self.gazebo_actual_rows[index].append(gazebo_row)
            self.last_actual_positions[index] = actual_position
            formation = values[11]
            if all(position is not None for position in self.last_actual_positions):
                formation_sum = [0.0, 0.0, 0.0]
                neighbor_count = 0
                for neighbor in range(len(UAV_NAMES)):
                    if neighbor == index:
                        continue
                    neighbor_reference = self.workbook[UAV_NAMES[neighbor]][reference_index]
                    neighbor_desired = (
                        neighbor_reference["x"],
                        neighbor_reference["y"],
                        neighbor_reference["h"],
                    )
                    for axis in range(3):
                        formation_sum[axis] += (
                            (actual_position[axis] - self.last_actual_positions[neighbor][axis])
                            - (desired_position[axis] - neighbor_desired[axis])
                        )
                    neighbor_count += 1
                formation = math.sqrt(
                    sum(
                        (value / neighbor_count) ** 2
                        for value in formation_sum
                    )
                )
            self.actual_writers[index].writerow(
                values + [tracking, formation, horizontal, height_error]
            )
            # Preserve every raw sample in CSV/rosbag, while the publication
            # metrics intentionally start after the declared C2 convergence.
            if values[0] < self.evaluation_start_time - 1e-9:
                return
            metric = self.metrics[index]
            metric["samples"] += 1
            metric["tracking_sum_sq"] += tracking * tracking
            metric["tracking_max"] = max(metric["tracking_max"], tracking)
            metric["formation_sum_sq"] += formation * formation
            metric["formation_max"] = max(metric["formation_max"], formation)
            metric["horizontal_sum_sq"] += horizontal * horizontal
            metric["horizontal_max"] = max(metric["horizontal_max"], horizontal)
            metric["height_sum_sq"] += height_error * height_error
            metric["height_max_abs"] = max(
                metric["height_max_abs"], abs(height_error)
            )
            metric["height_signed_sum"] += height_error
            if all(position is not None for position in self.last_actual_positions):
                for left in range(len(UAV_NAMES)):
                    for right in range(left + 1, len(UAV_NAMES)):
                        distance = math.sqrt(
                            sum(
                                (self.last_actual_positions[left][axis]
                                 - self.last_actual_positions[right][axis]) ** 2
                                for axis in range(3)
                            )
                        )
                        self.minimum_separation = min(self.minimum_separation, distance)

    def _control_callback(self, message, callback_args):
        if self.finalized:
            return
        index, kind = callback_args
        if len(message.data) != len(CONTROL_COLUMNS):
            return
        with self.lock:
            if kind == "applied":
                self.latest_applied_controls[index] = tuple(
                    float(value) for value in message.data[1:]
                )
            self.control_writers[(index, kind)].writerow(
                [float(value) for value in message.data]
            )

    def _imu_callback(self, message, index):
        angular = message.angular_velocity
        # MAVROS publishes body angular velocity in ROS FLU.  MATLAB uses
        # aerospace FRD p/q/r, therefore q and r change sign.
        with self.lock:
            self.latest_body_rates[index] = (
                float(angular.x),
                -float(angular.y),
                -float(angular.z),
            )

    def _write_gazebo_actual_workbook(self):
        if not any(self.gazebo_actual_rows):
            raise ValueError("no Gazebo/PX4 actual samples were recorded")
        communication_rows = []
        for row in self.gazebo_actual_rows[0]:
            time_value = float(row[0])
            state = schedule_state(self.config, self.scenario, time_value)
            values = [time_value]
            for link_name in LINK_NAMES:
                sender = int(link_name[1]) - 1
                receiver = int(link_name[2]) - 1
                values.append(
                    1.0 if state["links"][sender][receiver] else 0.0
                )
            communication_rows.append(tuple(values))
        sheets = [
            (name, COLUMNS, tuple(self.gazebo_actual_rows[index]))
            for index, name in enumerate(UAV_NAMES)
        ]
        sheets.append(
            (
                "Communication_Links",
                ("Time",) + LINK_NAMES,
                tuple(communication_rows),
            )
        )
        output_path = os.path.join(
            self.run_dir, "gazebo_actual_states.xlsx"
        )
        return write_numeric_workbook(output_path, sheets)

    def _start_bag(self):
        if not self.record_bag:
            return
        topics = self.config.get("recording", {}).get("topics", [])
        if not topics:
            raise ValueError("recording.topics cannot be empty when record_bag is true")
        bag_path = os.path.join(self.run_dir, "experiment.bag")
        command = ["rosbag", "record"]
        if self.config.get("recording", {}).get("compression") == "lz4":
            command.append("--lz4")
        command.extend(["-O", bag_path])
        command.extend(str(topic) for topic in topics)
        with open(os.path.join(self.run_dir, "rosbag.log"), "w", encoding="utf-8") as log:
            # The child inherits the open descriptor after this context closes.
            self.bag_process = subprocess.Popen(
                command,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        rospy.loginfo("Recording paper topics to %s", bag_path)

    def _stop_bag(self):
        process = self.bag_process
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGINT)
            process.wait(timeout=20.0)
        except (ProcessLookupError, PermissionError):
            pass
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.kill()
        self.bag_process = None

    def _publish_schedule(self, sim_time, force=False):
        state = schedule_state(self.config, self.scenario, sim_time)
        flat_links = tuple(
            bool(state["links"][sender][receiver])
            for sender in range(len(UAV_NAMES))
            for receiver in range(len(UAV_NAMES))
        )
        signature = (
            flat_links,
            tuple(state["leader_links"]),
            tuple(state["fault_flags"]),
            tuple(state["dos_flags"]),
            state["active_dos"],
            state["active_faults"],
        )
        if force or signature != self.last_schedule_signature:
            self.link_publisher.publish(
                Float64MultiArray(data=[1.0 if value else 0.0 for value in flat_links])
            )
            self.leader_link_publisher.publish(
                Float64MultiArray(
                    data=[1.0 if value else 0.0 for value in state["leader_links"]]
                )
            )
            event_message = {
                "time": round(float(sim_time), 6),
                "active_dos": list(state["active_dos"]),
                "active_faults": list(state["active_faults"]),
            }
            self.event_publisher.publish(
                String(data=json.dumps(event_message, sort_keys=True))
            )
            with self.lock:
                self.events_writer.writerow(
                    [
                        "%.6f" % float(sim_time),
                        ";".join(state["active_dos"]),
                        ";".join(state["active_faults"]),
                    ]
                )
            self.last_schedule_signature = signature
        return state

    def _publish_sample(self, sample_index, sim_time):
        state = self._publish_schedule(sim_time)
        self.sim_time_publisher.publish(Float64(data=float(sim_time)))
        for index, name in enumerate(UAV_NAMES):
            source_row = self.workbook[name][sample_index]
            row = copy.deepcopy(source_row)
            row["Fault_Flag"] = 1.0 if state["fault_flags"][index] else 0.0
            row["DoS_Flag"] = 1.0 if state["dos_flags"][index] else 0.0
            odometry = make_reference_odom(name, row)
            self.odom_publishers[index].publish(odometry)
            self.reference_publishers[index].publish(odometry)
            self.state_publishers[index].publish(
                Float64MultiArray(data=[float(row[column]) for column in COLUMNS])
            )
            self.fault_publishers[index].publish(
                Bool(data=state["fault_flags"][index])
            )
            self.dos_publishers[index].publish(Bool(data=state["dos_flags"][index]))
            with self.lock:
                self.reference_writers[index].writerow(
                    [float(row[column]) for column in COLUMNS]
                )

    def _publish_transition_reference(self):
        state = self._publish_schedule(0.0, force=self.last_schedule_signature is None)
        self.sim_time_publisher.publish(Float64(data=0.0))
        for index, name in enumerate(UAV_NAMES):
            row = copy.deepcopy(self.workbook[name][0])
            row["Fault_Flag"] = 1.0 if state["fault_flags"][index] else 0.0
            row["DoS_Flag"] = 1.0 if state["dos_flags"][index] else 0.0
            odometry = make_reference_odom(name, row)
            self.reference_publishers[index].publish(odometry)
            self.state_publishers[index].publish(
                Float64MultiArray(data=[float(row[column]) for column in COLUMNS])
            )

    def _wait_for_backend(self):
        self._set_status("waiting_for_backend")
        deadline = time.monotonic() + self.backend_timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if rospy.get_param("/uav_sim/physical_backend_ready", False):
                return
            rospy.rostime.wallsleep(0.1)
        raise RuntimeError("timed out waiting for four PX4/MAVROS instances")

    def _perform_takeoff(self):
        self._set_status("taking_off")
        deadline = time.monotonic() + self.takeoff_timeout
        # Wait for the takeoff controller subscriber before sending the one-shot
        # command. Re-sending this command would intentionally reset its takeoff
        # state machine, so it must not be used as a periodic heartbeat.
        while (
            not rospy.is_shutdown()
            and self.takeoff_publisher.get_num_connections() == 0
            and time.monotonic() < deadline
        ):
            rospy.rostime.wallsleep(0.05)
        if self.takeoff_publisher.get_num_connections() == 0:
            raise RuntimeError("takeoff controller did not subscribe to the 50 m command")
        self.takeoff_publisher.publish(Float64(data=self.takeoff_height))
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                complete = self.takeoff_complete
            if complete:
                return
            rospy.rostime.wallsleep(0.05)
        raise RuntimeError("timed out during physical VTOL takeoff to 50 m")

    def _settle_hover(self):
        self._set_status("hover_settle")
        start = rospy.Time.now().to_sec()
        deadline = time.monotonic() + max(30.0, 5.0 * self.hover_settle_time)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if rospy.Time.now().to_sec() - start >= self.hover_settle_time:
                return
            rospy.rostime.wallsleep(0.05)
        raise RuntimeError("simulation clock stopped during hover settling")

    def _perform_transition(self):
        self._set_status("transitioning_to_fixed_wing")
        self.mode_publisher.publish(UInt8(data=self.controller_mode))
        self._publish_transition_reference()
        self.replay_publisher.publish(Bool(data=True))
        deadline = time.monotonic() + self.transition_timeout
        wall_period = 1.0 / min(self.publish_rate, 50.0)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                ready = self.fixed_wing_ready
                phase = self.flight_phase
            if ready:
                return
            if phase == "transition_failed":
                raise RuntimeError("PX4 reported a fixed-wing transition failure")
            self._publish_transition_reference()
            rospy.rostime.wallsleep(wall_period)
        raise RuntimeError("timed out waiting for all aircraft to enter fixed-wing mode")

    def _track_reference(self):
        self._set_status("tracking")
        mission_start = rospy.Time.now().to_sec()
        self.manifest["trajectory_start_ros_time"] = mission_start
        self._write_yaml(self.manifest_path, self.manifest)
        rows = self.workbook[UAV_NAMES[0]]
        sample_index = 0
        last_progress_second = -1
        last_sim_clock = mission_start
        last_clock_progress_wall = time.monotonic()
        while not rospy.is_shutdown():
            sim_clock = rospy.Time.now().to_sec()
            if sim_clock > last_sim_clock + 1e-9:
                last_sim_clock = sim_clock
                last_clock_progress_wall = time.monotonic()
            elif time.monotonic() - last_clock_progress_wall > 30.0:
                raise RuntimeError("Gazebo /clock stopped for more than 30 wall seconds")
            elapsed = max(0.0, sim_clock - mission_start)
            elapsed = min(elapsed, self.duration)
            while (
                sample_index < len(rows)
                and rows[sample_index]["Time"] <= elapsed + 1e-9
                and rows[sample_index]["Time"] <= self.duration + 1e-9
            ):
                self._publish_sample(sample_index, rows[sample_index]["Time"])
                sample_index += 1
            whole_second = int(elapsed)
            if whole_second != last_progress_second and whole_second % 10 == 0:
                rospy.loginfo(
                    "Paper experiment %s/%s: %.1f / %.1f s",
                    self.scenario,
                    MODE_NAMES[self.controller_mode],
                    elapsed,
                    self.duration,
                )
                last_progress_second = whole_second
            if elapsed >= self.duration:
                break
            rospy.rostime.wallsleep(1.0 / self.publish_rate)
        if rospy.is_shutdown():
            raise RuntimeError("experiment interrupted before the trajectory completed")

    def _return_to_multicopter(self):
        self._set_status("returning_to_multicopter")
        self.replay_publisher.publish(Bool(data=False))
        deadline = time.monotonic() + self.return_timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                phase = self.flight_phase
            if phase == "hovering_at_50m":
                return
            rospy.rostime.wallsleep(0.1)
        raise RuntimeError("trajectory completed but multicopter recovery timed out")

    def execute(self):
        self._start_bag()
        # Give rosbag and all latched subscribers time to connect before the
        # first experiment command is sent.
        rospy.rostime.wallsleep(1.0)
        self._wait_for_backend()
        self._perform_takeoff()
        self._settle_hover()
        self._perform_transition()
        self._track_reference()
        self._return_to_multicopter()
        self.complete_publisher.publish(Bool(data=True))
        self._set_status("completed")

    def _summary(self, success, error):
        aircraft = {}
        for index, name in enumerate(UAV_NAMES):
            metric = self.metrics[index]
            count = metric["samples"]
            aircraft[name] = {
                "samples": count,
                "tracking_rmse_m": (
                    math.sqrt(metric["tracking_sum_sq"] / count) if count else None
                ),
                "tracking_max_m": metric["tracking_max"] if count else None,
                "horizontal_rmse_m": (
                    math.sqrt(metric["horizontal_sum_sq"] / count)
                    if count else None
                ),
                "horizontal_max_m": metric["horizontal_max"] if count else None,
                "height_rmse_m": (
                    math.sqrt(metric["height_sum_sq"] / count)
                    if count else None
                ),
                "height_max_abs_m": (
                    metric["height_max_abs"] if count else None
                ),
                "height_mean_signed_m": (
                    metric["height_signed_sum"] / count if count else None
                ),
                "formation_rmse_m": (
                    math.sqrt(metric["formation_sum_sq"] / count) if count else None
                ),
                "formation_max_m": metric["formation_max"] if count else None,
            }
        return {
            "success": bool(success),
            "error": str(error) if error else None,
            "evaluation_start_time_s": self.evaluation_start_time,
            "minimum_pairwise_separation_m": (
                self.minimum_separation
                if math.isfinite(self.minimum_separation)
                else None
            ),
            "aircraft": aircraft,
        }

    def finalize(self, success, error=None):
        if self.finalized:
            return
        self.finalized = True
        try:
            self.replay_publisher.publish(Bool(data=False))
            self.complete_publisher.publish(Bool(data=bool(success)))
        except rospy.ROSException:
            pass
        self._stop_bag()
        with self.lock:
            for stream in self.csv_streams:
                try:
                    stream.flush()
                    stream.close()
                except OSError:
                    pass
        gazebo_workbook = None
        gazebo_export_error = None
        try:
            gazebo_workbook = self._write_gazebo_actual_workbook()
            rospy.loginfo(
                "Gazebo/PX4 MATLAB-compatible workbook: %s",
                gazebo_workbook,
            )
        except (OSError, ValueError, TypeError) as caught:
            gazebo_export_error = str(caught)
            rospy.logwarn(
                "Could not export Gazebo/PX4 actual workbook: %s",
                caught,
            )
        summary = self._summary(success, error)
        self._write_yaml(os.path.join(self.run_dir, "summary.yaml"), summary)
        self.manifest.update(
            {
                "status": "completed" if success else "failed",
                "success": bool(success),
                "error": str(error) if error else None,
                "finished_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                "elapsed_wall_seconds": time.time() - self.run_started_epoch,
                "summary": summary,
                "gazebo_actual_workbook": {
                    "path": gazebo_workbook,
                    "error": gazebo_export_error,
                    "columns": list(COLUMNS),
                    "sample_source": "MAVROS/PX4 feedback and applied control",
                    "beta_note": "beta is currently zero because PX4 does not publish a direct sideslip estimate",
                },
            }
        )
        self._write_yaml(self.manifest_path, self.manifest)
        try:
            subprocess.run(
                ["rosparam", "dump", os.path.join(self.run_dir, "uav_sim_rosparams.yaml"), "/uav_sim"],
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=5.0,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass
        rospy.loginfo("Paper experiment results: %s", self.run_dir)

    def shutdown(self):
        if not self.finalized:
            self.finalize(False, "ROS shutdown before normal completion")


def main():
    rospy.init_node("paper_experiment")
    experiment = None
    success = False
    error = None
    try:
        experiment = PaperExperiment()
        experiment.execute()
        success = True
    except Exception as caught:
        error = caught
        rospy.logfatal("Paper experiment failed: %s", caught)
    finally:
        if experiment is not None:
            experiment.finalize(success, error)
    if not success:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
