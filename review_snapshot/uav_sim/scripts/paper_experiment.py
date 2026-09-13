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
from uav_sim.paper_rftcc.reference import FORMATION_OFFSETS
from uav_sim.trajectory import row_to_body_rates, row_to_body_velocity, row_to_rpy


ACTUAL_MESSAGE_COLUMNS = (
    "Time", "x", "y", "h", "V", "chi", "gamma", "mu", "alpha", "beta",
    "tracking_error", "formation_error", "controller_mode",
)
LEADER_RECEIVER_INDICES = (1, 2)
LEADER_PACKET_METADATA_COUNT = 3
LEADER_FORENSIC_COLUMNS = (
    "ros_time", "experiment_time", "uav_id", "sample_index",
    "reference_mode", "experiment_active",
    "leader_msg_source_timestamp", "leader_msg_receive_timestamp",
    "leader_msg_sequence", "leader_msg_epoch",
    "leader_raw_x", "leader_raw_y", "leader_raw_h", "leader_raw_V",
    "leader_raw_chi", "leader_raw_gamma",
    "leader_est_x", "leader_est_y", "leader_est_h", "leader_est_V",
    "leader_est_chi", "leader_est_gamma", "leader_prediction_age",
    "leader_confidence", "eg_neighbor_x", "eg_neighbor_y", "eg_neighbor_h",
    "eg_leader_x", "eg_leader_y", "eg_leader_h", "eg_total_x", "eg_total_y",
    "eg_total_h", "epos_x", "epos_y", "epos_h", "c_along", "c_cross",
    "c_normal", "Vref", "Vd", "desired_Vdot", "T_eff", "thrust_cmd",
)
LEADER_FORENSIC_MESSAGE_LENGTH = len(LEADER_FORENSIC_COLUMNS)
ACTUAL_CSV_COLUMNS = ACTUAL_MESSAGE_COLUMNS + (
    "tracking_error_reference", "formation_error_reference",
    "horizontal_error_reference", "height_error_reference",
)
CONTROL_COLUMNS = ("Time", "T", "psi2", "psi3")
DT_SPEED_COLUMNS = (
    "Time", "mavros_source_header_timestamp", "ros_receive_timestamp",
    "controller_timestamp", "reference_index", "controller_sample_index",
    "V_ref", "Vd", "V_actual", "zV", "V_ref_dot",
    "desired_Vdot", "u_nom_T", "u_eff_cmd_T", "adapter_thrust",
    "pitch", "gamma", "altitude",
    "a_requested", "a_achievable", "a_commanded", "a_realized",
    "u_trim", "u_dynamic", "u_raw", "u_final", "motor4",
    "model_envelope_limited", "accel_governor_limited", "rate_limited",
    "normalized_thrust_limited", "px4_physical_saturated",
    "limit_reason_code", "model_pitch_alpha_plus_gamma",
)
STATE_SNAPSHOT_COLUMNS = (
    "control_time", "uav_id", "snapshot_seq", "state_stamp",
    "state_recv_time", "state_age_ms", "state_dt_ms", "new_state",
    "control_updated", "skip_due_to_no_new_state", "pose_stamp",
    "velocity_stamp", "pose_velocity_skew_ms", "global_state_skew_ms",
    "position_x", "position_y", "position_z", "velocity_x", "velocity_y",
    "velocity_z", "seq_changed", "snapshot_reused_this_tick",
    "measurement_age_ms", "cache_age_ms", "source_stamp", "receive_time",
    "valid_state", "new_mask_code", "reuse_mask_code", "valid_mask_code",
    "hold_reason_code",
)
ATTITUDE_ID_COLUMNS = (
    "ros_time", "experiment_time", "uav_id", "excitation_enabled",
    "excitation_scale", "axis_mode_code", "envelope",
    "roll_cmd_nominal", "pitch_cmd_nominal", "delta_roll_requested",
    "delta_pitch_requested", "delta_roll_applied", "delta_pitch_applied",
    "roll_cmd_applied", "pitch_cmd_applied", "roll_actual", "pitch_actual",
    "p", "q", "r", "V", "chi", "gamma", "altitude", "thrust",
    "command_roll_clipped", "command_pitch_clipped", "roll_rate_limited",
    "pitch_rate_limited", "controller_mode", "flight_phase_code", "failsafe",
    "approach_abort",
)
BOUNDED_TRACKING_COLUMNS = (
    "ros_time", "experiment_time", "uav_id", "enabled",
    "detector_confirmed", "detector_signal", "detector_score",
    "detector_mode_code", "alpha_comp", "e_chi", "e_gamma",
    "e_roll", "e_pitch", "delta_roll_raw", "delta_pitch_raw",
    "delta_roll", "delta_pitch", "roll_cmd_nominal", "pitch_cmd_nominal",
    "roll_cmd_final_pre_safety", "pitch_cmd_final_pre_safety",
    "roll_cmd_applied", "pitch_cmd_applied", "roll_actual", "pitch_actual",
    "p", "r", "command_roll_clipped", "command_pitch_clipped",
    "roll_rate_limited", "pitch_rate_limited",
    "prediction_timestamp", "measurement_timestamp", "detector_timestamp",
    "detector_d_hat", "detector_innovation", "detector_threshold",
    "detector_exit_threshold", "detector_persistence", "detector_recovered",
    "detector_sigma", "A0_p_hat", "A0_r_hat", "A0_e_p", "A0_e_q",
    "A0_e_r", "A0_mu_p", "A0_mu_r", "A0_sigma_p", "A0_sigma_r",
    "A0_z_p", "A0_z_r", "V1_d_hat_p", "V1_d_hat_r", "J_raw",
    "J_plot", "detector_field_status",
)
FAULT_ESTIMATOR_COLUMNS = (
    "Time", "Fault_Flag",
    "lambda_hat_T", "lambda_hat_psi2", "lambda_hat_psi3",
    "bias_hat_T", "bias_hat_psi2", "bias_hat_psi3",
    "ueff_meas_T", "ueff_meas_psi2", "ueff_meas_psi3",
    "residual_T", "residual_psi2", "residual_psi3",
    "x2dot_V", "x2dot_chi", "x2dot_gamma",
)
ACTUATOR_FAULT_COLUMNS = (
    "experiment_time", "uav_id", "Fault_Flag",
    "u1_command", "u2_command", "u3_command",
    "rho1", "rho2", "rho3", "bias1", "bias2", "bias3",
    "u1_faulted", "u2_faulted", "u3_faulted",
)
ORACLE_FAULT_COLUMNS = (
    "experiment_time", "uav_id", "oracle_mode", "oracle_active",
    "Fault_Flag", "convention_a",
    "u_nominal_T", "u_nominal_psi2", "u_nominal_psi3",
    "u_pre_raw_T", "u_pre_raw_psi2", "u_pre_raw_psi3",
    "u_pre_limited_T", "u_pre_limited_psi2", "u_pre_limited_psi3",
    "rho_T", "rho_psi2", "rho_psi3",
    "bias_T", "bias_psi2", "bias_psi3",
    "u_faulted_T", "u_faulted_psi2", "u_faulted_psi3",
    "e_cancel_T", "e_cancel_psi2", "e_cancel_psi3",
    "saturated_T", "saturated_psi2", "saturated_psi3", "saturated_any",
    "available_T_min", "available_T_max", "alpha_limit", "bank_limit",
    "graceful_degradation_uav_id", "degraded_lateral_active", "lambda_form",
)
FORMAL_GRID_COLUMNS = (
    "sample_index", "grid_time", "uav_id", "state_source_time",
    "state_interpolated", "state_extrapolated",
) + COLUMNS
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
        controller_rate = float(self.config["experiment"]["controller_rate"])
        if abs(self.publish_rate - controller_rate) > 1.0e-9:
            raise ValueError(
                "reference publish_rate and controller_rate must match "
                "(%.3f != %.3f Hz)" % (self.publish_rate, controller_rate)
            )
        configured_duration = float(self.config["experiment"]["duration"])
        requested_duration = float(rospy.get_param("~run_duration", 0.0))
        self.duration = (
            requested_duration if requested_duration > 0.0 else configured_duration
        )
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
        self.tracking_start_snapshot = None
        self.transition_start_ros_time = None
        self.pretrack_group_progress = None
        self.control_authority_request_time = None
        self.experiment_start_ros_time = None
        self.experiment_activation_ros_time = None
        self.formal_start_latched = False
        self.last_pretrack_rows = None
        self.leader_packet_sequences = [0] * len(UAV_NAMES)
        self.virtual_leader_sequence = 0
        self.leader_indices = set(LEADER_RECEIVER_INDICES)
        self.flight_phase = "unknown"
        self.last_actual_positions = [None] * len(UAV_NAMES)
        self.actual_sample_buffers = {}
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
        self.dt_speed_writers = []
        self.state_snapshot_writers = []
        self.fault_estimator_writers = []
        self.actuator_fault_writers = []
        self.oracle_fault_writers = []
        self.attitude_id_writers = []
        self.bounded_tracking_writers = []
        self.first_authority_controller_time = None
        self.first_formal_controller_time = None
        self.first_experiment_active_controller_time = None
        self.recent_formal_controller_times = []
        self.formal_forensic_sample_indices = [0] * len(UAV_NAMES)
        # Formal reference logging is a fixed [0, duration) grid.  Transition
        # handover publications are control inputs, not formal samples.
        self.formal_reference_sample_counts = [0] * len(UAV_NAMES)
        self.control_transfer_complete_time = None
        self.first_formal_log_time = None
        self.gazebo_actual_rows = [[] for _ in UAV_NAMES]
        self.last_actual_sample_times = [None] * len(UAV_NAMES)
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
        self.virtual_leader_publisher = rospy.Publisher(
            "/uav_sim/virtual_leader/reference",
            Float64MultiArray,
            queue_size=50,
        )
        leader_indices = {
            int(name[-1]) - 1 for name in self.config.get("leader_receivers", [])
        }
        self.leader_indices = set(leader_indices)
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
            rospy.Subscriber(
                "/%s/dt_speed_diagnostic" % lower,
                Float64MultiArray,
                self._dt_speed_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/state_snapshot_diagnostic" % lower,
                Float64MultiArray,
                self._state_snapshot_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/fault_estimator_diagnostic" % lower,
                Float64MultiArray,
                self._fault_estimator_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/actuator_fault_diagnostic" % lower,
                Float64MultiArray,
                self._actuator_fault_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/oracle_fault_diagnostic" % lower,
                Float64MultiArray,
                self._oracle_fault_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/attitude_id_diagnostic" % lower,
                Float64MultiArray,
                self._attitude_id_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/bounded_tracking_compensation_diagnostic" % lower,
                Float64MultiArray,
                self._bounded_tracking_callback,
                callback_args=index,
                queue_size=100,
            )
            rospy.Subscriber(
                "/%s/pretrack_command_diagnostic" % lower,
                Float64MultiArray, self._pretrack_command_diagnostic_callback,
                callback_args=index, queue_size=100)
            rospy.Subscriber(
                "/%s/formal_command_diagnostic" % lower,
                Float64MultiArray, self._formal_command_diagnostic_callback,
                callback_args=index, queue_size=100)
            if index in LEADER_RECEIVER_INDICES:
                rospy.Subscriber(
                    "/%s/leader_t0_diagnostic" % lower,
                    Float64MultiArray, self._leader_forensic_callback,
                    callback_args=index, queue_size=100)

        self.takeoff_publisher = rospy.Publisher(
            "/uav_sim/takeoff_height", Float64, queue_size=1
        )
        self.replay_publisher = rospy.Publisher(
            "/uav_sim/replay_active", Bool, queue_size=1, latch=True
        )
        self.experiment_active_publisher = rospy.Publisher(
            "/uav_sim/experiment_active", Bool, queue_size=1, latch=True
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
        rospy.Subscriber(
            "/uav_sim/tracking_start_snapshot", String,
            self._tracking_start_snapshot_callback, queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/pretrack_readiness", Float64MultiArray,
            self._pretrack_readiness_callback, queue_size=100,
        )
        rospy.Subscriber(
            "/uav_sim/pretrack_group_progress", Float64,
            self._pretrack_group_progress_callback, queue_size=10)
        rospy.Subscriber(
            "/uav_sim/group_crossing_time", Float64,
            self._group_crossing_callback, queue_size=1)
        rospy.Subscriber(
            "/uav_sim/control_authority_active", Bool,
            self._control_authority_callback, queue_size=1)
        self.replay_publisher.publish(Bool(data=False))
        self.experiment_active_publisher.publish(Bool(data=False))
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
            self.dt_speed_writers.append(
                self._open_csv("%s_dt_speed.csv" % lower, DT_SPEED_COLUMNS)
            )
            self.state_snapshot_writers.append(
                self._open_csv(
                    "%s_state_snapshot.csv" % lower,
                    STATE_SNAPSHOT_COLUMNS,
                )
            )
            self.fault_estimator_writers.append(
                self._open_csv(
                    "%s_fault_estimator.csv" % lower,
                    FAULT_ESTIMATOR_COLUMNS,
                )
            )
            self.actuator_fault_writers.append(
                self._open_csv(
                    "%s_actuator_fault.csv" % lower,
                    ACTUATOR_FAULT_COLUMNS,
                )
            )
            self.oracle_fault_writers.append(
                self._open_csv(
                    "%s_oracle_fault.csv" % lower,
                    ORACLE_FAULT_COLUMNS,
                )
            )
            self.attitude_id_writers.append(
                self._open_csv("%s_attitude_id.csv" % lower, ATTITUDE_ID_COLUMNS)
            )
            self.bounded_tracking_writers.append(
                self._open_csv(
                    "%s_bounded_tracking_compensation.csv" % lower,
                    BOUNDED_TRACKING_COLUMNS,
                )
            )
        self.events_writer = self._open_csv(
            "events.csv", ("Time", "active_dos", "active_faults")
        )
        self.pretrack_writer = self._open_csv(
            "pretrack_log.csv", (
                "ros_time", "uav_id", "ready", "V_actual", "V_along_actual",
                "V_error", "V_along_error", "h_error", "chi_error",
                "gamma_error", "position_error", "speed_pass",
                "along_speed_pass", "altitude_pass", "heading_pass",
                "gamma_pass", "stable_elapsed", "pretrack_stage",
                "x_actual", "y_actual", "along_position",
                "cross_track_error", "cross_track_pass", "start_armed",
                "crossing_time", "crossing_time_spread",
                "relative_formation_error", "approach_abort",
            )
        )
        self.handover_writer = self._open_csv(
            "handover_commands.csv", (
                "ros_time", "uav_id", "source", "experiment_active",
                "blend_alpha", "thrust", "roll", "pitch", "yaw",
                "Vd", "chid", "gammad",
            ))
        self.leader_forensic_writer = self._open_csv(
            "leader_t0_forensic.csv", LEADER_FORENSIC_COLUMNS)

    def _write_yaml(self, path, data):
        # ROS subscriber callbacks and the main state machine may persist the
        # manifest concurrently.  A per-thread temporary avoids one callback
        # replacing another callback's temporary file.
        temporary = "%s.%d.%d.tmp" % (
            path, os.getpid(), threading.get_ident())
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
            # R10.1: freeze the effective scenario switches so a nominal run can
            # be verified independently of the scenario name.  lstm is always
            # off in this pipeline (it is a separate HIL shadow feature).
            "dos_enabled": bool(
                self.config["scenarios"][self.scenario].get("dos_enabled", False)
            ),
            "faults_enabled": bool(
                self.config["scenarios"][self.scenario].get("faults_enabled", False)
            ),
            "lstm_enabled": False,
            "controller_mode": self.controller_mode,
            "controller_name": MODE_NAMES[self.controller_mode],
            "r11c_state_source_mode": str(rospy.get_param(
                "/uav_sim/experiment/r11c_state_source_mode", "OFF"
            )).strip().upper(),
            "r11c_source_feedback_rate_hz": float(rospy.get_param(
                "/uav_sim/experiment/r11c_source_feedback_rate", 125.0
            )),
            "r11d_state_consumption_mode": str(rospy.get_param(
                "~r11d_state_consumption_mode",
                "LEGACY_FRESH_SEQ_GATE",
            )).strip().upper(),
            "r11e_ingress_enabled": bool(rospy.get_param(
                "~r11e_ingress_enabled", False)),
            "r12_event_driven_coherent_control": bool(rospy.get_param(
                "~r12_event_driven_coherent_control", False)),
            "r12_sync_history_size": int(rospy.get_param(
                "~r12_sync_history_size", 6)),
            "r12_sync_max_wait_s": float(rospy.get_param(
                "~r12_sync_max_wait", 0.020)),
            "r12_sync_max_bracket_s": float(rospy.get_param(
                "~r12_sync_max_bracket", 0.020)),
            "r12_publish_rate_hz": float(rospy.get_param(
                "~r12_publish_rate", 50.0)),
            "velocity_derivative_gain": float(rospy.get_param(
                "~velocity_derivative_gain", 0.03)),
            "acceleration_preview_time_s": float(rospy.get_param(
                "~acceleration_preview_time", 0.18)),
            "position_gain": float(rospy.get_param(
                "~position_gain", 0.22)),
            "velocity_gain": float(rospy.get_param(
                "~velocity_gain", 0.65)),
            "formation_gain": float(rospy.get_param(
                "~formation_gain", 0.30)),
            "along_track_position_boost": float(rospy.get_param(
                "~along_track_position_boost", 0.28)),
            "paper_rftcc_mode": str(rospy.get_param(
                "~paper_rftcc_mode", "OFF")).strip().upper(),
            "r17_1_speed_provenance_enabled": bool(rospy.get_param(
                "~r17_1_speed_provenance_enabled", False)),
            "r17_2_speed_demand_decomposition_enabled": bool(rospy.get_param(
                "~r17_2_speed_demand_decomposition_enabled", False)),
            "r13_control_chain_diagnostics_enabled": bool(rospy.get_param(
                "~r13_control_chain_diagnostics_enabled", False)),
            "r14_velocity_command_diagnostics_enabled": bool(rospy.get_param(
                "~r14_velocity_command_diagnostics_enabled", False)),
            "velocity_command_slew_limit": float(rospy.get_param(
                "~velocity_command_slew_limit", 0.0)),
            "r15_command_slew_diagnostics_enabled": bool(rospy.get_param(
                "~r15_command_slew_diagnostics_enabled", False)),
            "formation_deadband_enabled": bool(rospy.get_param(
                "~formation_deadband_enabled", False)),
            "formation_deadband_inner": float(rospy.get_param(
                "~formation_deadband_inner", 0.05)),
            "formation_deadband_outer": float(rospy.get_param(
                "~formation_deadband_outer", 0.10)),
            "r16_formation_deadband_diagnostics_enabled": bool(
                rospy.get_param("~r16_formation_deadband_diagnostics_enabled", False)),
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
            "attitude_id": {
                "enabled": bool(rospy.get_param(
                    "~attitude_id_excitation_enabled", False)),
                "uav_id": int(rospy.get_param("~attitude_id_uav", 1)),
                "axis_mode": str(rospy.get_param(
                    "~attitude_id_axis_mode", "both")),
                "scale": float(rospy.get_param("~attitude_id_scale", 1.0)),
                "profile": str(rospy.get_param(
                    "~attitude_id_profile", "formal_90s")),
                "config_path": str(rospy.get_param(
                    "~attitude_id_config", "")),
            },
            "tracking_start_validated": False,
            "experiment_start_ros_time": None,
            "pretrack_duration": None,
            "stable_duration": float(self.config["tracking_start"]["stable_duration"]),
            "excel_row0_index": 0,
            "excel_row0_sha256": hashlib.sha256(json.dumps(
                [{key: float(row[key]) for key in ("x", "y", "h", "V", "chi", "gamma")}
                 for row in (self.workbook[name][0] for name in UAV_NAMES)],
                sort_keys=True).encode("utf-8")).hexdigest(),
            "initial_state_snapshot": None,
            "max_initial_speed_error": None,
            "max_initial_position_error": None,
            "crossing_time_spread": None,
            "group_crossing_time": None,
            "start_gate_pass_time": None,
            "relative_formation_error_at_start": None,
            "approach_abort": None,
            "early_crossing_uavs": [],
            "control_transfer_request_time": None,
            "first_authority_controller_time": None,
            "control_transfer_complete_time": None,
            "experiment_activation_ros_time": None,
            "experiment_activation_latency": None,
            "first_formal_controller_time": None,
            "first_formal_controller_latency": None,
            "first_experiment_active_controller_time": None,
            "first_experiment_active_controller_latency": None,
            "first_formal_log_time": None,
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

    def _pretrack_group_progress_callback(self, message):
        with self.lock:
            self.pretrack_group_progress = float(message.data)

    def _group_crossing_callback(self, message):
        crossing_time = float(message.data)
        if crossing_time < 0.0:
            return
        activate_formal_clock = False
        with self.lock:
            if not self.formal_start_latched:
                activation_time = rospy.Time.now().to_sec()
                self.experiment_start_ros_time = crossing_time
                self.experiment_activation_ros_time = activation_time
                self.formal_start_latched = True
                activate_formal_clock = True
                self.manifest["group_crossing_time"] = crossing_time
                self.manifest["experiment_start_ros_time"] = crossing_time
                self.manifest["experiment_activation_ros_time"] = activation_time
                self.manifest["experiment_activation_latency"] = (
                    activation_time - crossing_time)
                self.manifest["control_transfer_request_time"] = (
                    self.control_authority_request_time)
                candidates = [value for value in self.recent_formal_controller_times
                              if value >= crossing_time]
                if candidates:
                    self.first_formal_controller_time = min(candidates)
                    self.manifest["first_formal_controller_time"] = (
                        self.first_formal_controller_time)
                    self.manifest["first_formal_controller_latency"] = (
                        self.first_formal_controller_time - crossing_time)
                self._write_yaml(self.manifest_path, self.manifest)
        if activate_formal_clock:
            # Authority is already active.  At the interpolated group-plane
            # event only the clock/reference source changes.
            self.experiment_active_publisher.publish(Bool(data=True))
            # Publish the Excel row-0 boundary only after the receiver has
            # been told that the formal epoch is active.  This prevents a
            # queued PRETRACK packet from winning the cross-topic race.
            self._publish_sample(0, 0.0)

    def _control_authority_callback(self, message):
        if bool(message.data):
            with self.lock:
                if self.control_authority_request_time is None:
                    self.control_authority_request_time = rospy.Time.now().to_sec()

    def _tracking_start_snapshot_callback(self, message):
        try:
            snapshot = json.loads(message.data)
        except (TypeError, ValueError):
            rospy.logerr("Ignoring malformed tracking-start snapshot")
            return
        if not snapshot.get("tracking_start_validated", False):
            return
        path = os.path.join(self.run_dir, "experiment_initial_state.json")
        temporary = path + ".tmp"
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump(snapshot, stream, indent=2, sort_keys=True)
            stream.write("\n")
        os.replace(temporary, path)
        aircraft = snapshot["aircraft"]
        max_speed = max(abs(float(value["errors"]["speed"]))
                        for value in aircraft.values())
        max_position = max(float(value["errors"]["position"])
                           for value in aircraft.values())
        with self.lock:
            self.tracking_start_snapshot = snapshot
            self.manifest["tracking_start_validated"] = True
            self.manifest["initial_state_snapshot"] = path
            self.manifest["max_initial_speed_error"] = max_speed
            self.manifest["max_initial_position_error"] = max_position
            self.manifest["crossing_time_spread"] = snapshot.get(
                "crossing_time_spread")
            self.manifest["group_crossing_time"] = snapshot.get(
                "group_crossing_time")
            self.manifest["start_gate_pass_time"] = snapshot.get(
                "snapshot_ros_time")
            self.manifest["relative_formation_error_at_start"] = snapshot.get(
                "relative_formation_error")
            self.manifest["approach_abort"] = snapshot.get("approach_abort")
            self.manifest["early_crossing_uavs"] = snapshot.get(
                "early_crossing_uavs", [])
            if self.transition_start_ros_time is not None:
                self.manifest["pretrack_duration"] = (
                    float(snapshot["snapshot_ros_time"])
                    - self.transition_start_ros_time)
            self._write_yaml(self.manifest_path, self.manifest)
            self.manifest["control_transfer_request_time"] = snapshot.get(
                "control_transfer_request_time", self.control_authority_request_time)
            self._write_yaml(self.manifest_path, self.manifest)

    def _pretrack_readiness_callback(self, message):
        if len(message.data) != 27:
            return
        with self.lock:
            self.pretrack_writer.writerow(
                [rospy.Time.now().to_sec()] + [float(value) for value in message.data]
            )

    def _pretrack_command_diagnostic_callback(self, message, index):
        if self.finalized or len(message.data) != 8:
            return
        values = [float(value) for value in message.data]
        with self.lock:
            self.handover_writer.writerow(
                [values[0], index + 1, "pretrack", 0.0, 0.0]
                + values[1:5] + values[5:8])

    def _formal_command_diagnostic_callback(self, message, index):
        if self.finalized or len(message.data) != 11:
            return
        values = [float(value) for value in message.data]
        changed = False
        with self.lock:
            self.handover_writer.writerow(
                [values[0], index + 1, "formal", values[1], values[3]]
                + values[4:8] + values[8:11])
            self.recent_formal_controller_times.append(values[0])
            cutoff = values[0] - 3.0
            self.recent_formal_controller_times = [
                value for value in self.recent_formal_controller_times
                if value >= cutoff]
            if self.first_authority_controller_time is None:
                self.first_authority_controller_time = values[0]
                self.manifest["first_authority_controller_time"] = values[0]
                changed = True
            if values[3] >= 1.0 and self.control_transfer_complete_time is None:
                self.control_transfer_complete_time = values[0]
                self.manifest["control_transfer_complete_time"] = values[0]
                changed = True
            if (self.experiment_start_ros_time is not None
                    and values[0] >= self.experiment_start_ros_time
                    and self.first_formal_controller_time is None):
                self.first_formal_controller_time = values[0]
                self.manifest["first_formal_controller_time"] = values[0]
                self.manifest["first_formal_controller_latency"] = (
                    values[0] - self.experiment_start_ros_time)
                changed = True
            if (values[1] > 0.5
                    and self.first_experiment_active_controller_time is None):
                self.first_experiment_active_controller_time = values[0]
                self.manifest["first_experiment_active_controller_time"] = values[0]
                if self.experiment_start_ros_time is not None:
                    self.manifest["first_experiment_active_controller_latency"] = (
                        values[0] - self.experiment_start_ros_time)
                changed = True
            if changed:
                self._write_yaml(self.manifest_path, self.manifest)

    def _leader_forensic_callback(self, message, index):
        if self.finalized or len(message.data) != LEADER_FORENSIC_MESSAGE_LENGTH:
            return
        values = [float(value) for value in message.data]
        values[4] = ("FORMAL_EXCEL" if values[4] >= 0.5
                     else "PRETRACK_EXTENSION")
        with self.lock:
            # The controller publishes its own sample index and all source /
            # accepted-state fields; this file is intentionally raw, not
            # resampled or overwritten by the synchronized result tables.
            self.leader_forensic_writer.writerow(values)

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
            if self.first_formal_log_time is None:
                self.first_formal_log_time = rospy.Time.now().to_sec()
                self.manifest["first_formal_log_time"] = self.first_formal_log_time
                self._write_yaml(self.manifest_path, self.manifest)
            applied = self.latest_applied_controls[index]
            body_rates = self.latest_body_rates[index]
            # All four actual_state messages are published from one controller
            # snapshot with the same mission time.  Buffer them by that time so
            # formation telemetry never mixes current and previous cycles.
            sample_key = round(values[0], 9)
            bucket = self.actual_sample_buffers.setdefault(sample_key, {})
            bucket[index] = (values, applied, body_rates)
            if len(bucket) < len(UAV_NAMES):
                return
            samples = self.actual_sample_buffers.pop(sample_key)
            self._write_atomic_actual_sample(samples)

    def _write_atomic_actual_sample(self, samples):
        """Record one complete, time-consistent four-aircraft snapshot."""
        positions = []
        desired_positions = []
        references = []
        reference_indices = []
        for index in range(len(UAV_NAMES)):
            values = samples[index][0]
            reference_index = bisect_left(self.reference_times, values[0])
            reference_index = max(0, min(
                reference_index, len(self.reference_times) - 1
            ))
            if (
                reference_index > 0
                and abs(self.reference_times[reference_index - 1] - values[0])
                < abs(self.reference_times[reference_index] - values[0])
            ):
                reference_index -= 1
            reference = self.workbook[UAV_NAMES[index]][reference_index]
            references.append(reference)
            reference_indices.append(reference_index)
            positions.append((values[1], values[2], values[3]))
            desired_positions.append(
                (reference["x"], reference["y"], reference["h"])
            )

        for index in range(len(UAV_NAMES)):
            values, applied, body_rates = samples[index]
            reference = references[index]
            actual_position = positions[index]
            desired_position = desired_positions[index]
            tracking = math.sqrt(sum(
                (actual - desired) ** 2
                for actual, desired in zip(actual_position, desired_position)
            ))
            horizontal = math.hypot(
                actual_position[0] - desired_position[0],
                actual_position[1] - desired_position[1],
            )
            height_error = actual_position[2] - desired_position[2]
            formation_sum = [0.0, 0.0, 0.0]
            for neighbor in range(len(UAV_NAMES)):
                if neighbor == index:
                    continue
                for axis in range(3):
                    formation_sum[axis] += (
                        (actual_position[axis] - positions[neighbor][axis])
                        - (desired_position[axis] - desired_positions[neighbor][axis])
                    )
            formation = math.sqrt(sum(
                (value / (len(UAV_NAMES) - 1)) ** 2
                for value in formation_sum
            ))
            if applied is None:
                applied = (
                    float(reference["T"]), float(reference["psi2"]),
                    float(reference["psi3"]),
                )
            event_state = schedule_state(self.config, self.scenario, values[0])
            gazebo_row = (
                values[0], values[1], values[2], values[3], values[4],
                values[5], values[6], -values[7], values[8], values[9],
                body_rates[0], body_rates[1], body_rates[2], applied[0],
                applied[1], applied[2],
                1.0 if event_state["fault_flags"][index] else 0.0,
                1.0 if event_state["dos_flags"][index] else 0.0,
            )
            self.gazebo_actual_writers[index].writerow(gazebo_row)
            self.gazebo_actual_rows[index].append(gazebo_row)
            self.actual_writers[index].writerow(
                values + [tracking, formation, horizontal, height_error]
            )
            if values[0] >= self.evaluation_start_time - 1e-9:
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

        self.last_actual_positions = list(positions)
        for index, sample in samples.items():
            self.last_actual_sample_times[index] = float(sample[0][0])
        if samples[0][0][0] >= self.evaluation_start_time - 1e-9:
            for left in range(len(UAV_NAMES)):
                for right in range(left + 1, len(UAV_NAMES)):
                    distance = math.sqrt(sum(
                        (positions[left][axis] - positions[right][axis]) ** 2
                        for axis in range(3)
                    ))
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

    def _dt_speed_callback(self, message, index):
        if self.finalized or len(message.data) != len(DT_SPEED_COLUMNS):
            return
        with self.lock:
            self.dt_speed_writers[index].writerow(
                [float(value) for value in message.data]
            )

    def _state_snapshot_callback(self, message, index):
        if self.finalized or len(message.data) != len(STATE_SNAPSHOT_COLUMNS):
            return
        with self.lock:
            self.state_snapshot_writers[index].writerow(
                [float(value) for value in message.data]
            )

    def _fault_estimator_callback(self, message, index):
        if self.finalized or len(message.data) != len(FAULT_ESTIMATOR_COLUMNS):
            return
        with self.lock:
            self.fault_estimator_writers[index].writerow(
                [float(value) for value in message.data]
            )

    def _actuator_fault_callback(self, message, index):
        if self.finalized or len(message.data) != len(ACTUATOR_FAULT_COLUMNS):
            return
        with self.lock:
            self.actuator_fault_writers[index].writerow(
                [float(value) for value in message.data]
            )

    def _oracle_fault_callback(self, message, index):
        if self.finalized or len(message.data) != len(ORACLE_FAULT_COLUMNS):
            return
        with self.lock:
            self.oracle_fault_writers[index].writerow(
                [float(value) for value in message.data]
            )

    def _attitude_id_callback(self, message, index):
        if self.finalized or len(message.data) != len(ATTITUDE_ID_COLUMNS):
            return
        with self.lock:
            self.attitude_id_writers[index].writerow(
                [float(value) for value in message.data]
            )

    def _bounded_tracking_callback(self, message, index):
        if self.finalized or len(message.data) != len(BOUNDED_TRACKING_COLUMNS):
            return
        with self.lock:
            self.bounded_tracking_writers[index].writerow(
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

    @staticmethod
    def _interpolate_formal_row(rows, target_time):
        """Return a raw/interpolated state row for one formal grid time."""
        if not rows:
            return None, None, False, False
        target_time = float(target_time)
        times = [float(row[0]) for row in rows]
        right = bisect_left(times, target_time)
        if right < len(rows) and abs(times[right] - target_time) <= 1.0e-9:
            return tuple(rows[right]), times[right], False, False
        if right <= 0:
            return tuple(rows[0]), times[0], True, False
        if right >= len(rows):
            # The synchronized table must contain the final requested sample;
            # mark a terminal hold explicitly if the raw callback stopped just
            # short of it.  Raw files are never changed or overwritten.
            return tuple(rows[-1]), times[-1], True, True
        left = right - 1
        t0, t1 = times[left], times[right]
        alpha = (target_time - t0) / max(t1 - t0, 1.0e-12)
        row = tuple(
            float(rows[left][column])
            + alpha * (float(rows[right][column]) - float(rows[left][column]))
            for column in range(len(COLUMNS))
        )
        row = (target_time,) + row[1:]
        return row, target_time, True, False

    def _write_formal_synchronized_grid(self):
        """Archive one complete 50-Hz [0,duration) table without touching raw logs."""
        expected = int(round(self.duration * self.publish_rate))
        output_path = os.path.join(self.run_dir, "formal_synchronized_50hz.csv")
        snapshot_aircraft = {}
        if self.tracking_start_snapshot is not None:
            snapshot_aircraft = self.tracking_start_snapshot.get("aircraft", {})
        rows_written = [0] * len(UAV_NAMES)
        interpolated = [0] * len(UAV_NAMES)
        extrapolated = [0] * len(UAV_NAMES)
        with open(output_path, "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(FORMAL_GRID_COLUMNS)
            for sample_index in range(expected):
                grid_time = sample_index / self.publish_rate
                for index, name in enumerate(UAV_NAMES):
                    if sample_index == 0 and name in snapshot_aircraft:
                        actual = snapshot_aircraft[name].get("actual", {})
                        reference = self.workbook[name][0]
                        state = tuple(float(actual.get(field, reference[field]))
                                      for field in COLUMNS)
                        state = (0.0,) + state[1:]
                        source_time = float(self.tracking_start_snapshot.get(
                            "snapshot_ros_time", self.experiment_start_ros_time or 0.0))
                        is_interpolated = False
                        is_extrapolated = False
                    else:
                        state, source_time, is_interpolated, is_extrapolated = (
                            self._interpolate_formal_row(
                                self.gazebo_actual_rows[index], grid_time))
                        if state is None:
                            raise ValueError(
                                "no raw MAVROS/PX4 state available for UAV%d formal grid"
                                % (index + 1))
                    writer.writerow([
                        sample_index, "%.9f" % grid_time, index + 1,
                        "%.9f" % float(source_time),
                        1 if is_interpolated else 0,
                        1 if is_extrapolated else 0,
                    ] + list(state))
                    rows_written[index] += 1
                    interpolated[index] += int(is_interpolated)
                    extrapolated[index] += int(is_extrapolated)
        return {
            "path": output_path,
            "expected_samples_per_uav": expected,
            "written_samples_per_uav": rows_written,
            "unique_sample_count_per_uav": rows_written,
            "duplicate_sample_count_per_uav": [0] * len(UAV_NAMES),
            "missing_sample_count_per_uav": [expected - count for count in rows_written],
            "first_sample_time_s": 0.0 if expected else None,
            "last_sample_time_s": ((expected - 1) / self.publish_rate
                                    if expected else None),
            "source_timestamp_available": True,
            "interpolated_samples_per_uav": interpolated,
            "terminal_extrapolated_samples_per_uav": extrapolated,
            "timing_valid": bool(all(count == expected for count in rows_written)),
        }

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

    def _publish_sample(self, sample_index, sim_time, record_reference=True):
        state = self._publish_schedule(sim_time)
        source_timestamp = rospy.Time.now().to_sec()
        self.sim_time_publisher.publish(Float64(data=float(sim_time)))
        self._publish_virtual_leader(
            self.workbook[UAV_NAMES[0]][sample_index], 1, source_timestamp)
        for index, name in enumerate(UAV_NAMES):
            source_row = self.workbook[name][sample_index]
            row = copy.deepcopy(source_row)
            row["Fault_Flag"] = 1.0 if state["fault_flags"][index] else 0.0
            row["DoS_Flag"] = 1.0 if state["dos_flags"][index] else 0.0
            odometry = make_reference_odom(name, row)
            self.odom_publishers[index].publish(odometry)
            self.reference_publishers[index].publish(odometry)
            self.state_publishers[index].publish(
                self._state_packet(row, index, 1, source_timestamp)
            )
            self.fault_publishers[index].publish(
                Bool(data=state["fault_flags"][index])
            )
            self.dos_publishers[index].publish(Bool(data=state["dos_flags"][index]))
            if record_reference:
                with self.lock:
                    self.reference_writers[index].writerow(
                        [float(row[column]) for column in COLUMNS]
                    )
                    if self.formal_start_latched:
                        self.formal_reference_sample_counts[index] += 1

    def _state_packet(self, row, index, epoch, source_timestamp):
        """Serialize one reference row with a common-sample identity.

        Metadata is attached to all four UAV references.  UAV2/UAV3 still
        traverse the leader-link gate, but downstream code can now determine
        whether all four cached rows came from the same publish group.
        """
        values = [float(row[column]) for column in COLUMNS]
        with self.lock:
            self.leader_packet_sequences[index] += 1
            sequence = self.leader_packet_sequences[index]
        values.extend((float(epoch), float(sequence),
                       float(source_timestamp)))
        return Float64MultiArray(data=values)

    def _publish_virtual_leader(self, uav1_row, epoch, source_timestamp):
        """Publish the sole PAPER-EXACT trajectory authority.

        The R17 workbook gate proved UAV1-D1 equals all other leader
        candidates to floating-point precision, so this is not averaging or
        an arbitrary selection among inconsistent trajectories.
        """
        offset = FORMATION_OFFSETS[0]
        with self.lock:
            self.virtual_leader_sequence += 1
            sequence = self.virtual_leader_sequence
        self.virtual_leader_publisher.publish(Float64MultiArray(data=[
            float(source_timestamp),
            float(uav1_row["x"]) - offset[0],
            float(uav1_row["y"]) - offset[1],
            float(uav1_row["h"]) - offset[2],
            float(uav1_row["V"]),
            float(uav1_row["chi"]),
            float(uav1_row["gamma"]),
            float(sequence),
            float(epoch),
        ]))

    def _publish_transition_reference(self):
        with self.lock:
            formal_start = self.experiment_start_ros_time
        if formal_start is not None:
            # Formal t0 is a hard Excel row-0 boundary.  Do not send a moving
            # or future row while the transition state machine is finishing;
            # the scheduled [0,duration) loop owns samples 1..N-1.
            self._publish_sample(0, 0.0, record_reference=False)
            return
        # PRETRACK is not experiment t=0. Force the nominal healthy graph and
        # do not write formal event rows while the reference index is frozen.
        state = schedule_state(self.config, "nominal", 0.0)
        flat_links = tuple(
            bool(state["links"][sender][receiver])
            for sender in range(len(UAV_NAMES))
            for receiver in range(len(UAV_NAMES))
        )
        self.link_publisher.publish(Float64MultiArray(
            data=[1.0 if value else 0.0 for value in flat_links]))
        self.leader_link_publisher.publish(Float64MultiArray(
            data=[1.0 if value else 0.0 for value in state["leader_links"]]))
        self.sim_time_publisher.publish(Float64(data=0.0))
        with self.lock:
            s_group = (0.0 if self.formal_start_latched else
                       self.pretrack_group_progress)
        published_rows = []
        source_timestamp = rospy.Time.now().to_sec()
        for index, name in enumerate(UAV_NAMES):
            row = copy.deepcopy(self.workbook[name][0])
            if s_group is not None:
                chi0, gamma0 = float(row["chi"]), float(row["gamma"])
                tangent = (math.cos(gamma0) * math.cos(chi0),
                           math.cos(gamma0) * math.sin(chi0), math.sin(gamma0))
                for axis, field in enumerate(("x", "y", "h")):
                    row[field] = float(row[field]) + float(s_group) * tangent[axis]
            row["Fault_Flag"] = 1.0 if state["fault_flags"][index] else 0.0
            row["DoS_Flag"] = 1.0 if state["dos_flags"][index] else 0.0
            odometry = make_reference_odom(name, row)
            self.reference_publishers[index].publish(odometry)
            epoch = 1 if formal_start is not None else 0
            self.state_publishers[index].publish(
                self._state_packet(row, index, epoch, source_timestamp)
            )
            published_rows.append(copy.deepcopy(row))
        with self.lock:
            self.last_pretrack_rows = tuple(published_rows)
        if published_rows:
            self._publish_virtual_leader(
                published_rows[0], epoch, source_timestamp)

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
        self.transition_start_ros_time = rospy.Time.now().to_sec()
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
                with self.lock:
                    snapshot_ready = self.tracking_start_snapshot is not None
                if snapshot_ready:
                    return
            if phase == "transition_failed":
                raise RuntimeError("PX4 reported a fixed-wing transition failure")
            self._publish_transition_reference()
            rospy.rostime.wallsleep(wall_period)
        raise RuntimeError("timed out waiting for all aircraft to enter fixed-wing mode")

    def _track_reference(self):
        if not self.manifest.get("tracking_start_validated", False):
            raise RuntimeError("formal tracking blocked: tracking_start_validated is false")
        self._set_status("tracking")
        # R10.1: one-time effective-scenario confirmation, printed exactly once
        # at the start of formal tracking so a nominal run can be verified from
        # the log without re-opening the manifest.  Diagnostics only.
        scenario_options = self.config["scenarios"][self.scenario]
        rospy.loginfo(
            "[R10.1 NOMINAL CHECK] scenario=%s dos_enabled=%s faults_enabled=%s lstm_enabled=false",
            self.scenario,
            str(bool(scenario_options.get("dos_enabled", False))).lower(),
            str(bool(scenario_options.get("faults_enabled", False))).lower(),
        )
        mission_start = float(self.experiment_start_ros_time)
        self.manifest["trajectory_start_ros_time"] = mission_start
        self.manifest["experiment_start_ros_time"] = mission_start
        self.manifest["control_transfer"] = {
            "timing": "completed_upstream_before_global_t0",
            "duration_s": float(self.config["tracking_start"].get(
                "transfer_duration", 1.0
            )),
            "formal_metrics_exclude_until_s": self.evaluation_start_time,
        }
        self._write_yaml(self.manifest_path, self.manifest)
        self.last_schedule_signature = None
        rows = self.workbook[UAV_NAMES[0]]
        reference_times = [float(row["Time"]) for row in rows]
        last_progress_second = -1
        last_sim_clock = mission_start
        last_clock_progress_wall = time.monotonic()
        period = 1.0 / self.publish_rate
        total_ticks = int(round(self.duration * self.publish_rate))
        # sample 0 is latched by _group_crossing_callback.  Always publish
        # ticks 1..N-1 so the archived formal grid is exactly [0, duration)
        # even when the handover callback starts a few milliseconds late.
        for tick in range(1, total_ticks):
            scheduled_time = float(tick) * period
            target_clock = mission_start + scheduled_time
            while not rospy.is_shutdown():
                sim_clock = rospy.Time.now().to_sec()
                if sim_clock > last_sim_clock + 1e-9:
                    last_sim_clock = sim_clock
                    last_clock_progress_wall = time.monotonic()
                elif time.monotonic() - last_clock_progress_wall > 30.0:
                    raise RuntimeError(
                        "Gazebo /clock stopped for more than 30 wall seconds"
                    )
                if sim_clock >= target_clock - 1e-9:
                    break
                # Poll against an absolute ROS-time deadline. Processing time
                # is therefore absorbed into the remaining period instead of
                # being added to a fixed 20 ms sleep on every cycle.
                rospy.rostime.wallsleep(min(0.002, 0.25 * period))
            if rospy.is_shutdown():
                break
            right = bisect_left(reference_times, scheduled_time)
            if right <= 0:
                sample_index = 0
            elif right >= len(reference_times):
                sample_index = len(reference_times) - 1
            else:
                left = right - 1
                sample_index = (
                    left
                    if scheduled_time - reference_times[left]
                    <= reference_times[right] - scheduled_time
                    else right
                )
            self._publish_sample(sample_index, scheduled_time)
            whole_second = int(scheduled_time)
            if whole_second != last_progress_second and whole_second % 10 == 0:
                rospy.loginfo(
                    "Paper experiment %s/%s: %.1f / %.1f s",
                    self.scenario,
                    MODE_NAMES[self.controller_mode],
                    scheduled_time,
                    self.duration,
                )
                last_progress_second = whole_second
        if rospy.is_shutdown():
            raise RuntimeError("experiment interrupted before the trajectory completed")
        self.experiment_active_publisher.publish(Bool(data=False))

    def _return_to_multicopter(self):
        self._set_status("returning_to_multicopter")
        self.experiment_active_publisher.publish(Bool(data=False))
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
        formal_grid_info = None
        formal_grid_error = None
        try:
            formal_grid_info = self._write_formal_synchronized_grid()
        except (OSError, ValueError, TypeError) as caught:
            formal_grid_error = str(caught)
            rospy.logwarn("Could not export formal synchronized grid: %s", caught)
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
        expected_formal_samples = int(round(self.duration * self.publish_rate))
        formal_reference_counts = list(self.formal_reference_sample_counts)
        formal_reference_grid_ok = (
            bool(self.formal_start_latched)
            and all(count == expected_formal_samples
                    for count in formal_reference_counts)
        )
        self.manifest.update(
            {
                "status": "completed" if success else "failed",
                "success": bool(success),
                "error": str(error) if error else None,
                "finished_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                "elapsed_wall_seconds": time.time() - self.run_started_epoch,
                "summary": summary,
                "formal_logging": {
                    "publish_rate_hz": self.publish_rate,
                    "duration_s": self.duration,
                    "expected_samples_per_uav": expected_formal_samples,
                    "reference_samples_per_uav": formal_reference_counts,
                    "reference_time_grid": "[0,duration)",
                    "reference_grid_first_time_s": 0.0,
                    "reference_grid_last_time_s": (
                        (expected_formal_samples - 1) / self.publish_rate
                        if expected_formal_samples else None
                    ),
                    "reference_grid_ok": formal_reference_grid_ok,
                    "formal_required_samples": expected_formal_samples,
                    "formal_written_samples": (
                        formal_grid_info.get("written_samples_per_uav")
                        if formal_grid_info else None
                    ),
                    "unique_sample_count": (
                        formal_grid_info.get("unique_sample_count_per_uav")
                        if formal_grid_info else None
                    ),
                    "duplicate_sample_count": (
                        formal_grid_info.get("duplicate_sample_count_per_uav")
                        if formal_grid_info else None
                    ),
                    "missing_sample_count": (
                        formal_grid_info.get("missing_sample_count_per_uav")
                        if formal_grid_info else None
                    ),
                    "first_sample_time": (
                        formal_grid_info.get("first_sample_time_s")
                        if formal_grid_info else None
                    ),
                    "last_sample_time": (
                        formal_grid_info.get("last_sample_time_s")
                        if formal_grid_info else None
                    ),
                    "source_timestamp_available": (
                        formal_grid_info.get("source_timestamp_available")
                        if formal_grid_info else None
                    ),
                    "timing_valid": (
                        formal_grid_info.get("timing_valid")
                        if formal_grid_info else False
                    ),
                    "synchronized_grid_path": (
                        formal_grid_info.get("path")
                        if formal_grid_info else None
                    ),
                    "synchronized_grid_error": formal_grid_error,
                    "interpolated_samples_per_uav": (
                        formal_grid_info.get("interpolated_samples_per_uav")
                        if formal_grid_info else None
                    ),
                    "terminal_extrapolated_samples_per_uav": (
                        formal_grid_info.get("terminal_extrapolated_samples_per_uav")
                        if formal_grid_info else None
                    ),
                },
                "leader_packet_gate": {
                    "receivers": [index + 1 for index in LEADER_RECEIVER_INDICES],
                    # Drop counters live in the receiver controller process;
                    # the orchestrator has no duplicate packet stream.  Keep
                    # an explicit null here rather than claiming zero drops.
                    "drop_counts": None,
                    "drop_log_entries": None,
                    "source": "resilient_trajectory_controller",
                },
                "leader_forensic": {
                    "path": os.path.join(self.run_dir, "leader_t0_forensic.csv"),
                    "columns": list(LEADER_FORENSIC_COLUMNS),
                    "message_length": LEADER_FORENSIC_MESSAGE_LENGTH,
                    "sample_source": "accepted leader reference packet and controller diagnostic",
                },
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
