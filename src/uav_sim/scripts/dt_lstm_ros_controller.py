#!/usr/bin/env python3
"""Four-UAV DT-LSTM SIL shadow controller.

This node is deliberately read-only with respect to PX4.  It subscribes to
MAVROS pose, velocity, and IMU feedback, reads the existing Excel workbook,
runs four independent :class:`DTControllerCore` instances, publishes JSON
diagnostics, and records CSV results.  It never creates an AttitudeTarget or
publishes to a PX4 setpoint topic.
"""

import bisect
import copy
import csv
import datetime
import json
import math
import os
import threading
import time

import rospy
import rospkg
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, State
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, String
from tf.transformations import euler_from_quaternion

from uav_sim.excel_workbook import UAV_NAMES, load_communication_links, load_workbook
from uav_sim.paper_scenario import validate_scenario_config
from uav_sim.trajectory import causal_align_position
from uav_sim_hil.causal_derivative import OnlineCausalDerivative
from uav_sim_hil.dt_controller_core import ControllerParameters, DTControllerCore
from uav_sim_hil.reference_types import FORMATION_OFFSETS, INCOMING_SOURCES
from uav_sim_hil.shadow_metrics import ShadowValidationMetrics


def _finite(values):
    return all(math.isfinite(float(value)) for value in values)


def _clamp(value, low, high):
    return max(float(low), min(float(high), float(value)))


def _nearest_index(times, value):
    if not times:
        raise ValueError("reference timeline is empty")
    index = bisect.bisect_left(times, float(value))
    if index <= 0:
        return 0
    if index >= len(times):
        return len(times) - 1
    before = index - 1
    return before if abs(times[before] - value) <= abs(times[index] - value) else index


class ExcelTimeline:
    """Read-only view of the original workbook and its communication sheet."""

    def __init__(self, path):
        self.path = os.path.abspath(os.path.expanduser(str(path)))
        self.workbook = load_workbook(self.path)
        self.communication = load_communication_links(self.path)
        if not self.communication:
            raise ValueError("Communication_Links sheet is required for shadow mode")
        self.times = [float(row["Time"]) for row in self.workbook[UAV_NAMES[0]]]
        self.communication_times = [float(row["Time"]) for row in self.communication]
        if self.times != self.communication_times:
            raise ValueError("Communication_Links must use the original reference time grid")
        if abs(self.times[0]) > 1.0e-9 or abs(self.times[-1] - 90.0) > 1.0e-9:
            raise ValueError("shadow reference must cover exactly 0..90 seconds")

    @property
    def duration(self):
        return self.times[-1]

    def rows_at(self, time_value):
        index = _nearest_index(self.times, time_value)
        return [self.workbook[name][index] for name in UAV_NAMES]

    def communication_at(self, time_value):
        return self.communication[_nearest_index(self.communication_times, time_value)]

    def leader_reference(self, time_value):
        rows = self.rows_at(time_value)
        # Reconstruct only the virtual leader reference from Excel rows.  This
        # is never used as an actual vehicle state.
        position_fields = ("x", "y", "h")
        leader_position = tuple(
            sum(float(row[position_fields[axis]]) - FORMATION_OFFSETS[index][axis]
                for index, row in enumerate(rows)) / float(len(rows))
            for axis in range(3)
        )
        master = rows[0]
        return leader_position + (
            float(master["V"]), float(master["chi"]), float(master["gamma"])
        )

    def physical_links(self, time_value, receiver):
        row = self.communication_at(time_value)
        return {
            source: bool(float(row["a%d%d" % (source + 1, receiver + 1)]) >= 0.5)
            for source in range(len(UAV_NAMES))
            if source != receiver
        }

    def leader_link(self, time_value, receiver):
        if receiver not in (1, 2):
            return False
        rows = self.rows_at(time_value)
        physical = self.physical_links(time_value, receiver)
        nominal_sources = INCOMING_SOURCES[receiver]
        physical_loss = any(not physical[source] for source in nominal_sources)
        # DoS_Flag is a receiver-level aggregate in the original workbook.
        # A flagged receiver with no physical nominal edge loss is therefore
        # the virtual-leader DoS event (UAV2: 15..22, UAV3: 65..71).
        return not (float(rows[receiver]["DoS_Flag"]) >= 0.5 and not physical_loss)


def _actual_state(pose, velocity, imu, target_time=None, maximum_age=0.0):
    """Convert direct MAVROS feedback to the MATLAB 12-state grouping."""
    position = pose.pose.position
    linear = velocity.twist.linear
    vx, vy, vz = float(linear.x), float(linear.y), float(linear.z)
    xyz = (float(position.x), float(position.y), float(position.z))
    if target_time is not None:
        sample_time = pose.header.stamp.to_sec()
        if sample_time <= 0.0:
            sample_time = float(target_time)
        xyz = causal_align_position(
            xyz, (vx, vy, vz), sample_time, target_time, maximum_age
        )
    x, y, h = xyz
    horizontal = math.hypot(vx, vy)
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    roll, pitch, yaw = euler_from_quaternion((
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w,
    ))
    chi = math.atan2(vy, vx) if horizontal > 1.0 else yaw
    gamma = math.atan2(vz, max(horizontal, 1.0e-6))
    # MATLAB's positive bank is an ENU left-turn angle; PX4/MAVROS roll is
    # positive in the opposite physical sense.  PX4 has no direct beta
    # estimate, so beta remains the documented zero placeholder.
    mu = -float(roll)
    alpha = _clamp(-float(pitch) - gamma, -0.8, 0.8)
    if imu is None:
        p, q, r = 0.0, 0.0, 0.0
    else:
        angular = imu.angular_velocity
        # MAVROS IMU is ROS FLU; MATLAB uses aerospace FRD p/q/r.
        p, q, r = float(angular.x), -float(angular.y), -float(angular.z)
    state = (x, y, h, speed, chi, gamma, mu, alpha, 0.0, p, q, r)
    if not _finite(state):
        raise ValueError("MAVROS state contains NaN or Inf")
    return state


def _json_safe(value):
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_safe(item) for item in value]
    if value is None or isinstance(value, (str, bool, int)):
        return value
    number = float(value)
    return number if math.isfinite(number) else None


class DTLSTMRosShadowController:
    def __init__(self):
        self.lock = threading.Lock()
        package_root = rospkg.RosPack().get_path("uav_sim")
        default_excel = os.path.join(package_root, "data", "UAV_dataset_4uav_ros_vtol_combined.xlsx")
        default_config = os.path.join(package_root, "config", "dt_lstm_controller.yaml")
        default_scenario_config = os.path.join(package_root, "config", "paper_scenarios.yaml")
        self.excel_path = rospy.get_param("~excel_path", default_excel)
        self.config_path = rospy.get_param("~config_file", default_config)
        self.scenario_config_path = rospy.get_param(
            "~scenario_config", default_scenario_config)
        with open(self.config_path, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
        shadow_config = dict(config.get("shadow", {}))
        with open(self.scenario_config_path, "r", encoding="utf-8") as stream:
            self.scenario_config = validate_scenario_config(yaml.safe_load(stream) or {})
        self.fault_config = dict(self.scenario_config["fault"])
        self.update_rate = float(rospy.get_param("~update_rate", shadow_config.get("update_rate", 50.0)))
        if self.update_rate <= 0.0:
            raise ValueError("shadow update_rate must be positive")
        self.state_alignment_max_age = float(rospy.get_param(
            "~state_alignment_max_age",
            shadow_config.get("state_alignment_max_age", 2.5 / self.update_rate),
        ))
        self.duration = float(rospy.get_param("~duration", shadow_config.get("duration", 90.0)))
        self.require_replay_active = bool(rospy.get_param(
            "~require_replay_active", shadow_config.get("require_replay_active", True)))
        if self.duration <= 0.0:
            raise ValueError("shadow duration must be positive")
        if self.state_alignment_max_age < 0.0:
            raise ValueError("state_alignment_max_age cannot be negative")
        self.timeline = ExcelTimeline(self.excel_path)
        if self.duration > self.timeline.duration:
            raise ValueError("shadow duration exceeds the Excel reference duration")
        self.parameters, self.parameter_source = self._load_parameters(config, package_root)
        self.cores = []
        self._reset_cores()
        self.poses = [None] * len(UAV_NAMES)
        self.velocities = [None] * len(UAV_NAMES)
        self.imus = [None] * len(UAV_NAMES)
        self.mavros_states = [None] * len(UAV_NAMES)
        self.extended_states = [None] * len(UAV_NAMES)
        self.fixed_wing_ready = False
        self.replay_active = not self.require_replay_active
        self.experiment_active = not self.require_replay_active
        self.sim_time = None
        self.started = False
        self.finished = False
        self.start_sim_time = None
        self.last_time = None
        self.last_wall_time = None
        self.wall_start = None
        self.last_cycle_monotonic = None
        self.sample_count = 0
        self.last_lstm_residuals = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.derivatives = [OnlineCausalDerivative() for _ in UAV_NAMES]
        self.world_offsets = [None] * len(UAV_NAMES)
        self.beta_source = "TEMPORARY_ZERO"
        self.metrics = ShadowValidationMetrics(
            1.0 / self.update_rate, self.fault_config)
        self.run_dir = None
        self.csv_files = []
        self.csv_writers = []
        self.timing_file = None
        self.timing_writer = None

        self.diag_publishers = [
            rospy.Publisher("/uav%d/dt_lstm_shadow/diagnostics" % (index + 1), String, queue_size=10)
            for index in range(len(UAV_NAMES))
        ]
        self.aggregate_publisher = rospy.Publisher(
            "/uav_sim/dt_lstm_shadow/diagnostics", String, queue_size=10)
        self.frequency_publisher = rospy.Publisher(
            "/uav_sim/dt_lstm_shadow/controller_frequency", Float64, queue_size=10)
        self.status_publisher = rospy.Publisher(
            "/uav_sim/dt_lstm_shadow/status", String, queue_size=1, latch=True)

        for index in range(len(UAV_NAMES)):
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/pose" % index,
                PoseStamped, self._pose_callback, callback_args=index, queue_size=20)
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/velocity_local" % index,
                TwistStamped, self._velocity_callback, callback_args=index, queue_size=20)
            rospy.Subscriber(
                "/plane_%d/mavros/imu/data" % index,
                Imu, self._imu_callback, callback_args=index, queue_size=20)
            rospy.Subscriber(
                "/plane_%d/mavros/state" % index,
                State, self._mavros_state_callback, callback_args=index, queue_size=5)
            rospy.Subscriber(
                "/plane_%d/mavros/extended_state" % index,
                ExtendedState, self._extended_state_callback, callback_args=index, queue_size=5)
        rospy.Subscriber("/uav_sim/replay_active", Bool, self._active_callback, queue_size=2)
        rospy.Subscriber("/uav_sim/experiment_active", Bool,
                         self._experiment_active_callback, queue_size=2)
        rospy.Subscriber("/uav_sim/sim_time", Float64, self._sim_time_callback, queue_size=5)
        rospy.Subscriber("/uav_sim/fixed_wing_ready", Bool,
                         self._fixed_wing_ready_callback, queue_size=2)
        rospy.on_shutdown(self.shutdown)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.update_rate), self._update)
        self.status_publisher.publish(String(data="waiting_for_mavros"))
        rospy.loginfo("DT-LSTM SIL SHADOW MODE ready: %.1f Hz, %.1f s, workbook=%s",
                      self.update_rate, self.duration, self.excel_path)
        if self.parameter_source == "temporary_python":
            rospy.logwarn("MATLAB LSTM PARAMETER PARITY: PENDING")
        rospy.logwarn("BETA SOURCE = TEMPORARY_ZERO")
        if self.fault_config["enabled"]:
            rospy.loginfo(
                "Single fault event label: UAV%d channel%d [%.3f, %.3f); physical fault NOT INJECTED",
                self.fault_config["uav_id"], self.fault_config["channel"],
                self.fault_config["start_time"], self.fault_config["end_time"])
        else:
            rospy.loginfo("Actuator fault disabled and unspecified; no fault overlay/event")
        rospy.loginfo("Shadow mode publishes diagnostics only; no PX4 setpoint topic is advertised")

    @staticmethod
    def _load_parameters(config, package_root):
        source = str(rospy.get_param(
            "~lstm_parameter_source", config.get("lstm_parameter_source", "temporary_python"))).strip()
        values = dict(config.get("controller_parameters", {}))
        values.update(config.get("lstm", {}))
        values["lstm_hidden_size"] = int(config.get("lstm_hidden_size", 14))
        if source == "temporary_python":
            return ControllerParameters.temporary_python(values), source
        if source != "matlab_export":
            raise ValueError("lstm_parameter_source must be matlab_export or temporary_python")
        default_path = os.path.join(package_root, "data", "controller_params_candidate.mat")
        path = rospy.get_param("~lstm_parameter_file", config.get("lstm_parameter_file", ""))
        path = os.path.abspath(os.path.expanduser(str(path or default_path)))
        if not os.path.isfile(path):
            raise RuntimeError("MATLAB LSTM parameter export is missing: %s" % path)
        return ControllerParameters.from_matlab_file(path), source

    def _reset_cores(self):
        self.cores = [DTControllerCore(index, self.parameters) for index in range(len(UAV_NAMES))]

    def _pose_callback(self, message, index):
        with self.lock:
            self.poses[index] = copy.deepcopy(message)

    def _velocity_callback(self, message, index):
        with self.lock:
            self.velocities[index] = copy.deepcopy(message)

    def _imu_callback(self, message, index):
        with self.lock:
            self.imus[index] = copy.deepcopy(message)

    def _mavros_state_callback(self, message, index):
        with self.lock:
            self.mavros_states[index] = copy.deepcopy(message)

    def _extended_state_callback(self, message, index):
        with self.lock:
            self.extended_states[index] = copy.deepcopy(message)

    def _fixed_wing_ready_callback(self, message):
        with self.lock:
            self.fixed_wing_ready = bool(message.data)

    def _experiment_active_callback(self, message):
        with self.lock:
            self.experiment_active = bool(message.data)

    def _active_callback(self, message):
        should_finish = False
        with self.lock:
            self.replay_active = bool(message.data) if self.require_replay_active else True
            should_finish = bool(
                self.require_replay_active and not self.replay_active and self.started
                and self.last_time is not None
                and self.last_time >= self.duration - 1.5 / self.update_rate)
        if should_finish:
            self._finish("completed")

    def _sim_time_callback(self, message):
        with self.lock:
            self.sim_time = float(message.data)

    def _ready_snapshot(self):
        with self.lock:
            return ([copy.deepcopy(value) for value in self.poses],
                    [copy.deepcopy(value) for value in self.velocities],
                    [copy.deepcopy(value) for value in self.imus],
                    [copy.deepcopy(value) for value in self.mavros_states],
                    [copy.deepcopy(value) for value in self.extended_states],
                    bool(self.fixed_wing_ready), bool(self.replay_active), self.sim_time)

    def _open_records(self):
        root = os.path.abspath(os.path.expanduser(str(
            rospy.get_param("~output_dir", "~/.ros/uav_sim_shadow"))))
        os.makedirs(root, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.run_dir = os.path.join(root, "shadow_%s" % stamp)
        os.makedirs(self.run_dir, exist_ok=False)
        self.csv_files = []
        self.csv_writers = []
        for index in range(len(UAV_NAMES)):
            columns = self._csv_columns(index)
            stream = open(os.path.join(self.run_dir, "uav%d_shadow.csv" % (index + 1)),
                          "w", newline="", encoding="utf-8")
            writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
            writer.writeheader()
            self.csv_files.append(stream)
            self.csv_writers.append(writer)
        timing_columns = [
            "Time", "wall_dt", "controller_dt", "computation_time",
            "frequency", "deadline_miss",
        ]
        self.timing_file = open(
            os.path.join(self.run_dir, "controller_timing.csv"),
            "w", newline="", encoding="utf-8")
        self.timing_writer = csv.DictWriter(
            self.timing_file, fieldnames=timing_columns, extrasaction="ignore")
        self.timing_writer.writeheader()
        rospy.loginfo("Shadow results will be recorded under %s", self.run_dir)

    @staticmethod
    def _csv_columns(index):
        columns = [
            "Time", "wall_dt", "controller_dt", "computation_time", "frequency",
            "deadline_miss", "actual_x", "actual_y", "actual_h",
            "actual_V", "actual_chi", "actual_gamma", "actual_mu", "actual_alpha",
            "actual_beta", "actual_p", "actual_q", "actual_r", "beta_source",
            "ref_x", "ref_y", "ref_h",
            "ref_V", "ref_chi", "ref_gamma", "fault_flag", "dos_flag", "comm_quality",
            "fault_channel",
            "graph_error_x", "graph_error_y", "graph_error_h", "X2_des_V", "X2_des_chi",
            "X2_des_gamma", "X2_des_raw_V", "X2_des_raw_chi", "X2_des_raw_gamma",
            "eg_neighbor_x", "eg_neighbor_y", "eg_neighbor_h",
            "eg_leader_x", "eg_leader_y", "eg_leader_h",
            "eg_total_x", "eg_total_y", "eg_total_h",
            "lstm_residual_V", "lstm_residual_chi", "lstm_residual_gamma",
            "lambda_hat_V", "lambda_hat_chi", "lambda_hat_gamma", "bias_hat_V",
            "bias_hat_chi", "bias_hat_gamma", "u_eff_cmd_T", "u_eff_cmd_psi2",
            "u_eff_cmd_psi3", "u_nom_T", "u_nom_psi2", "u_nom_psi3",
            "tracking_error", "formation_error", "finite_ok", "valid", "parameter_source",
            "leader_dt_x", "leader_dt_y", "leader_dt_h", "leader_dt_V", "leader_dt_chi",
            "leader_dt_gamma", "leader_received_x", "leader_received_y", "leader_received_h",
            "leader_received_V", "leader_received_chi", "leader_received_gamma",
            "leader_mode", "leader_prediction_age", "leader_confidence",
            "leader_resync_alpha", "leader_prediction_error", "leader_link_actual",
        ]
        for source in INCOMING_SOURCES[index]:
            prefix = "neighbor%d_dt_" % (source + 1)
            columns.extend(prefix + name for name in ("x", "y", "h", "V", "chi", "gamma"))
            actual_prefix = "neighbor%d_actual_" % (source + 1)
            columns.extend(actual_prefix + name for name in ("x", "y", "h", "V", "chi", "gamma"))
            columns.append("neighbor%d_prediction_error" % (source + 1))
            columns.append("A_actual_neighbor%d" % (source + 1))
            columns.append("ahat_neighbor%d" % (source + 1))
            columns.append("neighbor%d_mode" % (source + 1))
            columns.append("neighbor%d_prediction_age" % (source + 1))
            columns.append("neighbor%d_resync_alpha" % (source + 1))
        return columns

    def _write_row(self, index, time_value, wall_dt, controller_dt,
                   computation_time, frequency, deadline_miss, actual_states,
                   reference, leader_reference, row, result, physical,
                   leader_link, tracking_error, formation_error, finite_ok):
        actual = actual_states[index]
        values = {
            "Time": time_value, "wall_dt": wall_dt, "controller_dt": controller_dt,
            "computation_time": computation_time, "frequency": frequency,
            "deadline_miss": int(bool(deadline_miss)),
            "actual_x": actual[0], "actual_y": actual[1], "actual_h": actual[2],
            "actual_V": actual[3], "actual_chi": actual[4], "actual_gamma": actual[5],
            "actual_mu": actual[6], "actual_alpha": actual[7], "actual_beta": actual[8],
            "actual_p": actual[9], "actual_q": actual[10], "actual_r": actual[11],
            "beta_source": self.beta_source,
            "ref_x": reference[0], "ref_y": reference[1], "ref_h": reference[2],
            "ref_V": reference[3], "ref_chi": reference[4], "ref_gamma": reference[5],
            "fault_flag": row["Fault_Flag"], "dos_flag": row["DoS_Flag"],
            "fault_channel": (self.fault_config["channel"]
                              if self.fault_config["enabled"]
                              and float(row["Fault_Flag"]) >= 0.5 else ""),
            "comm_quality": result["comm_quality"],
            "tracking_error": tracking_error, "formation_error": formation_error,
            "finite_ok": int(bool(finite_ok)), "valid": int(bool(result["valid"])),
            "parameter_source": self.parameter_source,
            "leader_link_actual": int(bool(leader_link)) if index in (1, 2) else "",
        }
        for key, prefix in (("graph_error", "graph_error_"), ("desired_x2", "X2_des_"),
                            ("lstm_residual", "lstm_residual_"), ("lambda_hat", "lambda_hat_"),
                            ("bias_hat", "bias_hat_"), ("u_eff_cmd", "u_eff_cmd_")):
            names = ("x", "y", "h") if key == "graph_error" else (
                ("V", "chi", "gamma") if key in ("desired_x2", "lstm_residual", "lambda_hat")
                else ("V", "chi", "gamma") if key == "bias_hat" else ("T", "psi2", "psi3"))
            values.update({prefix + name: number for name, number in zip(names, result[key])})
        values.update({"u_nom_" + name: number for name, number in zip(
            ("T", "psi2", "psi3"), result["u_nom"])})
        for key, prefix in (("desired_x2_raw", "X2_des_raw_"),
                            ("eg_neighbor", "eg_neighbor_"),
                            ("eg_leader", "eg_leader_"),
                            ("eg_total", "eg_total_")):
            names = (("V", "chi", "gamma") if key == "desired_x2_raw"
                     else ("x", "y", "h"))
            values.update({prefix + name: number for name, number in zip(names, result[key])})
        leader_dt = result.get("leader_dt") or (None,) * 6
        values.update({"leader_dt_" + name: number for name, number in zip(
            ("x", "y", "h", "V", "chi", "gamma"), leader_dt)})
        values["leader_prediction_error"] = (
            math.sqrt(sum((leader_reference[axis] - leader_dt[axis]) ** 2 for axis in range(3)))
            if index in (1, 2) and leader_dt[0] is not None else "")
        leader_received = result.get("leader_received") or (None,) * 6
        values.update({"leader_received_" + name: number for name, number in zip(
            ("x", "y", "h", "V", "chi", "gamma"), leader_received)})
        values.update({
            "leader_mode": result.get("leader_mode", "UNPINNED"),
            "leader_prediction_age": result.get("leader_prediction_age", 0.0),
            "leader_confidence": result.get("leader_confidence", 0.0),
            "leader_resync_alpha": result.get("leader_resync_alpha", 0.0),
        })
        for source in INCOMING_SOURCES[index]:
            neighbor = result["neighbor_dt"].get(source, (None,) * 6)
            prefix = "neighbor%d_dt_" % (source + 1)
            values.update({prefix + name: number for name, number in zip(
                ("x", "y", "h", "V", "chi", "gamma"), neighbor)})
            neighbor_actual = actual_states[source][0:6]
            actual_prefix = "neighbor%d_actual_" % (source + 1)
            values.update({actual_prefix + name: number for name, number in zip(
                ("x", "y", "h", "V", "chi", "gamma"), neighbor_actual)})
            values["neighbor%d_prediction_error" % (source + 1)] = math.sqrt(sum(
                (neighbor_actual[axis] - neighbor[axis]) ** 2 for axis in range(3)))
            values["A_actual_neighbor%d" % (source + 1)] = int(bool(physical[source]))
            values["ahat_neighbor%d" % (source + 1)] = result["ahat"].get(source)
            neighbor_info = result["neighbor_diagnostics"][source]
            values["neighbor%d_mode" % (source + 1)] = neighbor_info["mode"]
            values["neighbor%d_prediction_age" % (source + 1)] = neighbor_info["prediction_age"]
            values["neighbor%d_resync_alpha" % (source + 1)] = neighbor_info["resync_alpha"]
        self.csv_writers[index].writerow(values)

    def _finish(self, status):
        if self.finished:
            return
        self.finished = True
        if hasattr(self, "timer"):
            self.timer.shutdown()
        last_sample_time = self.last_time or 0.0
        completed_duration = bool(
            status == "completed"
            and last_sample_time >= self.duration - 1.5 / self.update_rate)
        summary = self.metrics.summary(
            self.duration if completed_duration else last_sample_time,
            status, self.parameter_source, self.beta_source)
        summary.update({
            "last_sample_time": last_sample_time,
            "duration_requested_s": self.duration,
            "excel_path": self.excel_path,
            "config_path": self.config_path,
            "scenario_config_path": self.scenario_config_path,
            "actual_state_source": "PX4/Gazebo/MAVROS",
            "reference_state_source": "UAV_dataset_4uav_ros_vtol_combined.xlsx",
            "excel_fault_flag_columns": "IGNORED_OBSOLETE",
            "legacy_four_uav_fault_schedule_active": False,
            "dos_schedule_source": "Excel DoS_Flag and Communication_Links",
            "leader_prediction_horizon_s": self.parameters.leader_prediction_horizon,
            "leader_derivative_decay_tau_s": self.parameters.leader_derivative_decay_tau,
            "leader_confidence": {
                "formula": "max(confidence_min, exp(-prediction_age/tau))",
                "tau_s": self.parameters.leader_confidence_tau,
                "minimum": self.parameters.leader_confidence_min,
            },
            "leader_resync_duration_s": self.parameters.leader_resync_duration,
            "neighbor_resync_duration_s": self.parameters.neighbor_resync_duration,
            "leader_freeze_behavior": False,
            "dt_lstm_command_to_px4": "NO",
        })
        if self.run_dir:
            with open(os.path.join(self.run_dir, "summary.json"), "w", encoding="utf-8") as stream:
                json.dump(summary, stream, indent=2, sort_keys=True)
        for stream in self.csv_files:
            try:
                stream.flush()
                stream.close()
            except OSError:
                pass
        if self.timing_file is not None:
            try:
                self.timing_file.flush()
                self.timing_file.close()
            except OSError:
                pass
        self.status_publisher.publish(String(data=status))
        rospy.loginfo("DT-LSTM SIL shadow %s after %d samples", status, self.sample_count)

    def shutdown(self):
        self._finish("shutdown" if not self.finished else "completed")

    def _update(self, _event):
        if self.finished:
            return
        cycle_start = time.monotonic()
        (poses, velocities, imus, mavros_states, extended_states,
         fixed_wing_ready, active, sim_time) = self._ready_snapshot()
        if not active or not self.experiment_active:
            return
        mavros_complete = all(
            pose is not None and velocity is not None and imu is not None
            and state is not None and bool(state.connected) and extended is not None
            for pose, velocity, imu, state, extended in zip(
                poses, velocities, imus, mavros_states, extended_states))
        if not mavros_complete:
            self.status_publisher.publish(String(data="waiting_for_four_mavros_streams"))
            rospy.logwarn_throttle(
                5.0, "Shadow mode waiting for all four connected MAVROS pose/velocity/IMU/state streams")
            return
        all_fixed_wing = all(
            int(state.vtol_state) == ExtendedState.VTOL_STATE_FW
            for state in extended_states)
        if not fixed_wing_ready or not all_fixed_wing:
            self.status_publisher.publish(String(data="waiting_for_fixed_wing_stable"))
            rospy.logwarn_throttle(
                5.0, "Shadow t=0 inhibited until all four PX4 vehicles are fixed-wing stable")
            return
        now_wall = rospy.get_time()
        if not self.started:
            self.started = True
            # /uav_sim/sim_time is already the mission-relative Excel clock;
            # keep that clock rather than resetting it when MAVROS packets
            # arrive a few callbacks after replay activation.
            self.start_sim_time = 0.0 if sim_time is not None else now_wall
            self.last_time = 0.0
            self.last_wall_time = now_wall
            self.wall_start = now_wall
            self.last_cycle_monotonic = None
            self._reset_cores()
            self.last_lstm_residuals = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
            self.derivatives = [OnlineCausalDerivative() for _ in UAV_NAMES]
            self.world_offsets = [None] * len(UAV_NAMES)
            self.metrics = ShadowValidationMetrics(
                1.0 / self.update_rate, self.fault_config)
            self._open_records()
            self.status_publisher.publish(String(data="running"))
        time_value = (float(sim_time) - self.start_sim_time) if sim_time is not None else (now_wall - self.start_sim_time)
        time_value = max(0.0, time_value)
        time_value = min(time_value, self.duration)
        dt = float(time_value - self.last_time) if self.last_time is not None else 1.0 / self.update_rate
        if dt <= 1.0e-5 or dt > 0.25:
            dt = 1.0 / self.update_rate
        raw_actual_states = [_actual_state(
            pose, velocity, imu, now_wall, self.state_alignment_max_age)
                             for pose, velocity, imu in zip(poses, velocities, imus)]
        if self.world_offsets[0] is None:
            initial_rows = self.timeline.rows_at(time_value)
            self.world_offsets = [
                tuple(float(initial_rows[index][field]) - raw_actual_states[index][axis]
                      for axis, field in enumerate(("x", "y", "h")))
                for index in range(len(UAV_NAMES))
            ]
            for index, offset in enumerate(self.world_offsets):
                rospy.loginfo("UAV%d MAVROS local-to-Excel frame offset: (%.3f, %.3f, %.3f)",
                              index + 1, *offset)
        actual_states = [
            tuple(value + self.world_offsets[index][axis] if axis < 3 else value
                  for axis, value in enumerate(raw_state))
            for index, raw_state in enumerate(raw_actual_states)
        ]
        x2_rates = [self.derivatives[index].update(actual[3:6], dt)
                    for index, actual in enumerate(actual_states)]
        rows = [dict(row) for row in self.timeline.rows_at(time_value)]
        fault_active = bool(
            self.fault_config["enabled"]
            and self.fault_config["start_time"] <= time_value
            < self.fault_config["end_time"])
        fault_flags = [False] * len(UAV_NAMES)
        if fault_active:
            fault_flags[int(self.fault_config["uav_id"]) - 1] = True
        if sum(fault_flags) > 1:
            raise AssertionError("multiple simultaneous actuator faults are forbidden")
        for index, row in enumerate(rows):
            row["Fault_Flag"] = 1.0 if fault_flags[index] else 0.0
        leader = self.timeline.leader_reference(time_value)
        results = []
        finite_ok = True
        physical_links = []
        leader_links = []
        for index, core in enumerate(self.cores):
            physical = self.timeline.physical_links(time_value, index)
            physical_links.append(physical)
            leader_link = self.timeline.leader_link(time_value, index)
            leader_links.append(leader_link)
            neighbor_states = {source: actual_states[source][0:6] for source in range(len(UAV_NAMES)) if source != index}
            neighbor_rates = {source: x2_rates[source] for source in INCOMING_SOURCES[index]}
            neighbor_residuals = {source: self.last_lstm_residuals[source] for source in INCOMING_SOURCES[index]}
            result = core.step(
                actual_states[index], leader, neighbor_states, physical,
                leader_link,
                rows[index]["Fault_Flag"], rows[index]["DoS_Flag"], x2_rates[index],
                (rows[index]["T"], rows[index]["psi2"], rows[index]["psi3"]), dt,
                neighbor_x2dot=neighbor_rates,
                neighbor_lstm_residual=neighbor_residuals,
            )
            result_finite = all(_finite(result[key]) for key in (
                "u_eff_cmd", "u_nom", "desired_x2", "x2_error", "graph_error",
                "absolute_reference_error", "lstm_residual", "lambda_hat", "bias_hat",
                "ueff_meas", "estimator_residual"))
            finite_ok = finite_ok and result_finite
            results.append(result)
        self.last_lstm_residuals = [tuple(result["lstm_residual"]) for result in results]
        wall_dt = (cycle_start - self.last_cycle_monotonic
                   if self.last_cycle_monotonic is not None else None)
        frequency = 1.0 / wall_dt if wall_dt is not None and wall_dt > 0.0 else self.update_rate
        computation_time = time.monotonic() - cycle_start
        deadline_miss = bool(
            computation_time > 1.0 / self.update_rate
            or (wall_dt is not None and wall_dt > 1.5 / self.update_rate))
        actual_center = tuple(
            sum(actual_states[uav][axis] - FORMATION_OFFSETS[uav][axis]
                for uav in range(len(UAV_NAMES))) / float(len(UAV_NAMES))
            for axis in range(3))
        tracking_errors = []
        formation_errors = []
        for index in range(len(UAV_NAMES)):
            own_reference = tuple(float(rows[index][name]) for name in (
                "x", "y", "h", "V", "chi", "gamma"))
            tracking_errors.append(math.sqrt(sum(
                (actual_states[index][axis] - own_reference[axis]) ** 2
                for axis in range(3))))
            formation_errors.append(math.sqrt(sum(
                (actual_states[index][axis]
                 - (actual_center[axis] + FORMATION_OFFSETS[index][axis])) ** 2
                for axis in range(3))))
        self.metrics.update_cycle(
            time_value, actual_states, rows, leader, results,
            physical_links, leader_links)
        self.metrics.update_timing(wall_dt, dt, computation_time, deadline_miss)
        self.timing_writer.writerow({
            "Time": time_value,
            "wall_dt": wall_dt,
            "controller_dt": dt,
            "computation_time": computation_time,
            "frequency": frequency,
            "deadline_miss": int(deadline_miss),
        })
        aggregate = {
            "time": time_value, "wall_dt": wall_dt, "controller_dt": dt,
            "computation_time": computation_time, "frequency_hz": frequency,
            "deadline_miss": deadline_miss,
            "finite_ok": finite_ok, "lstm_parameter_source": self.parameter_source,
            "matlab_lstm_parameter_parity": "PENDING" if self.parameter_source != "matlab_export" else "LOADED",
            "uavs": [],
        }
        for index, result in enumerate(results):
            own_reference = tuple(float(rows[index][name]) for name in (
                "x", "y", "h", "V", "chi", "gamma"))
            payload = {
                "uav_id": index + 1, "time": time_value,
                "wall_dt": wall_dt, "controller_dt": dt,
                "computation_time": computation_time, "frequency_hz": frequency,
                "deadline_miss": deadline_miss,
                "finite_ok": finite_ok, "reference": own_reference,
                "leader_reference": leader,
                "actual": actual_states[index], "diagnostics": result,
                "beta_source": self.beta_source,
                "lstm_parameter_source": self.parameter_source,
                "matlab_lstm_parameter_parity": "PENDING" if self.parameter_source != "matlab_export" else "LOADED",
            }
            self.diag_publishers[index].publish(String(data=json.dumps(_json_safe(payload), sort_keys=True)))
            self._write_row(
                index, time_value, wall_dt, dt, computation_time, frequency,
                deadline_miss, actual_states, own_reference, leader, rows[index],
                result, physical_links[index], leader_links[index],
                tracking_errors[index], formation_errors[index], finite_ok)
            aggregate["uavs"].append(payload)
        self.aggregate_publisher.publish(String(data=json.dumps(_json_safe(aggregate), sort_keys=True)))
        self.frequency_publisher.publish(Float64(data=float(frequency)))
        self.sample_count += 1
        self.last_time = time_value
        self.last_wall_time = now_wall
        self.last_cycle_monotonic = cycle_start
        if not finite_ok:
            rospy.logerr_throttle(2.0, "DT-LSTM shadow produced a non-finite diagnostic")
        if time_value >= self.duration - 1.0e-9:
            self._finish("completed")


def main():
    rospy.init_node("dt_lstm_ros_controller", anonymous=False)
    DTLSTMRosShadowController()
    rospy.spin()


if __name__ == "__main__":
    main()
