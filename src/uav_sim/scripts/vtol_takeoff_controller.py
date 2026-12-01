#!/usr/bin/env python3
"""Arm all configured PX4 VTOLs and command takeoff to world z=50."""

import copy
import json
import math
import threading
import time

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, ExtendedState, ParamValue, State
from mavros_msgs.srv import (
    CommandBool,
    CommandLong,
    CommandVtolTransition,
    ParamGet,
    ParamSet,
    SetMode,
    StreamRate,
    StreamRateRequest,
)
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
from tf.transformations import quaternion_from_euler

from uav_sim.excel_workbook import UAV_NAMES, load_workbook
from uav_sim.vtol_transition_profile import (
    resolve_transition_speed_profile, px4_param_matches,
)
from uav_sim.tracking_start import (
    TrackingStartConfig, TrackingStartManager, synchronization_speed_correction,
    wrap_angle,
)


VEHICLE_COUNT = len(UAV_NAMES)
MODEL_NAMES = tuple("standard_vtol_%d" % index for index in range(VEHICLE_COUNT))
ENTRY_CAPTURE = 3
FINAL_TURN_ALIGN = 4
STRAIGHT_IN = 5
KINEMATIC_STABLE = 6
SYNCHRONIZED_APPROACH = 7
START_PLANE_CROSSING = 8
EXPERIMENT_ACTIVE = 9


class VtolTakeoffController:
    def __init__(self):
        self.lock = threading.RLock()
        self.states = [State() for _ in range(VEHICLE_COUNT)]
        self.extended_states = [ExtendedState() for _ in range(VEHICLE_COUNT)]
        self.local_poses = [None] * VEHICLE_COUNT
        self.local_velocities = [None] * VEHICLE_COUNT
        self.targets = [None] * VEHICLE_COUNT
        self.hold_altitudes = [None] * VEHICLE_COUNT
        self.transition_targets = [None] * VEHICLE_COUNT
        self.initial_world_z = [None] * VEHICLE_COUNT
        self.target_world_z = 50.0
        self.takeoff_requested = False
        self.takeoff_complete = False
        self.request_wall_time = 0.0
        self.last_service_wall_time = 0.0
        self.last_progress_wall_time = 0.0
        self.parameters_configured = [False] * VEHICLE_COUNT
        self.stream_rates_configured = [False] * VEHICLE_COUNT
        # Frequency synchronization fix: the formation/controller timer is
        # 50 Hz, so request fresh PX4 position feedback at the same rate.
        # Without this request PX4/MAVROS supplied LOCAL_POSITION_NED at about
        # 30 Hz and roughly 40% of 50 Hz control ticks reused an old state.
        self.state_feedback_rate = int(round(float(rospy.get_param(
            "~state_feedback_rate", 50.0))))
        if self.state_feedback_rate <= 0:
            raise ValueError("~state_feedback_rate must be positive")
        # R11-C changes only the PX4 -> MAVLink source cadence.  OFF retains
        # the established 50 Hz request exactly.  SOURCE_SIDE_FIXED requests
        # LOCAL_POSITION_NED at the native ~125 Hz vehicle_local_position
        # cadence so PX4 no longer performs the 125 -> 50 Hz 2/3-tick sample
        # selection that produced the Nyquist alternating residual.  The
        # controller remains an atomic latest-fresh 50 Hz consumer.
        self.r11c_state_source_mode = str(rospy.get_param(
            "~r11c_state_source_mode", "OFF")).strip().upper()
        if self.r11c_state_source_mode not in (
                "OFF", "SOURCE_SIDE_FIXED", "HIGH_RATE_DIRECT"):
            raise ValueError(
                "~r11c_state_source_mode must be OFF, SOURCE_SIDE_FIXED, "
                "or HIGH_RATE_DIRECT")
        if self.r11c_state_source_mode == "HIGH_RATE_DIRECT":
            raise ValueError(
                "R11-C HIGH_RATE_DIRECT is unavailable in this runtime; use "
                "SOURCE_SIDE_FIXED for the PX4 MAVLink source-cadence fix")
        self.r11c_source_feedback_rate = int(round(float(rospy.get_param(
            "~r11c_source_feedback_rate", 125.0))))
        if not 50 <= self.r11c_source_feedback_rate <= 200:
            raise ValueError(
                "~r11c_source_feedback_rate must be within [50, 200] Hz")
        self.local_position_feedback_rate = (
            self.r11c_source_feedback_rate
            if self.r11c_state_source_mode == "SOURCE_SIDE_FIXED"
            else self.state_feedback_rate
        )
        self.replay_active = False
        self.fixed_wing_ready = False
        self.flight_phase = "idle"
        self.replay_request_wall_time = 0.0
        self.fw_request_sent = [False] * VEHICLE_COUNT
        self.fw_request_wall_times = [None] * VEHICLE_COUNT
        self.fixed_wing_settle_start = None
        self.experiment_active = False
        self.control_authority_active = False
        self.control_authority_activation_time = None
        self.group_crossing_published = False
        self.pretrack_stages = [ENTRY_CAPTURE] * VEHICLE_COUNT
        self.pretrack_speed_integrals = [0.0] * VEHICLE_COUNT
        self.pretrack_group_progress = None
        self.pretrack_group_progress_wall_time = None
        self.pretrack_stage_diagnostics = [{} for _ in range(VEHICLE_COUNT)]
        self.mc_request_sent = [False] * VEHICLE_COUNT
        self.saw_fw_transition = [False] * VEHICLE_COUNT
        self.transition_regressed = [False] * VEHICLE_COUNT
        self.transition_lead = float(rospy.get_param("~transition_lead", 80.0))
        self.transition_speed_lead = float(
            rospy.get_param("~transition_speed_lead", 2.0)
        )
        self.pretransition_velocity_limit = float(
            rospy.get_param("~pretransition_velocity_limit", 18.0)
        )
        self.pretransition_cruise_speed = float(
            rospy.get_param("~pretransition_cruise_speed", 14.5)
        )
        self.pretransition_speed_mode = str(
            rospy.get_param("~pretransition_speed_mode", "excel")
        ).strip().lower()
        self.pretransition_speed_margin = float(
            rospy.get_param("~pretransition_speed_margin", 1.0)
        )
        self.maximum_handoff_speed = float(
            rospy.get_param("~maximum_handoff_speed", 27.0)
        )
        self.pretransition_timeout = float(
            rospy.get_param("~pretransition_timeout", 20.0)
        )
        # PX4's default VT_TRANS_TIMEOUT is 15 s. Abort back to multicopter
        # before that safety timer fires instead of waiting for a Quadchute.
        self.transition_timeout = float(
            rospy.get_param("~transition_timeout", 12.0)
        )
        # Multi-instance Gazebo SITL can occasionally stop updating one
        # vehicle's airspeed_validated topic while leaving its last finite
        # value latched. PX4's VTOL transition logic then neither sees the
        # current airspeed nor selects its open-loop branch. FW_ARSP_MODE=1 is
        # PX4's supported airspeed-less mode; the ROS controller still gates
        # the request with measured MAVROS groundspeed before using it.
        self.airspeedless_transition = bool(
            int(rospy.get_param("~airspeedless_transition", 1))
        )
        self.open_loop_transition_time = float(
            rospy.get_param("~open_loop_transition_time", 3.0)
        )
        self.fixed_wing_settle_time = float(
            rospy.get_param("~fixed_wing_settle_time", 5.0)
        )
        tracking_values = rospy.get_param("/uav_sim/paper/tracking_start")
        self.tracking_config = TrackingStartConfig(tracking_values)
        self.pretrack_timeout = self.tracking_config.timeout
        self.pretrack_entry_distance = float(tracking_values["entry_distance"])
        self.pretrack_staging_radius = float(tracking_values["staging_radius"])
        self.pretrack_turn_speed = float(tracking_values["turn_speed"])
        self.pretrack_turn_completion_heading_tolerance = float(
            tracking_values["turn_completion_heading_tolerance"])
        self.pretrack_line_capture_lookahead = float(
            tracking_values["line_capture_lookahead"])
        self.pretrack_heading_to_roll_gain = float(tracking_values["heading_to_roll_gain"])
        self.pretrack_roll_limit = float(tracking_values["roll_limit"])
        self.pretrack_speed_gain = float(tracking_values["speed_gain"])
        self.pretrack_speed_integral_gain = float(
            tracking_values["speed_integral_gain"])
        self.pretrack_speed_integral_limit = float(
            tracking_values["speed_integral_limit"])
        self.pretrack_thrust_trim = float(tracking_values["thrust_trim"])
        self.pretrack_thrust_min = float(tracking_values["thrust_min"])
        self.pretrack_thrust_max = float(tracking_values["thrust_max"])
        self.pretrack_minimum_safe_speed = float(
            tracking_values["minimum_safe_speed"])
        self.pretrack_alpha_trim = float(tracking_values["alpha_trim"])
        self.pretrack_altitude_to_gamma_gain = float(
            tracking_values["altitude_to_gamma_gain"])
        self.pretrack_gamma_feedback_gain = float(tracking_values["gamma_feedback_gain"])
        self.pretrack_sync_speed_gain = float(tracking_values["sync_speed_gain"])
        self.pretrack_sync_speed_limit = float(tracking_values["sync_speed_limit"])
        self.pretrack_transfer_duration = float(tracking_values["transfer_duration"])
        self.pretrack_control_period = 0.02
        if self.fixed_wing_settle_time < 0.0:
            raise ValueError("~fixed_wing_settle_time cannot be negative")
        excel_path = str(rospy.get_param("~excel_path"))
        workbook = load_workbook(excel_path)
        self.row0_references = tuple(dict(workbook[name][0]) for name in UAV_NAMES)
        self.tracking_start = TrackingStartManager(
            self.row0_references, self.tracking_config)
        self.handoff_speeds = tuple(
            float(workbook[name][0]["V"]) for name in UAV_NAMES
        )
        self.handoff_headings = tuple(
            float(workbook[name][0]["chi"]) for name in UAV_NAMES
        )
        self.handoff_altitudes = tuple(
            float(workbook[name][0]["h"]) for name in UAV_NAMES
        )
        self.handoff_gammas = tuple(
            float(workbook[name][0]["gamma"]) for name in UAV_NAMES
        )
        transition_profile = resolve_transition_speed_profile(
            self.handoff_speeds, mode=self.pretransition_speed_mode,
            speed_lead=self.transition_speed_lead,
            cruise_floor=self.pretransition_cruise_speed,
            velocity_floor=self.pretransition_velocity_limit,
            speed_margin=self.pretransition_speed_margin,
            maximum_handoff=self.maximum_handoff_speed,
        )
        self.transition_request_speeds = transition_profile["request_speeds"]
        self.pretransition_cruise_speed = transition_profile["cruise_speed"]
        self.pretransition_velocity_limit = transition_profile["velocity_limit"]
        if self.airspeedless_transition and not (
            1.0 <= self.open_loop_transition_time < self.transition_timeout
        ):
            raise ValueError(
                "~open_loop_transition_time must be in [1 s, transition_timeout)"
            )
        rospy.loginfo(
            "Excel initial speeds: [%s] m/s; transition request speeds: [%s] m/s",
            ", ".join("%.2f" % value for value in self.handoff_speeds),
            ", ".join(
                "%.2f" % value for value in self.transition_request_speeds
            ),
        )
        rospy.loginfo(
            "PX4 transition profile (%s): MPC_XY_VEL_MAX=%.2f, "
            "MPC_XY_CRUISE=%.2f m/s; request source=MAVROS horizontal "
            "GROUND SPEED (not airspeed). Parameters require readback before arming.",
            self.pretransition_speed_mode, self.pretransition_velocity_limit,
            self.pretransition_cruise_speed,
        )

        self.setpoint_publishers = []
        self.attitude_publishers = []
        self.arm_services = []
        self.mode_services = []
        self.param_services = []
        self.param_get_services = []
        self.stream_rate_services = []
        self.command_services = []
        self.transition_services = []
        for index in range(VEHICLE_COUNT):
            namespace = "/plane_%d/mavros" % index
            self.setpoint_publishers.append(
                rospy.Publisher(
                    namespace + "/setpoint_position/local",
                    PoseStamped,
                    queue_size=20,
                )
            )
            self.attitude_publishers.append(rospy.Publisher(
                namespace + "/setpoint_raw/attitude",
                AttitudeTarget, queue_size=20,
            ))
            self.arm_services.append(
                rospy.ServiceProxy(namespace + "/cmd/arming", CommandBool)
            )
            self.mode_services.append(
                rospy.ServiceProxy(namespace + "/set_mode", SetMode)
            )
            self.param_services.append(
                rospy.ServiceProxy(namespace + "/param/set", ParamSet)
            )
            self.param_get_services.append(
                rospy.ServiceProxy(namespace + "/param/get", ParamGet)
            )
            self.stream_rate_services.append(
                rospy.ServiceProxy(namespace + "/set_stream_rate", StreamRate)
            )
            self.command_services.append(
                rospy.ServiceProxy(namespace + "/cmd/command", CommandLong)
            )
            self.transition_services.append(
                rospy.ServiceProxy(
                    namespace + "/cmd/vtol_transition", CommandVtolTransition
                )
            )
            rospy.Subscriber(
                namespace + "/state",
                State,
                self._state_callback,
                callback_args=index,
                queue_size=10,
            )
            rospy.Subscriber(
                namespace + "/local_position/pose",
                PoseStamped,
                self._pose_callback,
                callback_args=index,
                queue_size=10,
            )
            rospy.Subscriber(
                namespace + "/local_position/velocity_local",
                TwistStamped,
                self._velocity_callback,
                callback_args=index,
                queue_size=10,
            )
            rospy.Subscriber(
                namespace + "/extended_state",
                ExtendedState,
                self._extended_state_callback,
                callback_args=index,
                queue_size=10,
            )

        self.progress_publisher = rospy.Publisher(
            "/uav_sim/takeoff_progress", Float64, queue_size=1, latch=True
        )
        self.complete_publisher = rospy.Publisher(
            "/uav_sim/takeoff_complete", Bool, queue_size=1, latch=True
        )
        self.status_publisher = rospy.Publisher(
            "/uav_sim/takeoff_status", String, queue_size=1, latch=True
        )
        self.fixed_wing_ready_publisher = rospy.Publisher(
            "/uav_sim/fixed_wing_ready", Bool, queue_size=1, latch=True
        )
        self.flight_phase_publisher = rospy.Publisher(
            "/uav_sim/flight_phase", String, queue_size=1, latch=True
        )
        self.readiness_publisher = rospy.Publisher(
            "/uav_sim/pretrack_readiness", Float64MultiArray,
            queue_size=20,
        )
        self.snapshot_publisher = rospy.Publisher(
            "/uav_sim/tracking_start_snapshot", String, queue_size=1, latch=True
        )
        self.control_authority_publisher = rospy.Publisher(
            "/uav_sim/control_authority_active", Bool, queue_size=1, latch=True)
        self.group_progress_publisher = rospy.Publisher(
            "/uav_sim/pretrack_group_progress", Float64, queue_size=10)
        self.group_crossing_publisher = rospy.Publisher(
            "/uav_sim/group_crossing_time", Float64, queue_size=1, latch=True)
        self.pretrack_command_publishers = [
            rospy.Publisher("/uav%d/pretrack_command_diagnostic" % (index + 1),
                            Float64MultiArray, queue_size=20)
            for index in range(VEHICLE_COUNT)
        ]
        rospy.Subscriber(
            "/uav_sim/takeoff_height",
            Float64,
            self._takeoff_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/replay_active",
            Bool,
            self._replay_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/experiment_active", Bool,
            self._experiment_active_callback, queue_size=1,
        )
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState, persistent=True
        )
        self.complete_publisher.publish(Bool(data=False))
        self.progress_publisher.publish(Float64(data=0.0))
        self.fixed_wing_ready_publisher.publish(Bool(data=False))
        self.control_authority_publisher.publish(Bool(data=False))
        self.group_crossing_publisher.publish(Float64(data=-1.0))
        self.flight_phase_publisher.publish(String(data=self.flight_phase))
        self.timer = rospy.Timer(rospy.Duration(self.pretrack_control_period), self._update)

    def _state_callback(self, message, index):
        with self.lock:
            self.states[index] = message

    def _pose_callback(self, message, index):
        with self.lock:
            self.local_poses[index] = copy.deepcopy(message)

    def _velocity_callback(self, message, index):
        with self.lock:
            self.local_velocities[index] = copy.deepcopy(message)

    def _extended_state_callback(self, message, index):
        with self.lock:
            previous_state = self.extended_states[index].vtol_state
            self.extended_states[index] = copy.deepcopy(message)
            if message.vtol_state == ExtendedState.VTOL_STATE_TRANSITION_TO_FW:
                self.saw_fw_transition[index] = True
            if (
                self.replay_active
                and self.fw_request_sent[index]
                and self.saw_fw_transition[index]
                and previous_state
                in (
                    ExtendedState.VTOL_STATE_TRANSITION_TO_FW,
                    ExtendedState.VTOL_STATE_FW,
                )
                and message.vtol_state == ExtendedState.VTOL_STATE_MC
            ):
                self.transition_regressed[index] = True

    def _publish_phase(self, phase, status):
        with self.lock:
            self.flight_phase = phase
        self.flight_phase_publisher.publish(String(data=phase))
        self.status_publisher.publish(String(data=status))

    def _takeoff_callback(self, message):
        target = float(message.data)
        if abs(target - 50.0) > 1e-6:
            rospy.logwarn("Ignoring VTOL takeoff target %.2f; required height is 50 m", target)
            return
        with self.lock:
            self.target_world_z = target
            self.takeoff_requested = True
            self.takeoff_complete = False
            self.request_wall_time = time.monotonic()
            self.targets = [None] * VEHICLE_COUNT
            self.hold_altitudes = [None] * VEHICLE_COUNT
            self.transition_targets = [None] * VEHICLE_COUNT
            self.initial_world_z = [None] * VEHICLE_COUNT
            self.parameters_configured = [False] * VEHICLE_COUNT
            self.fixed_wing_ready = False
            self.fixed_wing_settle_start = None
            self.pretrack_stages = [ENTRY_CAPTURE] * VEHICLE_COUNT
            self.pretrack_speed_integrals = [0.0] * VEHICLE_COUNT
            self.pretrack_group_progress = None
            self.pretrack_group_progress_wall_time = None
            self.pretrack_stage_diagnostics = [{} for _ in range(VEHICLE_COUNT)]
            self.control_authority_active = False
            self.control_authority_activation_time = None
            self.tracking_start.reset()
        self.complete_publisher.publish(Bool(data=False))
        self.progress_publisher.publish(Float64(data=0.0))
        self.fixed_wing_ready_publisher.publish(Bool(data=False))
        self.control_authority_publisher.publish(Bool(data=False))
        self._publish_phase("taking_off", "waiting_for_px4")
        rospy.loginfo("Physical PX4 VTOL takeoff to world z=50.0 m requested")

    def _replay_callback(self, message):
        active = bool(message.data)
        with self.lock:
            self.fixed_wing_ready = False
            self.fw_request_sent = [False] * VEHICLE_COUNT
            self.fw_request_wall_times = [None] * VEHICLE_COUNT
            self.mc_request_sent = [False] * VEHICLE_COUNT
            self.saw_fw_transition = [False] * VEHICLE_COUNT
            self.transition_regressed = [False] * VEHICLE_COUNT
            self.fixed_wing_settle_start = None
            self.pretrack_stages = [ENTRY_CAPTURE] * VEHICLE_COUNT
            self.pretrack_speed_integrals = [0.0] * VEHICLE_COUNT
            self.pretrack_group_progress = None
            self.pretrack_group_progress_wall_time = None
            self.pretrack_stage_diagnostics = [{} for _ in range(VEHICLE_COUNT)]
            self.control_authority_active = False
            self.control_authority_activation_time = None
            self.tracking_start.reset()
            if active and self.takeoff_complete:
                self.replay_active = True
                self.replay_request_wall_time = time.monotonic()
                self.hold_altitudes = [
                    (
                        self.targets[index].pose.position.z
                        if self.targets[index] is not None
                        else pose.pose.position.z if pose is not None else None
                    )
                    for index, pose in enumerate(self.local_poses)
                ]
                # Freeze one straight transition corridor at replay start.
                # Recomputing this target from the instantaneous yaw makes a
                # small heading deviation move the target sideways and creates
                # a positive-feedback weave.
                self.transition_targets = [
                    self._make_transition_target(
                        pose,
                        self.hold_altitudes[index],
                        self.handoff_headings[index],
                    )
                    for index, pose in enumerate(self.local_poses)
                ]
                phase = "preaccelerating"
                status = "preaccelerating_for_fixed_wing_transition"
            elif active:
                self.replay_active = False
                phase = "transition_failed"
                status = "takeoff_to_50m_must_complete_before_transition"
            else:
                self.replay_active = False
                self.transition_targets = [None] * VEHICLE_COUNT
                for index, pose in enumerate(self.local_poses):
                    if pose is not None:
                        self.targets[index] = copy.deepcopy(pose)
                        self.hold_altitudes[index] = pose.pose.position.z
                if any(
                    state.vtol_state
                    in (
                        ExtendedState.VTOL_STATE_FW,
                        ExtendedState.VTOL_STATE_TRANSITION_TO_FW,
                    )
                    for state in self.extended_states
                ):
                    phase = "returning_to_multicopter"
                    status = "returning_to_multicopter_hover"
                else:
                    phase = "hovering_at_50m"
                    status = "hovering_at_50m"
        self.fixed_wing_ready_publisher.publish(Bool(data=False))
        self.control_authority_publisher.publish(Bool(data=False))
        self._publish_phase(phase, status)

    def _experiment_active_callback(self, message):
        active = bool(message.data)
        with self.lock:
            self.experiment_active = active
            ready = self.fixed_wing_ready
        if active and ready:
            self.pretrack_stages = [EXPERIMENT_ACTIVE] * VEHICLE_COUNT
            self._publish_phase("experiment_active", "global_experiment_time_running")

    def _configure_parameters(self, index):
        # Do not silently make a larger workbook trim legal by lowering the
        # airframe minimum or raising its maximum. These are PX4 airspeed
        # bounds; matching the workbook's kinematic V numerically is not an
        # airspeed measurement or a wind-compensation guarantee.
        lower = self.param_get_services[index](param_id="FW_AIRSPD_MIN")
        upper = self.param_get_services[index](param_id="FW_AIRSPD_MAX")
        if not lower.success or not upper.success:
            rospy.logerr("plane_%d cannot read PX4 FW airspeed bounds; "
                         "parameter setup remains blocked", index)
            return False
        low, high = float(lower.value.real), float(upper.value.real)
        trim = self.handoff_speeds[index]
        if not (math.isfinite(low) and math.isfinite(high)
                and 0.0 < low <= trim <= high):
            rospy.logerr(
                "plane_%d Excel initial V %.2f is outside PX4 FW_AIRSPD_MIN/MAX "
                "[%.2f, %.2f]; refusing trim write/arming (bounds unchanged)",
                index, trim, low, high)
            return False
        settings = (
            ("COM_ARM_ARSP_EN", ParamValue(integer=0, real=0.0)),
            ("CBRK_AIRSPD_CHK", ParamValue(integer=162128, real=0.0)),
            # Force PX4's documented open-loop transition branch. This avoids
            # a stale-but-finite airspeed_validated sample blocking only one
            # vehicle forever in transition_to_fw. The transition command is
            # still issued only after measured horizontal ground speed reaches
            # Excel initial V minus transition_speed_lead (not airspeed).
            (
                "FW_ARSP_MODE",
                ParamValue(
                    integer=1 if self.airspeedless_transition else 0,
                    real=0.0,
                ),
            ),
            (
                "VT_F_TR_OL_TM",
                ParamValue(integer=0, real=self.open_loop_transition_time),
            ),
            ("MPC_TKO_SPEED", ParamValue(integer=0, real=5.0)),
            ("MPC_Z_VEL_MAX_UP", ParamValue(integer=0, real=8.0)),
            # PX4's standard_vtol requires VT_ARSP_TRANS=10 m/s by default.
            # The stock 8 m/s limit prevents a reliable transition.  Use a
            # corridor whose request point is read from the first Excel row.
            (
                "MPC_XY_VEL_MAX",
                ParamValue(integer=0, real=self.pretransition_velocity_limit),
            ),
            (
                "MPC_XY_CRUISE",
                ParamValue(integer=0, real=self.pretransition_cruise_speed),
            ),
            (
                "FW_AIRSPD_TRIM",
                ParamValue(integer=0, real=self.handoff_speeds[index]),
            ),
        )
        for param_id, value in settings:
            response = self.param_services[index](param_id=param_id, value=value)
            if not response.success:
                return False
            observed = self.param_get_services[index](param_id=param_id)
            integer_parameter = param_id in (
                "COM_ARM_ARSP_EN", "CBRK_AIRSPD_CHK", "FW_ARSP_MODE")
            if not observed.success or not px4_param_matches(
                    value, observed.value, integer=integer_parameter):
                rospy.logerr(
                    "plane_%d PX4 parameter %s readback failed/mismatched; "
                    "arming and front transition remain blocked", index, param_id)
                return False
        rospy.loginfo(
            "plane_%d PX4 transition parameters read back: velocity cap %.2f, "
            "cruise %.2f, FW trim %.2f m/s", index,
            self.pretransition_velocity_limit, self.pretransition_cruise_speed,
            self.handoff_speeds[index])
        return True

    def _configure_state_stream_rate(self, index):
        """Request a state stream rate commensurate with the outer loop."""
        # Frequency synchronization fix: MAV_DATA_STREAM_POSITION includes
        # LOCAL_POSITION_NED, which drives MAVROS local_position pose/velocity.
        self.stream_rate_services[index](
            stream_id=StreamRateRequest.STREAM_POSITION,
            message_rate=self.state_feedback_rate,
            on_off=True,
        )
        # PX4 v1.14 retains REQUEST_DATA_STREAM compatibility but may keep its
        # profile's 30 Hz LOCAL_POSITION_NED rate.  MAV_CMD_SET_MESSAGE_INTERVAL
        # is the authoritative per-message request: command 511, message 32,
        # interval in microseconds.
        response = self.command_services[index](
            broadcast=False,
            command=511,
            confirmation=0,
            param1=32.0,
            param2=1.0e6 / self.local_position_feedback_rate,
            param3=0.0,
            param4=0.0,
            param5=0.0,
            param6=0.0,
            param7=0.0,
        )
        accepted = bool(response.success and response.result == 0)
        if accepted:
            rospy.loginfo(
                "Frequency synchronization fix: plane_%d "
                "LOCAL_POSITION_NED interval requested at %d Hz "
                "(R11-C source mode=%s; controller remains 50 Hz)",
                index, self.local_position_feedback_rate,
                self.r11c_state_source_mode,
            )
        else:
            rospy.logwarn(
                "plane_%d rejected LOCAL_POSITION_NED interval request "
                "(success=%s result=%d)", index, response.success,
                response.result,
            )
        return accepted

    def _initialize_target(self, index, local_pose):
        try:
            world_state = self.get_model_state(MODEL_NAMES[index], "world")
        except rospy.ServiceException:
            return None
        if not world_state.success:
            return None
        target = copy.deepcopy(local_pose)
        target.pose.position.z += self.target_world_z - world_state.pose.position.z
        target.header.frame_id = "map"
        self.initial_world_z[index] = world_state.pose.position.z
        self.hold_altitudes[index] = target.pose.position.z
        return target

    def _publish_setpoints(self, targets):
        stamp = rospy.Time.now()
        for publisher, target in zip(self.setpoint_publishers, targets):
            if target is not None:
                target.header.stamp = stamp
                publisher.publish(target)

    @staticmethod
    def _horizontal_speed(velocity):
        if velocity is None:
            return 0.0
        linear = velocity.twist.linear
        return math.hypot(linear.x, linear.y)

    @staticmethod
    def _yaw_from_pose(pose):
        orientation = pose.pose.orientation
        return math.atan2(
            2.0
            * (
                orientation.w * orientation.z
                + orientation.x * orientation.y
            ),
            1.0
            - 2.0
            * (
                orientation.y * orientation.y
                + orientation.z * orientation.z
            ),
        )

    def _make_transition_target(self, pose, altitude, heading):
        if pose is None or altitude is None:
            return None
        target = copy.deepcopy(pose)
        yaw = float(heading)
        target.pose.position.x += self.transition_lead * math.cos(yaw)
        target.pose.position.y += self.transition_lead * math.sin(yaw)
        target.pose.position.z = altitude
        target.pose.orientation.x = 0.0
        target.pose.orientation.y = 0.0
        target.pose.orientation.z = math.sin(0.5 * yaw)
        target.pose.orientation.w = math.cos(0.5 * yaw)
        target.header.frame_id = "map"
        return target

    def _request_fixed_wing(self, index):
        try:
            response = self.transition_services[index](
                state=ExtendedState.VTOL_STATE_FW
            )
        except rospy.ServiceException as error:
            rospy.logwarn("VTOL transition failed for plane_%d: %s", index, error)
            return
        if response.success:
            with self.lock:
                self.fw_request_sent[index] = True
                self.fw_request_wall_times[index] = time.monotonic()
            rospy.loginfo(
                "plane_%d front-transition requested at %.1f m/s; "
                "Excel starts at %.1f m/s after fixed-wing handoff",
                index,
                self.transition_request_speeds[index],
                self.handoff_speeds[index],
            )
        else:
            rospy.logwarn(
                "PX4 rejected fixed-wing transition request for plane_%d (result=%d)",
                index,
                response.result,
            )

    def _request_multicopter(self, index):
        try:
            response = self.transition_services[index](
                state=ExtendedState.VTOL_STATE_MC
            )
        except rospy.ServiceException as error:
            rospy.logwarn("VTOL multicopter recovery failed for plane_%d: %s", index, error)
            return
        if response.success:
            with self.lock:
                self.mc_request_sent[index] = True
        else:
            rospy.logwarn(
                "PX4 rejected multicopter recovery for plane_%d (result=%d)",
                index,
                response.result,
            )

    def _service_step(self, states, extended_states, velocities, phase):
        for index, state in enumerate(states):
            if not state.connected or self.targets[index] is None:
                continue
            try:
                if not self.parameters_configured[index]:
                    self.parameters_configured[index] = self._configure_parameters(index)
                elif not self.stream_rates_configured[index]:
                    self.stream_rates_configured[index] = \
                        self._configure_state_stream_rate(index)
                elif not state.armed:
                    self.arm_services[index](value=True)
                elif state.mode != "OFFBOARD":
                    self.mode_services[index](base_mode=0, custom_mode="OFFBOARD")
            except rospy.ServiceException as error:
                rospy.logwarn_throttle(
                    2.0, "PX4 service call failed for plane_%d: %s", index, error
                )

        if phase in ("preaccelerating", "transitioning"):
            for index, (state, extended_state, velocity) in enumerate(
                zip(states, extended_states, velocities)
            ):
                if (
                    state.connected
                    and state.armed
                    and self.parameters_configured[index]
                    and not self.fw_request_sent[index]
                    and (
                        extended_state.vtol_state == ExtendedState.VTOL_STATE_FW
                        or self._horizontal_speed(velocity)
                        >= self.transition_request_speeds[index]
                    )
                ):
                    if extended_state.vtol_state == ExtendedState.VTOL_STATE_FW:
                        with self.lock:
                            self.fw_request_sent[index] = True
                            self.fw_request_wall_times[index] = time.monotonic()
                    else:
                        self._request_fixed_wing(index)

            with self.lock:
                all_requested = all(self.fw_request_sent)
            if all_requested and phase == "preaccelerating":
                self._publish_phase(
                    "transitioning", "waiting_for_all_aircraft_fixed_wing_state"
                )

        if phase in ("returning_to_multicopter", "transition_failed"):
            for index, (state, extended_state) in enumerate(
                zip(states, extended_states)
            ):
                if (
                    state.connected
                    and state.armed
                    and extended_state.vtol_state
                    not in (
                        ExtendedState.VTOL_STATE_MC,
                        ExtendedState.VTOL_STATE_UNDEFINED,
                    )
                    and not self.mc_request_sent[index]
                ):
                    self._request_multicopter(index)

    def _enter_transition_failure(self, reason, local_poses):
        with self.lock:
            self.replay_active = False
            self.fixed_wing_ready = False
            self.mc_request_sent = [False] * VEHICLE_COUNT
            for index, pose in enumerate(local_poses):
                if pose is not None:
                    self.targets[index] = copy.deepcopy(pose)
                    self.hold_altitudes[index] = pose.pose.position.z
        self.fixed_wing_ready_publisher.publish(Bool(data=False))
        self._publish_phase("transition_failed", reason)
        rospy.logerr("VTOL transition aborted safely: %s", reason)

    @staticmethod
    def _vtol_state_name(state):
        return {
            ExtendedState.VTOL_STATE_UNDEFINED: "undefined",
            ExtendedState.VTOL_STATE_TRANSITION_TO_FW: "transition_to_fw",
            ExtendedState.VTOL_STATE_TRANSITION_TO_MC: "transition_to_mc",
            ExtendedState.VTOL_STATE_MC: "multicopter",
            ExtendedState.VTOL_STATE_FW: "fixed_wing",
        }.get(int(state), "unknown_%d" % int(state))

    def _transition_status(self, extended_states, velocities):
        return "; ".join(
            "plane_%d=%s, vxy=%.2f m/s, request=%.2f, ExcelV=%.2f"
            % (
                index,
                self._vtol_state_name(state.vtol_state),
                self._horizontal_speed(velocity),
                self.transition_request_speeds[index],
                self.handoff_speeds[index],
            )
            for index, (state, velocity) in enumerate(
                zip(extended_states, velocities)
            )
        )

    def _world_positions(self):
        positions = []
        for model_name in MODEL_NAMES:
            try:
                response = self.get_model_state(model_name, "world")
            except rospy.ServiceException:
                return None
            if not response.success:
                return None
            positions.append((response.pose.position.x, response.pose.position.y,
                              response.pose.position.z))
        return positions

    @staticmethod
    def _actual_states(world_positions, velocities):
        if world_positions is None or any(value is None for value in velocities):
            return None
        result = []
        for position, velocity in zip(world_positions, velocities):
            linear = velocity.twist.linear
            result.append({"position": position,
                           "velocity": (linear.x, linear.y, linear.z)})
        return result

    def _publish_readiness(self, result):
        for index, value in enumerate(result["aircraft"]):
            errors, flags = value["errors"], value["flags"]
            crossing = result["crossings"][index]
            self.readiness_publisher.publish(Float64MultiArray(data=[
                float(index + 1), 1.0 if value["kinematic_ready"] else 0.0,
                value["actual"]["V"], value["actual"]["V_along"],
                errors["speed"], errors["along_speed"], errors["altitude"],
                errors["heading"], errors["gamma"], errors["position"],
                1.0 if flags["speed"] else 0.0,
                1.0 if flags["along_speed"] else 0.0,
                1.0 if flags["altitude"] else 0.0,
                1.0 if flags["heading"] else 0.0,
                1.0 if flags["gamma"] else 0.0,
                result["stable_elapsed"],
                float(self.pretrack_stages[index]),
                value["actual"]["x"], value["actual"]["y"],
                errors["along"], errors["cross_track"],
                1.0 if flags["cross_track"] else 0.0,
                1.0 if result["start_armed"] else 0.0,
                -1.0 if crossing is None else float(crossing["time"]),
                -1.0 if result["crossing_time_spread"] is None
                else float(result["crossing_time_spread"]),
                float(result["formation_error"]),
                1.0 if result["approach_abort"] else 0.0,
            ]))

    def _snapshot(self, result, ros_time):
        crossing_aircraft = {}
        for index, value in enumerate(result["aircraft"]):
            crossing = result["crossings"][index]
            item = copy.deepcopy(value)
            actual = crossing["actual"]
            reference = item["reference"]
            item["actual"] = copy.deepcopy(actual)
            item["errors"] = {
                "speed": actual["V"] - float(reference["V"]),
                "along_speed": actual["V_along"] - float(reference["V"]),
                "altitude": actual["h"] - float(reference["h"]),
                "heading": wrap_angle(actual["chi"] - float(reference["chi"])),
                "gamma": wrap_angle(actual["gamma"] - float(reference["gamma"])),
                "along": crossing["along_interpolated_error"],
                "cross_track": actual["cross_track"],
                "position": actual["cross_track"],
            }
            crossing_aircraft[UAV_NAMES[index]] = item
        return {
            "schema_version": 2,
            "tracking_start_validated": True,
            "snapshot_ros_time": float(ros_time),
            "reference_index": 0,
            "stable_duration": self.tracking_config.stable_duration,
            "tolerances": {name: getattr(self.tracking_config, name)
                           for name in TrackingStartConfig.FIELDS},
            "aircraft": crossing_aircraft,
            "state_at_start_gate_pass": {
                UAV_NAMES[index]: value
                for index, value in enumerate(result["aircraft"])},
            "entry_points": {
                UAV_NAMES[index]: list(self.tracking_start.pretrack_references(
                    -self.pretrack_entry_distance)[index][name]
                    for name in ("x", "y", "h"))
                for index in range(VEHICLE_COUNT)
            },
            "entry_distance": self.pretrack_entry_distance,
            "initial_tangent": list(self.tracking_start.tangent),
            "stage_diagnostics": {
                UAV_NAMES[index]: value
                for index, value in enumerate(self.pretrack_stage_diagnostics)
            },
            "kinematic_stable_time": (
                None if self.tracking_start.kinematic_ready_since is None else
                self.tracking_start.kinematic_ready_since
                + self.tracking_config.stable_duration),
            "start_armed": result["start_armed"],
            "start_armed_time": result["start_armed_time"],
            "control_transfer_request_time": self.control_authority_activation_time,
            "crossings": {
                UAV_NAMES[index]: value
                for index, value in enumerate(result["crossings"])
            },
            "crossing_time_spread": result["crossing_time_spread"],
            "group_crossing_time": result["group_crossing_time"],
            "relative_formation_error": result["formation_error"],
            "early_crossing_uavs": list(result["early_crossing_uavs"]),
            "approach_abort": result["approach_abort"],
        }

    def _publish_pretrack_attitude(
            self, poses, velocities, world_positions, publish_attitude=True):
        stamp = rospy.Time.now()
        if not world_positions:
            return
        tangent3 = self.tracking_start.tangent
        tangent = tangent3[:2]
        along_values = []
        for row, world_position in zip(self.row0_references, world_positions):
            along_values.append(sum(
                (world_position[axis] - float(row[name])) * tangent3[axis]
                for axis, name in enumerate(("x", "y", "h"))))

        if all(stage >= STRAIGHT_IN for stage in self.pretrack_stages):
            # One measured group progress produces zero-mean synchronization
            # corrections: lagging aircraft speed up and leading aircraft slow
            # down without shifting the common nominal speed away from V0.
            self.pretrack_group_progress = sum(along_values) / VEHICLE_COUNT
            moving_rows = self.tracking_start.pretrack_references(
                self.pretrack_group_progress)
            self.group_progress_publisher.publish(Float64(
                data=float(self.pretrack_group_progress)))
        else:
            moving_rows = self.tracking_start.pretrack_references(
                -self.pretrack_entry_distance)

        for index, (publisher, pose, velocity, world_position) in enumerate(zip(
                self.attitude_publishers, poses, velocities, world_positions)):
            if pose is None or velocity is None or world_position is None:
                continue
            linear = velocity.twist.linear
            speed = math.sqrt(linear.x ** 2 + linear.y ** 2 + linear.z ** 2)
            horizontal = max(math.hypot(linear.x, linear.y), 1e-9)
            gamma = math.atan2(linear.z, horizontal)
            row = self.row0_references[index]
            actual_heading = math.atan2(linear.y, linear.x)
            if self.pretrack_stages[index] == ENTRY_CAPTURE:
                waypoint = (moving_rows[index]["x"], moving_rows[index]["y"])
                if math.hypot(world_position[0] - waypoint[0],
                              world_position[1] - waypoint[1]) <= self.pretrack_staging_radius:
                    self.pretrack_stages[index] = FINAL_TURN_ALIGN
                    self.pretrack_stage_diagnostics[index]["entry_capture"] = {
                        "ros_time": stamp.to_sec(), "position": list(world_position)}
            if self.pretrack_stages[index] == ENTRY_CAPTURE:
                target_xy = waypoint
                desired_heading = math.atan2(target_xy[1] - world_position[1],
                                             target_xy[0] - world_position[0])
            elif self.pretrack_stages[index] == FINAL_TURN_ALIGN:
                desired_heading = float(row["chi"])
                if abs(wrap_angle(actual_heading - row["chi"])) \
                        <= self.pretrack_turn_completion_heading_tolerance:
                    self.pretrack_stages[index] = STRAIGHT_IN
                    self.pretrack_stage_diagnostics[index]["final_turn_complete"] = {
                        "ros_time": stamp.to_sec(), "position": list(world_position),
                        "along": along_values[index], "heading_error":
                        wrap_angle(actual_heading - row["chi"])}
            else:
                dx = world_position[0] - row["x"]
                dy = world_position[1] - row["y"]
                cross_track = -math.sin(row["chi"]) * dx + math.cos(row["chi"]) * dy
                desired_heading = wrap_angle(
                    row["chi"] - math.atan2(
                        cross_track, self.pretrack_line_capture_lookahead))
            roll = max(-self.pretrack_roll_limit, min(self.pretrack_roll_limit,
                -self.pretrack_heading_to_roll_gain
                * wrap_angle(desired_heading - actual_heading)))
            altitude_error = row["h"] - world_position[2]
            gamma_command = max(-0.08, min(0.08,
                self.pretrack_altitude_to_gamma_gain * altitude_error))
            pitch = max(-0.18, min(0.08,
                -self.pretrack_alpha_trim - gamma_command
                - self.pretrack_gamma_feedback_gain * (gamma_command - gamma)))
            speed_target = (self.pretrack_turn_speed
                            if self.pretrack_stages[index] == FINAL_TURN_ALIGN
                            else self.handoff_speeds[index])
            if self.pretrack_group_progress is not None:
                speed_target += synchronization_speed_correction(
                    self.pretrack_group_progress - along_values[index],
                    self.pretrack_sync_speed_gain, self.pretrack_sync_speed_limit)
            speed_error = speed_target - speed
            self.pretrack_speed_integrals[index] = max(
                -self.pretrack_speed_integral_limit,
                min(self.pretrack_speed_integral_limit,
                    self.pretrack_speed_integrals[index]
                    + self.pretrack_speed_integral_gain * speed_error
                    * self.pretrack_control_period))
            thrust = max(self.pretrack_thrust_min, min(self.pretrack_thrust_max,
                self.pretrack_thrust_trim
                + self.pretrack_speed_gain * speed_error
                + self.pretrack_speed_integrals[index]))
            if speed < self.pretrack_minimum_safe_speed:
                thrust = self.pretrack_thrust_max
            self.pretrack_command_publishers[index].publish(
                Float64MultiArray(data=[
                    stamp.to_sec(), thrust, roll, pitch, desired_heading,
                    speed_target, desired_heading, gamma_command,
                ]))
            quaternion = quaternion_from_euler(
                roll, pitch, desired_heading
            )
            target = AttitudeTarget()
            target.header.stamp = stamp
            target.header.frame_id = "world"
            target.type_mask = (
                AttitudeTarget.IGNORE_ROLL_RATE
                | AttitudeTarget.IGNORE_PITCH_RATE
                | AttitudeTarget.IGNORE_YAW_RATE
            )
            target.orientation.x, target.orientation.y = quaternion[0:2]
            target.orientation.z, target.orientation.w = quaternion[2:4]
            target.thrust = thrust
            if publish_attitude:
                publisher.publish(target)

    def _measure_progress(self):
        progress_values = []
        at_target = True
        for index, model_name in enumerate(MODEL_NAMES):
            try:
                response = self.get_model_state(model_name, "world")
            except rospy.ServiceException:
                return
            if not response.success or self.initial_world_z[index] is None:
                return
            start_z = self.initial_world_z[index]
            denominator = max(0.1, self.target_world_z - start_z)
            progress = (response.pose.position.z - start_z) / denominator
            progress_values.append(max(0.0, min(1.0, progress)))
            at_target = at_target and abs(response.pose.position.z - self.target_world_z) < 0.75

        minimum_progress = min(progress_values) if progress_values else 0.0
        self.progress_publisher.publish(Float64(data=minimum_progress))
        if at_target and not self.takeoff_complete:
            self.takeoff_complete = True
            self.complete_publisher.publish(Bool(data=True))
            self._publish_phase("hovering_at_50m", "hovering_at_50m")
            rospy.loginfo("All configured physical PX4 VTOLs are hovering at world z=50 m")

    def _update(self, _event):
        with self.lock:
            if not self.takeoff_requested:
                return
            states = list(self.states)
            extended_states = [
                copy.deepcopy(state) for state in self.extended_states
            ]
            local_poses = [copy.deepcopy(pose) for pose in self.local_poses]
            local_velocities = [
                copy.deepcopy(velocity) for velocity in self.local_velocities
            ]
            for index, pose in enumerate(local_poses):
                if self.targets[index] is None and pose is not None and states[index].connected:
                    self.targets[index] = self._initialize_target(index, pose)
            targets = [copy.deepcopy(target) for target in self.targets]
            transition_targets = [
                copy.deepcopy(target) for target in self.transition_targets
            ]
            phase = self.flight_phase
            fw_request_wall_times = list(self.fw_request_wall_times)
            transition_regressed = list(self.transition_regressed)

        now = time.monotonic()
        if phase in ("preaccelerating", "transitioning"):
            rospy.loginfo_throttle(
                1.0,
                "VTOL transition monitor: %s",
                self._transition_status(extended_states, local_velocities),
            )
            if all(
                state.vtol_state == ExtendedState.VTOL_STATE_FW
                for state in extended_states
            ):
                with self.lock:
                    self.fixed_wing_settle_start = now
                self._publish_phase(
                    "wait_fixed_wing_stable",
                    "fixed_wing_noise_observation_and_settling",
                )
                rospy.loginfo(
                    "All VTOLs entered fixed-wing state; holding the Excel "
                    "row-0 kinematics until stable, then using synchronized "
                    "start-plane crossing (stable duration %.1f s)",
                    self.tracking_config.stable_duration,
                )
                phase = "wait_fixed_wing_stable"
            elif any(transition_regressed):
                self._enter_transition_failure(
                    "PX4 returned to multicopter during front transition",
                    local_poses,
                )
                phase = "transition_failed"
            elif (
                phase == "preaccelerating"
                and now - self.replay_request_wall_time
                > self.pretransition_timeout
                and any(not sent for sent in self.fw_request_sent)
            ):
                self._enter_transition_failure(
                    "pretransition horizontal groundspeed was not reached in time",
                    local_poses,
                )
                phase = "transition_failed"
            elif any(
                request_time is not None
                and now - request_time > self.transition_timeout
                and extended_states[index].vtol_state
                != ExtendedState.VTOL_STATE_FW
                for index, request_time in enumerate(fw_request_wall_times)
            ):
                self._enter_transition_failure(
                    "fixed-wing state was not reached before the safety "
                    "timeout (%s)"
                    % self._transition_status(
                        extended_states, local_velocities
                    ),
                    local_poses,
                )
                phase = "transition_failed"

        world_positions = None
        pretrack_phases = (
            "wait_fixed_wing_stable", "pretrack_conditioning",
            "pretrack_hold", "entry_approach", "straight_in",
            "kinematic_stable", "start_armed", "global_ready",
        )
        if phase in pretrack_phases:
            if any(
                state.vtol_state != ExtendedState.VTOL_STATE_FW
                for state in extended_states
            ):
                self._enter_transition_failure(
                    "an aircraft left fixed-wing state during handoff settling",
                    local_poses,
                )
                phase = "transition_failed"
            else:
                world_positions = self._world_positions()
                actual_states = self._actual_states(
                    world_positions, local_velocities)
                minimum_settle_complete = (
                    self.fixed_wing_settle_start is not None
                    and now - self.fixed_wing_settle_start
                    >= self.fixed_wing_settle_time
                )
                if minimum_settle_complete and phase == "wait_fixed_wing_stable":
                    self._publish_phase(
                        "pretrack_conditioning", "conditioning_to_excel_row0")
                    phase = "pretrack_conditioning"
                if minimum_settle_complete and actual_states is not None:
                    ros_now = rospy.Time.now().to_sec()
                    straight_in = all(stage >= STRAIGHT_IN
                                      for stage in self.pretrack_stages)
                    result = (self.tracking_start.evaluate(ros_now, actual_states)
                              if straight_in else None)
                    if result is not None and result["kinematic_stable"]:
                        self.pretrack_stages = [KINEMATIC_STABLE] * VEHICLE_COUNT
                    if result is not None and result["start_armed"]:
                        self.pretrack_stages = [SYNCHRONIZED_APPROACH] * VEHICLE_COUNT
                        group_along = sum(
                            value["errors"]["along"]
                            for value in result["aircraft"]) / VEHICLE_COUNT
                        mean_speed = sum(self.handoff_speeds) / VEHICLE_COUNT
                        transfer_lead_distance = mean_speed * (
                            self.pretrack_transfer_duration
                            + self.pretrack_control_period)
                        if (not self.control_authority_active
                                and group_along >= -transfer_lead_distance):
                            self.control_authority_active = True
                            self.control_authority_activation_time = ros_now
                            self.control_authority_publisher.publish(Bool(data=True))
                            rospy.loginfo(
                                "CONTROL_AUTHORITY_ACTIVE at %.6f, s_group=%.3f m; "
                                "experiment clock remains frozen",
                                ros_now, group_along)
                    if result is not None:
                        self._publish_readiness(result)
                    desired_phase = (
                        "start_armed" if result is not None and result["start_armed"] else
                        "kinematic_stable" if result is not None and result["kinematic_stable"] else
                        "straight_in" if straight_in else "entry_approach")
                    if phase not in (desired_phase, "global_ready"):
                        self._publish_phase(desired_phase, desired_phase)
                        phase = desired_phase
                    if result is not None and result["approach_abort"]:
                        self._enter_transition_failure(
                            "synchronized approach aborted: aircraft crossed "
                            "before START_ARMED or lost kinematic readiness",
                            local_poses)
                        phase = "transition_failed"
                    elif (result is not None and result["start_valid"]
                          and not self.fixed_wing_ready):
                        self.pretrack_stages = [START_PLANE_CROSSING] * VEHICLE_COUNT
                        result = self.tracking_start.latch_global_start(
                            ros_now, actual_states)
                        snapshot = self._snapshot(result, ros_now)
                        with self.lock:
                            self.fixed_wing_ready = True
                        self.snapshot_publisher.publish(String(
                            data=json.dumps(snapshot, sort_keys=True)))
                        self.fixed_wing_ready_publisher.publish(Bool(data=True))
                        self._publish_phase(
                            "global_ready", "synchronized_start_plane_crossing_valid")
                        # The paper experiment binds its formal clock as soon as
                        # this event is received.  Publish it only after the four
                        # interpolated crossings and every independent safety
                        # gate have passed, while preserving the original
                        # interpolated event timestamp in the payload.
                        if not self.group_crossing_published:
                            self.group_crossing_published = True
                            self.group_crossing_publisher.publish(Float64(
                                data=float(result["group_crossing_time"])))
                            rospy.loginfo(
                                "GROUP CROSSING VALIDATED at %.6f; formal clock "
                                "release follows complete start-gate validation",
                                result["group_crossing_time"])
                        rospy.loginfo(
                            "GLOBAL READY: synchronized row-0 plane crossing; "
                            "spread=%.3f s, formation_error=%.3f m",
                            result["crossing_time_spread"],
                            result["formation_error"],
                        )
                        phase = "global_ready"
                if (
                    self.fixed_wing_settle_start is not None
                    and now - self.fixed_wing_settle_start > self.pretrack_timeout
                ):
                    self._enter_transition_failure(
                        "synchronized fly-through approach timeout", local_poses
                    )
                    phase = "transition_failed"
        if phase == "experiment_active" and any(
            state.vtol_state != ExtendedState.VTOL_STATE_FW
            for state in extended_states
        ):
            self._enter_transition_failure(
                "an aircraft left fixed-wing state; recovering multicopter hover",
                local_poses,
            )
            phase = "transition_failed"

        if phase == "returning_to_multicopter" and all(
            state.vtol_state == ExtendedState.VTOL_STATE_MC
            for state in extended_states
        ):
            self._publish_phase("hovering_at_50m", "hovering_at_50m")
            phase = "hovering_at_50m"

        # Position control owns takeoff, pre-acceleration, transition and
        # recovery. Attitude/thrust control owns only confirmed FW tracking.
        if phase in ("preaccelerating", "transitioning"):
            self._publish_setpoints(transition_targets)
        elif phase in pretrack_phases:
            if world_positions is None:
                world_positions = self._world_positions()
            self._publish_pretrack_attitude(
                local_poses, local_velocities, world_positions,
                publish_attitude=not self.control_authority_active)
        elif phase != "experiment_active":
            self._publish_setpoints(targets)

        if now - self.request_wall_time > 2.0 and now - self.last_service_wall_time > 1.0:
            self.last_service_wall_time = now
            self._service_step(
                states,
                extended_states,
                local_velocities,
                phase,
            )
        if now - self.last_progress_wall_time > 0.2 and all(
            target is not None for target in targets
        ):
            self.last_progress_wall_time = now
            self._measure_progress()


def main():
    rospy.init_node("vtol_takeoff_controller")
    try:
        VtolTakeoffController()
    except Exception as error:
        rospy.logfatal("VTOL takeoff controller initialization failed: %s", error)
        raise
    rospy.spin()


if __name__ == "__main__":
    main()
