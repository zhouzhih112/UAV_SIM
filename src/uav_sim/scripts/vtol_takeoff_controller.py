#!/usr/bin/env python3
"""Arm all configured PX4 VTOLs and command takeoff to world z=50."""

import copy
import math
import threading
import time

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, ParamValue, State
from mavros_msgs.srv import (
    CommandBool,
    CommandVtolTransition,
    ParamSet,
    SetMode,
)
from std_msgs.msg import Bool, Float64, String

from uav_sim.excel_workbook import UAV_NAMES, load_workbook


VEHICLE_COUNT = len(UAV_NAMES)
MODEL_NAMES = tuple("standard_vtol_%d" % index for index in range(VEHICLE_COUNT))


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
        self.replay_active = False
        self.fixed_wing_ready = False
        self.flight_phase = "idle"
        self.replay_request_wall_time = 0.0
        self.fw_request_sent = [False] * VEHICLE_COUNT
        self.fw_request_wall_times = [None] * VEHICLE_COUNT
        self.fixed_wing_settle_start = None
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
        if self.fixed_wing_settle_time < 0.0:
            raise ValueError("~fixed_wing_settle_time cannot be negative")
        excel_path = str(rospy.get_param("~excel_path"))
        workbook = load_workbook(excel_path)
        self.handoff_speeds = tuple(
            float(workbook[name][0]["V"]) for name in UAV_NAMES
        )
        self.handoff_headings = tuple(
            float(workbook[name][0]["chi"]) for name in UAV_NAMES
        )
        self.transition_request_speeds = tuple(
            speed - self.transition_speed_lead
            for speed in self.handoff_speeds
        )
        if not all(
            10.0 < speed <= self.maximum_handoff_speed
            for speed in self.handoff_speeds
        ):
            raise ValueError(
                "each Excel initial V must be above VT_ARSP_TRANS=10 m/s "
                "and at or below ~maximum_handoff_speed"
            )
        if not (
            max(self.transition_request_speeds)
            <= self.pretransition_cruise_speed
            <= self.pretransition_velocity_limit
        ):
            raise ValueError(
                "~pretransition_cruise_speed must cover every transition "
                "request speed (Excel initial V minus speed lead) and not "
                "exceed ~pretransition_velocity_limit"
            )
        if self.transition_speed_lead < 0.0 or not all(
            10.0 < request_speed <= excel_speed
            for request_speed, excel_speed in zip(
                self.transition_request_speeds, self.handoff_speeds
            )
        ):
            raise ValueError(
                "Excel initial V minus ~transition_speed_lead must remain "
                "above 10 m/s"
            )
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

        self.setpoint_publishers = []
        self.arm_services = []
        self.mode_services = []
        self.param_services = []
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
            self.arm_services.append(
                rospy.ServiceProxy(namespace + "/cmd/arming", CommandBool)
            )
            self.mode_services.append(
                rospy.ServiceProxy(namespace + "/set_mode", SetMode)
            )
            self.param_services.append(
                rospy.ServiceProxy(namespace + "/param/set", ParamSet)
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
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState, persistent=True
        )
        self.complete_publisher.publish(Bool(data=False))
        self.progress_publisher.publish(Float64(data=0.0))
        self.fixed_wing_ready_publisher.publish(Bool(data=False))
        self.flight_phase_publisher.publish(String(data=self.flight_phase))
        self.timer = rospy.Timer(rospy.Duration(0.05), self._update)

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
        self.complete_publisher.publish(Bool(data=False))
        self.progress_publisher.publish(Float64(data=0.0))
        self.fixed_wing_ready_publisher.publish(Bool(data=False))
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
        self._publish_phase(phase, status)

    def _configure_parameters(self, index):
        settings = (
            ("COM_ARM_ARSP_EN", ParamValue(integer=0, real=0.0)),
            ("CBRK_AIRSPD_CHK", ParamValue(integer=162128, real=0.0)),
            # Force PX4's documented open-loop transition branch. This avoids
            # a stale-but-finite airspeed_validated sample blocking only one
            # vehicle forever in transition_to_fw. The transition command is
            # still issued only after actual vxy reaches the Excel initial V.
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
        return True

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
                    "stabilizing_fixed_wing",
                    "fixed_wing_heading_and_speed_settling",
                )
                rospy.loginfo(
                    "All VTOLs entered fixed-wing state; holding the Excel "
                    "initial headings for %.1f s before trajectory handoff",
                    self.fixed_wing_settle_time,
                )
                phase = "stabilizing_fixed_wing"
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
                    "pretransition airspeed was not reached in time",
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

        if phase == "stabilizing_fixed_wing":
            if any(
                state.vtol_state != ExtendedState.VTOL_STATE_FW
                for state in extended_states
            ):
                self._enter_transition_failure(
                    "an aircraft left fixed-wing state during handoff settling",
                    local_poses,
                )
                phase = "transition_failed"
            elif (
                self.fixed_wing_settle_start is not None
                and now - self.fixed_wing_settle_start
                >= self.fixed_wing_settle_time
            ):
                with self.lock:
                    self.fixed_wing_ready = True
                self.fixed_wing_ready_publisher.publish(Bool(data=True))
                self._publish_phase(
                    "fixed_wing_tracking",
                    "fixed_wing_settled_excel_tracking_started",
                )
                rospy.loginfo(
                    "Fixed-wing handoff settling complete; locking mission-frame "
                    "origins and starting the Excel closed-loop simulation"
                )
                phase = "fixed_wing_tracking"
        if phase == "fixed_wing_tracking" and any(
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
        if phase in (
            "preaccelerating",
            "transitioning",
            "stabilizing_fixed_wing",
        ):
            self._publish_setpoints(transition_targets)
        elif phase != "fixed_wing_tracking":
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
