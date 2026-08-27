#!/usr/bin/env python3
"""Online cooperative and fault-tolerant controller for four PX4 VTOLs."""

import copy
import math
import threading

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, ExtendedState
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, Float64MultiArray, String, UInt8
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from uav_sim.excel_workbook import COLUMNS, UAV_NAMES
from uav_sim.paper_scenario import fault_profiles, validate_scenario_config
from uav_sim.resilient_control import (
    FAULT_BIAS,
    FAULT_RHO,
    MODE_COOPERATIVE,
    MODE_FEEDFORWARD,
    MODE_NAMES,
    MODE_RESILIENT,
    apply_actuator_fault,
    clamp,
    compensate_known_fault,
    coordinated_bank_from_acceleration,
    cooperative_velocity_command,
    guidance_bank_to_px4_roll,
    limited_acceleration_preview,
    predict_position,
    wrap_angle,
)
from uav_sim.trajectory import (
    SmoothedTrajectoryDifferentiator,
    mission_frame_offset,
    row_to_rpy,
)

LEADER_GATED_RECEIVERS = (1, 2)


class ResilientTrajectoryController:
    """Use MAVROS feedback to turn the workbook into a causal closed loop."""

    def __init__(self):
        self.lock = threading.Lock()
        self.replay_active = False
        self.fixed_wing_ready = False
        self.extended_states = [ExtendedState() for _ in UAV_NAMES]
        self.mode = int(rospy.get_param("~controller_mode", MODE_RESILIENT))
        self.mode = self.mode if self.mode in MODE_NAMES else MODE_RESILIENT
        self.sim_time = 0.0
        self.references = [None] * len(UAV_NAMES)
        self.reference_stamps = [None] * len(UAV_NAMES)
        self.reference_kinematics = [None] * len(UAV_NAMES)
        self.local_poses = [None] * len(UAV_NAMES)
        self.local_velocities = [None] * len(UAV_NAMES)
        self.world_offsets = [None] * len(UAV_NAMES)
        self.handoff_references = [None] * len(UAV_NAMES)
        self.handoff_poses = [None] * len(UAV_NAMES)
        self.network_states = {}
        self.last_bank_commands = [None] * len(UAV_NAMES)

        # State used by the filtered velocity-error derivative.
        self.last_velocity_errors = [None] * len(UAV_NAMES)
        self.filtered_velocity_error_derivatives = [
            (0.0, 0.0, 0.0) for _ in UAV_NAMES
        ]
        self.last_velocity_derivative_times = [None] * len(UAV_NAMES)
        self.altitude_error_integrals = [0.0] * len(UAV_NAMES)
        self.last_altitude_integral_times = [None] * len(UAV_NAMES)

        self.fault_rho = FAULT_RHO
        self.fault_bias = FAULT_BIAS
        scenario_config_param = str(
            rospy.get_param("~scenario_config_param", "/uav_sim/paper")
        )
        scenario_config = rospy.get_param(scenario_config_param, None)
        if scenario_config is not None:
            try:
                scenario_config = validate_scenario_config(scenario_config)
                self.fault_rho, self.fault_bias = fault_profiles(scenario_config)
            except ValueError as error:
                raise ValueError(
                    "invalid paper fault configuration at %s: %s"
                    % (scenario_config_param, error)
                )

        self.position_gain = float(rospy.get_param("~position_gain", 0.22))
        self.velocity_gain = float(rospy.get_param("~velocity_gain", 0.55))

        # Filtered derivative damping of horizontal velocity error.
        # e_v = v_actual - v_reference
        # d(e_v)/dt provides an acceleration-like damping signal.
        self.velocity_derivative_gain = float(
            rospy.get_param("~velocity_derivative_gain", 0.03)
        )
        self.velocity_derivative_filter = float(
            rospy.get_param("~velocity_derivative_filter", 0.85)
        )
        self.velocity_derivative_filter = clamp(
            self.velocity_derivative_filter, 0.0, 0.999
        )
        self.velocity_derivative_limit = float(
            rospy.get_param("~velocity_derivative_limit", 5.0)
        )
        self.along_track_position_boost = float(
            rospy.get_param("~along_track_position_boost", 0.28)
        )
        self.cross_track_position_boost = float(
            rospy.get_param("~cross_track_position_boost", 0.08)
        )
        self.vertical_position_gain = float(
            rospy.get_param("~vertical_position_gain", 0.40)
        )
        self.vertical_velocity_gain = float(
            rospy.get_param("~vertical_velocity_gain", 0.75)
        )
        self.vertical_integral_gain = float(
            rospy.get_param("~vertical_integral_gain", 0.05)
        )
        self.vertical_integral_limit = float(
            rospy.get_param("~vertical_integral_limit", 10.0)
        )
        self.vertical_integral_correction_limit = float(
            rospy.get_param("~vertical_integral_correction_limit", 0.50)
        )
        self.formation_gain = float(rospy.get_param("~formation_gain", 0.30))
        self.minimum_speed = float(rospy.get_param("~minimum_speed", 14.0))
        self.maximum_speed = float(rospy.get_param("~maximum_speed", 27.0))
        self.thrust_speed_gain = float(
            rospy.get_param("~thrust_speed_gain", 2.2)
        )
        self.heading_to_bank_gain = float(
            rospy.get_param("~heading_to_bank_gain", 0.65)
        )
        self.heading_deadband = float(rospy.get_param("~heading_deadband", 0.015))
        self.bank_limit = float(rospy.get_param("~bank_limit", 0.35))
        self.bank_rate_limit = float(
            rospy.get_param("~bank_rate_limit", 0.30)
        )
        self.applied_bank_limit = float(
            rospy.get_param("~applied_bank_limit", 0.45)
        )
        self.gamma_to_alpha_gain = float(
            rospy.get_param("~gamma_to_alpha_gain", 0.8)
        )
        self.thrust_trim = float(rospy.get_param("~thrust_trim", 0.40))
        self.minimum_thrust = float(rospy.get_param("~minimum_thrust", 0.08))
        self.maximum_thrust = float(rospy.get_param("~maximum_thrust", 0.70))
        self.link_timeout = float(rospy.get_param("~link_timeout", 0.15))
        self.prediction_limit = float(rospy.get_param("~prediction_limit", 5.0))
        self.prediction_decay = float(rospy.get_param("~prediction_decay", 0.12))
        self.acceleration_preview_time = float(
            rospy.get_param("~acceleration_preview_time", 0.18)
        )
        self.attitude_preview_time = float(
            rospy.get_param("~attitude_preview_time", 0.12)
        )
        self.angular_course_feedforward_gain = float(
            rospy.get_param("~angular_course_feedforward_gain", 0.20)
        )
        self.angular_flight_path_feedforward_gain = float(
            rospy.get_param("~angular_flight_path_feedforward_gain", 0.20)
        )
        self.maximum_reference_acceleration = float(
            rospy.get_param("~maximum_reference_acceleration", 4.0)
        )
        self.acceleration_thrust_gain = float(
            rospy.get_param("~acceleration_thrust_gain", 0.8)
        )
        self.acceleration_bank_blend = clamp(
            rospy.get_param("~acceleration_bank_blend", 0.65), 0.0, 1.0
        )

        differentiator_parameters = {
            "velocity_time_constant": float(
                rospy.get_param("~velocity_smoothing_time", 0.06)
            ),
            "acceleration_time_constant": float(
                rospy.get_param("~acceleration_smoothing_time", 0.16)
            ),
            "angular_rate_time_constant": float(
                rospy.get_param("~angular_rate_smoothing_time", 0.08)
            ),
            "angular_acceleration_time_constant": float(
                rospy.get_param("~angular_acceleration_smoothing_time", 0.18)
            ),
            "maximum_gap": float(
                rospy.get_param("~reference_derivative_maximum_gap", 0.25)
            ),
        }
        self.reference_differentiators = [
            SmoothedTrajectoryDifferentiator(**differentiator_parameters)
            for _ in UAV_NAMES
        ]

        self.setpoint_publishers = []
        self.nominal_publishers = []
        self.precompensated_publishers = []
        self.applied_publishers = []
        self.actual_state_publishers = []
        self.kinematics_publishers = []

        for index, name in enumerate(UAV_NAMES):
            lower = name.lower()
            namespace = "/plane_%d/mavros/local_position" % index
            self.setpoint_publishers.append(
                rospy.Publisher(
                    "/plane_%d/mavros/setpoint_raw/attitude" % index,
                    AttitudeTarget,
                    queue_size=20,
                )
            )
            self.nominal_publishers.append(
                rospy.Publisher(
                    "/%s/control/nominal" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
            )
            self.precompensated_publishers.append(
                rospy.Publisher(
                    "/%s/control/precompensated" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
            )
            self.applied_publishers.append(
                rospy.Publisher(
                    "/%s/control/applied" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
            )
            self.actual_state_publishers.append(
                rospy.Publisher(
                    "/%s/actual_state" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
            )
            self.kinematics_publishers.append(
                rospy.Publisher(
                    "/%s/reference_kinematics" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
            )
            rospy.Subscriber(
                "/%s/state" % lower,
                Float64MultiArray,
                self._reference_callback,
                callback_args=index,
                queue_size=20,
            )
            rospy.Subscriber(
                namespace + "/pose",
                PoseStamped,
                self._pose_callback,
                callback_args=index,
                queue_size=20,
            )
            rospy.Subscriber(
                namespace + "/velocity_local",
                TwistStamped,
                self._velocity_callback,
                callback_args=index,
                queue_size=20,
            )
            rospy.Subscriber(
                "/plane_%d/mavros/extended_state" % index,
                ExtendedState,
                self._extended_state_callback,
                callback_args=index,
                queue_size=10,
            )

        for sender in range(len(UAV_NAMES)):
            for receiver in range(len(UAV_NAMES)):
                if sender == receiver:
                    continue
                rospy.Subscriber(
                    "/uav_sim/network/uav%d_to_uav%d/odom"
                    % (sender + 1, receiver + 1),
                    Odometry,
                    self._network_callback,
                    callback_args=(sender, receiver),
                    queue_size=10,
                )

        rospy.Subscriber(
            "/uav_sim/replay_active",
            Bool,
            self._active_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/fixed_wing_ready",
            Bool,
            self._fixed_wing_ready_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/controller_mode",
            UInt8,
            self._mode_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/sim_time",
            Float64,
            self._sim_time_callback,
            queue_size=2,
        )
        self.status_publisher = rospy.Publisher(
            "/uav_sim/controller_status", String, queue_size=1, latch=True
        )

        update_rate = float(rospy.get_param("~update_rate", 50.0))
        if update_rate <= 0.0:
            raise ValueError("~update_rate must be positive")
        self.update_rate = update_rate
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / update_rate), self._update
        )
        self._publish_status()
        rospy.loginfo(
            "Resilient cooperative VTOL controller ready at %.1f Hz in %s mode",
            update_rate,
            MODE_NAMES[self.mode],
        )
        rospy.loginfo(
            "Smoothed derivative feed-forward enabled: velocity/acceleration "
            "and roll/pitch/yaw first/second differences"
        )

    def _publish_status(self):
        self.status_publisher.publish(String(data=MODE_NAMES[self.mode]))

    def _mode_callback(self, message):
        requested = int(message.data)
        if requested not in MODE_NAMES:
            rospy.logwarn("Ignoring unknown controller mode %d", requested)
            return
        with self.lock:
            changed = requested != self.mode
            self.mode = requested
        if changed:
            rospy.loginfo("Controller mode changed to %s", MODE_NAMES[requested])
            self._publish_status()

    def _sim_time_callback(self, message):
        with self.lock:
            self.sim_time = float(message.data)

    def _active_callback(self, message):
        active = bool(message.data)
        with self.lock:
            if active and not self.replay_active:
                self.world_offsets = [None] * len(UAV_NAMES)
                self.handoff_references = [None] * len(UAV_NAMES)
                self.handoff_poses = [None] * len(UAV_NAMES)
                self.last_bank_commands = [None] * len(UAV_NAMES)
                self.altitude_error_integrals = [0.0] * len(UAV_NAMES)
                self.last_altitude_integral_times = [None] * len(UAV_NAMES)
                self.reference_kinematics = [None] * len(UAV_NAMES)
                for differentiator in self.reference_differentiators:
                    differentiator.reset()
                # Do not reuse packets cached during an earlier mission.
                # Every neighbor sample in this replay must have traversed
                # the current DoS-gated ROS topic.
                self.network_states.clear()
                for receiver in LEADER_GATED_RECEIVERS:
                    self.references[receiver] = None
                    self.reference_stamps[receiver] = None
            self.replay_active = active
        rospy.loginfo(
            "Resilient controller %s",
            "armed for fixed-wing handoff" if active else "paused",
        )

    def _fixed_wing_ready_callback(self, message):
        ready = bool(message.data)
        with self.lock:
            self.fixed_wing_ready = ready
            if ready:
                self.handoff_poses = [
                    copy.deepcopy(pose) for pose in self.local_poses
                ]
        if ready:
            rospy.loginfo(
                "PX4 fixed-wing state confirmed; attitude/thrust tracking enabled"
            )
        else:
            rospy.loginfo("Attitude/thrust tracking inhibited outside fixed-wing state")

    def _extended_state_callback(self, message, index):
        with self.lock:
            self.extended_states[index] = copy.deepcopy(message)

    def _reference_callback(self, message, index):
        if len(message.data) != len(COLUMNS):
            rospy.logwarn_throttle(
                2.0,
                "%s reference has %d values; expected %d",
                UAV_NAMES[index],
                len(message.data),
                len(COLUMNS),
            )
            return
        row = {name: float(value) for name, value in zip(COLUMNS, message.data)}
        with self.lock:
            self.references[index] = row
            self.reference_stamps[index] = rospy.Time.now()
            if self.replay_active and self.handoff_references[index] is None:
                self.handoff_references[index] = copy.deepcopy(row)
            self.reference_kinematics[index] = (
                self.reference_differentiators[index].update(row)
            )

    def _pose_callback(self, message, index):
        with self.lock:
            self.local_poses[index] = copy.deepcopy(message)

    def _velocity_callback(self, message, index):
        with self.lock:
            self.local_velocities[index] = copy.deepcopy(message)

    def _network_callback(self, message, link):
        with self.lock:
            self.network_states[link] = (
                copy.deepcopy(message),
                rospy.Time.now(),
            )

    @staticmethod
    def _reference_position(row):
        return row["x"], row["y"], row["h"]

    @staticmethod
    def _reference_velocity(row):
        speed = row["V"]
        gamma = row["gamma"]
        chi = row["chi"]
        return (
            speed * math.cos(gamma) * math.cos(chi),
            speed * math.cos(gamma) * math.sin(chi),
            speed * math.sin(gamma),
        )

    def _predict_stale_reference(self, row, sim_time, fresh, mode):
        """Propagate a lost virtual-Leader row in resilient mode.

        Leader DoS previously froze the desired position and then exposed the
        position loop to one large jump when the link recovered.  Propagating
        the last received row with its own V/chi/gamma keeps the prediction
        causal and bounds the recovery transient.  Cooperative mode retains
        hold-last behavior as the paper comparison baseline.
        """
        predicted = copy.deepcopy(row)
        if fresh or mode != MODE_RESILIENT or row is None:
            return predicted
        stale_age = max(0.0, float(sim_time) - float(row["Time"]))
        horizon = min(stale_age, self.prediction_limit)
        velocity = self._reference_velocity(row)
        predicted["x"] += velocity[0] * horizon
        predicted["y"] += velocity[1] * horizon
        predicted["h"] += velocity[2] * horizon
        predicted["Time"] += horizon
        return predicted

    @staticmethod
    def _kinematic_vector(kinematics, name, fallback=(0.0, 0.0, 0.0)):
        if kinematics is None:
            return tuple(fallback)
        return tuple(float(value) for value in kinematics[name])

    @staticmethod
    def _pose_tuple(message):
        position = message.pose.position
        return position.x, position.y, position.z

    @staticmethod
    def _velocity_tuple(message):
        linear = message.twist.linear
        return linear.x, linear.y, linear.z

    def _calibrate_offsets(self, references, poses):
        with self.lock:
            offsets = list(self.world_offsets)
        changed = False
        for index, (reference, pose) in enumerate(zip(references, poses)):
            if offsets[index] is not None or reference is None or pose is None:
                continue
            local = self._pose_tuple(pose)
            world = self._reference_position(reference)
            offsets[index] = mission_frame_offset(local, world)
            changed = True
            rospy.loginfo(
                "UAV%d PX4-local to Excel-world offset: (%.3f, %.3f, %.3f)",
                index + 1,
                *offsets[index]
            )
        if changed:
            with self.lock:
                self.world_offsets = offsets
        return offsets

    @staticmethod
    def _world_position(pose, offset):
        local = ResilientTrajectoryController._pose_tuple(pose)
        return tuple(value + correction for value, correction in zip(local, offset))

    def _altitude_integral_correction(self, index, sim_time, height_error, enabled):
        """Return bounded integral vertical-speed correction in m/s.

        The signed error is actual height minus reference height.  A positive
        result is subtracted from the vertical velocity command, so a vehicle
        above the reference is commanded downward.  Mission-time integration
        makes the behavior deterministic under simulated time and the two
        limits provide anti-windup during transitions or large disturbances.
        """
        if not enabled or self.vertical_integral_gain <= 0.0:
            self.altitude_error_integrals[index] = 0.0
            self.last_altitude_integral_times[index] = float(sim_time)
            return 0.0

        current_time = float(sim_time)
        last_time = self.last_altitude_integral_times[index]
        self.last_altitude_integral_times[index] = current_time
        if last_time is not None:
            time_step = current_time - last_time
            if 0.0 < time_step <= 0.20:
                integral = (
                    self.altitude_error_integrals[index]
                    + float(height_error) * time_step
                )
                self.altitude_error_integrals[index] = clamp(
                    integral,
                    -self.vertical_integral_limit,
                    self.vertical_integral_limit,
                )
        return clamp(
            self.vertical_integral_gain * self.altitude_error_integrals[index],
            -self.vertical_integral_correction_limit,
            self.vertical_integral_correction_limit,
        )

    def _neighbor_samples(
        self,
        receiver,
        now,
        mode,
        references,
        offsets,
        network_states,
    ):
        samples = []
        for sender in range(len(UAV_NAMES)):
            if sender == receiver:
                continue
            cached = network_states.get((sender, receiver))
            if cached is None or references[sender] is None or offsets[sender] is None:
                continue
            message, arrival_time = cached
            age = max(0.0, (now - arrival_time).to_sec())
            local_position = (
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
            )
            velocity = (
                message.twist.twist.linear.x,
                message.twist.twist.linear.y,
                message.twist.twist.linear.z,
            )
            world_position = tuple(
                value + correction
                for value, correction in zip(local_position, offsets[sender])
            )
            stale_age = max(0.0, age - self.link_timeout)
            use_predictor = mode == MODE_RESILIENT
            estimated_position = predict_position(
                world_position,
                velocity,
                stale_age,
                use_predictor=use_predictor,
                prediction_limit=self.prediction_limit,
            )
            weight = (
                math.exp(-self.prediction_decay * stale_age)
                if use_predictor
                else 1.0
            )
            samples.append(
                (
                    estimated_position,
                    self._reference_position(references[sender]),
                    weight,
                )
            )
        return samples

    def _actual_angles(self, pose, velocity):
        quaternion = pose.pose.orientation
        roll, pitch, yaw = euler_from_quaternion(
            (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
        )
        horizontal_speed = math.hypot(velocity[0], velocity[1])
        speed = math.sqrt(horizontal_speed ** 2 + velocity[2] ** 2)
        chi = math.atan2(velocity[1], velocity[0]) if horizontal_speed > 1.0 else yaw
        gamma = math.atan2(velocity[2], max(horizontal_speed, 1e-6))
        alpha = clamp(-pitch - gamma, -0.35, 0.35)
        return speed, chi, gamma, roll, alpha

    def _limit_bank_command(self, index, requested_bank, reference_bank):
        """Rate-limit the guidance bank without filtering actuator faults."""
        requested_bank = clamp(requested_bank, -self.bank_limit, self.bank_limit)
        with self.lock:
            previous = self.last_bank_commands[index]
            if previous is None:
                previous = clamp(
                    reference_bank,
                    -self.bank_limit,
                    self.bank_limit,
                )
            maximum_step = self.bank_rate_limit / self.update_rate
            command = previous + clamp(
                requested_bank - previous,
                -maximum_step,
                maximum_step,
            )
            self.last_bank_commands[index] = command
        return command

    def _velocity_derivative_damping(
        self,
        index,
        sim_time,
        actual_velocity,
        reference_velocity,
    ):
        """Return filtered horizontal derivative damping.

        Velocity error:
            e_v = v_actual - v_reference

        Raw derivative:
            de_v/dt = (e_v[k] - e_v[k-1]) / dt

        Low-pass filtered derivative:
            d_f[k] = alpha*d_f[k-1] + (1-alpha)*de_v/dt

        The returned vector is Kd*d_f.  Only x/y components are used so
        the existing altitude controller is left unchanged.
        """

        velocity_error = tuple(
            float(actual) - float(reference)
            for actual, reference in zip(
                actual_velocity, reference_velocity
            )
        )

        with self.lock:
            previous_error = self.last_velocity_errors[index]
            previous_time = self.last_velocity_derivative_times[index]
            previous_filtered = (
                self.filtered_velocity_error_derivatives[index]
            )

            self.last_velocity_errors[index] = velocity_error
            self.last_velocity_derivative_times[index] = float(sim_time)

            # First sample, time reset, or unusually large gap:
            # initialise derivative state without generating an impulse.
            if previous_error is None or previous_time is None:
                self.filtered_velocity_error_derivatives[index] = (
                    0.0, 0.0, 0.0
                )
                return (0.0, 0.0, 0.0)

            dt = float(sim_time) - float(previous_time)

            # Controller normally runs at 50 Hz (dt ~= 0.02 s).
            # Reject time resets and long discontinuities.
            if dt <= 1.0e-4 or dt > 0.20:
                self.filtered_velocity_error_derivatives[index] = (
                    0.0, 0.0, 0.0
                )
                return (0.0, 0.0, 0.0)

            limit = max(0.0, self.velocity_derivative_limit)

            raw_derivative = tuple(
                clamp(
                    (current - previous) / dt,
                    -limit,
                    limit,
                )
                for current, previous in zip(
                    velocity_error, previous_error
                )
            )

            alpha = self.velocity_derivative_filter

            filtered = tuple(
                alpha * old
                + (1.0 - alpha) * raw
                for old, raw in zip(
                    previous_filtered,
                    raw_derivative,
                )
            )

            self.filtered_velocity_error_derivatives[index] = filtered

        kd = self.velocity_derivative_gain

        # Only horizontal x/y damping for now.
        return (
            kd * filtered[0],
            kd * filtered[1],
            0.0,
        )


    def _command_aircraft(
        self,
        index,
        now,
        sim_time,
        mode,
        reference,
        reference_kinematics,
        actual_position,
        actual_velocity,
        pose,
        neighbors,
        metric_neighbors,
        reference_fresh,
    ):
        reference_position = self._reference_position(reference)
        reference_velocity = self._kinematic_vector(
            reference_kinematics,
            "velocity",
            self._reference_velocity(reference),
        )
        raw_reference_acceleration = self._kinematic_vector(
            reference_kinematics, "acceleration"
        )
        guidance_velocity, reference_acceleration = (
            limited_acceleration_preview(
                reference_velocity,
                raw_reference_acceleration,
                self.acceleration_preview_time,
                self.maximum_reference_acceleration,
            )
        )
        _, _, formation_error = cooperative_velocity_command(
            reference_position,
            reference_velocity,
            actual_position,
            actual_velocity,
            metric_neighbors,
            0.0,
            0.0,
            1.0,
            self.minimum_speed,
            self.maximum_speed,
        )

        if mode == MODE_FEEDFORWARD:
            velocity_command = guidance_velocity
            tracking_error = math.sqrt(
                sum(
                    (actual - desired) ** 2
                    for actual, desired in zip(actual_position, reference_position)
                )
            )
        else:
            velocity_command, tracking_error, _ = cooperative_velocity_command(
                reference_position,
                guidance_velocity,
                actual_position,
                actual_velocity,
                neighbors,
                (
                    self.position_gain,
                    self.position_gain,
                    self.vertical_position_gain,
                ),
                (
                    self.velocity_gain,
                    self.velocity_gain,
                    self.vertical_velocity_gain,
                ),
                self.formation_gain,
                self.minimum_speed,
                self.maximum_speed,
            )

            # Additional filtered derivative damping.
            #
            # Existing controller:
            #   v_c = v_r - Kp*e_p - Kv*e_v - Kf*e_f
            #
            # Added term:
            #   v_c = v_c - Kd*d(e_v)/dt
            #
            derivative_damping = self._velocity_derivative_damping(
                index,
                sim_time,
                actual_velocity,
                guidance_velocity,
            )

            velocity_command = list(velocity_command)
            velocity_command[0] -= derivative_damping[0]
            velocity_command[1] -= derivative_damping[1]

            # Re-apply the fixed-wing horizontal speed limits.
            horizontal_speed = math.hypot(
                velocity_command[0],
                velocity_command[1],
            )
            if horizontal_speed > 1.0e-9:
                limited_speed = clamp(
                    horizontal_speed,
                    self.minimum_speed,
                    self.maximum_speed,
                )
                scale = limited_speed / horizontal_speed
                velocity_command[0] *= scale
                velocity_command[1] *= scale

            velocity_command = tuple(velocity_command)

        height_error = actual_position[2] - reference_position[2]
        performance_boost_active = (
            mode != MODE_FEEDFORWARD
            and reference_fresh
            and reference["Fault_Flag"] < 0.5
        )
        if performance_boost_active and (
            self.along_track_position_boost > 0.0
            or self.cross_track_position_boost > 0.0
        ):
            reference_horizontal_speed = math.hypot(
                reference_velocity[0], reference_velocity[1]
            )
            if reference_horizontal_speed > 1e-6:
                along_unit = (
                    reference_velocity[0] / reference_horizontal_speed,
                    reference_velocity[1] / reference_horizontal_speed,
                )
                cross_unit = (-along_unit[1], along_unit[0])
                along_error = sum(
                    (actual_position[axis] - reference_position[axis])
                    * along_unit[axis]
                    for axis in range(2)
                )
                cross_error = sum(
                    (actual_position[axis] - reference_position[axis])
                    * cross_unit[axis]
                    for axis in range(2)
                )
                velocity_command = list(velocity_command)
                for axis in range(2):
                    velocity_command[axis] -= (
                        self.along_track_position_boost
                        * along_error
                        * along_unit[axis]
                        + self.cross_track_position_boost
                        * cross_error
                        * cross_unit[axis]
                    )
                horizontal_speed = math.hypot(
                    velocity_command[0], velocity_command[1]
                )
                if horizontal_speed > 1e-9:
                    limited_speed = clamp(
                        horizontal_speed, self.minimum_speed, self.maximum_speed
                    )
                    scale = limited_speed / horizontal_speed
                    velocity_command[0] *= scale
                    velocity_command[1] *= scale
                velocity_command = tuple(velocity_command)
        integral_correction = self._altitude_integral_correction(
            index,
            sim_time,
            height_error,
            mode != MODE_FEEDFORWARD,
        )
        velocity_command = list(velocity_command)
        velocity_command[2] -= integral_correction
        velocity_command = tuple(velocity_command)

        actual_speed, actual_chi, actual_gamma, actual_roll, actual_alpha = (
            self._actual_angles(pose, actual_velocity)
        )
        horizontal_command = math.hypot(
            velocity_command[0], velocity_command[1]
        )
        speed_command = math.sqrt(
            horizontal_command ** 2 + velocity_command[2] ** 2
        )
        angular_rate = self._kinematic_vector(
            reference_kinematics, "angular_rate"
        )
        angular_acceleration = self._kinematic_vector(
            reference_kinematics, "angular_acceleration"
        )
        angular_preview = tuple(
            self.attitude_preview_time * rate
            + 0.5 * self.attitude_preview_time ** 2 * acceleration
            for rate, acceleration in zip(
                angular_rate, angular_acceleration
            )
        )
        chi_command = wrap_angle(
            math.atan2(velocity_command[1], velocity_command[0])
            + self.angular_course_feedforward_gain * angular_preview[2]
        )
        gamma_command = clamp(
            math.atan2(
                velocity_command[2], max(horizontal_command, 1e-6)
            )
            - self.angular_flight_path_feedforward_gain * angular_preview[1],
            -0.35,
            0.35,
        )

        reference_speed = math.sqrt(
            sum(value ** 2 for value in reference_velocity)
        )
        along_track_acceleration = (
            sum(
                velocity * acceleration
                for velocity, acceleration in zip(
                    reference_velocity, reference_acceleration
                )
            )
            / max(reference_speed, 1e-6)
        )
        thrust_nominal = clamp(
            reference["T"]
            + self.thrust_speed_gain * (speed_command - actual_speed)
            + self.acceleration_thrust_gain * along_track_acceleration,
            10.0,
            70.0,
        )
        heading_error = wrap_angle(chi_command - actual_chi)
        if abs(heading_error) < self.heading_deadband:
            heading_error = 0.0
        attitude_bank_preview = reference["mu"] + angular_preview[0]
        acceleration_bank = coordinated_bank_from_acceleration(
            reference_velocity, reference_acceleration
        )
        bank_feedforward = (
            (1.0 - self.acceleration_bank_blend) * attitude_bank_preview
            + self.acceleration_bank_blend * acceleration_bank
        )
        bank_nominal = self._limit_bank_command(
            index,
            bank_feedforward + self.heading_to_bank_gain * heading_error,
            bank_feedforward,
        )
        alpha_nominal = clamp(
            reference["alpha"]
            + self.gamma_to_alpha_gain * (gamma_command - actual_gamma),
            0.01,
            0.30,
        )
        nominal = (
            thrust_nominal,
            alpha_nominal * math.sin(bank_nominal),
            alpha_nominal * math.cos(bank_nominal),
        )

        fault_active = reference["Fault_Flag"] >= 0.5
        rho = self.fault_rho[index]
        bias = self.fault_bias[index]
        if mode == MODE_RESILIENT:
            precompensated = compensate_known_fault(
                nominal, rho, bias, fault_active
            )
        else:
            precompensated = nominal
        applied = apply_actuator_fault(
            precompensated, rho, bias, fault_active
        )

        applied_thrust = clamp(applied[0], 1.0, 80.0)
        applied_alpha = clamp(math.hypot(applied[1], applied[2]), 0.01, 0.35)
        applied_bank = clamp(
            math.atan2(applied[1], applied[2]),
            -self.applied_bank_limit,
            self.applied_bank_limit,
        )
        roll, pitch, yaw = row_to_rpy(
            {
                "chi": chi_command,
                "gamma": gamma_command,
                # Workbook/MATLAB positive bank means an ENU left turn;
                # MAVROS/PX4 positive roll means right-wing-down.  Keeping
                # this conversion at the physical command boundary preserves
                # the documented [T, psi2, psi3] fault-channel convention.
                "mu": guidance_bank_to_px4_roll(applied_bank),
                "alpha": applied_alpha,
                "beta": reference["beta"],
            }
        )
        quaternion = quaternion_from_euler(roll, pitch, yaw)

        target = AttitudeTarget()
        target.header.stamp = now
        target.header.frame_id = "world"
        target.type_mask = (
            AttitudeTarget.IGNORE_ROLL_RATE
            | AttitudeTarget.IGNORE_PITCH_RATE
            | AttitudeTarget.IGNORE_YAW_RATE
        )
        target.orientation.x = quaternion[0]
        target.orientation.y = quaternion[1]
        target.orientation.z = quaternion[2]
        target.orientation.w = quaternion[3]
        reference_thrust = max(abs(reference["T"]), 1.0)
        target.thrust = clamp(
            self.thrust_trim * applied_thrust / reference_thrust,
            self.minimum_thrust,
            self.maximum_thrust,
        )
        self.setpoint_publishers[index].publish(target)

        # Experiment time is independent of a potentially DoS-stale Leader
        # reference.  This keeps telemetry causal and its time axis monotonic
        # while the controller still acts on the information it actually
        # received.
        time_value = float(sim_time)
        self.nominal_publishers[index].publish(
            Float64MultiArray(data=[time_value] + list(nominal))
        )
        self.precompensated_publishers[index].publish(
            Float64MultiArray(data=[time_value] + list(precompensated))
        )
        self.applied_publishers[index].publish(
            Float64MultiArray(data=[time_value] + list(applied))
        )
        self.actual_state_publishers[index].publish(
            Float64MultiArray(
                data=[
                    time_value,
                    actual_position[0],
                    actual_position[1],
                    actual_position[2],
                    actual_speed,
                    actual_chi,
                    actual_gamma,
                    actual_roll,
                    actual_alpha,
                    0.0,
                    tracking_error,
                    formation_error,
                    float(mode),
                ]
            )
        )
        self.kinematics_publishers[index].publish(
            Float64MultiArray(
                data=(
                    [time_value]
                    + list(reference_velocity)
                    + list(reference_acceleration)
                    + list(angular_rate)
                    + list(angular_acceleration)
                )
            )
        )

    def _update(self, _event):
        now = rospy.Time.now()
        with self.lock:
            if not self.replay_active or not self.fixed_wing_ready:
                return
            mode = self.mode
            sim_time = self.sim_time
            references = copy.deepcopy(self.references)
            reference_stamps = list(self.reference_stamps)
            reference_kinematics = copy.deepcopy(self.reference_kinematics)
            poses = [copy.deepcopy(value) for value in self.local_poses]
            velocities = [copy.deepcopy(value) for value in self.local_velocities]
            handoff_references = copy.deepcopy(self.handoff_references)
            handoff_poses = [
                copy.deepcopy(value) for value in self.handoff_poses
            ]
            network_states = copy.deepcopy(self.network_states)
            extended_states = [
                copy.deepcopy(value) for value in self.extended_states
            ]

        if any(
            state.vtol_state != ExtendedState.VTOL_STATE_FW
            for state in extended_states
        ):
            rospy.logerr_throttle(
                1.0,
                "Attitude targets blocked: at least one VTOL is not in fixed-wing state",
            )
            return

        if any(
            value is None
            for value in references + reference_kinematics + poses + velocities
        ):
            rospy.logwarn_throttle(
                2.0, "Controller is waiting for four references and MAVROS states"
            )
            return
        if any(
            value is None
            for value in handoff_references + handoff_poses
        ):
            rospy.logwarn_throttle(
                2.0,
                "Controller is waiting for the atomic Excel/physical handoff snapshot",
            )
            return
        offsets = self._calibrate_offsets(handoff_references, handoff_poses)
        if any(value is None for value in offsets):
            return

        actual_positions = [
            self._world_position(pose, offset)
            for pose, offset in zip(poses, offsets)
        ]
        actual_velocities = [
            self._velocity_tuple(velocity)
            for velocity in velocities
        ]
        reference_freshness = [
            stamp is not None and (now - stamp).to_sec() <= self.link_timeout
            for stamp in reference_stamps
        ]
        guidance_references = [
            self._predict_stale_reference(
                reference, sim_time, fresh, mode
            )
            for reference, fresh in zip(references, reference_freshness)
        ]

        for receiver in range(len(UAV_NAMES)):
            neighbors = self._neighbor_samples(
                receiver,
                now,
                mode,
                guidance_references,
                offsets,
                network_states,
            )
            metric_neighbors = [
                (
                    actual_positions[sender],
                    self._reference_position(guidance_references[sender]),
                    1.0,
                )
                for sender in range(len(UAV_NAMES))
                if sender != receiver
            ]
            self._command_aircraft(
                receiver,
                now,
                sim_time,
                mode,
                guidance_references[receiver],
                reference_kinematics[receiver],
                actual_positions[receiver],
                actual_velocities[receiver],
                poses[receiver],
                neighbors,
                metric_neighbors,
                reference_freshness[receiver],
            )


def main():
    rospy.init_node("resilient_trajectory_controller")
    ResilientTrajectoryController()
    rospy.spin()


if __name__ == "__main__":
    main()
