#!/usr/bin/env python3
"""Online cooperative and fault-tolerant controller for four PX4 VTOLs."""

import copy
import csv
import json
import math
import os
import threading
import time

import yaml
import rospy
import rospkg
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, ExtendedState, State
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, Float64MultiArray, String, UInt8
from tf.transformations import (
    euler_from_quaternion,
    quaternion_from_euler,
    quaternion_matrix,
)

from uav_sim.excel_workbook import COLUMNS, DEFAULT_WORKBOOK, UAV_NAMES, load_workbook
from uav_sim.paper_scenario import (
    fault_profiles,
    parse_controller_mode,
    schedule_state,
    validate_scenario_config,
)
from uav_sim.paper_rftcc.modes import (
    OFF as PAPER_RFTCC_OFF,
    PAPER_GRAPH_ONLY,
    parse_paper_rftcc_mode,
)
from uav_sim.paper_rftcc.core import PaperGraphDiagnosticCore
from uav_sim.paper_rftcc.graph import (
    INCOMING_SOURCES as PAPER_INCOMING_SOURCES,
    LEADER_PINNED as PAPER_LEADER_PINNED,
)
from uav_sim.paper_rftcc.link_weight import (
    DEFAULT_C1 as PAPER_LINK_C1,
    DEFAULT_C2 as PAPER_LINK_C2,
    DEFAULT_P as PAPER_LINK_P,
    DEFAULT_Q as PAPER_LINK_Q,
)
from uav_sim.paper_rftcc.reference import (
    authoritative_follower_row,
    parse_virtual_leader_packet,
)
from uav_sim.resilient_control import (
    FAULT_BIAS,
    FAULT_RHO,
    MODE_COOPERATIVE,
    MODE_FEEDFORWARD,
    MODE_NAMES,
    MODE_RESILIENT,
    MODE_THRUST_IDENTIFICATION,
    apply_actuator_fault,
    clamp,
    compensate_known_fault,
    coordinated_bank_from_acceleration,
    cooperative_velocity_command,
    guidance_bank_to_px4_roll,
    effective_channel_command,
    effective_lateral_to_alpha_bank,
    limit_effective_command,
    limited_acceleration_preview,
    predict_position,
    smooth_deadband,
    wrap_angle,
)
from uav_sim.thrust_identification import (
    scheduled_thrust,
    validate_thrust_identification,
)
from uav_sim.longitudinal_adapter import (
    MODES as SPEED_ACTUATION_MODES,
    identified_inverse,
    legacy_linear,
    refined_identified,
)
from uav_sim.trajectory import (
    SmoothedTrajectoryDifferentiator,
    causal_align_position,
    mission_frame_offset,
    row_to_rpy,
)
LEADER_FORENSIC_MESSAGE_LENGTH = 44
from uav_sim_hil.dt_controller_core import ControllerParameters, DTControllerCore
from uav_sim_hil.attitude_id_excitation import AttitudeIdExcitation
from uav_sim_hil.fault_estimator import fault_estimator_step
from uav_sim_hil.hybrid_fault_observer import HybridFaultObserver
from uav_sim_hil.a0_pr_detector import A0PRModel, A0PRResidualDetector
from uav_sim_hil.bounded_tracking_compensation import (
    BoundedTrackingErrorCompensator,
    disabled_result as disabled_bounded_tracking_result,
)
from uav_sim_hil.position_to_x2 import decompose_correction
from uav_sim_hil.reference_types import FORMATION_OFFSETS, INCOMING_SOURCES
from uav_sim.leader_epoch import LeaderPacketGate, FORMAL_EPOCH, PRETRACK_EPOCH
from uav_sim.r11_state_resampler import (
    TimestampAwareStateResampler,
    TimestampedState,
)
from uav_sim.coherent_state_sync import (
    CoherentStateSynchronizer,
    slerp_quaternion,
)

LEADER_GATED_RECEIVERS = (1, 2)

# State-chain timing is deliberately kept separate from the flight-data CSV
# schema.  Rows are buffered in memory and flushed once at shutdown, so the
# odom callback never performs synchronous disk IO.
STATE_CHAIN_TIMING_COLUMNS = (
    "ros_time", "uav_id", "msg_stamp", "callback_enter_time",
    "callback_exit_time", "snapshot_time", "msg_dt_ms", "callback_dt_ms",
    "callback_latency_ms", "callback_exec_ms", "snapshot_seq",
    "snapshot_generated", "controller_time", "state_age_ms",
    "controller_exec_ms", "new_state", "control_updated",
    "skip_no_new_state", "queue_backlog_estimate",
    # R11-D: state-consumption provenance.  These fields are intentionally
    # appended so earlier timing columns retain their meaning.
    "seq_changed", "snapshot_reused_this_tick", "source_stamp",
    "receive_time", "measurement_age_ms", "cache_age_ms", "valid_state",
    "group_source_skew_ms", "new_mask", "reuse_mask", "valid_mask",
    "hold_reason",
)

R11D_HOLD_REASONS = (
    "NONE", "MISSING_SNAPSHOT", "STALE_MEASUREMENT",
    "SOURCE_SKEW_TOO_LARGE", "INVALID_STATE", "NO_NEW_SEQ",
)
R11D_HOLD_REASON_CODES = {
    reason: index for index, reason in enumerate(R11D_HOLD_REASONS)
}
R11E_INGRESS_COLUMNS = (
    "uav_id", "callback_enter_time", "callback_exit_time",
    "callback_enter_seq", "source_stamp", "receive_time",
    "callback_enter_dt_ms", "source_dt_ms", "callback_exec_ms",
    "snapshot_commit_time", "snapshot_seq", "snapshot_committed",
)
R12_COHERENT_COLUMNS = (
    "group_seq", "generated_time", "t_sync", "pre_sync_skew_ms",
    "post_sync_skew_ms", "sync_age_ms", "alpha_uav1", "alpha_uav2",
    "alpha_uav3", "alpha_uav4",
)
R12_COMPUTE_COLUMNS = (
    "group_seq", "t_sync", "compute_start", "compute_end",
    "compute_exec_ms", "sync_stamp_dt_ms", "wall_compute_dt_ms",
    "pending_overwrite_count",
)
R12_PUBLISH_COLUMNS = (
    "publish_time", "publish_interval_ms", "group_seq",
    "command_compute_age_ms", "command_measurement_age_ms",
    "setpoint_reused",
)
R11_STATE_RESAMPLE_COLUMNS = (
    "ros_time", "experiment_time", "uav_id", "mode",
    "raw_snapshot_seq", "raw_source_stamp", "resampled_source_stamp",
    "raw_state_age_ms", "resampled_state_age_ms", "source_dt_ms",
    "interpolation_alpha", "lower_seq", "upper_seq",
    "used_interpolation", "history_clamped",
    "raw_position_x", "raw_position_y", "raw_position_z",
    "resampled_position_x", "resampled_position_y", "resampled_position_z",
    "raw_velocity_x", "raw_velocity_y", "raw_velocity_z",
    "resampled_velocity_x", "resampled_velocity_y", "resampled_velocity_z",
)
NETWORK_TIMING_COLUMNS = (
    "control_time", "experiment_time", "receiver_id", "sender_id",
    "source_stamp", "source_sequence", "controller_receive_time",
    "measurement_age_ms", "transport_age_ms", "cache_age_ms",
    "new_neighbor_state", "raw_position_x", "raw_position_y",
    "raw_position_z", "aligned_position_x", "aligned_position_y",
    "aligned_position_z", "velocity_x", "velocity_y", "velocity_z",
    "self_source_stamp", "self_neighbor_skew_ms",
    "neighbor_measurement_skew_ms", "formation_error_control",
    "formation_error_atomic", "fake_feedback_error",
)
REFERENCE_TIMING_COLUMNS = (
    "control_time", "experiment_time",
    "ref_source_stamp_uav1", "ref_source_stamp_uav2",
    "ref_source_stamp_uav3", "ref_source_stamp_uav4",
    "ref_sequence_uav1", "ref_sequence_uav2",
    "ref_sequence_uav3", "ref_sequence_uav4",
    "ref_age_ms_uav1", "ref_age_ms_uav2", "ref_age_ms_uav3",
    "ref_age_ms_uav4", "ref_receive_age_ms_uav1",
    "ref_receive_age_ms_uav2", "ref_receive_age_ms_uav3",
    "ref_receive_age_ms_uav4", "reference_skew_ms",
    "reference_sequence_delta", "same_reference_group", "control_updated",
)
FORMATION_TIMING_COLUMNS = (
    "control_time", "experiment_time", "uav_id",
    "formation_error_control", "formation_error_atomic",
    "fake_feedback_error", "control_error_x", "control_error_y",
    "control_error_z", "atomic_error_x", "atomic_error_y",
    "atomic_error_z",
)
CONTROL_EXECUTION_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "controller_dt_ms",
    "control_updated", "command_held",
    "formation_error_control_x", "formation_error_control_y",
    "formation_error_control_z", "formation_error_control_norm",
    "tracking_error_x", "tracking_error_y", "tracking_error_z",
    "tracking_error_norm", "velocity_command_raw_x",
    "velocity_command_raw_y", "velocity_command_raw_z",
    "velocity_command_raw_norm", "velocity_command_x",
    "velocity_command_y", "velocity_command_z", "velocity_command_norm",
    "actual_velocity_x", "actual_velocity_y", "actual_velocity_z",
    "actual_velocity_norm", "actual_speed", "desired_speed", "speed_error",
    "desired_heading_raw", "desired_heading_wrapped", "actual_heading",
    "heading_error_raw", "heading_error_wrapped",
    "heading_error_after_deadband", "bank_actual",
    "bank_command_raw", "bank_command_after_angle_limit",
    "bank_command_after_rate_limit", "bank_angle_limit_active",
    "bank_rate_limit_active", "bank_command_delta_raw",
    "bank_command_delta_limited", "roll_command", "pitch_command",
    "yaw_command", "roll_actual", "pitch_actual", "yaw_actual",
    "roll_tracking_error", "pitch_tracking_error", "p_actual", "q_actual",
    "r_actual", "desired_gamma", "actual_gamma", "alpha_command",
    "alpha_actual", "altitude", "thrust_raw", "thrust_limited",
    "derivative_raw_x", "derivative_raw_y", "derivative_filtered_x",
    "derivative_filtered_y", "derivative_term_x", "derivative_term_y",
    "derivative_dt_ms", "state_age_ms",
)
SETPOINT_TIMING_COLUMNS = (
    "uav_id", "controller_tick_time", "setpoint_publish_time",
    "setpoint_interval_ms", "controller_to_publish_delay_ms",
    "setpoint_sequence", "setpoint_reused", "roll_cmd", "pitch_cmd",
    "yaw_cmd", "thrust_cmd", "controller_dt_ms",
)
R13_CONTROL_CHAIN_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "controller_dt_ms",
    "formation_error_control_norm", "velocity_command_norm",
    "actual_velocity_norm", "desired_heading_wrapped", "actual_heading",
    "bank_command_raw", "bank_command_after_rate_limit", "bank_actual",
    "heading_error_wrapped", "roll_tracking_error", "pitch_tracking_error",
    "speed_error", "derivative_raw_norm", "derivative_filtered_norm",
    "derivative_term_norm", "derivative_dt_ms",
)
R14_VELOCITY_COMMAND_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "controller_dt_ms",
    "reference_position_x", "reference_position_y", "reference_position_z",
    "raw_position_x", "raw_position_y", "raw_position_z",
    "reference_velocity_x", "reference_velocity_y", "reference_velocity_z",
    "raw_velocity_x", "raw_velocity_y", "raw_velocity_z",
    "tracking_error_x", "tracking_error_y", "tracking_error_z",
    "formation_error_x", "formation_error_y", "formation_error_z",
    "velocity_error_x", "velocity_error_y", "velocity_error_z",
    "tracking_term_x", "tracking_term_y", "tracking_term_z",
    "formation_term_x", "formation_term_y", "formation_term_z",
    "velocity_term_x", "velocity_term_y", "velocity_term_z",
    "velocity_command_raw_x", "velocity_command_raw_y", "velocity_command_raw_z",
    "velocity_command_limited_x", "velocity_command_limited_y",
    "velocity_command_limited_z", "desired_heading", "bank_command_raw",
    "bank_command_limited", "bank_actual", "actual_speed", "speed_reference",
    "speed_error", "heading_error", "roll_tracking_error", "pitch_tracking_error",
    "actual_gamma", "desired_gamma", "p_actual", "q_actual", "r_actual",
    "formation_scale", "position_gain", "formation_gain", "velocity_gain",
    "control_updated", "command_held",
)
R15_COMMAND_SLEW_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "controller_dt_ms",
    "formation_error_norm", "formation_error_x", "formation_error_y",
    "formation_error_z", "velocity_command_raw_x",
    "velocity_command_raw_y", "velocity_command_raw_z",
    "velocity_command_out_x", "velocity_command_out_y",
    "velocity_command_out_z", "velocity_command_delta_norm",
    "velocity_command_slew_active", "velocity_command_slew_scale",
    "velocity_command_slew_limit", "desired_heading",
    "bank_command_raw", "bank_command_limited", "bank_actual",
    "actual_speed", "speed_reference", "heading_error",
    "actual_gamma", "desired_gamma", "roll_tracking_error",
    "pitch_tracking_error", "control_updated", "command_held",
)
R16_FORMATION_DEADBAND_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "controller_dt_ms",
    "formation_error_raw_x", "formation_error_raw_y",
    "formation_error_raw_z", "formation_error_effective_x",
    "formation_error_effective_y", "formation_error_effective_z",
    "deadband_active_x", "deadband_active_y", "deadband_scale_x",
    "deadband_scale_y", "formation_error_raw_norm",
    "formation_error_effective_norm", "velocity_command_raw_x",
    "velocity_command_raw_y", "velocity_command_raw_z", "desired_heading",
    "bank_command_raw", "bank_command_limited", "bank_actual",
    "actual_speed", "speed_reference", "heading_error", "actual_gamma",
    "desired_gamma", "control_updated", "command_held",
)
PAPER_REFERENCE_GRAPH_COLUMNS = (
    "time", "uav_id", "leader_x", "leader_y", "leader_h",
    "D_i0_x", "D_i0_y", "D_i0_h", "ref_x", "ref_y", "ref_h",
    "actual_x", "actual_y", "actual_h", "paper_error_x",
    "paper_error_y", "paper_error_h", "eg_neighbor_x", "eg_neighbor_y",
    "eg_neighbor_h", "eg_leader_x", "eg_leader_y", "eg_leader_h",
    "eg_total_x", "eg_total_y", "eg_total_h",
)
PAPER_EDGE_ERROR_COLUMNS = (
    "time", "receiver", "sender", "a_actual", "a_hat", "a_hat_dot",
    "D_ij_x", "D_ij_y", "D_ij_h", "neighbor_actual_x",
    "neighbor_actual_y", "neighbor_actual_h", "neighbor_virtual_x",
    "neighbor_virtual_y", "neighbor_virtual_h", "edge_error_x",
    "edge_error_y", "edge_error_h", "dos_active",
)
PAPER_LINK_WEIGHT_COLUMNS = (
    "time", "receiver", "sender", "a_actual", "a_hat", "ea",
    "a_hat_dot", "p", "q", "c1", "c2",
)
R17_1_SPEED_PROVENANCE_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "V_ref_excel",
    "velocity_command_raw_x", "velocity_command_raw_y", "Vd_raw",
    "velocity_command_limited_x", "velocity_command_limited_y",
    "Vd_limited", "V_actual_ground", "V_air", "V_air_valid",
    "speed_error_to_reference", "speed_error_to_command",
    "command_speed_correction_raw", "command_speed_correction_limited",
    "minimum_speed", "maximum_speed", "speed_clamp_active",
    "minimum_speed_clamp_active", "maximum_speed_clamp_active",
    "tracking_error_x", "tracking_error_y", "tracking_error_norm",
    "paper_tracking_error_x", "paper_tracking_error_y",
    "paper_tracking_error_h", "paper_tracking_error_norm",
    "paper_graph_error_x", "paper_graph_error_y", "paper_graph_error_h",
    "paper_graph_error_norm", "legacy_formation_error_norm",
    "thrust_raw", "thrust_limited", "thrust_applied",
    "thrust_limit_active", "thrust_rate_limit_active",
    "controller_dt_ms", "control_updated", "command_held",
)
R17_2_SPEED_DEMAND_COLUMNS = (
    "mission_time", "ros_time", "uav_id", "V_ref", "V_ref_excel",
    "V_actual", "v_ref_x", "v_ref_y", "v_ref_z",
    "V_after_tracking", "V_after_formation", "V_after_velocity_feedback",
    "V_after_base_clamp", "V_after_derivative_raw", "V_after_derivative",
    "V_after_along_boost", "V_after_cross_boost", "V_before_clamp",
    "V_after_clamp", "V_after_altitude", "V_after_slew",
    "delta_V_tracking", "delta_V_formation", "delta_V_velocity",
    "delta_V_base_clamp", "delta_V_derivative", "delta_V_derivative_clamp",
    "delta_V_along", "delta_V_cross", "delta_V_final_clamp",
    "delta_V_clamp", "delta_V_altitude", "delta_V_slew",
    "tracking_error_x", "tracking_error_y", "tracking_error_z",
    "tracking_term_x", "tracking_term_y", "tracking_term_z",
    "formation_error_x", "formation_error_y", "formation_error_z",
    "formation_term_x", "formation_term_y", "formation_term_z",
    "velocity_error_x", "velocity_error_y", "velocity_error_z",
    "velocity_term_x", "velocity_term_y", "velocity_term_z",
    "derivative_raw_x", "derivative_raw_y", "derivative_raw_z",
    "derivative_filtered_x", "derivative_filtered_y", "derivative_filtered_z",
    "derivative_term_x", "derivative_term_y", "derivative_term_z",
    "derivative_term_norm",
    "along_error", "along_unit_x", "along_unit_y",
    "along_term_x", "along_term_y", "along_term_z",
    "along_term_norm",
    "cross_error", "cross_unit_x", "cross_unit_y",
    "cross_term_x", "cross_term_y", "cross_term_z",
    "cross_term_norm",
    "tracking_term_along", "formation_term_along", "velocity_term_along",
    "tracking_error_along",
    "derivative_term_along", "along_term_along", "cross_term_along",
    "minimum_speed", "maximum_speed", "minimum_speed_clamp_active",
    "maximum_speed_clamp_active", "speed_clamp_active",
    "base_clamp_active", "derivative_clamp_active", "final_clamp_active",
    "reconstructed_command_x", "reconstructed_command_y",
    "reconstructed_command_z", "legacy_command_x", "legacy_command_y",
    "legacy_command_z", "reconstruction_error_norm",
    "altitude_integral_term_z", "slew_effect_norm", "reference_fresh",
)

# R10 formation-error provenance: per-edge forensic decomposition.  Rows are
# buffered in memory and flushed once at shutdown (never from the 50 Hz
# control callback).  The field count is deliberately large; this round only
# records, it never changes the control output.
FORMATION_EDGE_COLUMNS = (
    "control_time", "mission_time", "receiver_id", "sender_id",

    "edge_weight", "edge_active", "active_neighbor_count", "total_weight",

    "self_source_seq", "neighbor_source_seq",
    "self_source_stamp", "neighbor_source_stamp",
    "self_seq_delta", "neighbor_seq_delta",
    "self_stamp_delta_ms", "neighbor_stamp_delta_ms",

    "self_position_raw_x", "self_position_raw_y", "self_position_raw_z",
    "neighbor_position_raw_x", "neighbor_position_raw_y",
    "neighbor_position_raw_z",
    "self_position_aligned_x", "self_position_aligned_y",
    "self_position_aligned_z",
    "neighbor_position_aligned_x", "neighbor_position_aligned_y",
    "neighbor_position_aligned_z",

    "self_alignment_delta_x", "self_alignment_delta_y",
    "self_alignment_delta_z", "self_alignment_delta_norm",
    "neighbor_alignment_delta_x", "neighbor_alignment_delta_y",
    "neighbor_alignment_delta_z", "neighbor_alignment_delta_norm",

    "self_velocity_x", "self_velocity_y", "self_velocity_z",
    "neighbor_velocity_x", "neighbor_velocity_y", "neighbor_velocity_z",
    "relative_velocity_x", "relative_velocity_y", "relative_velocity_z",
    "relative_velocity_norm",

    "self_reference_x", "self_reference_y", "self_reference_z",
    "neighbor_reference_x", "neighbor_reference_y", "neighbor_reference_z",
    "self_reference_sequence", "neighbor_reference_sequence",

    "actual_relative_x", "actual_relative_y", "actual_relative_z",
    "reference_relative_x", "reference_relative_y", "reference_relative_z",

    "edge_error_x", "edge_error_y", "edge_error_z", "edge_error_norm",
    "weighted_edge_error_x", "weighted_edge_error_y", "weighted_edge_error_z",

    "measurement_age_ms", "transport_age_ms", "cache_age_ms",
    "alignment_requested_age_ms", "alignment_used_age_ms",
    "alignment_clamped",
    "link_stale", "predictor_active", "prediction_horizon_ms",
    "new_neighbor_state",

    "self_position_controller_x", "self_position_controller_y",
    "self_position_controller_z",
    "neighbor_position_controller_x", "neighbor_position_controller_y",
    "neighbor_position_controller_z",

    "measured_delta_relative_x", "measured_delta_relative_y",
    "measured_delta_relative_z",
    "predicted_delta_relative_x", "predicted_delta_relative_y",
    "predicted_delta_relative_z",
    "relative_motion_residual_x", "relative_motion_residual_y",
    "relative_motion_residual_z", "relative_motion_residual_norm",
)

# R10 raw MAVROS state continuity: one row per UAV per control tick, used to
# decide whether a raw position jump is physically consistent with velocity.
STATE_CONTINUITY_COLUMNS = (
    "control_time", "mission_time", "uav_id",

    "source_seq", "source_seq_delta", "source_stamp",
    "source_stamp_delta_ms", "state_age_ms",

    "raw_position_x", "raw_position_y", "raw_position_z",
    "aligned_position_x", "aligned_position_y", "aligned_position_z",
    "velocity_x", "velocity_y", "velocity_z",

    "delta_position_x", "delta_position_y", "delta_position_z",
    "expected_delta_x", "expected_delta_y", "expected_delta_z",
    "continuity_residual_x", "continuity_residual_y",
    "continuity_residual_z", "continuity_residual_norm",

    "alignment_requested_age_ms", "alignment_used_age_ms",
    "alignment_clamped",
)

# R10.2 alignment-phase / odd-even tick forensic.  One row per UAV per control
# tick; the four-UAV group signature (seq/stamp/skew/new_mask) is repeated on
# every row so the analyzer can study the all-four gate and the controller/
# source phase relationship without touching the control law.  Diagnostics
# only -- these buffers never feed the controller output.
ALIGNMENT_PHASE_COLUMNS = (
    "control_time", "mission_time",
    "controller_tick_index", "controller_tick_parity",

    "uav_id",

    "snapshot_seq", "snapshot_seq_delta",

    "source_stamp", "source_stamp_delta_ms",

    "snapshot_receive_time",
    "controller_minus_source_ms", "controller_minus_receive_ms",

    "odom_callback_enter_time", "odom_callback_exit_time",
    "callback_latency_ms", "controller_after_callback_ms",

    "raw_position_x", "raw_position_y", "raw_position_z",

    "velocity_x", "velocity_y", "velocity_z",

    "alignment_requested_age_ms", "alignment_used_age_ms",
    "alignment_clamped",

    "alignment_delta_x", "alignment_delta_y", "alignment_delta_z",
    "alignment_delta_norm",

    "controller_position_x", "controller_position_y",
    "controller_position_z",

    "new_state_this_tick", "control_updated", "command_held",

    "global_seq_uav1", "global_seq_uav2",
    "global_seq_uav3", "global_seq_uav4",

    "global_source_stamp_uav1", "global_source_stamp_uav2",
    "global_source_stamp_uav3", "global_source_stamp_uav4",

    "global_source_skew_ms", "new_mask",
)


class AtomicStateSnapshot:
    """Immutable-by-convention pose/velocity sample from one source stamp.

    The controller receives a complete PoseStamped/TwistStamped pair built
    from one MAVROS Odometry message.  The pair is published to the consumer
    by replacing one object under ``state_lock``; no callback can leave a
    partially updated position/velocity state visible to the timer.
    """

    __slots__ = (
        "seq", "stamp", "recv_time", "pose", "velocity", "source",
        "pose_stamp", "velocity_stamp",
    )

    def __init__(self, seq, stamp, recv_time, pose, velocity, source):
        self.seq = int(seq)
        self.stamp = stamp
        self.recv_time = recv_time
        self.pose = pose
        self.velocity = velocity
        self.source = str(source)
        self.pose_stamp = pose.header.stamp
        self.velocity_stamp = velocity.header.stamp


class ResilientTrajectoryController:
    """Use MAVROS feedback to turn the workbook into a causal closed loop."""

    def __init__(self, controlled_uav_ids=None, hil_board_mode=False):
        self.lock = threading.Lock()
        if controlled_uav_ids is None:
            configured_ids = rospy.get_param("~controlled_uav_ids", "0,1,2,3")
            if isinstance(configured_ids, (list, tuple)):
                values = configured_ids
            else:
                values = str(configured_ids).replace(",", " ").split()
            controlled_uav_ids = [int(value) for value in values]
        self.controlled_uav_ids = tuple(sorted(set(controlled_uav_ids)))
        if not self.controlled_uav_ids or any(
            value < 0 or value >= len(UAV_NAMES)
            for value in self.controlled_uav_ids
        ):
            raise ValueError("controlled UAV ids must be a non-empty subset of 0..3")
        self.hil_board_mode = bool(hil_board_mode)
        self.replay_active = False
        self.experiment_active = False
        self.control_authority_active = False
        self.control_authority_activation_time = None
        self.fixed_wing_ready = False
        self.extended_states = [ExtendedState() for _ in UAV_NAMES]
        self.mavros_states = [State() for _ in UAV_NAMES]
        self.body_rates = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.flight_phase = "unknown"
        self.approach_abort = False
        self.mode = parse_controller_mode(
            rospy.get_param("~controller_mode", MODE_RESILIENT)
        )
        self.paper_rftcc_mode = parse_paper_rftcc_mode(
            rospy.get_param("~paper_rftcc_mode", PAPER_RFTCC_OFF)
        )
        if self.paper_rftcc_mode not in (PAPER_RFTCC_OFF, PAPER_GRAPH_ONLY):
            raise RuntimeError(
                "BLOCKED_EQ34_MODEL_PARAMETERS: paper outer/full modes require "
                "validated F1, G1, aerodynamic parameters, neighbor Xa_dot/"
                "Xa_ddot, a_hat_dot and a_hat_ddot"
            )
        self.paper_physical_links = {
            (sender, receiver): True
            for receiver, sources in enumerate(PAPER_INCOMING_SOURCES)
            for sender in sources
        }
        self.paper_leader_links = list(PAPER_LEADER_PINNED)
        self.paper_graph_core = (
            PaperGraphDiagnosticCore()
            if self.paper_rftcc_mode == PAPER_GRAPH_ONLY else None
        )
        if (self.paper_rftcc_mode == PAPER_GRAPH_ONLY
                and len(self.controlled_uav_ids) != len(UAV_NAMES)):
            raise ValueError(
                "PAPER_GRAPH_ONLY currently requires the centralized four-UAV state set"
            )
        self.scenario_name = str(rospy.get_param(
            "/uav_sim/experiment/scenario", "combined")).strip().lower()
        self.sim_time = 0.0
        self.last_paper_graph_errors = [None] * len(UAV_NAMES)
        self.references = [None] * len(UAV_NAMES)
        self.reference_stamps = [None] * len(UAV_NAMES)
        self.reference_kinematics = [None] * len(UAV_NAMES)
        self.formal_row0_kinematics = [None] * len(UAV_NAMES)
        self.reference_rebase_pending = [False] * len(UAV_NAMES)
        self.experiment_start_ros_time = None
        self.reference_epochs = [PRETRACK_EPOCH] * len(UAV_NAMES)
        self.reference_sequences = [-1] * len(UAV_NAMES)
        self.reference_source_timestamps = [None] * len(UAV_NAMES)
        self.reference_receive_timestamps = [None] * len(UAV_NAMES)
        self.reference_pending_groups = {}
        self.virtual_leader_reference = None
        self.virtual_leader_receive_time = None
        self.virtual_leader_pending = {}
        self.leader_packet_gates = {
            index: LeaderPacketGate(timestamp_tolerance=1.0e-6)
            for index in LEADER_GATED_RECEIVERS
        }
        self.leader_packet_drop_counts = {
            index: {reason: 0 for reason in LeaderPacketGate.REASONS}
            for index in LEADER_GATED_RECEIVERS
        }
        self.leader_packet_drop_reasons = []
        self.leader_raw_rows = [None] * len(UAV_NAMES)
        self.leader_est_rows = [None] * len(UAV_NAMES)
        self.leader_forensic_publishers = [None] * len(UAV_NAMES)
        self.last_forensic_speed_command = [None] * len(UAV_NAMES)
        self.last_forensic_speed_time = [None] * len(UAV_NAMES)
        self.forensic_sample_indices = [0] * len(UAV_NAMES)
        excel_path = os.path.abspath(os.path.expanduser(rospy.get_param(
            "~excel_path", os.path.join(
                rospkg.RosPack().get_path("uav_sim"), "data", DEFAULT_WORKBOOK))))
        try:
            workbook = load_workbook(excel_path)
            self.excel_row0 = [copy.deepcopy(workbook[name][0])
                               for name in UAV_NAMES]
        except (OSError, ValueError, KeyError, IndexError):
            self.excel_row0 = [None] * len(UAV_NAMES)
        self.local_poses = [None] * len(UAV_NAMES)
        self.local_velocities = [None] * len(UAV_NAMES)
        self.velocity_receive_stamps = [None] * len(UAV_NAMES)
        self.dt_speed_sample_indices = [0] * len(UAV_NAMES)
        # Frequency synchronization fix: the formal controller consumes one
        # complete state object per UAV.  Position and velocity are never
        # independently read by the control timer in the odom path.
        self.state_lock = threading.Lock()
        self.state_snapshot_source = str(rospy.get_param(
            "~state_snapshot_source", "odom")).strip().lower()
        if self.state_snapshot_source not in ("odom", "pose_velocity_sync"):
            raise ValueError(
                "~state_snapshot_source must be odom or pose_velocity_sync")
        self.state_snapshot_slop = float(rospy.get_param(
            "~state_snapshot_slop", 0.004))
        if self.state_snapshot_slop < 0.0:
            raise ValueError("~state_snapshot_slop cannot be negative")
        self.latest_state_snapshots = [None] * len(UAV_NAMES)
        self.state_snapshot_sequences = [0] * len(UAV_NAMES)
        self.last_used_snapshot_sequences = [-1] * len(UAV_NAMES)
        self.r12_event_driven_coherent_control = bool(rospy.get_param(
            "~r12_event_driven_coherent_control", False))
        self.r12_sync_history_size = int(rospy.get_param(
            "~r12_sync_history_size", 6))
        self.r12_sync_max_wait = float(rospy.get_param(
            "~r12_sync_max_wait", 0.020))
        self.r12_sync_max_bracket = float(rospy.get_param(
            "~r12_sync_max_bracket", 0.020))
        self.r12_publish_rate = float(rospy.get_param(
            "~r12_publish_rate", 50.0))
        if self.r12_sync_history_size < 2:
            raise ValueError("~r12_sync_history_size must be at least two")
        if self.r12_sync_max_wait < 0.0 or self.r12_sync_max_bracket <= 0.0:
            raise ValueError("R12 sync wait/bracket limits must be positive")
        if self.r12_publish_rate <= 0.0:
            raise ValueError("~r12_publish_rate must be positive")
        self.r12_synchronizer = CoherentStateSynchronizer(
            len(UAV_NAMES), self.r12_sync_history_size,
            self.r12_sync_max_wait, self.r12_sync_max_bracket,
            lambda snapshot: snapshot.stamp.to_sec(),
            self._r12_interpolate_snapshot,
        )
        self.r12_pending_lock = threading.Lock()
        self.r12_pending_event = threading.Event()
        self.r12_pending_group = None
        self.r12_pending_overwrite_count = 0
        self.r12_last_processed_group_seq = 0
        self.r12_coherent_rows = []
        self.r12_compute_rows = []
        self.r12_publish_rows = []
        self.r12_last_compute_wall = None
        self.r12_last_compute_sync_stamp = None
        self.r12_last_publish_time = None
        self.r12_last_published_group_seq = 0
        self.last_command_compute_time = None
        self.last_command_sync_stamp = None
        self.last_command_group_seq = 0
        self.r12_staging_targets = None
        # R11-B is deliberately opt-in.  OFF preserves the existing atomic
        # latest-snapshot path byte-for-byte; TIMESTAMP_RESAMPLE is the only
        # new state-consumption mode used by the A/B validation.
        self.r11_state_fix_mode = str(rospy.get_param(
            "~r11_state_fix_mode", "OFF")).strip().upper()
        if self.r11_state_fix_mode not in (
                "OFF", "HIGH_RATE_SOURCE", "TIMESTAMP_RESAMPLE"):
            raise ValueError(
                "~r11_state_fix_mode must be OFF, HIGH_RATE_SOURCE, "
                "or TIMESTAMP_RESAMPLE")
        if self.r11_state_fix_mode == "HIGH_RATE_SOURCE":
            raise ValueError(
                "R11-B HIGH_RATE_SOURCE is unavailable: no high-rate PX4 "
                "ROS local-position topic is exposed in this runtime")
        # R11-D decouples high-rate atomic snapshot ingestion from the fixed
        # 50 Hz control consumer.  The default is deliberately legacy so an
        # existing launch remains byte-for-byte comparable; the A/B fixed arm
        # opts into reuse of a still-fresh complete snapshot.
        self.r11d_state_consumption_mode = str(rospy.get_param(
            "~r11d_state_consumption_mode",
            "LEGACY_FRESH_SEQ_GATE",
        )).strip().upper()
        if self.r11d_state_consumption_mode not in (
                "LEGACY_FRESH_SEQ_GATE", "LATEST_VALID_SNAPSHOT"):
            raise ValueError(
                "~r11d_state_consumption_mode must be "
                "LEGACY_FRESH_SEQ_GATE or LATEST_VALID_SNAPSHOT")
        # R11-E ingress tracing is memory-only during flight.  The complete
        # callback trace is flushed once at shutdown, so it cannot introduce
        # synchronous disk IO into the odometry callback.
        self.r11e_ingress_enabled = bool(rospy.get_param(
            "~r11e_ingress_enabled", False))
        self.r11_state_resample_delay = float(rospy.get_param(
            "~r11_state_resample_delay", 0.009))
        self.r11_state_history_size = int(rospy.get_param(
            "~r11_state_history_size", 4))
        if self.r11_state_resample_delay < 0.0:
            raise ValueError("~r11_state_resample_delay cannot be negative")
        if self.r11_state_history_size < 2:
            raise ValueError("~r11_state_history_size must be at least two")
        self.r11_state_resamplers = [
            TimestampAwareStateResampler(
                history_size=self.r11_state_history_size,
                delay_s=self.r11_state_resample_delay,
            )
            for _ in UAV_NAMES
        ]
        self.r11_state_resample_rows = []
        self.pending_poses = [None] * len(UAV_NAMES)
        self.pending_velocities = [None] * len(UAV_NAMES)
        self.pending_pose_receive_times = [None] * len(UAV_NAMES)
        self.pending_velocity_receive_times = [None] * len(UAV_NAMES)
        self.state_receive_period_samples = [[] for _ in UAV_NAMES]
        self.state_age_samples = [[] for _ in UAV_NAMES]
        self.state_inter_uav_skew_samples = []
        self.state_pose_velocity_skew_samples = [[] for _ in UAV_NAMES]
        self.state_pose_received = [0] * len(UAV_NAMES)
        self.state_velocity_received = [0] * len(UAV_NAMES)
        self.state_matched_pair_count = [0] * len(UAV_NAMES)
        self.state_unmatched_drop_count = [0] * len(UAV_NAMES)
        self.state_duplicate_snapshot_count = [0] * len(UAV_NAMES)
        self.state_timer_cycles = 0
        self.state_control_update_count = [0] * len(UAV_NAMES)
        self.state_skip_count = [0] * len(UAV_NAMES)
        self.state_old_recomputation_count = [0] * len(UAV_NAMES)
        # Lightweight state-chain instrumentation.  These counters and
        # bounded timing samples are diagnostic only; they are not inputs to
        # the controller equations.
        self.timer_callback_count = 0
        self.odom_callback_count = [0] * len(UAV_NAMES)
        self.snapshot_generated_count = [0] * len(UAV_NAMES)
        self.last_odom_callback_enter_ros = [None] * len(UAV_NAMES)
        self.last_odom_callback_exit_ros = [None] * len(UAV_NAMES)
        self.last_odom_callback_source_stamp = [None] * len(UAV_NAMES)
        self.last_odom_callback_seq = [None] * len(UAV_NAMES)
        self.last_odom_msg_dt = [None] * len(UAV_NAMES)
        self.last_odom_callback_dt = [None] * len(UAV_NAMES)
        self.last_odom_callback_latency_ms = [None] * len(UAV_NAMES)
        self.last_odom_callback_exec_ms = [None] * len(UAV_NAMES)
        self.callback_period_samples = [[] for _ in UAV_NAMES]
        self.callback_exec_samples = [[] for _ in UAV_NAMES]
        self.callback_latency_samples = [[] for _ in UAV_NAMES]
        self.r11e_ingress_rows = []
        self.controller_exec_samples = [[] for _ in UAV_NAMES]
        self.controller_total_exec_samples = []
        self.timing_rows = []
        self.network_timing_rows = []
        self.reference_timing_rows = []
        self.formation_timing_rows = []
        self.r9_diagnostics_enabled = bool(rospy.get_param(
            "~r9_diagnostics_enabled", False))
        self.control_execution_rows = []
        self.setpoint_timing_rows = []
        self.r13_control_chain_diagnostics_enabled = bool(rospy.get_param(
            "~r13_control_chain_diagnostics_enabled", False))
        self.r13_control_chain_rows = []
        self.r14_velocity_command_diagnostics_enabled = bool(rospy.get_param(
            "~r14_velocity_command_diagnostics_enabled", False))
        self.r14_velocity_command_rows = []
        self.r15_command_slew_diagnostics_enabled = bool(rospy.get_param(
            "~r15_command_slew_diagnostics_enabled", False))
        self.r15_command_slew_rows = []
        self.r16_formation_deadband_diagnostics_enabled = bool(rospy.get_param(
            "~r16_formation_deadband_diagnostics_enabled", False))
        self.r16_formation_deadband_rows = []
        self.r17_1_speed_provenance_enabled = bool(rospy.get_param(
            "~r17_1_speed_provenance_enabled", False))
        self.r17_1_speed_provenance_rows = []
        self.r17_2_speed_demand_decomposition_enabled = bool(rospy.get_param(
            "~r17_2_speed_demand_decomposition_enabled", False))
        self.r17_2_speed_demand_rows = []
        self.paper_reference_graph_rows = []
        self.paper_edge_error_rows = []
        self.paper_link_weight_rows = []
        self.r9_setpoint_sequences = [0] * len(UAV_NAMES)
        self.r9_last_setpoint_publish_times = [None] * len(UAV_NAMES)
        self.r9_last_control_execution = [None] * len(UAV_NAMES)
        # R10 formation-error provenance diagnostics.  These buffers are
        # in-memory only and share the existing timing-rows lock; disk IO is
        # deferred to _write_timing_csv at shutdown.
        self.r10_diagnostics_enabled = bool(rospy.get_param(
            "~r10_diagnostics_enabled", False))
        self.formation_edge_rows = []
        self.state_continuity_rows = []
        self.r10_previous_self_state = [None] * len(UAV_NAMES)
        self.r10_previous_edge_state = {}
        self.r10_previous_network_source = {}
        # R10.2 alignment-phase / odd-even tick forensic.  Buffers only; the
        # recorded values never enter the control equations.  The tick index
        # is incremented per active controller-timer callback so parity is
        # the controller timer parity, not the snapshot sequence parity.
        self.r10_2_diagnostics_enabled = bool(rospy.get_param(
            "~r10_2_diagnostics_enabled", False))
        self.r10_2_tick_index = 0
        self.alignment_phase_rows = []
        self.r10_2_previous_snapshot = [None] * len(UAV_NAMES)
        self.timing_rows_lock = threading.Lock()
        raw_timing_output_dir = rospy.get_param("~timing_output_dir", "")
        self.timing_output_dir = (
            os.path.abspath(os.path.expanduser(str(raw_timing_output_dir)))
            if raw_timing_output_dir else ""
        )
        self.last_hold_log_ros_time = None
        self.state_snapshot_diagnostic_publishers = [None] * len(UAV_NAMES)
        self.last_control_targets = [None] * len(UAV_NAMES)
        self.state_odom_frame_ids = [None] * len(UAV_NAMES)
        self.state_odom_child_frame_ids = [None] * len(UAV_NAMES)
        self.world_offsets = [None] * len(UAV_NAMES)
        self.handoff_references = [None] * len(UAV_NAMES)
        self.handoff_poses = [None] * len(UAV_NAMES)
        self.network_states = {}
        self.last_used_network_source_keys = {}
        self.network_world_offsets = {}
        self.last_bank_commands = [None] * len(UAV_NAMES)
        self.last_bank_limit_diagnostics = [None] * len(UAV_NAMES)
        self.last_update_monotonic = [None] * len(UAV_NAMES)
        # Frequency synchronization fix: retain a bounded window of measured
        # ROS-time periods for the shared controller timer and every MAVROS
        # pose stream.  This verifies the effective rates and jitter instead
        # of trusting launch parameters alone.
        self.controller_period_samples = []
        self.last_controller_ros_time = None
        self.state_period_samples = [[] for _ in UAV_NAMES]
        self.last_state_source_times = [None] * len(UAV_NAMES)
        self.last_timing_report_ros_time = None
        self.last_timing_report_counts = {
            "timer": 0,
            "odom": [0] * len(UAV_NAMES),
            "snapshot": [0] * len(UAV_NAMES),
            "update": [0] * len(UAV_NAMES),
        }
        self.pretrack_commands = [None] * len(UAV_NAMES)
        self.control_transfer_duration = float(rospy.get_param(
            "/uav_sim/paper/tracking_start/transfer_duration", 1.0))
        raw_identification = rospy.get_param("/uav_sim/thrust_identification", None)
        self.thrust_identification = (
            validate_thrust_identification(raw_identification)
            if raw_identification is not None else None
        )
        self.identification_uav = (
            self.thrust_identification["target_uav_id"] - 1
            if self.thrust_identification is not None else None
        )
        self.identification_heading = None
        self.identification_altitude = None
        self.identification_aborted = False
        self.longitudinal_actuation = rospy.get_param(
            "/uav_sim/longitudinal_actuation", {}
        )
        self.speed_actuation_mode = str(rospy.get_param(
            "~speed_actuation_mode",
            self.longitudinal_actuation.get(
                "speed_actuation_mode", "legacy_linear"
            ),
        )).strip().lower()
        if self.speed_actuation_mode not in SPEED_ACTUATION_MODES:
            raise ValueError("unsupported speed_actuation_mode: %s"
                             % self.speed_actuation_mode)
        inverse_config = self.longitudinal_actuation.get(
            "identified_inverse", {}
        )
        self.identified_inverse_models = inverse_config.get("models", ())
        self.identified_inverse_limits = tuple(inverse_config.get(
            "validated_thrust_limits", (0.329, 0.430)
        ))
        if self.speed_actuation_mode == "identified_inverse":
            if not inverse_config.get("activated", False):
                raise ValueError(
                    "identified_inverse is prepared but not activated"
                )
            if len(self.identified_inverse_models) != len(UAV_NAMES):
                raise ValueError("identified_inverse requires four models")
        refined_config = self.longitudinal_actuation.get(
            "refined_identified", {})
        self.refined_inverse_models = refined_config.get("models", ())
        self.refined_uav_ids = set(int(value) - 1 for value in
                                   refined_config.get("uav_ids", (1, 2, 3, 4)))
        self.last_refined_thrust = [None] * len(UAV_NAMES)
        if self.speed_actuation_mode == "refined_identified":
            if not refined_config.get("activated", False):
                raise ValueError(
                    "refined_identified is prepared but not activated")
            if len(self.refined_inverse_models) != len(UAV_NAMES):
                raise ValueError("refined_identified requires four models")
            if any(value < 0 or value >= len(UAV_NAMES)
                   for value in self.refined_uav_ids):
                raise ValueError("refined_identified uav_ids must be within 1..4")

        self.last_adapter_speeds = [None] * len(UAV_NAMES)
        self.last_adapter_speed_times = [None] * len(UAV_NAMES)
        self.filtered_realized_acceleration = [0.0] * len(UAV_NAMES)

        # State used by the filtered velocity-error derivative.
        self.last_velocity_errors = [None] * len(UAV_NAMES)
        self.filtered_velocity_error_derivatives = [
            (0.0, 0.0, 0.0) for _ in UAV_NAMES
        ]
        self.last_velocity_derivative_diagnostics = [None] * len(UAV_NAMES)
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
                self.fault_rho, self.fault_bias = fault_profiles(
                    scenario_config, self.scenario_name)
                self.scenario_config = scenario_config
            except ValueError as error:
                raise ValueError(
                    "invalid paper fault configuration at %s: %s"
                    % (scenario_config_param, error)
                )
        if not hasattr(self, "scenario_config"):
            self.scenario_config = None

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
        self.formation_deadband_enabled = bool(rospy.get_param(
            "~formation_deadband_enabled", False))
        self.formation_deadband_inner = float(rospy.get_param(
            "~formation_deadband_inner", 0.05))
        self.formation_deadband_outer = float(rospy.get_param(
            "~formation_deadband_outer", 0.10))
        if self.formation_deadband_inner < 0.0 or self.formation_deadband_outer <= self.formation_deadband_inner:
            raise ValueError("formation deadband requires 0 <= inner < outer")
        self.velocity_command_slew_limit = float(rospy.get_param(
            "~velocity_command_slew_limit", 0.0))
        if self.velocity_command_slew_limit < 0.0:
            raise ValueError("velocity_command_slew_limit must be non-negative")
        self.last_velocity_command_slew = [None] * len(UAV_NAMES)
        self.last_velocity_command_slew_time = [None] * len(UAV_NAMES)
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
        attitude_id_config = dict(rospy.get_param("/uav_sim/attitude_id", {}) or {})
        for key, param_name in (
                ("enabled", "~attitude_id_excitation_enabled"),
                ("uav_id", "~attitude_id_uav"),
                ("axis_mode", "~attitude_id_axis_mode"),
                ("scale", "~attitude_id_scale"),
                ("profile", "~attitude_id_profile")):
            if rospy.has_param(param_name):
                attitude_id_config[key] = rospy.get_param(param_name)
        self.attitude_id = AttitudeIdExcitation(
            attitude_id_config,
            dt=1.0 / max(float(rospy.get_param("~update_rate", 50.0)), 1.0),
            roll_limit=self.applied_bank_limit,
            pitch_limit=float(rospy.get_param("~attitude_id_pitch_limit", 0.65)),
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

        # Optional speed-only DT fixed-time integration. The default remains
        # OFF; modes A-D are used exclusively by the nominal speed diagnostic.
        self.dt_speed_test_mode = str(
            rospy.get_param("~dt_speed_test_mode", "OFF")
        ).strip().upper()
        if self.dt_speed_test_mode not in ("OFF", "A", "B", "C", "D", "CAL"):
            raise ValueError("dt_speed_test_mode must be OFF, A, B, C, D, or CAL")
        self.dt_speed_enabled = self.dt_speed_test_mode != "OFF"
        if self.dt_speed_enabled and self.controlled_uav_ids != tuple(range(len(UAV_NAMES))):
            raise ValueError("DT speed diagnostic requires four local controlled UAVs")
        self.dt_speed_reference_derivative_enabled = (
            self.dt_speed_test_mode in ("B", "C", "D", "CAL")
        )
        self.fault_compensation_mode = str(rospy.get_param(
            "~fault_compensation_mode", "off"
        )).strip().lower()
        if self.fault_compensation_mode not in (
                "off", "known", "adaptive", "bounded_tracking",
                "oracle_upper_bound_dev_only"):
            raise ValueError(
                "fault_compensation_mode must be off, known, adaptive, "
                "bounded_tracking, or oracle_upper_bound_dev_only"
            )
        self.oracle_upper_bound_enabled = (
            self.fault_compensation_mode == "oracle_upper_bound_dev_only")
        self.graceful_degradation_uav_index = int(rospy.get_param(
            "~graceful_degradation_uav_id", 0)) - 1
        self.graceful_degradation_lambda = clamp(rospy.get_param(
            "~graceful_degradation_lambda_form", 1.0), 0.0, 1.0)
        if self.graceful_degradation_uav_index not in (-1, 0, 1, 2, 3):
            raise ValueError("graceful_degradation_uav_id must be 0..4")
        if (self.graceful_degradation_uav_index >= 0
                and not self.oracle_upper_bound_enabled):
            raise ValueError(
                "graceful degradation is restricted to the development-only "
                "oracle benchmark"
            )
        self.oracle_lateral_authority_limited = [False] * len(UAV_NAMES)
        self.bounded_tracking_enabled = (
            self.fault_compensation_mode == "bounded_tracking")
        bounded_gain_level = str(rospy.get_param(
            "~bounded_tracking_gain_level", "BASE")).strip().upper()
        bounded_gains = {
            "LOW": (0.20, 0.30, 0.15, 0.20),
            "BASE": (0.30, 0.40, 0.20, 0.30),
            "HIGH": (0.40, 0.55, 0.25, 0.40),
        }
        if bounded_gain_level not in bounded_gains:
            raise ValueError("bounded_tracking_gain_level must be LOW, BASE, or HIGH")
        self.bounded_tracking_gain_level = bounded_gain_level
        k_chi, k_roll, k_gamma, k_pitch = bounded_gains[bounded_gain_level]
        self.bounded_tracking_compensators = [
            BoundedTrackingErrorCompensator(
                k_chi=k_chi, k_roll=k_roll,
                k_gamma=k_gamma, k_pitch=k_pitch,
                roll_bound_deg=float(rospy.get_param(
                    "~bounded_tracking_roll_bound_deg", 1.5)),
                pitch_bound_deg=float(rospy.get_param(
                    "~bounded_tracking_pitch_bound_deg", 0.75)),
                roll_slew_deg_s=float(rospy.get_param(
                    "~bounded_tracking_roll_slew_deg_s", 6.0)),
                pitch_slew_deg_s=float(rospy.get_param(
                    "~bounded_tracking_pitch_slew_deg_s", 3.0)),
                activation_time=float(rospy.get_param(
                    "~bounded_tracking_activation_time", 0.20)),
                recovery_time=float(rospy.get_param(
                    "~bounded_tracking_recovery_time", 0.40)),
            ) for _ in UAV_NAMES
        ]
        # The existing causal hybrid DOB is used only as a detector here.
        # Its input is a measured attitude tracking residual; no scheduled
        # Fault_Flag, rho, or bias enters this path.
        self.bounded_fault_detectors = [
            HybridFaultObserver(
                alpha=float(rospy.get_param(
                    "~bounded_tracking_detector_alpha", 0.35)),
                innovation_limit=float(rospy.get_param(
                    "~bounded_tracking_detector_innovation_limit", 0.50)),
                disturbance_limit=float(rospy.get_param(
                    "~bounded_tracking_detector_disturbance_limit", 0.50)),
                detection_threshold=float(rospy.get_param(
                    "~bounded_tracking_detector_threshold", 4.0)),
                persistence_samples=int(rospy.get_param(
                    "~bounded_tracking_detector_persistence", 3)),
                blend_samples=1,
                exit_threshold_ratio=float(rospy.get_param(
                    "~bounded_tracking_detector_exit_ratio", 0.50)),
            ) for _ in UAV_NAMES
        ]
        detector_sigma = max(float(rospy.get_param(
            "~bounded_tracking_detector_sigma", 0.05)), 1.0e-6)
        for detector in self.bounded_fault_detectors:
            detector.set_nominal_sigma(detector_sigma)
        # The final host-side mainline uses the predefined scenario clock as
        # its only fault-activation signal.  Historical detector modes remain
        # available for archived experiments, but ``off`` is the formal
        # default and never constructs or updates an online detector.
        self.detector_mode = str(rospy.get_param(
            "~detector_mode", "off")).strip().lower()
        if self.detector_mode not in (
                "off", "legacy_attitude_residual", A0PRResidualDetector.MODE):
            raise ValueError("unsupported detector_mode: %s" % self.detector_mode)
        self.a0_pr_detectors = [None] * len(UAV_NAMES)
        if self.detector_mode == "off":
            # Keep the diagnostic schema stable, but do not calculate a
            # detector score, update a residual observer, or expose a
            # detector decision to the control path.
            detector_signal = 0.0
            detector_result = {
                "score": 0.0, "detected": False, "mode": "OFF",
                "d_hat": 0.0, "innovation": 0.0,
                "detection_threshold": 0.0, "exit_threshold": 0.0,
                "persistence": 0.0, "recovered": False, "sigma": 0.0,
            }
        elif self.detector_mode == A0PRResidualDetector.MODE:
            parameter_path = os.path.abspath(os.path.expanduser(rospy.get_param(
                "~a0_detector_params_path",
                "/home/lu/uav_sim_results/PHASE_3_16C2_OFFLINE_20260911/"
                "SELECTED_DETECTOR_PARAMETERS.yaml")))
            with open(parameter_path, encoding="utf-8") as stream:
                detector_parameters = yaml.safe_load(stream) or {}
            per_uav = detector_parameters.get("per_uav", {})
            persistence = int(detector_parameters.get("persistence_samples", 3))
            exit_ratio = float(detector_parameters.get("exit_ratio", 0.50))
            covariance_epsilon = float(detector_parameters.get(
                "covariance_epsilon", 1.0e-12))
            for index in range(len(UAV_NAMES)):
                config = per_uav.get(str(index + 1), {})
                model_path = config.get("model")
                stats_path = config.get("residual_stats")
                model_root = detector_parameters.get("model_root", "")
                stats_root = detector_parameters.get("stats_root", "")
                if "%" in str(model_path):
                    model_path = str(model_path) % (index + 1)
                if not os.path.isabs(str(model_path)):
                    model_path = os.path.join(model_root, str(model_path))
                if "%" in str(stats_path):
                    stats_path = str(stats_path) % (index + 1)
                if not os.path.isabs(str(stats_path)):
                    stats_path = os.path.join(stats_root, str(stats_path))
                model = A0PRModel(model_path, stats_path, covariance_epsilon)
                self.a0_pr_detectors[index] = A0PRResidualDetector(
                    model, float(config["threshold"]), persistence, exit_ratio,
                    v1_gain=float(detector_parameters.get("v1_gain", 0.20)))
            rospy.loginfo(
                "DETECTOR MODE: %s; frozen A0 p/r models loaded from %s",
                self.detector_mode, parameter_path)
        else:
            rospy.loginfo("DETECTOR MODE: %s", self.detector_mode)
        self.bounded_tracking_last_diagnostic = [None] * len(UAV_NAMES)
        adaptive_config = self.longitudinal_actuation.get(
            "adaptive_fault_estimator", {}
        )
        self.adaptive_parameter_source = str(adaptive_config.get(
            "parameter_source", "unconfigured"
        ))
        self.adaptive_filter_alpha = clamp(
            adaptive_config.get("derivative_filter_alpha", 0.85), 0.0, 0.999
        )
        self.adaptive_lambda_bounds = tuple(float(value) for value in
                                             adaptive_config.get(
                                                 "lambda_bounds", (0.2, 1.15)))
        self.adaptive_bias_limit = tuple(float(value) for value in
                                          adaptive_config.get(
                                              "bias_limit", (50.0, 1.5, 1.5)))
        self.adaptive_gamma_lambda = tuple(float(value) for value in
                                            adaptive_config.get(
                                                "Gamma_lambda", (0.15, 0.12, 0.12)))
        self.adaptive_gamma_bias = tuple(float(value) for value in
                                          adaptive_config.get(
                                              "Gamma_bias", (0.08, 0.06, 0.06)))
        self.adaptive_a_nom = tuple(tuple(float(value) for value in row)
                                    for row in adaptive_config.get("a_nom", ()))
        self.adaptive_b_nom = tuple(tuple(float(value) for value in row)
                                    for row in adaptive_config.get("b_nom", ()))
        if self.fault_compensation_mode == "adaptive":
            if (len(self.adaptive_a_nom) != len(UAV_NAMES)
                    or len(self.adaptive_b_nom) != len(UAV_NAMES)
                    or any(len(row) != 3 for row in self.adaptive_a_nom)
                    or any(len(row) != 3 for row in self.adaptive_b_nom)):
                raise ValueError(
                    "adaptive fault estimator requires 4x3 a_nom and b_nom"
                )
            rospy.logwarn(
                "ADAPTIVE FAULT PARAMETER SOURCE: %s; MATLAB PARAMETER PARITY: PENDING",
                self.adaptive_parameter_source,
            )
        self.adaptive_lambda_hat = [(1.0, 1.0, 1.0) for _ in UAV_NAMES]
        self.adaptive_bias_hat = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.adaptive_previous_x2 = [None] * len(UAV_NAMES)
        self.adaptive_previous_time = [None] * len(UAV_NAMES)
        self.adaptive_filtered_x2dot = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.adaptive_previous_input = [None] * len(UAV_NAMES)
        self.adaptive_last_diagnostic = [None] * len(UAV_NAMES)
        self.adaptive_fault_was_active = [False] * len(UAV_NAMES)
        self.dt_thrust_trim_norm = float(rospy.get_param(
            "~dt_thrust_trim_norm", 0.369
        ))
        self.dt_thrust_gain = float(rospy.get_param(
            "~dt_thrust_gain", 0.028
        ))
        self.dt_calibration_step = float(rospy.get_param(
            "~dt_calibration_step", 0.015
        ))
        self.dt_last_reference_speed = [None] * len(UAV_NAMES)
        self.dt_last_reference_time = [None] * len(UAV_NAMES)
        self.dt_reference_speed_derivative = [0.0] * len(UAV_NAMES)
        self.dt_speed_cores = []
        if self.dt_speed_enabled:
            parameters = ControllerParameters.debug_zero_weights()
            parameters.kx2_low = (
                float(rospy.get_param("~kx2_low_v", parameters.kx2_low[0])),
                parameters.kx2_low[1], parameters.kx2_low[2],
            )
            parameters.kx2_high = (
                float(rospy.get_param("~kx2_high_v", parameters.kx2_high[0])),
                parameters.kx2_high[1], parameters.kx2_high[2],
            )
            parameters.position_to_x2_mode = str(rospy.get_param(
                "~position_to_x2_mode", "vector_norm"
            )).strip().lower()
            parameters.speed_command_mode = str(rospy.get_param(
                "~speed_command_mode", "formation_generated"
            )).strip().lower()
            if parameters.speed_command_mode not in (
                    "formation_generated", "reference_only_diagnostic"):
                raise ValueError(
                    "unsupported speed_command_mode: %s"
                    % parameters.speed_command_mode
                )
            parameters.speed_bounds = (self.minimum_speed, self.maximum_speed)
            configured_along_limit = rospy.get_param(
                "~max_along_speed_correction", None
            )
            parameters.max_along_speed_correction = (
                None if configured_along_limit in (None, "", "null")
                else float(configured_along_limit)
            )
            # LSTM is structurally present but exactly zero. Estimator updates
            # are disabled; with lambda=1 and bias=0, u_eff equals u_nom.
            parameters.gamma_lambda = (0.0, 0.0, 0.0)
            parameters.gamma_bias = (0.0, 0.0, 0.0)
            parameters.calibration_valid = True
            self.dt_speed_cores = [
                DTControllerCore(index, parameters)
                for index in range(len(UAV_NAMES))
            ]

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

        self.setpoint_publishers = [None] * len(UAV_NAMES)
        self.nominal_publishers = [None] * len(UAV_NAMES)
        self.precompensated_publishers = [None] * len(UAV_NAMES)
        self.applied_publishers = [None] * len(UAV_NAMES)
        self.actual_state_publishers = [None] * len(UAV_NAMES)
        self.kinematics_publishers = [None] * len(UAV_NAMES)
        self.timing_publishers = [None] * len(UAV_NAMES)
        self.dt_speed_diagnostic_publishers = [None] * len(UAV_NAMES)
        self.formal_command_diagnostic_publishers = [None] * len(UAV_NAMES)
        self.fault_estimator_publishers = [None] * len(UAV_NAMES)
        self.actuator_fault_diagnostic_publishers = [None] * len(UAV_NAMES)
        self.oracle_fault_diagnostic_publishers = [None] * len(UAV_NAMES)
        self.attitude_id_diagnostic_publishers = [None] * len(UAV_NAMES)
        self.bounded_tracking_diagnostic_publishers = [None] * len(UAV_NAMES)

        for index, name in enumerate(UAV_NAMES):
            lower = name.lower()
            controlled = index in self.controlled_uav_ids
            if self.hil_board_mode and controlled:
                pose_topic = "/hil/uav%d/pose" % (index + 1)
                velocity_topic = "/hil/uav%d/velocity" % (index + 1)
                extended_state_topic = "/hil/uav%d/extended_state" % (index + 1)
                reference_topic = "/hil/uav%d/reference" % (index + 1)
                control_topic = "/hil/uav%d/control" % (index + 1)
            else:
                namespace = "/plane_%d/mavros/local_position" % index
                pose_topic = namespace + "/pose"
                velocity_topic = namespace + "/velocity_local"
                odom_topic = namespace + "/odom"
                extended_state_topic = "/plane_%d/mavros/extended_state" % index
                reference_topic = "/%s/state" % lower
                control_topic = "/plane_%d/mavros/setpoint_raw/attitude" % index

            if controlled:
                self.setpoint_publishers[index] = rospy.Publisher(
                    control_topic,
                    AttitudeTarget,
                    queue_size=20,
                )
                self.nominal_publishers[index] = rospy.Publisher(
                    "/%s/control/nominal" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
                self.precompensated_publishers[index] = rospy.Publisher(
                    "/%s/control/precompensated" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
                self.applied_publishers[index] = rospy.Publisher(
                    "/%s/control/applied" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
                self.actual_state_publishers[index] = rospy.Publisher(
                    "/%s/actual_state" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
                self.kinematics_publishers[index] = rospy.Publisher(
                    "/%s/reference_kinematics" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
                self.timing_publishers[index] = rospy.Publisher(
                    "/hil/uav%d/controller_timing" % (index + 1),
                    Float64MultiArray,
                    queue_size=20,
                )
                self.dt_speed_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/dt_speed_diagnostic" % lower,
                    Float64MultiArray,
                    queue_size=20,
                )
                self.formal_command_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/formal_command_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                self.fault_estimator_publishers[index] = rospy.Publisher(
                    "/%s/fault_estimator_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                self.actuator_fault_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/actuator_fault_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                self.oracle_fault_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/oracle_fault_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                self.attitude_id_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/attitude_id_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                self.bounded_tracking_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/bounded_tracking_compensation_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                self.state_snapshot_diagnostic_publishers[index] = rospy.Publisher(
                    "/%s/state_snapshot_diagnostic" % lower,
                    Float64MultiArray, queue_size=20)
                if index in LEADER_GATED_RECEIVERS:
                    self.leader_forensic_publishers[index] = rospy.Publisher(
                        "/%s/leader_t0_diagnostic" % lower,
                        Float64MultiArray, queue_size=20)

            rospy.Subscriber(
                reference_topic,
                Float64MultiArray,
                self._reference_callback,
                callback_args=index,
                queue_size=20,
            )
            if controlled:
                use_odom = (
                    not self.hil_board_mode
                    and self.state_snapshot_source == "odom"
                )
                if use_odom:
                    # Frequency synchronization fix: one Odometry message
                    # carries pose and local velocity under the same header
                    # stamp.  queue_size=1 intentionally keeps only the
                    # newest complete state instead of a backlog.
                    rospy.Subscriber(
                        odom_topic, Odometry, self._odom_callback,
                        callback_args=index, queue_size=1,
                    )
                else:
                    # Explicit fallback for HIL or a MAVROS installation
                    # without local_position/odom.  The two callbacks are
                    # paired by source stamp before a snapshot is published.
                    rospy.Subscriber(
                        pose_topic, PoseStamped, self._pose_callback,
                        callback_args=index, queue_size=1,
                    )
                    rospy.Subscriber(
                        velocity_topic, TwistStamped, self._velocity_callback,
                        callback_args=index, queue_size=1,
                    )
                rospy.Subscriber(
                    extended_state_topic, ExtendedState,
                    self._extended_state_callback,
                    callback_args=index, queue_size=10,
                )
                rospy.Subscriber(
                    "/%s/pretrack_command_diagnostic" % lower,
                    Float64MultiArray, self._pretrack_command_callback,
                    callback_args=index, queue_size=20)
                # MAVROS state and body-rate telemetry are per-aircraft
                # subscriptions.  Keep them in the per-UAV block so every
                # controlled vehicle is observed (rather than accidentally
                # reusing the final loop index from the network setup below).
                rospy.Subscriber(
                    "/plane_%d/mavros/state" % index,
                    State, self._mavros_state_callback,
                    callback_args=index, queue_size=10,
                )
                rospy.Subscriber(
                    "/plane_%d/mavros/imu/data" % index,
                    Imu, self._imu_callback,
                    callback_args=index, queue_size=50,
                )

        for receiver in self.controlled_uav_ids:
            for sender in range(len(UAV_NAMES)):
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
            "/uav_sim/experiment_active", Bool,
            self._experiment_active_callback, queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/group_crossing_time", Float64,
            self._group_crossing_callback, queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/control_authority_active", Bool,
            self._control_authority_callback, queue_size=1,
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
        rospy.Subscriber(
            "/uav_sim/virtual_leader/reference",
            Float64MultiArray,
            self._virtual_leader_callback,
            queue_size=20,
        )
        rospy.Subscriber(
            "/uav_sim/link_status", Float64MultiArray,
            self._paper_link_status_callback, queue_size=1)
        rospy.Subscriber(
            "/uav_sim/leader_link_status", Float64MultiArray,
            self._paper_leader_link_status_callback, queue_size=1)
        rospy.Subscriber(
            "/uav_sim/flight_phase", String,
            self._flight_phase_callback, queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/tracking_start_snapshot", String,
            self._tracking_start_snapshot_callback, queue_size=1,
        )
        status_topic = (
            "/hil/uav%d/controller_status" % (self.controlled_uav_ids[0] + 1)
            if self.hil_board_mode and len(self.controlled_uav_ids) == 1
            else "/uav_sim/controller_status"
        )
        self.status_publisher = rospy.Publisher(
            status_topic, String, queue_size=1, latch=True
        )

        update_rate = float(rospy.get_param("~update_rate", 50.0))
        if update_rate <= 0.0:
            raise ValueError("~update_rate must be positive")
        self.update_rate = update_rate
        self.state_alignment_max_age = float(rospy.get_param(
            "~state_alignment_max_age", 2.5 / update_rate
        ))
        if self.state_alignment_max_age < 0.0:
            raise ValueError("~state_alignment_max_age cannot be negative")
        # Do not let the fixed-rate timer choose an arbitrary phase before
        # MAVROS has delivered a complete four-UAV state set.  With otherwise
        # healthy 50 Hz streams, an unlucky phase can repeatedly fire just
        # before UAV4's frame and make the conservative all-four gate hold an
        # otherwise usable cycle.  A short bootstrap timer arms the real
        # 50 Hz timer immediately after the first complete snapshot.  This is
        # scheduling-only: the configured period and control law are unchanged.
        self.timer = None
        self._control_timer_armed = False
        self._control_timer_arming = False
        self.timer_arm_oneshot = None
        self.timer_bootstrap = None
        self.r12_publish_timer = None
        self.r12_preformal_trigger_timer = None
        self.r12_worker_thread = None
        if self.r12_event_driven_coherent_control:
            self.r12_worker_thread = threading.Thread(
                target=self._r12_compute_worker,
                name="r12_coherent_control_worker",
                daemon=True,
            )
            self.r12_worker_thread.start()
            self.r12_publish_timer = rospy.Timer(
                rospy.Duration(1.0 / self.r12_publish_rate),
                self._r12_publish_latest_commands,
            )
            # The tracking-start controller is frozen and was validated at
            # 50 Hz.  Keep that pre-formal cadence while still consuming only
            # coherent groups; once experiment_active rises, odometry events
            # trigger every subsequent computation directly.
            self.r12_preformal_trigger_timer = rospy.Timer(
                rospy.Duration(1.0 / self.update_rate),
                self._r12_trigger_preformal_compute,
            )
        else:
            self.timer_bootstrap = rospy.Timer(
                rospy.Duration(0.02), self._arm_control_timer
            )
        # Keep the diagnostic summary off the 50 Hz control callback.  The
        # summary computes percentiles and emits log messages; doing that in
        # _update can extend one control tick and create an artificial F6
        # rate drop.  This timer is diagnostics-only and does not alter the
        # controller period or any control-law state.
        self.timing_report_timer = rospy.Timer(
            rospy.Duration(1.0), self._timing_report_callback
        )
        rospy.on_shutdown(self._write_timing_csv)
        self._publish_status()
        rospy.loginfo(
            "Resilient cooperative VTOL controller ready at %.1f Hz in %s "
            "mode for UAV ids %s (hil_board_mode=%s)",
            update_rate,
            MODE_NAMES[self.mode],
            self.controlled_uav_ids,
            self.hil_board_mode,
        )
        rospy.loginfo(
            "Frequency synchronization fix: state source=%s, fallback slop=%.3f s, "
            "formal timer remains %.1f Hz",
            self.state_snapshot_source, self.state_snapshot_slop, self.update_rate,
        )
        rospy.loginfo(
            "R11-B state fix mode=%s (delay=%.3f s, history=%d); "
            "controller rate remains %.1f Hz",
            self.r11_state_fix_mode, self.r11_state_resample_delay,
            self.r11_state_history_size, self.update_rate,
        )
        rospy.loginfo(
            "R11-D state consumption mode=%s; freshness=%.3f s; "
            "group source-skew limit uses same %.3f s validated window",
            self.r11d_state_consumption_mode, self.state_alignment_max_age,
            self.state_alignment_max_age,
        )
        rospy.loginfo("R11-E ingress trace=%s (memory-only until shutdown)",
                      self.r11e_ingress_enabled)
        rospy.loginfo(
            "R12 coherent event-driven control=%s history=%d wait=%.3f s "
            "bracket=%.3f s; independent publish=%.1f Hz",
            self.r12_event_driven_coherent_control,
            self.r12_sync_history_size, self.r12_sync_max_wait,
            self.r12_sync_max_bracket, self.r12_publish_rate,
        )
        rospy.loginfo(
            "Smoothed derivative feed-forward enabled: velocity/acceleration "
            "and roll/pitch/yaw first/second differences"
        )
        if self.dt_speed_enabled:
            rospy.logwarn(
                "DT SPEED TEST %s: nominal speed channel only; LSTM OFF; "
                "effective-channel fault compensation=%s",
                self.dt_speed_test_mode, self.fault_compensation_mode,
            )
        if self.mode == MODE_THRUST_IDENTIFICATION:
            if self.thrust_identification is None:
                raise ValueError("thrust_identification mode requires its configuration")
            rospy.logwarn(
                "THRUST IDENTIFICATION: excitation is limited to UAV%d; "
                "K_T remains frozen at %.3f",
                self.identification_uav + 1, self.dt_thrust_gain,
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

    def _mavros_state_callback(self, message, index):
        with self.lock:
            self.mavros_states[index] = copy.deepcopy(message)

    def _imu_callback(self, message, index):
        angular = message.angular_velocity
        # MAVROS angular velocity is ROS FLU; A0/ID analysis uses aerospace
        # FRD p/q/r, so q and r change sign.
        with self.lock:
            self.body_rates[index] = (
                float(angular.x), -float(angular.y), -float(angular.z))

    def _flight_phase_callback(self, message):
        with self.lock:
            self.flight_phase = str(message.data)

    def _tracking_start_snapshot_callback(self, message):
        try:
            snapshot = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.approach_abort = bool(snapshot.get("approach_abort", False))

    def _active_callback(self, message):
        active = bool(message.data)
        with self.lock:
            if active and not self.replay_active:
                self.world_offsets = [None] * len(UAV_NAMES)
                self.handoff_references = [None] * len(UAV_NAMES)
                self.handoff_poses = [None] * len(UAV_NAMES)
                self.last_bank_commands = [None] * len(UAV_NAMES)
                self.last_bank_limit_diagnostics = [None] * len(UAV_NAMES)
                self.last_velocity_command_slew = [None] * len(UAV_NAMES)
                self.last_velocity_command_slew_time = [None] * len(UAV_NAMES)
                self.last_control_targets = [None] * len(UAV_NAMES)
                self.r9_setpoint_sequences = [0] * len(UAV_NAMES)
                self.r9_last_setpoint_publish_times = [None] * len(UAV_NAMES)
                self.r9_last_control_execution = [None] * len(UAV_NAMES)
                with self.timing_rows_lock:
                    self.control_execution_rows = []
                    self.setpoint_timing_rows = []
                    self.r13_control_chain_rows = []
                    self.r14_velocity_command_rows = []
                    self.r15_command_slew_rows = []
                    self.r16_formation_deadband_rows = []
                    self.paper_reference_graph_rows = []
                    self.paper_edge_error_rows = []
                    self.paper_link_weight_rows = []
                    self.r17_1_speed_provenance_rows = []
                    self.r17_2_speed_demand_rows = []
                if self.paper_rftcc_mode == PAPER_GRAPH_ONLY:
                    self.paper_graph_core = PaperGraphDiagnosticCore()
                self.last_paper_graph_errors = [None] * len(UAV_NAMES)
                if self.r10_diagnostics_enabled:
                    with self.timing_rows_lock:
                        self.formation_edge_rows = []
                        self.state_continuity_rows = []
                    self.r10_previous_self_state = [None] * len(UAV_NAMES)
                    self.r10_previous_edge_state = {}
                    self.r10_previous_network_source = {}
                with self.state_lock:
                    self.last_used_snapshot_sequences = list(
                        self.state_snapshot_sequences)
                    for resampler in self.r11_state_resamplers:
                        resampler.clear()
                    self.r11_state_resample_rows = []
                    self.state_timer_cycles = 0
                    self.state_control_update_count = [0] * len(UAV_NAMES)
                    self.state_skip_count = [0] * len(UAV_NAMES)
                    self.state_old_recomputation_count = [0] * len(UAV_NAMES)
                    self.state_age_samples = [[] for _ in UAV_NAMES]
                    self.state_inter_uav_skew_samples = []
                    self.r12_synchronizer.clear()
                with self.r12_pending_lock:
                    self.r12_pending_group = None
                    self.r12_pending_overwrite_count = 0
                with self.timing_rows_lock:
                    self.r12_coherent_rows = []
                    self.r12_compute_rows = []
                    self.r12_publish_rows = []
                self.r12_last_processed_group_seq = 0
                self.r12_last_compute_wall = None
                self.r12_last_compute_sync_stamp = None
                self.r12_last_publish_time = None
                self.r12_last_published_group_seq = 0
                self.last_command_compute_time = None
                self.last_command_sync_stamp = None
                self.last_command_group_seq = 0
                self.altitude_error_integrals = [0.0] * len(UAV_NAMES)
                self.last_altitude_integral_times = [None] * len(UAV_NAMES)
                self.reference_kinematics = [None] * len(UAV_NAMES)
                self.dt_speed_sample_indices = [0] * len(UAV_NAMES)
                for differentiator in self.reference_differentiators:
                    differentiator.reset()
                # Do not reuse packets cached during an earlier mission.
                # Every neighbor sample in this replay must have traversed
                # the current DoS-gated ROS topic.
                self.network_states.clear()
                self.network_world_offsets.clear()
                self.last_used_network_source_keys.clear()
                self.reference_pending_groups.clear()
                self.virtual_leader_pending.clear()
                for receiver in LEADER_GATED_RECEIVERS:
                    self.references[receiver] = None
                    self.reference_stamps[receiver] = None
            self.replay_active = active
        rospy.loginfo(
            "Resilient controller %s",
            "armed for fixed-wing handoff" if active else "paused",
        )

    def _experiment_active_callback(self, message):
        active = bool(message.data)
        with self.lock:
            if active and not self.experiment_active:
                self.reference_pending_groups.clear()
                self.virtual_leader_pending.clear()
                self.r16_formation_deadband_rows = []
                self.last_velocity_command_slew = [None] * len(UAV_NAMES)
                self.last_velocity_command_slew_time = [None] * len(UAV_NAMES)
                self.dt_last_reference_speed = [None] * len(UAV_NAMES)
                self.dt_last_reference_time = [None] * len(UAV_NAMES)
                self.dt_reference_speed_derivative = [0.0] * len(UAV_NAMES)
                self.dt_speed_sample_indices = [0] * len(UAV_NAMES)
                self._reset_adaptive_fault_estimator()
                # Rebase the kinematic differentiators at the continuous
                # PRETRACK_EXTENSION -> Excel boundary.  Transport through
                # the leader-link emulator can otherwise make the final
                # pretrack sample appear as a one-cycle position jump and
                # create a false velocity/acceleration impulse.
                for index, differentiator in enumerate(
                        self.reference_differentiators):
                    differentiator.reset()
                    self.reference_rebase_pending[index] = True
                    if self.references[index] is not None:
                        self.reference_kinematics[index] = (
                            differentiator.update(self.references[index]))
            self.experiment_active = active
            for index in LEADER_GATED_RECEIVERS:
                self.leader_packet_gates[index].set_active(active)
                if active and self.excel_row0[index] is not None:
                    # Formal t0 initialization is deliberately independent of
                    # the delayed transport queue.  Later epoch-1 packets may
                    # refine this row, but epoch-0 packets can never replace it.
                    self._initialize_formal_leader_locked(index)

    def _reset_adaptive_fault_estimator(self):
        self.adaptive_lambda_hat = [(1.0, 1.0, 1.0) for _ in UAV_NAMES]
        self.adaptive_bias_hat = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.adaptive_previous_x2 = [None] * len(UAV_NAMES)
        self.adaptive_previous_time = [None] * len(UAV_NAMES)
        self.adaptive_filtered_x2dot = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.adaptive_previous_input = [None] * len(UAV_NAMES)
        self.adaptive_last_diagnostic = [None] * len(UAV_NAMES)
        self.adaptive_fault_was_active = [False] * len(UAV_NAMES)
        for compensator in self.bounded_tracking_compensators:
            compensator.reset()
        for detector in self.bounded_fault_detectors:
            detector.reset()
        self.bounded_tracking_last_diagnostic = [None] * len(UAV_NAMES)

    def _fault_label_active(self, index, sim_time, reference):
        """Return the scenario label used only by the software plant model.

        The exact-source scenario must not inherit the stale four-window
        Fault_Flag values stored in the unchanged workbook.  For all legacy
        scenarios the workbook label remains the historical source.
        """
        if (self.scenario_name in (
                "actuator_fault_source_exact",
                "actuator_fault_recoverable_demo")
                and self.scenario_config is not None):
            state = schedule_state(
                self.scenario_config, self.scenario_name, float(sim_time))
            return bool(state["fault_flags"][index])
        return bool(float(reference.get("Fault_Flag", 0.0)) >= 0.5)

    def _adaptive_fault_compensation(self, index, sim_time, nominal,
                                     actual_x2, fault_active):
        """Run the MATLAB-form gain/bias estimator without fault truth input."""
        # Isolate a local actuator estimator from ordinary tracking and graph
        # transients.  The event flag is a detector/label, not parameter truth:
        # rho and bias are still inferred only from measured X2 derivatives.
        if fault_active and not self.adaptive_fault_was_active[index]:
            self.adaptive_lambda_hat[index] = (1.0, 1.0, 1.0)
            self.adaptive_bias_hat[index] = (0.0, 0.0, 0.0)
        self.adaptive_fault_was_active[index] = bool(fault_active)
        now_value = float(sim_time)
        previous_x2 = self.adaptive_previous_x2[index]
        previous_time = self.adaptive_previous_time[index]
        filtered = self.adaptive_filtered_x2dot[index]
        estimator_input = self.adaptive_previous_input[index]
        ueff_meas = (0.0, 0.0, 0.0)
        residual = (0.0, 0.0, 0.0)
        if previous_x2 is not None and previous_time is not None:
            dt = now_value - previous_time
            if 1.0e-4 < dt <= 0.25:
                raw = (
                    (float(actual_x2[0]) - previous_x2[0]) / dt,
                    wrap_angle(float(actual_x2[1]) - previous_x2[1]) / dt,
                    wrap_angle(float(actual_x2[2]) - previous_x2[2]) / dt,
                )
                alpha = self.adaptive_filter_alpha
                filtered = tuple(
                    alpha * old + (1.0 - alpha) * value
                    for old, value in zip(filtered, raw)
                )
                if estimator_input is not None and fault_active:
                    next_lambda, next_bias, ueff_meas, residual = (
                        fault_estimator_step(
                            self.adaptive_lambda_hat[index],
                            self.adaptive_bias_hat[index],
                            estimator_input,
                            filtered,
                            self.adaptive_a_nom[index],
                            self.adaptive_b_nom[index],
                            dt,
                            self.adaptive_lambda_bounds,
                            self.adaptive_bias_limit,
                            self.adaptive_gamma_lambda,
                            self.adaptive_gamma_bias,
                        )
                    )
                    self.adaptive_lambda_hat[index] = next_lambda
                    self.adaptive_bias_hat[index] = next_bias
        self.adaptive_previous_x2[index] = tuple(float(value)
                                                  for value in actual_x2)
        self.adaptive_previous_time[index] = now_value
        self.adaptive_filtered_x2dot[index] = filtered

        estimates_lambda = self.adaptive_lambda_hat[index]
        estimates_bias = self.adaptive_bias_hat[index]
        if fault_active:
            compensated = tuple(
                (float(command) - bias)
                / max(lam, self.adaptive_lambda_bounds[0])
                for command, lam, bias in zip(
                    nominal, estimates_lambda, estimates_bias)
            )
        else:
            compensated = tuple(float(value) for value in nominal)
        # The regressor is the command entering the unknown fault block, not
        # the nominal demand and never the configured true rho/bias.
        self.adaptive_previous_input[index] = compensated
        self.adaptive_last_diagnostic[index] = (
            estimates_lambda, estimates_bias, ueff_meas, residual, filtered
        )
        return compensated

    def _control_authority_callback(self, message):
        active = bool(message.data)
        now = rospy.Time.now().to_sec()
        with self.lock:
            if active and not self.control_authority_active:
                self.control_authority_activation_time = now
                self.world_offsets = [None] * len(UAV_NAMES)
                self.handoff_references = [None] * len(UAV_NAMES)
                self.handoff_poses = [copy.deepcopy(pose) for pose in self.local_poses]
                self.last_bank_commands = [None] * len(UAV_NAMES)
                self.last_bank_limit_diagnostics = [None] * len(UAV_NAMES)
                self.last_velocity_command_slew = [None] * len(UAV_NAMES)
                self.last_velocity_command_slew_time = [None] * len(UAV_NAMES)
                self.r9_setpoint_sequences = [0] * len(UAV_NAMES)
                self.r9_last_setpoint_publish_times = [None] * len(UAV_NAMES)
                self.r9_last_control_execution = [None] * len(UAV_NAMES)
                self.altitude_error_integrals = [0.0] * len(UAV_NAMES)
                self.last_altitude_integral_times = [None] * len(UAV_NAMES)
                with self.timing_rows_lock:
                    self.r16_formation_deadband_rows = []
                self.reference_kinematics = [None] * len(UAV_NAMES)
                for differentiator in self.reference_differentiators:
                    differentiator.reset()
            self.control_authority_active = active
        rospy.loginfo("CONTROL AUTHORITY %s at %.6f",
                      "ACTIVE" if active else "INACTIVE", now)

    def _group_crossing_callback(self, message):
        value = float(message.data)
        if value < 0.0:
            return
        with self.lock:
            self.experiment_start_ros_time = value
            for index in LEADER_GATED_RECEIVERS:
                self.leader_packet_gates[index].set_start_time(value)
                # Crossing is the formal boundary, even if the latched
                # EXPERIMENT_ACTIVE topic reaches this process a few
                # milliseconds later.  Replace any already accepted pretrack
                # cache immediately so a timer callback cannot publish it
                # after t0.  Delayed epoch-0 packets remain available only for
                # drop diagnostics through the packet gate.
                if self.excel_row0[index] is not None:
                    self._initialize_formal_leader_locked(index)

    def _initialize_formal_leader_locked(self, index):
        """Hard-initialize one leader receiver at the Excel row-0 boundary.

        Caller must hold ``self.lock``.  Keeping a cached row-0 kinematic
        state lets the timer callback repair a snapshot taken concurrently
        with the crossing callback without differentiating across pretrack.
        """
        row = copy.deepcopy(self.excel_row0[index])
        self.references[index] = row
        self.reference_epochs[index] = FORMAL_EPOCH
        self.reference_sequences[index] = -1
        crossing = self.experiment_start_ros_time
        self.reference_source_timestamps[index] = (
            crossing if crossing is not None else rospy.Time.now().to_sec()
        )
        self.reference_receive_timestamps[index] = rospy.Time.now()
        self.reference_rebase_pending[index] = False
        differentiator = self.reference_differentiators[index]
        differentiator.reset()
        self.formal_row0_kinematics[index] = copy.deepcopy(
            differentiator.update(row))
        self.reference_kinematics[index] = copy.deepcopy(
            self.formal_row0_kinematics[index])

    def _pretrack_command_callback(self, message, index):
        if len(message.data) != 8:
            return
        with self.lock:
            self.pretrack_commands[index] = tuple(float(value) for value in message.data)

    def _fixed_wing_ready_callback(self, message):
        ready = bool(message.data)
        with self.lock:
            self.fixed_wing_ready = ready
            if ready and not self.control_authority_active:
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
        expected_lengths = (len(COLUMNS), len(COLUMNS) + 3)
        if len(message.data) not in expected_lengths:
            rospy.logwarn_throttle(
                2.0,
                "%s reference has %d values; expected %d",
                UAV_NAMES[index],
                len(message.data),
                len(COLUMNS),
            )
            return
        values = [float(value) for value in message.data]
        row = {name: value for name, value in zip(COLUMNS, values)}
        packet_epoch = PRETRACK_EPOCH
        packet_sequence = -1
        packet_source_timestamp = rospy.Time.now().to_sec()
        if len(values) == len(COLUMNS) + 3:
            packet_epoch = int(round(values[len(COLUMNS)]))
            packet_sequence = int(round(values[len(COLUMNS) + 1]))
            packet_source_timestamp = values[len(COLUMNS) + 2]
        received_at = rospy.Time.now()
        with self.lock:
            if index in LEADER_GATED_RECEIVERS:
                gate = self.leader_packet_gates[index]
                accepted, reason = gate.validate(
                    packet_epoch, packet_source_timestamp, packet_sequence)
                if not accepted:
                    gate.record_drop(reason)
                    self.leader_packet_drop_counts[index][reason] += 1
                    self.leader_packet_drop_reasons.append({
                        "uav_id": index + 1, "reason": reason,
                        "receive_timestamp": received_at.to_sec(),
                        "source_timestamp": packet_source_timestamp,
                        "sequence": packet_sequence,
                        "epoch": packet_epoch,
                    })
                    self.leader_packet_drop_reasons = \
                        self.leader_packet_drop_reasons[-200:]
                    rospy.logwarn_throttle(
                        1.0,
                        "UAV%d leader packet dropped: %s (epoch=%d seq=%d)",
                        index + 1, reason, packet_epoch, packet_sequence)
                    return
            packet = {
                "row": row,
                "epoch": packet_epoch,
                "sequence": packet_sequence,
                "source_timestamp": packet_source_timestamp,
                "received_at": received_at,
            }
            # In the nominal formal run all links are healthy, so commit one
            # four-UAV reference group atomically.  DoS scenarios deliberately
            # keep their per-receiver stale/packet-loss semantics unchanged.
            group_nominal = bool(
                self.scenario_name == "nominal"
                and packet_epoch == FORMAL_EPOCH
                and packet_sequence >= 0
            )
            if group_nominal:
                group = self.reference_pending_groups.setdefault(
                    packet_sequence, {})
                group[index] = packet
                if len(group) == len(UAV_NAMES):
                    source_stamps = [
                        float(group[uav]["source_timestamp"])
                        for uav in range(len(UAV_NAMES))
                    ]
                    if max(source_stamps) - min(source_stamps) > 1.0e-6:
                        rospy.logwarn_throttle(
                            1.0,
                            "Reference group %d has inconsistent source stamps",
                            packet_sequence,
                        )
                    for uav in range(len(UAV_NAMES)):
                        self._commit_reference_locked(uav, group[uav])
                    self._promote_virtual_leader_locked(
                        packet_source_timestamp, packet_epoch)
                    self.reference_pending_groups = {
                        sequence: pending
                        for sequence, pending in self.reference_pending_groups.items()
                        if sequence > packet_sequence
                    }
                elif len(self.reference_pending_groups) > 8:
                    oldest = sorted(self.reference_pending_groups)[:-8]
                    for sequence in oldest:
                        self.reference_pending_groups.pop(sequence, None)
                return
            self._commit_reference_locked(index, packet)

    def _virtual_leader_callback(self, message):
        try:
            packet = parse_virtual_leader_packet(message.data)
        except ValueError as error:
            rospy.logwarn_throttle(
                2.0, "Rejected virtual leader packet: %s", error)
            return
        with self.lock:
            self.virtual_leader_pending[packet["source_stamp"]] = packet
            # PRETRACK has no formal four-row atomic group. Formal nominal
            # packets are promoted only when their matching group commits.
            if packet["epoch"] == PRETRACK_EPOCH:
                self._promote_virtual_leader_locked(
                    packet["source_stamp"], packet["epoch"])
            elif all(
                    stamp is not None
                    and abs(float(stamp) - packet["source_stamp"]) <= 1.0e-6
                    and epoch == packet["epoch"]
                    for stamp, epoch in zip(
                        self.reference_source_timestamps,
                        self.reference_epochs)):
                self._promote_virtual_leader_locked(
                    packet["source_stamp"], packet["epoch"])

    def _promote_virtual_leader_locked(self, source_stamp, epoch):
        matches = [
            (stamp, packet)
            for stamp, packet in self.virtual_leader_pending.items()
            if abs(float(stamp) - float(source_stamp)) <= 1.0e-6
            and packet["epoch"] == int(epoch)
        ]
        if not matches:
            return
        _stamp, packet = max(matches, key=lambda item: item[1]["sequence"])
        current = self.virtual_leader_reference
        if current is not None:
            older_epoch = packet["epoch"] < current["epoch"]
            nonmonotonic = (
                packet["epoch"] == current["epoch"]
                and packet["sequence"] <= current["sequence"]
            )
            if older_epoch or nonmonotonic:
                return
        self.virtual_leader_reference = packet
        self.virtual_leader_receive_time = rospy.Time.now()
        self.virtual_leader_pending = {
            stamp: pending
            for stamp, pending in self.virtual_leader_pending.items()
            if pending["sequence"] > packet["sequence"]
        }

    def _paper_link_status_callback(self, message):
        if len(message.data) != len(UAV_NAMES) ** 2:
            rospy.logwarn_throttle(2.0, "paper link-status packet must have 16 values")
            return
        matrix = [bool(float(value) >= 0.5) for value in message.data]
        with self.lock:
            self.paper_physical_links = {
                (sender, receiver): matrix[sender * len(UAV_NAMES) + receiver]
                for receiver, sources in enumerate(PAPER_INCOMING_SOURCES)
                for sender in sources
            }

    def _paper_leader_link_status_callback(self, message):
        if len(message.data) != len(UAV_NAMES):
            rospy.logwarn_throttle(2.0, "paper leader-link packet must have 4 values")
            return
        with self.lock:
            self.paper_leader_links = [
                bool(float(value) >= 0.5) for value in message.data
            ]

    def _commit_reference_locked(self, index, packet):
        """Commit one parsed reference packet; caller holds ``self.lock``."""
        row = copy.deepcopy(packet["row"])
        received_at = packet["received_at"]
        self.references[index] = row
        self.reference_stamps[index] = received_at
        self.reference_epochs[index] = int(packet["epoch"])
        self.reference_sequences[index] = int(packet["sequence"])
        self.reference_source_timestamps[index] = float(
            packet["source_timestamp"])
        self.reference_receive_timestamps[index] = received_at
        if index in LEADER_GATED_RECEIVERS:
            self.leader_raw_rows[index] = copy.deepcopy(row)
            self.leader_est_rows[index] = copy.deepcopy(row)
        if self.replay_active and self.handoff_references[index] is None:
            self.handoff_references[index] = copy.deepcopy(row)
        if self.control_authority_active:
            if self.experiment_active and self.reference_rebase_pending[index]:
                differentiator = self.reference_differentiators[index]
                differentiator.reset()
                self.reference_rebase_pending[index] = False
            self.reference_kinematics[index] = (
                self.reference_differentiators[index].update(row)
            )

    def _store_state_snapshot_locked(
            self, index, pose, velocity, source, receive_time):
        """Atomically replace one UAV's complete state snapshot.

        ``state_lock`` must be held by the caller.  The old independent pose
        and velocity caches are retained only for the pre-existing handoff and
        diagnostics paths; the formal control timer copies this snapshot.
        """
        stamp = pose.header.stamp
        source_time = stamp.to_sec()
        if source_time <= 0.0:
            stamp = receive_time
            pose.header.stamp = stamp
            velocity.header.stamp = stamp
            source_time = stamp.to_sec()
        previous = self.last_state_source_times[index]
        if source_time > 0.0 and previous is not None and source_time > previous:
            samples = self.state_period_samples[index]
            samples.append(source_time - previous)
            del samples[:-250]
        if source_time > 0.0:
            self.last_state_source_times[index] = source_time
        previous_receive = self.state_receive_period_samples[index][-1][1] \
            if self.state_receive_period_samples[index] else None
        if previous_receive is not None and receive_time.to_sec() > previous_receive:
            samples = self.state_receive_period_samples[index]
            samples.append((source_time, receive_time.to_sec()))
            del samples[:-250]
        elif not self.state_receive_period_samples[index]:
            self.state_receive_period_samples[index].append(
                (source_time, receive_time.to_sec()))
        self.state_snapshot_sequences[index] += 1
        self.snapshot_generated_count[index] += 1
        snapshot = AtomicStateSnapshot(
            self.state_snapshot_sequences[index], stamp, receive_time,
            pose, velocity, source,
        )
        self.latest_state_snapshots[index] = snapshot
        # Keep the legacy snapshot path alive even if a simulator startup
        # packet contains a transient non-finite field.  Such a packet is
        # not eligible for R11 interpolation, but it must not terminate the
        # odometry callback thread or change OFF-mode behavior.
        try:
            self.r11_state_resamplers[index].push(TimestampedState(
                stamp=source_time,
                position=(
                    float(pose.pose.position.x),
                    float(pose.pose.position.y),
                    float(pose.pose.position.z),
                ),
                velocity=(
                    float(velocity.twist.linear.x),
                    float(velocity.twist.linear.y),
                    float(velocity.twist.linear.z),
                ),
                quaternion=(
                    float(pose.pose.orientation.x),
                    float(pose.pose.orientation.y),
                    float(pose.pose.orientation.z),
                    float(pose.pose.orientation.w),
                ),
                seq=snapshot.seq,
                receive_time=receive_time.to_sec(),
            ))
        except (TypeError, ValueError):
            pass
        self.local_poses[index] = pose
        self.local_velocities[index] = velocity
        self.velocity_receive_stamps[index] = receive_time

    def _r11_resampled_snapshot(self, index, raw_snapshot):
        """Return a causal first-order state sample for R11-B.

        The interpolation operates on complete pose/twist samples with the
        same source timestamp.  It is intentionally outside the controller
        equations and is bypassed entirely when ``r11_state_fix_mode=OFF``.
        """
        if (raw_snapshot is None
                or self.r11_state_fix_mode != "TIMESTAMP_RESAMPLE"):
            return raw_snapshot, None
        sampled = self.r11_state_resamplers[index].sample()
        if sampled is None:
            return raw_snapshot, None
        state = sampled.state
        pose = copy.deepcopy(raw_snapshot.pose)
        velocity = copy.deepcopy(raw_snapshot.velocity)
        stamp = rospy.Time.from_sec(float(state.stamp))
        pose.header.stamp = stamp
        velocity.header.stamp = stamp
        pose.pose.position.x = float(state.position[0])
        pose.pose.position.y = float(state.position[1])
        pose.pose.position.z = float(state.position[2])
        pose.pose.orientation.x = float(state.quaternion[0])
        pose.pose.orientation.y = float(state.quaternion[1])
        pose.pose.orientation.z = float(state.quaternion[2])
        pose.pose.orientation.w = float(state.quaternion[3])
        velocity.twist.linear.x = float(state.velocity[0])
        velocity.twist.linear.y = float(state.velocity[1])
        velocity.twist.linear.z = float(state.velocity[2])
        return AtomicStateSnapshot(
            raw_snapshot.seq, stamp,
            raw_snapshot.recv_time, pose, velocity,
            "timestamp_resample",
        ), sampled

    @staticmethod
    def _r12_interpolate_snapshot(left, right, alpha, t_sync):
        """Interpolate one complete atomic state onto the causal group stamp."""
        pose = copy.deepcopy(left.pose)
        velocity = copy.deepcopy(left.velocity)
        stamp = rospy.Time.from_sec(float(t_sync))
        pose.header.stamp = stamp
        velocity.header.stamp = stamp
        for field in ("x", "y", "z"):
            left_value = float(getattr(left.pose.pose.position, field))
            right_value = float(getattr(right.pose.pose.position, field))
            setattr(pose.pose.position, field,
                    left_value + float(alpha) * (right_value - left_value))
            left_value = float(getattr(left.velocity.twist.linear, field))
            right_value = float(getattr(right.velocity.twist.linear, field))
            setattr(velocity.twist.linear, field,
                    left_value + float(alpha) * (right_value - left_value))
            left_value = float(getattr(left.velocity.twist.angular, field))
            right_value = float(getattr(right.velocity.twist.angular, field))
            setattr(velocity.twist.angular, field,
                    left_value + float(alpha) * (right_value - left_value))
        quaternion = slerp_quaternion(
            (left.pose.pose.orientation.x, left.pose.pose.orientation.y,
             left.pose.pose.orientation.z, left.pose.pose.orientation.w),
            (right.pose.pose.orientation.x, right.pose.pose.orientation.y,
             right.pose.pose.orientation.z, right.pose.pose.orientation.w),
            alpha,
        )
        pose.pose.orientation.x = quaternion[0]
        pose.pose.orientation.y = quaternion[1]
        pose.pose.orientation.z = quaternion[2]
        pose.pose.orientation.w = quaternion[3]
        receive_time = max(left.recv_time, right.recv_time,
                           key=lambda value: value.to_sec())
        return AtomicStateSnapshot(
            max(left.seq, right.seq), stamp, receive_time, pose, velocity,
            "r12_coherent_interpolation",
        )

    def _r12_offer_group(self, group):
        if group is None or not self.r12_event_driven_coherent_control:
            return
        row = [
            group.seq, group.generated_time, group.t_sync,
            1000.0 * group.pre_sync_skew,
            1000.0 * group.post_sync_skew,
            1000.0 * max(0.0, group.generated_time - group.t_sync),
        ] + list(group.alphas)
        with self.timing_rows_lock:
            self.r12_coherent_rows.append(row)
            del self.r12_coherent_rows[:-100000]
        with self.r12_pending_lock:
            if self.r12_pending_group is not None:
                self.r12_pending_overwrite_count += 1
            self.r12_pending_group = group
        if self.experiment_active:
            self.r12_pending_event.set()

    def _r12_trigger_preformal_compute(self, _event):
        """Preserve the frozen 50 Hz tracking-start cadence before formal t0."""
        if not self.r12_event_driven_coherent_control or self.experiment_active:
            return
        with self.r12_pending_lock:
            ready = self.r12_pending_group is not None
        if ready:
            self.r12_pending_event.set()

    def _odom_callback(self, message, index):
        """Build one atomic state from MAVROS local_position/odom."""
        callback_started = time.perf_counter()
        receive_time = rospy.Time.now()
        callback_enter = receive_time.to_sec()
        source_time = message.header.stamp.to_sec()
        message_seq = int(getattr(message.header, "seq", -1))
        previous_source = self.last_odom_callback_source_stamp[index]
        previous_enter = self.last_odom_callback_enter_ros[index]
        msg_dt = (source_time - previous_source
                  if previous_source is not None and source_time > previous_source
                  else None)
        callback_dt = (callback_enter - previous_enter
                       if previous_enter is not None and callback_enter > previous_enter
                       else None)
        self.odom_callback_count[index] += 1
        self.last_odom_callback_source_stamp[index] = source_time
        self.last_odom_callback_seq[index] = message_seq
        self.last_odom_callback_enter_ros[index] = callback_enter
        self.last_odom_msg_dt[index] = msg_dt
        self.last_odom_callback_dt[index] = callback_dt
        if callback_dt is not None:
            self.callback_period_samples[index].append(callback_dt)
            del self.callback_period_samples[index][:-5000]
        if source_time > 0.0:
            latency_ms = 1000.0 * (callback_enter - source_time)
            self.last_odom_callback_latency_ms[index] = latency_ms
            self.callback_latency_samples[index].append(latency_ms / 1000.0)
            del self.callback_latency_samples[index][:-5000]
        if self.state_odom_frame_ids[index] is None:
            self.state_odom_frame_ids[index] = str(message.header.frame_id)
            self.state_odom_child_frame_ids[index] = str(message.child_frame_id)
            rospy.loginfo(
                "Frequency synchronization fix: UAV%d odom frame=%s child_frame=%s; "
                "twist rotated child->local ENU",
                index + 1, message.header.frame_id, message.child_frame_id,
            )
        pose = PoseStamped()
        pose.header = copy.deepcopy(message.header)
        pose.pose = copy.deepcopy(message.pose.pose)
        velocity = TwistStamped()
        velocity.header = copy.deepcopy(message.header)
        velocity.twist = copy.deepcopy(message.twist.twist)
        # Frequency synchronization fix: MAVROS local_position/velocity_local
        # is local ENU, while the standard odometry twist is expressed in its
        # child frame (normally base_link).  Rotate the latter through the
        # odometry quaternion so the controller keeps its original velocity
        # convention without splitting pose and velocity timestamps.
        local_velocity = self._odom_local_velocity(message)
        velocity.twist.linear.x = float(local_velocity[0])
        velocity.twist.linear.y = float(local_velocity[1])
        velocity.twist.linear.z = float(local_velocity[2])
        velocity.header.frame_id = message.header.frame_id
        with self.state_lock:
            self.state_pose_received[index] += 1
            self.state_velocity_received[index] += 1
            self._store_state_snapshot_locked(
                index, pose, velocity, "odom", receive_time)
            snapshot_seq = self.state_snapshot_sequences[index]
            coherent_group = (
                self.r12_synchronizer.push(
                    index, self.latest_state_snapshots[index],
                    receive_time.to_sec())
                if self.r12_event_driven_coherent_control else None
            )
        self._r12_offer_group(coherent_group)
        snapshot_commit_time = rospy.Time.now().to_sec()
        callback_exit = rospy.Time.now().to_sec()
        callback_exec_ms = 1000.0 * (time.perf_counter() - callback_started)
        self.last_odom_callback_exit_ros[index] = callback_exit
        self.last_odom_callback_exec_ms[index] = callback_exec_ms
        self.callback_exec_samples[index].append(callback_exec_ms / 1000.0)
        del self.callback_exec_samples[index][:-5000]
        if self.r11e_ingress_enabled:
            # A bounded in-memory append is intentionally the only operation
            # added to the callback.  CSV serialization is deferred to
            # _write_timing_csv during node shutdown.
            self.r11e_ingress_rows.append([
                index + 1,
                callback_enter,
                callback_exit,
                message_seq,
                source_time,
                receive_time.to_sec(),
                (1000.0 * callback_dt
                 if callback_dt is not None else ""),
                (1000.0 * msg_dt if msg_dt is not None else ""),
                callback_exec_ms,
                snapshot_commit_time,
                snapshot_seq,
                1,
            ])
            if len(self.r11e_ingress_rows) > 100000:
                del self.r11e_ingress_rows[:-100000]

    def _try_pair_pose_velocity_locked(self, index):
        pose = self.pending_poses[index]
        velocity = self.pending_velocities[index]
        if pose is None or velocity is None:
            return
        pose_stamp = pose.header.stamp.to_sec()
        velocity_stamp = velocity.header.stamp.to_sec()
        skew = abs(pose_stamp - velocity_stamp)
        if skew <= self.state_snapshot_slop:
            receive_time = max(
                self.pending_pose_receive_times[index],
                self.pending_velocity_receive_times[index],
                key=lambda value: value.to_sec(),
            )
            self.state_pose_velocity_skew_samples[index].append(skew)
            del self.state_pose_velocity_skew_samples[index][:-250]
            self.state_matched_pair_count[index] += 1
            self._store_state_snapshot_locked(
                index, copy.deepcopy(pose), copy.deepcopy(velocity),
                "pose_velocity_sync", receive_time,
            )
            self.pending_poses[index] = None
            self.pending_velocities[index] = None
            self.pending_pose_receive_times[index] = None
            self.pending_velocity_receive_times[index] = None
            return
        # Keep the newer side and count the older side as unmatched.  This is
        # deliberately bounded by the configured slop; no large implicit
        # synchronization window is allowed to hide stale state.
        if pose_stamp <= velocity_stamp:
            self.state_unmatched_drop_count[index] += 1
            self.pending_poses[index] = None
            self.pending_pose_receive_times[index] = None
        else:
            self.state_unmatched_drop_count[index] += 1
            self.pending_velocities[index] = None
            self.pending_velocity_receive_times[index] = None

    def _pose_callback(self, message, index):
        with self.state_lock:
            self.state_pose_received[index] += 1
            self.pending_poses[index] = copy.deepcopy(message)
            self.pending_pose_receive_times[index] = rospy.Time.now()
            self._try_pair_pose_velocity_locked(index)

    def _velocity_callback(self, message, index):
        with self.state_lock:
            self.state_velocity_received[index] += 1
            self.pending_velocities[index] = copy.deepcopy(message)
            self.pending_velocity_receive_times[index] = rospy.Time.now()
            self._try_pair_pose_velocity_locked(index)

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

    @staticmethod
    def _odom_local_velocity(message):
        """Rotate an Odometry child-frame twist into its local/world frame."""
        body = message.twist.twist.linear
        quaternion = message.pose.pose.orientation
        rotation = quaternion_matrix((
            quaternion.x, quaternion.y, quaternion.z, quaternion.w
        ))[:3, :3]
        local = rotation.dot((body.x, body.y, body.z))
        return float(local[0]), float(local[1]), float(local[2])

    def _calibrate_offsets(self, references, poses):
        with self.lock:
            offsets = list(self.world_offsets)
        changed = False
        for index, (reference, pose) in enumerate(zip(references, poses)):
            if index not in self.controlled_uav_ids:
                continue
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
    def _world_position(pose, velocity, offset, target_time, maximum_age):
        local = ResilientTrajectoryController._pose_tuple(pose)
        linear = ResilientTrajectoryController._velocity_tuple(velocity)
        sample_time = pose.header.stamp.to_sec()
        if sample_time <= 0.0:
            sample_time = float(target_time)
        aligned = causal_align_position(
            local, linear, sample_time, target_time, maximum_age
        )
        return tuple(value + correction for value, correction in zip(aligned, offset))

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
        self_source_stamp,
    ):
        samples = []
        diagnostics = []
        now_seconds = now.to_sec()
        for sender in range(len(UAV_NAMES)):
            if sender == receiver:
                continue
            cached = network_states.get((sender, receiver))
            if cached is None or references[sender] is None:
                continue
            message, controller_receive_time = cached
            source_stamp = message.header.stamp.to_sec()
            sample_time = (
                source_stamp if source_stamp > 0.0
                else controller_receive_time.to_sec()
            )
            measurement_age = max(0.0, now_seconds - sample_time)
            transport_age = max(
                0.0, controller_receive_time.to_sec() - sample_time)
            cache_age = max(
                0.0, now_seconds - controller_receive_time.to_sec())
            raw_local_position = (
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
            )
            # Relay messages preserve the original MAVROS Odometry.  Its
            # twist is in child/body coordinates, so rotate it before using
            # it with local/world-frame position.
            local_velocity = self._odom_local_velocity(message)
            aligned_local_position = causal_align_position(
                raw_local_position,
                local_velocity,
                sample_time,
                now_seconds,
                self.state_alignment_max_age,
            )
            sender_offset = offsets[sender]
            if sender_offset is None:
                with self.lock:
                    sender_offset = self.network_world_offsets.get(sender)
                    if sender_offset is None:
                        sender_offset = mission_frame_offset(
                            aligned_local_position,
                            self._reference_position(references[sender]),
                        )
                        self.network_world_offsets[sender] = sender_offset
                        rospy.loginfo(
                            "UAV%d neighbor packet to Excel-world offset: "
                            "(%.3f, %.3f, %.3f)",
                            sender + 1,
                            *sender_offset
                        )
            world_position = tuple(
                value + correction
                for value, correction in zip(
                    aligned_local_position, sender_offset)
            )
            stale_age = max(0.0, measurement_age - self.link_timeout)
            use_predictor = mode == MODE_RESILIENT
            estimated_position = predict_position(
                world_position,
                local_velocity,
                stale_age,
                use_predictor=use_predictor,
                prediction_limit=self.prediction_limit,
            )
            weight = (
                math.exp(-self.prediction_decay * stale_age)
                if use_predictor
                else 1.0
            )
            # R10: causal-alignment requested/used age and clamp flag.  The
            # controller keeps calling causal_align_position unchanged; these
            # values only document what it saw so the analyzer can separate
            # raw discontinuities from alignment corrections.
            alignment_requested_age = max(0.0, now_seconds - sample_time)
            alignment_used_age = min(
                alignment_requested_age, self.state_alignment_max_age)
            alignment_clamped = (
                alignment_requested_age
                > self.state_alignment_max_age + 1.0e-12)
            link_stale = stale_age > 0.0
            predictor_active = bool(use_predictor and link_stale)
            prediction_horizon_ms = 1000.0 * min(
                stale_age, self.prediction_limit)
            raw_world_position = tuple(
                value + correction
                for value, correction in zip(raw_local_position, sender_offset)
            )
            # samples and diagnostics are appended in the same loop and same
            # order; _update relies on that pairing (see zip in _update).
            samples.append(
                (
                    estimated_position,
                    self._reference_position(references[sender]),
                    weight,
                )
            )
            source_key = (int(message.header.seq), source_stamp)
            link = (sender, receiver)
            new_neighbor_state = (
                source_key != self.last_used_network_source_keys.get(link)
            )
            self.last_used_network_source_keys[link] = source_key
            diagnostics.append({
                "receiver": receiver,
                "sender": sender,
                "source_stamp": source_stamp,
                "source_sequence": int(message.header.seq),
                "controller_receive_time": controller_receive_time.to_sec(),
                "measurement_age_ms": 1000.0 * measurement_age,
                "transport_age_ms": 1000.0 * transport_age,
                "cache_age_ms": 1000.0 * cache_age,
                "new_neighbor_state": new_neighbor_state,
                "raw_position": raw_local_position,
                "aligned_position": aligned_local_position,
                "velocity": local_velocity,
                "raw_world_position": raw_world_position,
                "aligned_world_position": world_position,
                "estimated_world_position": estimated_position,
                "weight": weight,
                "alignment_requested_age_ms": 1000.0 * alignment_requested_age,
                "alignment_used_age_ms": 1000.0 * alignment_used_age,
                "alignment_clamped": alignment_clamped,
                "link_stale": link_stale,
                "predictor_active": predictor_active,
                "prediction_horizon_ms": prediction_horizon_ms,
                "self_source_stamp": self_source_stamp,
                "self_neighbor_skew_ms": (
                    1000.0 * (sample_time - self_source_stamp)
                    if self_source_stamp is not None else float("nan")
                ),
            })
        valid_stamps = [
            item["source_stamp"] for item in diagnostics
            if item["source_stamp"] > 0.0
        ]
        neighbor_skew_ms = (
            1000.0 * (max(valid_stamps) - min(valid_stamps))
            if valid_stamps else float("nan")
        )
        for item in diagnostics:
            item["neighbor_measurement_skew_ms"] = neighbor_skew_ms
        return samples, diagnostics

    @staticmethod
    def _formation_error_vector(reference_position, actual_position, neighbors):
        total_weight = 0.0
        residual = [0.0, 0.0, 0.0]
        for neighbor_actual, neighbor_reference, weight in neighbors:
            weight = max(0.0, float(weight))
            if weight <= 0.0:
                continue
            for axis in range(3):
                residual[axis] += weight * (
                    (float(actual_position[axis])
                     - float(neighbor_actual[axis]))
                    - (float(reference_position[axis])
                       - float(neighbor_reference[axis]))
                )
            total_weight += weight
        if total_weight <= 0.0:
            return 0.0, 0.0, 0.0
        return tuple(value / total_weight for value in residual)

    def _formation_deadband_vector(self, raw_error):
        """Apply the opt-in smooth deadband independently on x/y only."""
        raw_error = tuple(float(value) for value in raw_error)
        if not self.formation_deadband_enabled:
            return raw_error, (0, 0), (1.0, 1.0)
        effective = list(raw_error)
        active = []
        scales = []
        for axis in (0, 1):
            value = raw_error[axis]
            effective[axis] = smooth_deadband(
                value, self.formation_deadband_inner,
                self.formation_deadband_outer,
            )
            active.append(
                1 if abs(value) < self.formation_deadband_outer else 0
            )
            scales.append(
                effective[axis] / value if abs(value) > 1.0e-12 else 0.0
            )
        return tuple(effective), tuple(active), tuple(scales)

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
        requested_raw = float(requested_bank)
        angle_limited = clamp(
            requested_raw, -self.bank_limit, self.bank_limit)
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
                angle_limited - previous,
                -maximum_step,
                maximum_step,
            )
            self.last_bank_commands[index] = command
            self.last_bank_limit_diagnostics[index] = {
                "requested_raw": requested_raw,
                "after_angle_limit": angle_limited,
                "after_rate_limit": command,
                "angle_limit_active": abs(requested_raw - angle_limited) > 1.0e-12,
                "rate_limit_active": abs(angle_limited - previous) > maximum_step + 1.0e-12,
                "delta_raw": requested_raw - previous,
                "delta_limited": command - previous,
                "previous": previous,
                "maximum_step": maximum_step,
            }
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
                self.last_velocity_derivative_diagnostics[index] = {
                    "raw": (0.0, 0.0, 0.0),
                    "filtered": (0.0, 0.0, 0.0),
                    "dt": float("nan"),
                    "term": (0.0, 0.0, 0.0),
                }
                return (0.0, 0.0, 0.0)

            dt = float(sim_time) - float(previous_time)

            # Controller normally runs at 50 Hz (dt ~= 0.02 s).
            # Reject time resets and long discontinuities.
            if dt <= 1.0e-4 or dt > 0.20:
                self.filtered_velocity_error_derivatives[index] = (
                    0.0, 0.0, 0.0
                )
                self.last_velocity_derivative_diagnostics[index] = {
                    "raw": (0.0, 0.0, 0.0),
                    "filtered": (0.0, 0.0, 0.0),
                    "dt": dt,
                    "term": (0.0, 0.0, 0.0),
                }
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
        derivative_term = (kd * filtered[0], kd * filtered[1], 0.0)
        self.last_velocity_derivative_diagnostics[index] = {
            "raw": raw_derivative,
            "filtered": filtered,
            "dt": dt,
            "term": derivative_term,
        }

        # Only horizontal x/y damping for now.
        return derivative_term

    def _apply_velocity_command_slew(self, index, command, sim_time,
                                     controller_dt_ms):
        """Limit the norm of command changes without changing command math.

        A zero limit disables the opt-in R15 mechanism.  The first valid
        command seeds the previous value so no artificial ramp is introduced.
        """
        command = tuple(float(value) for value in command)
        limit = float(self.velocity_command_slew_limit)
        if limit <= 0.0:
            self.last_velocity_command_slew[index] = None
            self.last_velocity_command_slew_time[index] = None
            return command, {
                "delta_norm": 0.0, "active": False, "scale": 1.0,
                "limit": limit,
            }

        dt = float(controller_dt_ms) / 1000.0
        previous_time = self.last_velocity_command_slew_time[index]
        if not (0.005 <= dt <= 0.05):
            if previous_time is not None:
                candidate = float(sim_time) - float(previous_time)
                if 0.005 <= candidate <= 0.05:
                    dt = candidate
                else:
                    dt = 0.02
            else:
                dt = 0.02

        previous = self.last_velocity_command_slew[index]
        self.last_velocity_command_slew_time[index] = float(sim_time)
        if previous is None:
            self.last_velocity_command_slew[index] = command
            return command, {
                "delta_norm": 0.0, "active": False, "scale": 1.0,
                "limit": limit,
            }

        delta = tuple(current - old for current, old in zip(command, previous))
        delta_norm = math.sqrt(sum(value * value for value in delta))
        delta_max = limit * dt
        scale = min(1.0, delta_max / delta_norm) if delta_norm > 1.0e-12 else 1.0
        limited_delta = tuple(value * scale for value in delta)
        output = tuple(old + value for old, value in zip(previous, limited_delta))
        self.last_velocity_command_slew[index] = output
        return output, {
            "delta_norm": delta_norm, "active": scale < 1.0 - 1.0e-12,
            "scale": scale, "limit": limit,
        }

    def _dt_speed_results(
        self, sim_time, references, actual_positions, actual_velocities, poses
    ):
        """Run the DT fixed-time core with every communication link healthy."""
        if not self.dt_speed_enabled:
            return [None] * len(UAV_NAMES)
        actual_states = []
        for index in range(len(UAV_NAMES)):
            speed, chi, gamma, roll, alpha = self._actual_angles(
                poses[index], actual_velocities[index]
            )
            actual_states.append(
                actual_positions[index] +
                (speed, chi, gamma, -roll, alpha, 0.0, 0.0, 0.0, 0.0)
            )
        leader = tuple(
            float(references[0][field]) - FORMATION_OFFSETS[0][axis]
            for axis, field in enumerate(("x", "y", "h"))
        ) + tuple(float(references[0][field]) for field in ("V", "chi", "gamma"))
        results = []
        for index, core in enumerate(self.dt_speed_cores):
            current_time = float(sim_time)
            current_speed = float(references[index]["V"])
            previous_time = self.dt_last_reference_time[index]
            previous_speed = self.dt_last_reference_speed[index]
            if previous_time is not None and current_time > previous_time + 1.0e-9:
                self.dt_reference_speed_derivative[index] = (
                    (current_speed - previous_speed) /
                    (current_time - previous_time)
                )
            self.dt_last_reference_time[index] = current_time
            self.dt_last_reference_speed[index] = current_speed
            neighbors = {
                source: actual_states[source][:6]
                for source in range(len(UAV_NAMES)) if source != index
            }
            healthy = {source: True for source in INCOMING_SOURCES[index]}
            result = core.step(
                actual_states[index], leader, neighbors, healthy, True,
                0.0, 0.0, (0.0, 0.0, 0.0),
                (
                    references[index]["T"], references[index]["psi2"],
                    references[index]["psi3"],
                ),
                1.0 / self.update_rate,
                reference_speed_derivative=(
                    self.dt_reference_speed_derivative[index]
                ),
                enable_speed_reference_derivative=(
                    self.dt_speed_reference_derivative_enabled
                ),
            )
            results.append(result)
        return results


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
        dt_speed_result=None,
        velocity_source_stamp=None,
        velocity_receive_stamp=None,
        control_error_vector=None,
        controller_dt_ms=float("nan"),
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
        fault_label_active = self._fault_label_active(index, sim_time, reference)
        degraded_lateral_active = bool(
            self.oracle_upper_bound_enabled
            and fault_label_active
            and index == self.graceful_degradation_uav_index
            and self.oracle_lateral_authority_limited[index]
            and self.graceful_degradation_lambda < 1.0
        )
        formation_scale = (
            self.graceful_degradation_lambda
            if degraded_lateral_active else 1.0
        )
        raw_formation_error = self._formation_error_vector(
            reference_position, actual_position, neighbors)
        effective_formation_error, deadband_active, deadband_scale = (
            self._formation_deadband_vector(raw_formation_error)
        )
        # R17.2 diagnostic reconstruction.  These vectors mirror the legacy
        # command path but are never fed back into the controller.  The
        # explicit base-clamp stage is important: cooperative_velocity_command
        # applies a horizontal clamp before derivative/along/cross additions.
        r17_2_v_ref = tuple(float(value) for value in guidance_velocity)
        r17_2_tracking_error = tuple(
            float(actual_position[axis]) - float(reference_position[axis])
            for axis in range(3)
        )
        r17_2_formation_error = tuple(
            float(value) for value in effective_formation_error
        )
        r17_2_velocity_error = tuple(
            float(actual_velocity[axis]) - float(guidance_velocity[axis])
            for axis in range(3)
        )
        r17_2_tracking_term = (0.0, 0.0, 0.0)
        r17_2_formation_term = (0.0, 0.0, 0.0)
        r17_2_velocity_term = (0.0, 0.0, 0.0)
        r17_2_derivative_term = (0.0, 0.0, 0.0)
        r17_2_derivative_raw = (0.0, 0.0, 0.0)
        r17_2_derivative_filtered = (0.0, 0.0, 0.0)
        r17_2_along_term = (0.0, 0.0, 0.0)
        r17_2_cross_term = (0.0, 0.0, 0.0)
        r17_2_along_error = 0.0
        r17_2_cross_error = 0.0
        r17_2_along_unit = (float("nan"), float("nan"))
        r17_2_cross_unit = (float("nan"), float("nan"))
        r17_2_after_tracking = r17_2_v_ref
        r17_2_after_formation = r17_2_v_ref
        r17_2_after_velocity = r17_2_v_ref
        r17_2_after_base_clamp = r17_2_v_ref
        r17_2_after_derivative_raw = r17_2_v_ref
        r17_2_after_derivative = r17_2_v_ref
        r17_2_after_along = r17_2_v_ref
        r17_2_after_cross = r17_2_v_ref
        r17_2_before_clamp = r17_2_v_ref
        r17_2_after_clamp = r17_2_v_ref
        r17_2_base_clamp_active = False
        r17_2_derivative_clamp_active = False
        r17_2_final_clamp_active = False
        r17_2_min_clamp_active = False
        r17_2_max_clamp_active = False

        def r17_2_horizontal_clamp(command):
            command = tuple(float(value) for value in command)
            horizontal = math.hypot(command[0], command[1])
            if horizontal <= 1.0e-9:
                return command, False, False, False
            limited = clamp(horizontal, self.minimum_speed,
                            self.maximum_speed)
            minimum_active = horizontal < self.minimum_speed - 1.0e-12
            maximum_active = horizontal > self.maximum_speed + 1.0e-12
            if not (minimum_active or maximum_active):
                return command, False, False, False
            scale = limited / horizontal
            return (
                command[0] * scale, command[1] * scale, command[2]
            ), True, minimum_active, maximum_active

        if mode != MODE_FEEDFORWARD:
            position_gains = (
                self.position_gain, self.position_gain,
                self.vertical_position_gain,
            )
            velocity_gains = (
                self.velocity_gain, self.velocity_gain,
                self.vertical_velocity_gain,
            )
            r17_2_tracking_term = tuple(
                -position_gains[axis] * r17_2_tracking_error[axis]
                for axis in range(3)
            )
            r17_2_formation_term = tuple(
                -position_gains[axis] * self.formation_gain
                * formation_scale * r17_2_formation_error[axis]
                for axis in range(3)
            )
            r17_2_velocity_term = tuple(
                -velocity_gains[axis] * r17_2_velocity_error[axis]
                for axis in range(3)
            )
            r17_2_after_tracking = tuple(
                r17_2_v_ref[axis] + r17_2_tracking_term[axis]
                for axis in range(3)
            )
            r17_2_after_formation = tuple(
                r17_2_after_tracking[axis] + r17_2_formation_term[axis]
                for axis in range(3)
            )
            r17_2_after_velocity = tuple(
                r17_2_after_formation[axis] + r17_2_velocity_term[axis]
                for axis in range(3)
            )
            r17_2_after_base_clamp, r17_2_base_clamp_active, base_min, base_max = (
                r17_2_horizontal_clamp(r17_2_after_velocity)
            )
            r17_2_min_clamp_active = r17_2_min_clamp_active or base_min
            r17_2_max_clamp_active = r17_2_max_clamp_active or base_max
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

        # R14 command-term audit.  These are the exact feedback terms used by
        # cooperative_velocity_command before its horizontal speed limiter;
        # they are diagnostic-only and never fed back into the controller.
        if (self.r14_velocity_command_diagnostics_enabled
                or self.r15_command_slew_diagnostics_enabled):
            r14_tracking_error = tuple(
                float(actual_position[axis]) - float(reference_position[axis])
                for axis in range(3)
            )
            r14_formation_error = self._formation_error_vector(
                reference_position, actual_position, neighbors)
            r14_velocity_error = tuple(
                float(actual_velocity[axis]) - float(guidance_velocity[axis])
                for axis in range(3)
            )
            if self.r14_velocity_command_diagnostics_enabled:
                r14_tracking_term = tuple(
                    -gain * error for gain, error in zip(
                        (self.position_gain, self.position_gain,
                         self.vertical_position_gain), r14_tracking_error)
                )
                r14_formation_term = tuple(
                    -gain * self.formation_gain * formation_scale * error
                    for gain, error in zip(
                        (self.position_gain, self.position_gain,
                         self.vertical_position_gain), r14_formation_error)
                )
                r14_velocity_term = tuple(
                    -gain * error for gain, error in zip(
                        (self.velocity_gain, self.velocity_gain,
                         self.vertical_velocity_gain), r14_velocity_error)
                )
            else:
                r14_tracking_term = (float("nan"),) * 3
                r14_formation_term = (float("nan"),) * 3
                r14_velocity_term = (float("nan"),) * 3
        else:
            r14_formation_error = (float("nan"),) * 3
            r14_velocity_error = (float("nan"),) * 3
            r14_tracking_term = (float("nan"),) * 3
            r14_formation_term = (float("nan"),) * 3
            r14_velocity_term = (float("nan"),) * 3

        if mode == MODE_FEEDFORWARD:
            velocity_command = guidance_velocity
            r14_tracking_term = (0.0, 0.0, 0.0)
            r14_formation_term = (0.0, 0.0, 0.0)
            r14_velocity_term = (0.0, 0.0, 0.0)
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
                formation_scale=formation_scale,
                formation_error_override=effective_formation_error,
            )

            # Preserve the controller's unmodified cooperative output for
            # R9 diagnostics.  This is a copy only; the control path below
            # continues to use the existing tuple and limiter sequence.
            velocity_command_raw = tuple(velocity_command)

            speed_clamp_active = False
            minimum_speed_clamp_active = False
            maximum_speed_clamp_active = False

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
            r17_2_derivative_term = (
                -float(derivative_damping[0]),
                -float(derivative_damping[1]),
                0.0,
            )
            derivative_diag_r17_2 = self.last_velocity_derivative_diagnostics[index]
            r17_2_derivative_raw = tuple(
                float(value) for value in derivative_diag_r17_2["raw"]
            )
            r17_2_derivative_filtered = tuple(
                float(value) for value in derivative_diag_r17_2["filtered"]
            )
            r17_2_after_derivative_raw = tuple(
                r17_2_after_base_clamp[axis] + r17_2_derivative_term[axis]
                for axis in range(3)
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
                minimum_speed_clamp_active = (
                    horizontal_speed < self.minimum_speed - 1.0e-12)
                maximum_speed_clamp_active = (
                    horizontal_speed > self.maximum_speed + 1.0e-12)
                speed_clamp_active = (
                    minimum_speed_clamp_active or maximum_speed_clamp_active)
                scale = limited_speed / horizontal_speed
                velocity_command[0] *= scale
                velocity_command[1] *= scale

            velocity_command = tuple(velocity_command)
            r17_2_after_derivative = tuple(velocity_command)
            r17_2_derivative_clamp_active = (
                horizontal_speed > 1.0e-9
                and (minimum_speed_clamp_active or maximum_speed_clamp_active)
            )
            r17_2_min_clamp_active = (
                r17_2_min_clamp_active or minimum_speed_clamp_active)
            r17_2_max_clamp_active = (
                r17_2_max_clamp_active or maximum_speed_clamp_active)

        if mode == MODE_FEEDFORWARD:
            velocity_command_raw = tuple(velocity_command)
            speed_clamp_active = False
            minimum_speed_clamp_active = False
            maximum_speed_clamp_active = False

        height_error = actual_position[2] - reference_position[2]
        performance_boost_active = (
            mode != MODE_FEEDFORWARD
            and reference_fresh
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
                r17_2_along_unit = tuple(float(value) for value in along_unit)
                r17_2_cross_unit = tuple(float(value) for value in cross_unit)
                r17_2_along_error = float(along_error)
                r17_2_cross_error = float(cross_error)
                r17_2_along_term = (
                    -self.along_track_position_boost * along_error * along_unit[0],
                    -self.along_track_position_boost * along_error * along_unit[1],
                    0.0,
                )
                r17_2_cross_term = (
                    -self.cross_track_position_boost * cross_error * cross_unit[0],
                    -self.cross_track_position_boost * cross_error * cross_unit[1],
                    0.0,
                )
                r17_2_after_along = tuple(
                    r17_2_after_derivative[axis] + r17_2_along_term[axis]
                    for axis in range(3)
                )
                r17_2_after_cross = tuple(
                    r17_2_after_along[axis] + r17_2_cross_term[axis]
                    for axis in range(3)
                )
                r17_2_before_clamp = r17_2_after_cross
                r17_2_after_clamp, r17_2_final_clamp_active, final_min, final_max = (
                    r17_2_horizontal_clamp(r17_2_before_clamp)
                )
                r17_2_min_clamp_active = r17_2_min_clamp_active or final_min
                r17_2_max_clamp_active = r17_2_max_clamp_active or final_max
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
                    minimum_speed_clamp_active = (
                        minimum_speed_clamp_active
                        or horizontal_speed < self.minimum_speed - 1.0e-12)
                    maximum_speed_clamp_active = (
                        maximum_speed_clamp_active
                        or horizontal_speed > self.maximum_speed + 1.0e-12)
                    speed_clamp_active = (
                        minimum_speed_clamp_active
                        or maximum_speed_clamp_active)
                    scale = limited_speed / horizontal_speed
                    velocity_command[0] *= scale
                    velocity_command[1] *= scale
                velocity_command = tuple(velocity_command)
        else:
            r17_2_after_along = r17_2_after_derivative
            r17_2_after_cross = r17_2_after_derivative
            r17_2_before_clamp = r17_2_after_derivative
            r17_2_after_clamp = r17_2_after_derivative
        integral_correction = self._altitude_integral_correction(
            index,
            sim_time,
            height_error,
            mode != MODE_FEEDFORWARD,
        )
        velocity_command = list(velocity_command)
        velocity_command[2] -= integral_correction
        velocity_command = tuple(velocity_command)
        velocity_command_raw_r15 = velocity_command
        velocity_command, r15_slew_diag = self._apply_velocity_command_slew(
            index, velocity_command, sim_time, controller_dt_ms)

        # Complete the R17.2 diagnostic chain after the unchanged legacy
        # command path has finished.  The altitude-integral and optional slew
        # stages are included explicitly so the reconstruction gate compares
        # against the exact command actually handed to the attitude adapter.
        r17_2_altitude_term = (0.0, 0.0, -float(integral_correction))
        r17_2_after_altitude = tuple(
            r17_2_after_clamp[axis] + r17_2_altitude_term[axis]
            for axis in range(3)
        )
        r17_2_after_slew = tuple(float(value) for value in velocity_command)
        r17_2_reconstruction_error = math.sqrt(sum(
            (r17_2_after_slew[axis] - r17_2_after_altitude[axis]) ** 2
            for axis in range(3)
        ))
        r17_2_speed = lambda vector: math.hypot(
            float(vector[0]), float(vector[1]))
        r17_2_v = {
            "V_ref": r17_2_speed(r17_2_v_ref),
            "V_ref_excel": float(reference["V"]),
            "V_actual": math.hypot(
                float(actual_velocity[0]), float(actual_velocity[1])),
            "v_ref_x": r17_2_v_ref[0], "v_ref_y": r17_2_v_ref[1],
            "v_ref_z": r17_2_v_ref[2],
            "V_after_tracking": r17_2_speed(r17_2_after_tracking),
            "V_after_formation": r17_2_speed(r17_2_after_formation),
            "V_after_velocity_feedback": r17_2_speed(r17_2_after_velocity),
            "V_after_base_clamp": r17_2_speed(r17_2_after_base_clamp),
            "V_after_derivative_raw": r17_2_speed(r17_2_after_derivative_raw),
            "V_after_derivative": r17_2_speed(r17_2_after_derivative),
            "V_after_along_boost": r17_2_speed(r17_2_after_along),
            "V_after_cross_boost": r17_2_speed(r17_2_after_cross),
            "V_before_clamp": r17_2_speed(r17_2_before_clamp),
            "V_after_clamp": r17_2_speed(r17_2_after_clamp),
            "V_after_altitude": r17_2_speed(r17_2_after_altitude),
            "V_after_slew": r17_2_speed(r17_2_after_slew),
        }
        r17_2_v.update({
            "delta_V_tracking": r17_2_v["V_after_tracking"] - r17_2_v["V_ref"],
            "delta_V_formation": r17_2_v["V_after_formation"] - r17_2_v["V_after_tracking"],
            "delta_V_velocity": r17_2_v["V_after_velocity_feedback"] - r17_2_v["V_after_formation"],
            "delta_V_base_clamp": r17_2_v["V_after_base_clamp"] - r17_2_v["V_after_velocity_feedback"],
            "delta_V_derivative": r17_2_v["V_after_derivative_raw"] - r17_2_v["V_after_base_clamp"],
            "delta_V_derivative_clamp": r17_2_v["V_after_derivative"] - r17_2_v["V_after_derivative_raw"],
            "delta_V_along": r17_2_v["V_after_along_boost"] - r17_2_v["V_after_derivative"],
            "delta_V_cross": r17_2_v["V_after_cross_boost"] - r17_2_v["V_after_along_boost"],
            "delta_V_final_clamp": r17_2_v["V_after_clamp"] - r17_2_v["V_before_clamp"],
            "delta_V_clamp": (
                r17_2_v["V_after_base_clamp"] - r17_2_v["V_after_velocity_feedback"]
                + r17_2_v["V_after_derivative"] - r17_2_v["V_after_derivative_raw"]
                + r17_2_v["V_after_clamp"] - r17_2_v["V_before_clamp"]
            ),
            "delta_V_altitude": r17_2_v["V_after_altitude"] - r17_2_v["V_after_clamp"],
            "delta_V_slew": r17_2_v["V_after_slew"] - r17_2_v["V_after_altitude"],
        })

        def r17_2_along_projection(vector):
            if not all(math.isfinite(value) for value in r17_2_along_unit):
                return float("nan")
            return (float(vector[0]) * r17_2_along_unit[0]
                    + float(vector[1]) * r17_2_along_unit[1])

        r17_2_record = dict(r17_2_v)
        r17_2_record.update({
            "mission_time": float(sim_time), "ros_time": now.to_sec(),
            "uav_id": index + 1,
            "tracking_error_x": r17_2_tracking_error[0],
            "tracking_error_y": r17_2_tracking_error[1],
            "tracking_error_z": r17_2_tracking_error[2],
            "tracking_term_x": r17_2_tracking_term[0],
            "tracking_term_y": r17_2_tracking_term[1],
            "tracking_term_z": r17_2_tracking_term[2],
            "tracking_term_norm": math.sqrt(sum(
                value * value for value in r17_2_tracking_term)),
            "formation_error_x": r17_2_formation_error[0],
            "formation_error_y": r17_2_formation_error[1],
            "formation_error_z": r17_2_formation_error[2],
            "formation_term_x": r17_2_formation_term[0],
            "formation_term_y": r17_2_formation_term[1],
            "formation_term_z": r17_2_formation_term[2],
            "formation_term_norm": math.sqrt(sum(
                value * value for value in r17_2_formation_term)),
            "velocity_error_x": r17_2_velocity_error[0],
            "velocity_error_y": r17_2_velocity_error[1],
            "velocity_error_z": r17_2_velocity_error[2],
            "velocity_term_x": r17_2_velocity_term[0],
            "velocity_term_y": r17_2_velocity_term[1],
            "velocity_term_z": r17_2_velocity_term[2],
            "velocity_term_norm": math.sqrt(sum(
                value * value for value in r17_2_velocity_term)),
            "derivative_raw_x": r17_2_derivative_raw[0],
            "derivative_raw_y": r17_2_derivative_raw[1],
            "derivative_raw_z": r17_2_derivative_raw[2],
            "derivative_filtered_x": r17_2_derivative_filtered[0],
            "derivative_filtered_y": r17_2_derivative_filtered[1],
            "derivative_filtered_z": r17_2_derivative_filtered[2],
            "derivative_term_x": r17_2_derivative_term[0],
            "derivative_term_y": r17_2_derivative_term[1],
            "derivative_term_z": r17_2_derivative_term[2],
            "derivative_term_norm": math.sqrt(sum(
                value * value for value in r17_2_derivative_term)),
            "along_error": r17_2_along_error,
            "along_unit_x": r17_2_along_unit[0],
            "along_unit_y": r17_2_along_unit[1],
            "along_term_x": r17_2_along_term[0],
            "along_term_y": r17_2_along_term[1],
            "along_term_z": r17_2_along_term[2],
            "along_term_norm": math.sqrt(sum(
                value * value for value in r17_2_along_term)),
            "cross_error": r17_2_cross_error,
            "cross_unit_x": r17_2_cross_unit[0],
            "cross_unit_y": r17_2_cross_unit[1],
            "cross_term_x": r17_2_cross_term[0],
            "cross_term_y": r17_2_cross_term[1],
            "cross_term_z": r17_2_cross_term[2],
            "cross_term_norm": math.sqrt(sum(
                value * value for value in r17_2_cross_term)),
            "tracking_term_along": r17_2_along_projection(r17_2_tracking_term),
            "tracking_error_along": r17_2_along_projection(r17_2_tracking_error),
            "formation_term_along": r17_2_along_projection(r17_2_formation_term),
            "velocity_term_along": r17_2_along_projection(r17_2_velocity_term),
            "derivative_term_along": r17_2_along_projection(r17_2_derivative_term),
            "along_term_along": r17_2_along_projection(r17_2_along_term),
            "cross_term_along": r17_2_along_projection(r17_2_cross_term),
            "minimum_speed": self.minimum_speed,
            "maximum_speed": self.maximum_speed,
            "minimum_speed_clamp_active": int(r17_2_min_clamp_active),
            "maximum_speed_clamp_active": int(r17_2_max_clamp_active),
            "speed_clamp_active": int(
                r17_2_min_clamp_active or r17_2_max_clamp_active),
            "base_clamp_active": int(r17_2_base_clamp_active),
            "derivative_clamp_active": int(r17_2_derivative_clamp_active),
            "final_clamp_active": int(r17_2_final_clamp_active),
            "reconstructed_command_x": r17_2_after_altitude[0],
            "reconstructed_command_y": r17_2_after_altitude[1],
            "reconstructed_command_z": r17_2_after_altitude[2],
            "legacy_command_x": r17_2_after_slew[0],
            "legacy_command_y": r17_2_after_slew[1],
            "legacy_command_z": r17_2_after_slew[2],
            "reconstruction_error_norm": r17_2_reconstruction_error,
            "altitude_integral_term_z": r17_2_altitude_term[2],
            "slew_effect_norm": float(r15_slew_diag.get("delta_norm", 0.0))
            if r15_slew_diag.get("active", False) else 0.0,
            "reference_fresh": int(bool(reference_fresh)),
        })
        self._record_r17_2_speed_demand(r17_2_record)

        actual_speed, actual_chi, actual_gamma, actual_roll, actual_alpha = (
            self._actual_angles(pose, actual_velocity)
        )
        pose_roll_actual, pose_pitch_actual, pose_yaw_actual = euler_from_quaternion((
            pose.pose.orientation.x, pose.pose.orientation.y,
            pose.pose.orientation.z, pose.pose.orientation.w,
        ))
        identification_target = (
            mode == MODE_THRUST_IDENTIFICATION
            and index == self.identification_uav
        )
        if identification_target and self.identification_heading is None:
            self.identification_heading = float(actual_chi)
            self.identification_altitude = float(actual_position[2])
        horizontal_command = math.hypot(
            velocity_command[0], velocity_command[1]
        )
        speed_command = math.sqrt(
            horizontal_command ** 2 + velocity_command[2] ** 2
        )
        if dt_speed_result is not None:
            speed_command = float(dt_speed_result["desired_x2"][0])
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
        desired_heading_raw = (
            math.atan2(velocity_command[1], velocity_command[0])
            + self.angular_course_feedforward_gain * angular_preview[2]
        )
        desired_heading_wrapped = wrap_angle(desired_heading_raw)
        chi_command = desired_heading_wrapped
        gamma_command = clamp(
            math.atan2(
                velocity_command[2], max(horizontal_command, 1e-6)
            )
            - self.angular_flight_path_feedforward_gain * angular_preview[1],
            -0.35,
            0.35,
        )
        if identification_target:
            chi_command = self.identification_heading
            desired_heading_raw = self.identification_heading
            desired_heading_wrapped = self.identification_heading
            # Keep the established altitude/gamma loop active. A fixed
            # gamma/alpha trial caused a slow 0.02 rad climb and correctly
            # tripped the altitude safety gate; straight heading and zero
            # bank are sufficient to isolate forward propulsion while this
            # vertical stabilization is recorded as a coupled regressor.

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
        if dt_speed_result is not None:
            # Fault estimator compensation is disabled in this diagnostic, so
            # u_eff_cmd[0] == u_nom[0]. Preserve the other two channels below.
            thrust_nominal = float(dt_speed_result["u_eff_cmd"][0])
        heading_error_raw = float(desired_heading_wrapped - actual_chi)
        heading_error_wrapped = wrap_angle(heading_error_raw)
        heading_error = heading_error_wrapped
        if abs(heading_error) < self.heading_deadband:
            heading_error = 0.0
        heading_error_after_deadband = heading_error
        attitude_bank_preview = reference["mu"] + angular_preview[0]
        acceleration_bank = coordinated_bank_from_acceleration(
            reference_velocity, reference_acceleration
        )
        bank_feedforward = (
            (1.0 - self.acceleration_bank_blend) * attitude_bank_preview
            + self.acceleration_bank_blend * acceleration_bank
        )
        bank_command_raw = (
            bank_feedforward + self.heading_to_bank_gain * heading_error)
        bank_nominal = self._limit_bank_command(
            index,
            bank_command_raw,
            bank_feedforward,
        )
        alpha_nominal = clamp(
            reference["alpha"]
            + self.gamma_to_alpha_gain * (gamma_command - actual_gamma),
            0.01,
            0.30,
        )
        if identification_target:
            bank_nominal = self.thrust_identification["fixed_bank"]
        convention_a = (
            dt_speed_result is not None
            and self.dt_speed_test_mode not in ("A", "B")
        )
        nominal = effective_channel_command(
            thrust_nominal,
            reference["T"],
            alpha_nominal * math.sin(bank_nominal),
            alpha_nominal * math.cos(bank_nominal),
            convention_a,
        )

        # The workbook flag is a plant-side simulation label only.  It is
        # intentionally not used to activate bounded tracking compensation;
        # that path below consumes the causal detector result instead.
        rho = self.fault_rho[index]
        bias = self.fault_bias[index]
        oracle_pre_raw = tuple(nominal)
        oracle_pre_limited = tuple(nominal)
        oracle_saturated = (False, False, False)
        oracle_active = bool(
            mode == MODE_RESILIENT
            and self.oracle_upper_bound_enabled
            and fault_label_active
        )
        if oracle_active:
            # Development-only source-truth inverse. The existing plant-side
            # fault injector below remains active; detector output is not used.
            oracle_pre_raw = compensate_known_fault(nominal, rho, bias, True)
            if convention_a:
                raise ValueError(
                    "oracle_upper_bound_dev_only requires the legacy "
                    "effective-thrust channel frozen for the exact-source run"
                )
            oracle_pre_limited, oracle_saturated = limit_effective_command(
                oracle_pre_raw,
                longitudinal_limits=(1.0, 80.0),
                alpha_limit=0.35,
                bank_limit=self.applied_bank_limit,
            )
            self.oracle_lateral_authority_limited[index] = bool(
                oracle_saturated[1] or oracle_saturated[2]
            )
            precompensated = oracle_pre_limited
        elif mode == MODE_RESILIENT and self.fault_compensation_mode == "known":
            known_inverse = compensate_known_fault(
                nominal, rho, bias, fault_label_active
            )
            # Formal host mainline: known-schedule inverse compensation is
            # still bounded by the frozen Phase-3.17C implementation/model
            # envelope.  This keeps UAV2/UAV3 authority-limited residuals
            # explicit and prevents known fault truth from implying infinite
            # actuator authority.
            precompensated, known_saturated = limit_effective_command(
                known_inverse,
                longitudinal_limits=(1.0, 80.0),
                alpha_limit=0.35,
                bank_limit=self.applied_bank_limit,
            )
        elif mode == MODE_RESILIENT and self.fault_compensation_mode == "adaptive":
            precompensated = self._adaptive_fault_compensation(
                index,
                sim_time,
                nominal,
                (actual_speed, actual_chi, actual_gamma),
                fault_label_active,
            )
        else:
            precompensated = nominal
            if not fault_label_active:
                self.oracle_lateral_authority_limited[index] = False
        applied = apply_actuator_fault(
            precompensated, rho, bias, fault_label_active
        )

        applied_thrust = clamp(
            applied[0] + float(reference["T"]) if convention_a else applied[0],
            1.0,
            80.0,
        )
        applied_alpha, applied_bank_raw = effective_lateral_to_alpha_bank(
            applied[1], applied[2], alpha_limit=0.35
        )
        applied_bank = clamp(
            applied_bank_raw,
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
        adapter_result = {
            "raw_thrust": float("nan"), "thrust": float("nan"),
            "u_trim": float("nan"), "u_dynamic": float("nan"),
            "requested_acceleration": float("nan"),
            "achievable_acceleration": float("nan"),
            "commanded_acceleration": float("nan"),
            "model_envelope_limited": False, "rate_limited": False,
            "limit_reason": "none",
        }
        if dt_speed_result is None or self.dt_speed_test_mode in ("A", "B"):
            adapter_thrust = self.thrust_trim * applied_thrust / reference_thrust
        else:
            # Convention A fault injection is performed directly on the
            # acceleration command before the identified inverse. Do not
            # apply rho/bias to normalized PX4 thrust or to the Excel T trim.
            delta_thrust = (
                applied[0] if convention_a
                else applied_thrust - float(reference["T"])
            )
            if (self.speed_actuation_mode == "refined_identified"
                    and index in self.refined_uav_ids):
                adapter_result = refined_identified(
                    delta_thrust, speed_command, actual_speed,
                    actual_alpha + actual_gamma, actual_gamma,
                    self.refined_inverse_models[index],
                    self.refined_inverse_models[index].get(
                        "thrust_limits", self.identified_inverse_limits),
                    previous_thrust=self.last_refined_thrust[index],
                    dt=1.0 / max(self.update_rate, 1.0),
                )
                self.last_refined_thrust[index] = adapter_result["thrust"]
            elif self.speed_actuation_mode in (
                    "identified_inverse", "refined_identified"):
                adapter_result = identified_inverse(
                    delta_thrust,
                    actual_speed,
                    actual_alpha + actual_gamma,
                    actual_gamma,
                    self.identified_inverse_models[index],
                    self.identified_inverse_models[index].get(
                        "thrust_limits", self.identified_inverse_limits
                    ),
                )
            else:
                adapter_result = legacy_linear(
                    delta_thrust,
                    self.dt_thrust_trim_norm,
                    self.dt_thrust_gain,
                    (self.minimum_thrust, self.maximum_thrust),
                )
            adapter_thrust = adapter_result["thrust"]
            if self.dt_speed_test_mode == "CAL":
                # Small, zero-mean square step for local thrust/speed gain
                # identification. Heading and gamma commands are unchanged.
                calibration_phase = int(float(sim_time) / 5.0) % 2
                adapter_thrust += self.dt_calibration_step * (
                    1.0 if calibration_phase else -1.0
                )
        if identification_target:
            requested_thrust, excitation_id, _kind, _segment = scheduled_thrust(
                self.thrust_identification, sim_time
            )
            safety = self.thrust_identification["safety"]
            actual_pitch = actual_alpha + actual_gamma
            stable = (
                abs(actual_roll) <= safety["maximum_abs_roll"]
                and abs(actual_pitch) <= safety["maximum_abs_pitch"]
                and abs(actual_gamma) <= safety["maximum_abs_gamma"]
                and safety["minimum_speed"] <= actual_speed <= safety["maximum_speed"]
                and abs(actual_position[2] - self.identification_altitude)
                <= safety["maximum_altitude_deviation"]
            )
            if not stable:
                self.identification_aborted = True
            adapter_thrust = (
                requested_thrust if stable and not self.identification_aborted
                else self.thrust_identification["trim"]
            )
            if self.identification_aborted:
                rospy.logwarn_throttle(
                    2.0,
                    "UAV%d identification ABORT latched at %s; using trim",
                    index + 1, excitation_id,
                )
        thrust_raw_unlimited = float(adapter_thrust)
        target.thrust = clamp(
            thrust_raw_unlimited, self.minimum_thrust, self.maximum_thrust
        )
        thrust_limit_active = (
            abs(target.thrust - thrust_raw_unlimited) > 1.0e-12)
        blend_alpha = 1.0
        authority_time = self.control_authority_activation_time
        pretrack = self.pretrack_commands[index]
        if authority_time is not None and pretrack is not None:
            blend_alpha = clamp(
                (now.to_sec() - authority_time) /
                max(self.control_transfer_duration, 1.0e-6), 0.0, 1.0)
            if blend_alpha < 1.0:
                pre_thrust, pre_roll, pre_pitch, pre_yaw = pretrack[1:5]
                roll = pre_roll + blend_alpha * wrap_angle(roll - pre_roll)
                pitch = pre_pitch + blend_alpha * wrap_angle(pitch - pre_pitch)
                yaw = pre_yaw + blend_alpha * wrap_angle(yaw - pre_yaw)
                target.thrust = pre_thrust + blend_alpha * (target.thrust - pre_thrust)
                quaternion = quaternion_from_euler(roll, pitch, yaw)
                target.orientation.x, target.orientation.y = quaternion[0:2]
                target.orientation.z, target.orientation.w = quaternion[2:4]

        # Phase 3.16A-ID injection point: nominal attitude is complete,
        # thrust/yaw/reference channels are untouched, and the additive
        # excitation is applied immediately before the final quaternion is
        # published.  The disabled path is numerically identity.
        roll_cmd_nominal = roll
        pitch_cmd_nominal = pitch
        detector_signal = max(
            abs(wrap_angle(chi_command - actual_chi)),
            abs(gamma_command - actual_gamma),
            abs(wrap_angle(roll_cmd_nominal - actual_roll)),
            abs(pitch_cmd_nominal - (actual_alpha + actual_gamma)),
        )
        detector_ready = (
            self.experiment_active and self.control_authority_active
            and self.fixed_wing_ready and blend_alpha >= 1.0 - 1.0e-9
        )
        a0_result = None
        if self.detector_mode == A0PRResidualDetector.MODE:
            # Frozen Phase-3.15B A0 was trained with the workbook/FRD roll
            # convention (mu).  MAVROS attitude Euler roll is ROS/FLU, whose
            # sign is the opposite of that frozen feature.  Keep the
            # controller's actual_roll untouched for guidance and safety; the
            # conversion is local to the detector feature path only.
            a0_roll_actual = -actual_roll
            a0_result = self.a0_pr_detectors[index].step(
                now.to_sec(),
                self.body_rates[index][0], self.body_rates[index][1],
                self.body_rates[index][2], a0_roll_actual,
                actual_alpha + actual_gamma, roll_cmd_nominal,
                pitch_cmd_nominal, ready=detector_ready)
            detector_score = a0_result["j_raw"]
            detector_signal = (
                detector_score if math.isfinite(detector_score) else 0.0)
            detector_result = {
                "score": detector_score if math.isfinite(detector_score) else 0.0,
                "detected": bool(a0_result["confirmed"]),
                "mode": "A0_PR_RESIDUAL",
                "d_hat": math.hypot(a0_result["v1_dhat_p"],
                                    a0_result["v1_dhat_r"]),
                "innovation": math.hypot(
                    a0_result["e_p"] - a0_result["mu_p"],
                    a0_result["e_r"] - a0_result["mu_r"])
                    if a0_result["valid"] else 0.0,
                "detection_threshold": a0_result["threshold"],
                "exit_threshold": a0_result["exit_threshold"],
                "persistence": a0_result["persistence"],
                "recovered": a0_result["recovered"],
                "sigma": math.sqrt(
                    a0_result["sigma_p"] * a0_result["sigma_r"]),
            }
        elif self.detector_mode == "off":
            # Formal host-side mainline: diagnostics are fixed zeroes.  Do
            # not update the historical bounded detector, because even a
            # diagnostic-only update can produce a misleading confirmed flag
            # in the recorder and make the OFF configuration look active.
            detector_result = {
                "score": 0.0, "detected": False, "mode": "OFF",
                "d_hat": 0.0, "innovation": 0.0,
                "detection_threshold": 0.0, "exit_threshold": 0.0,
                "persistence": 0.0, "recovered": False, "sigma": 0.0,
            }
        else:
            if not detector_ready:
                # Do not learn transition/approach transients as a fault. The
                # causal detector starts from a clean state at formal t0.
                self.bounded_fault_detectors[index].reset()
                detector_result = self.bounded_fault_detectors[index].update(
                    0.0, 0.0, 0.0)
            else:
                detector_result = self.bounded_fault_detectors[index].update(
                    0.0, 0.0, detector_signal)
        detector_confirmed = bool(detector_result["detected"])
        if self.bounded_tracking_enabled and mode == MODE_RESILIENT:
            bounded_result = self.bounded_tracking_compensators[index].step(
                1.0 / max(self.update_rate, 1.0), detector_confirmed,
                chi_command, actual_chi, gamma_command, actual_gamma,
                roll_cmd_nominal, pitch_cmd_nominal,
                actual_roll, actual_alpha + actual_gamma,
            )
            roll_cmd_for_safety = bounded_result["roll_cmd_final_pre_safety"]
            pitch_cmd_for_safety = bounded_result["pitch_cmd_final_pre_safety"]
        else:
            bounded_result = disabled_bounded_tracking_result(
                chi_command, actual_chi, gamma_command, actual_gamma,
                roll_cmd_nominal, pitch_cmd_nominal,
                actual_roll, actual_alpha + actual_gamma,
            )
            roll_cmd_for_safety = roll_cmd_nominal
            pitch_cmd_for_safety = pitch_cmd_nominal
        bounded_result["detector_signal"] = detector_signal
        bounded_result["detector_score"] = float(detector_result["score"])
        bounded_result["detector_mode_code"] = {
            "OFF": 0.0,
            "HEALTHY": 0.0,
            "FAST_DOB_COMPENSATION": 1.0,
            "PARAMETER_INVERSE_COMPENSATION": 2.0,
            "A0_PR_RESIDUAL": 3.0,
        }.get(detector_result["mode"], -1.0)
        # Keep the historical diagnostic fields for log compatibility.  In
        # the formal ``off`` mode these are fixed zeros and do not gate known
        # schedule compensation.
        bounded_result["detector_confirmed"] = detector_confirmed
        bounded_result["detector_recovered"] = bool(
            detector_result.get("recovered", False))
        bounded_result["detector_d_hat"] = float(detector_result["d_hat"])
        bounded_result["detector_innovation"] = float(
            detector_result["innovation"])
        bounded_result["detector_threshold"] = float(
            detector_result["detection_threshold"])
        bounded_result["detector_exit_threshold"] = float(
            detector_result["exit_threshold"])
        bounded_result["detector_persistence"] = float(
            detector_result["persistence"])
        bounded_result["detector_sigma"] = float(detector_result["sigma"])
        if a0_result is None:
            a0_result = {
                "p_hat": float("nan"), "r_hat": float("nan"),
                "e_p": float("nan"), "e_q": float("nan"),
                "e_r": float("nan"), "mu_p": float("nan"),
                "mu_r": float("nan"), "sigma_p": float("nan"),
                "sigma_r": float("nan"), "z_p": float("nan"),
                "z_r": float("nan"), "v1_dhat_p": float("nan"),
                "v1_dhat_r": float("nan"), "j_raw": float("nan"),
                "j_plot": float("nan"), "valid": False,
                "prediction_timestamp": float(now.to_sec()),
                "measurement_timestamp": float(now.to_sec()),
                "detector_timestamp": float(now.to_sec()),
            }
        bounded_result["a0_p_hat"] = float(a0_result["p_hat"])
        bounded_result["a0_r_hat"] = float(a0_result["r_hat"])
        bounded_result["a0_e_p"] = float(a0_result["e_p"])
        bounded_result["a0_e_q"] = float(a0_result["e_q"])
        bounded_result["a0_e_r"] = float(a0_result["e_r"])
        bounded_result["a0_mu_p"] = float(a0_result["mu_p"])
        bounded_result["a0_mu_r"] = float(a0_result["mu_r"])
        bounded_result["a0_sigma_p"] = float(a0_result["sigma_p"])
        bounded_result["a0_sigma_r"] = float(a0_result["sigma_r"])
        bounded_result["a0_z_p"] = float(a0_result["z_p"])
        bounded_result["a0_z_r"] = float(a0_result["z_r"])
        bounded_result["v1_dhat_p"] = float(a0_result["v1_dhat_p"])
        bounded_result["v1_dhat_r"] = float(a0_result["v1_dhat_r"])
        bounded_result["j_raw"] = float(a0_result["j_raw"])
        bounded_result["j_plot"] = float(a0_result["j_plot"])
        bounded_result["detector_field_status"] = (
            1.0 if self.detector_mode == A0PRResidualDetector.MODE
            and bool(a0_result["valid"]) else 0.0)
        bounded_result["prediction_timestamp"] = float(
            a0_result["prediction_timestamp"])
        bounded_result["measurement_timestamp"] = float(
            a0_result["measurement_timestamp"])
        bounded_result["detector_timestamp"] = float(
            a0_result["detector_timestamp"])
        self.bounded_tracking_last_diagnostic[index] = bounded_result
        mavros_state = self.mavros_states[index]
        mavros_mode = str(getattr(mavros_state, "mode", "")).upper()
        failsafe = "FAILSAFE" in mavros_mode
        safety_healthy = (
            all(math.isfinite(float(value)) for value in (
                actual_speed, actual_chi, actual_gamma, actual_roll,
                actual_alpha, roll, pitch, yaw))
            and not self.identification_aborted
        )
        attitude_id_result = self.attitude_id.step(
            sim_time,
            roll_cmd_for_safety,
            pitch_cmd_for_safety,
            active=(self.experiment_active and self.control_authority_active
                    and self.fixed_wing_ready and blend_alpha >= 1.0 - 1.0e-9),
            selected_uav=(index + 1 == self.attitude_id.uav_id),
            safety_healthy=safety_healthy,
            failsafe=failsafe,
            approach_abort=self.approach_abort,
            roll_limit=self.applied_bank_limit,
            pitch_limit=float(rospy.get_param("~attitude_id_pitch_limit", 0.65)),
        )
        roll = attitude_id_result["roll_cmd_applied"]
        pitch = attitude_id_result["pitch_cmd_applied"]
        quaternion = quaternion_from_euler(roll, pitch, yaw)
        target.orientation.x = quaternion[0]
        target.orientation.y = quaternion[1]
        target.orientation.z = quaternion[2]
        target.orientation.w = quaternion[3]
        # Frequency synchronization fix: retain the exact last command for a
        # no-new-state timer tick.  The hold path republishes this object
        # without invoking any controller computation.
        if self.r12_event_driven_coherent_control:
            # The worker assembles all four targets off-lock, then commits the
            # complete set atomically after this control pass succeeds.
            if self.r12_staging_targets is not None:
                self.r12_staging_targets[index] = copy.deepcopy(target)
        else:
            with self.lock:
                self.last_control_targets[index] = copy.deepcopy(target)
            self.setpoint_publishers[index].publish(target)
            self._record_r9_setpoint_timing(
                index, now.to_sec(), target, controller_dt_ms, reused=False)
        bank_diag = self.last_bank_limit_diagnostics[index] or {
            "requested_raw": float("nan"),
            "after_angle_limit": float("nan"),
            "after_rate_limit": float("nan"),
            "angle_limit_active": False,
            "rate_limit_active": False,
            "delta_raw": float("nan"),
            "delta_limited": float("nan"),
        }
        derivative_diag = self.last_velocity_derivative_diagnostics[index] or {
            "raw": (float("nan"),) * 3,
            "filtered": (float("nan"),) * 3,
            "dt": float("nan"),
            "term": (float("nan"),) * 3,
        }
        formation_vector = tuple(control_error_vector or (0.0, 0.0, 0.0))
        tracking_vector = tuple(
            float(actual_position[axis]) - float(reference_position[axis])
            for axis in range(3)
        )
        raw_velocity_norm = math.sqrt(sum(
            float(value) * float(value) for value in velocity_command_raw))
        final_velocity_norm = math.sqrt(sum(
            float(value) * float(value) for value in velocity_command))
        actual_velocity_norm = math.sqrt(sum(
            float(value) * float(value) for value in actual_velocity))
        state_age_ms = (
            1000.0 * max(0.0, now.to_sec() - velocity_source_stamp.to_sec())
            if velocity_source_stamp is not None else float("nan")
        )
        actual_ground_speed = math.hypot(
            float(actual_velocity[0]), float(actual_velocity[1]))
        raw_command_speed = math.hypot(
            float(velocity_command_raw[0]), float(velocity_command_raw[1]))
        limited_command_speed = math.hypot(
            float(velocity_command[0]), float(velocity_command[1]))
        paper_tracking_vector = tracking_vector
        paper_graph_vector = self.last_paper_graph_errors[index]
        if paper_graph_vector is None:
            paper_graph_vector = (float("nan"),) * 3
        control_values = {
            "mission_time": float(sim_time), "ros_time": now.to_sec(),
            "uav_id": index + 1, "controller_dt_ms": float(controller_dt_ms),
            "control_updated": 1, "command_held": 0,
            "formation_error_control_x": formation_vector[0],
            "formation_error_control_y": formation_vector[1],
            "formation_error_control_z": formation_vector[2],
            "formation_error_control_norm": math.sqrt(sum(
                value * value for value in formation_vector)),
            "formation_error_raw_x": raw_formation_error[0],
            "formation_error_raw_y": raw_formation_error[1],
            "formation_error_raw_z": raw_formation_error[2],
            "formation_error_effective_x": effective_formation_error[0],
            "formation_error_effective_y": effective_formation_error[1],
            "formation_error_effective_z": effective_formation_error[2],
            "deadband_active_x": deadband_active[0],
            "deadband_active_y": deadband_active[1],
            "deadband_scale_x": deadband_scale[0],
            "deadband_scale_y": deadband_scale[1],
            "formation_error_raw_norm": math.sqrt(sum(
                value * value for value in raw_formation_error)),
            "formation_error_effective_norm": math.sqrt(sum(
                value * value for value in effective_formation_error)),
            "tracking_error_x": tracking_vector[0],
            "tracking_error_y": tracking_vector[1],
            "tracking_error_z": tracking_vector[2],
            "tracking_error_norm": math.sqrt(sum(
                value * value for value in tracking_vector)),
            "velocity_command_raw_x": velocity_command_raw[0],
            "velocity_command_raw_y": velocity_command_raw[1],
            "velocity_command_raw_z": velocity_command_raw[2],
            "velocity_command_raw_norm": raw_velocity_norm,
            "velocity_command_x": velocity_command[0],
            "velocity_command_y": velocity_command[1],
            "velocity_command_z": velocity_command[2],
            "velocity_command_norm": final_velocity_norm,
            "actual_velocity_x": actual_velocity[0],
            "actual_velocity_y": actual_velocity[1],
            "actual_velocity_z": actual_velocity[2],
            "actual_velocity_norm": actual_velocity_norm,
            "actual_speed": actual_speed, "desired_speed": speed_command,
            "speed_error": actual_speed - speed_command,
            "V_ref_excel": float(reference["V"]),
            "Vd_raw": raw_command_speed,
            "Vd_limited": limited_command_speed,
            "V_actual_ground": actual_ground_speed,
            "speed_error_to_reference": actual_ground_speed - float(reference["V"]),
            "speed_error_to_command": actual_ground_speed - limited_command_speed,
            "command_speed_correction_raw": raw_command_speed - float(reference["V"]),
            "command_speed_correction_limited": limited_command_speed - float(reference["V"]),
            "minimum_speed_clamp_active": 1 if minimum_speed_clamp_active else 0,
            "maximum_speed_clamp_active": 1 if maximum_speed_clamp_active else 0,
            "speed_clamp_active": 1 if speed_clamp_active else 0,
            "minimum_speed": self.minimum_speed,
            "maximum_speed": self.maximum_speed,
            "V_air": float("nan"), "V_air_valid": 0,
            "desired_heading_raw": desired_heading_raw,
            "desired_heading_wrapped": desired_heading_wrapped,
            "actual_heading": actual_chi,
            "heading_error_raw": heading_error_raw,
            "heading_error_wrapped": heading_error_wrapped,
            "heading_error_after_deadband": heading_error_after_deadband,
            "bank_actual": -pose_roll_actual,
            "bank_command_raw": bank_diag["requested_raw"],
            "bank_command_after_angle_limit": bank_diag["after_angle_limit"],
            "bank_command_after_rate_limit": bank_diag["after_rate_limit"],
            "bank_angle_limit_active": 1 if bank_diag["angle_limit_active"] else 0,
            "bank_rate_limit_active": 1 if bank_diag["rate_limit_active"] else 0,
            "bank_command_delta_raw": bank_diag["delta_raw"],
            "bank_command_delta_limited": bank_diag["delta_limited"],
            "roll_command": roll, "pitch_command": pitch,
            "yaw_command": yaw, "roll_actual": pose_roll_actual,
            "pitch_actual": pose_pitch_actual, "yaw_actual": pose_yaw_actual,
            "roll_tracking_error": wrap_angle(roll - pose_roll_actual),
            "pitch_tracking_error": wrap_angle(pitch - pose_pitch_actual),
            "p_actual": self.body_rates[index][0],
            "q_actual": self.body_rates[index][1],
            "r_actual": self.body_rates[index][2],
            "desired_gamma": gamma_command, "actual_gamma": actual_gamma,
            "alpha_command": applied_alpha, "alpha_actual": actual_alpha,
            "altitude": actual_position[2], "thrust_raw": thrust_raw_unlimited,
            "thrust_limited": target.thrust,
            "thrust_applied": target.thrust,
            "thrust_limit_active": 1 if thrust_limit_active else 0,
            "thrust_rate_limit_active": 0,
            "derivative_raw_x": derivative_diag["raw"][0],
            "derivative_raw_y": derivative_diag["raw"][1],
            "derivative_filtered_x": derivative_diag["filtered"][0],
            "derivative_filtered_y": derivative_diag["filtered"][1],
            "derivative_term_x": derivative_diag["term"][0],
            "derivative_term_y": derivative_diag["term"][1],
            "derivative_dt_ms": 1000.0 * derivative_diag["dt"]
            if math.isfinite(derivative_diag["dt"]) else float("nan"),
            "state_age_ms": state_age_ms,
            # R14 exact velocity-command decomposition.  The command terms
            # are evaluated with the same effective guidance velocity and
            # neighbor samples that cooperative_velocity_command receives.
            "reference_position_x": reference_position[0],
            "reference_position_y": reference_position[1],
            "reference_position_z": reference_position[2],
            "raw_position_x": actual_position[0],
            "raw_position_y": actual_position[1],
            "raw_position_z": actual_position[2],
            "reference_velocity_x": guidance_velocity[0],
            "reference_velocity_y": guidance_velocity[1],
            "reference_velocity_z": guidance_velocity[2],
            "raw_velocity_x": actual_velocity[0],
            "raw_velocity_y": actual_velocity[1],
            "raw_velocity_z": actual_velocity[2],
            "formation_error_x": r14_formation_error[0],
            "formation_error_y": r14_formation_error[1],
            "formation_error_z": r14_formation_error[2],
            "velocity_error_x": r14_velocity_error[0],
            "velocity_error_y": r14_velocity_error[1],
            "velocity_error_z": r14_velocity_error[2],
            "tracking_term_x": r14_tracking_term[0],
            "tracking_term_y": r14_tracking_term[1],
            "tracking_term_z": r14_tracking_term[2],
            "formation_term_x": r14_formation_term[0],
            "formation_term_y": r14_formation_term[1],
            "formation_term_z": r14_formation_term[2],
            "velocity_term_x": r14_velocity_term[0],
            "velocity_term_y": r14_velocity_term[1],
            "velocity_term_z": r14_velocity_term[2],
            "velocity_command_limited_x": velocity_command[0],
            "velocity_command_limited_y": velocity_command[1],
            "velocity_command_limited_z": velocity_command[2],
            "velocity_command_out_x": velocity_command[0],
            "velocity_command_out_y": velocity_command[1],
            "velocity_command_out_z": velocity_command[2],
            "velocity_command_delta_norm": r15_slew_diag["delta_norm"],
            "velocity_command_slew_active": 1 if r15_slew_diag["active"] else 0,
            "velocity_command_slew_scale": r15_slew_diag["scale"],
            "velocity_command_slew_limit": r15_slew_diag["limit"],
            "velocity_command_raw_r15_x": velocity_command_raw_r15[0],
            "velocity_command_raw_r15_y": velocity_command_raw_r15[1],
            "velocity_command_raw_r15_z": velocity_command_raw_r15[2],
            "desired_heading": desired_heading_wrapped,
            "bank_command_limited": bank_diag["after_rate_limit"],
            "bank_actual": -pose_roll_actual,
            "speed_reference": math.sqrt(sum(
                float(value) * float(value) for value in reference_velocity)),
            "heading_error": heading_error_wrapped,
            "formation_scale": formation_scale,
            "position_gain": self.position_gain,
            "formation_gain": self.formation_gain,
            "velocity_gain": self.velocity_gain,
            "control_updated": 1,
            "command_held": 0,
            "paper_tracking_error_x": paper_tracking_vector[0],
            "paper_tracking_error_y": paper_tracking_vector[1],
            "paper_tracking_error_h": paper_tracking_vector[2],
            "paper_tracking_error_norm": math.sqrt(sum(
                value * value for value in paper_tracking_vector)),
            "paper_graph_error_x": paper_graph_vector[0],
            "paper_graph_error_y": paper_graph_vector[1],
            "paper_graph_error_h": paper_graph_vector[2],
            "paper_graph_error_norm": math.sqrt(sum(
                value * value for value in paper_graph_vector)),
        }
        self._record_r9_control_execution(control_values)
        self._record_r13_control_chain(control_values)
        self._record_r14_velocity_command(control_values)
        self._record_r15_command_slew(control_values)
        self._record_r16_formation_deadband(control_values)
        self._record_r17_1_speed_provenance(control_values)
        self.formal_command_diagnostic_publishers[index].publish(
            Float64MultiArray(data=[
                now.to_sec(), 1.0 if self.experiment_active else 0.0,
                float(sim_time), blend_alpha, float(target.thrust),
                roll, pitch, yaw, speed_command, chi_command, gamma_command,
            ]))
        phase_codes = {
            "idle": 0.0, "taking_off": 1.0, "hover_settle": 2.0,
            "transitioning_to_fixed_wing": 3.0, "pretrack": 4.0,
            "tracking": 5.0, "returning_to_multicopter": 6.0,
            "transition_failed": 7.0,
        }
        axis_codes = {"both": 0.0, "roll_only": 1.0, "pitch_only": 2.0}
        self.attitude_id_diagnostic_publishers[index].publish(
            Float64MultiArray(data=[
                now.to_sec(), float(sim_time), float(index + 1),
                1.0 if attitude_id_result["enabled"] else 0.0,
                float(attitude_id_result["scale"]),
                axis_codes.get(attitude_id_result["axis_mode"], -1.0),
                float(attitude_id_result["envelope"]),
                float(roll_cmd_nominal), float(pitch_cmd_nominal),
                float(attitude_id_result["delta_roll_requested"]),
                float(attitude_id_result["delta_pitch_requested"]),
                float(attitude_id_result["delta_roll_applied"]),
                float(attitude_id_result["delta_pitch_applied"]),
                float(roll), float(pitch),
                float(actual_roll), float(actual_alpha + actual_gamma),
                float(self.body_rates[index][0]), float(self.body_rates[index][1]),
                float(self.body_rates[index][2]), float(actual_speed),
                float(actual_chi), float(actual_gamma), float(actual_position[2]),
                float(target.thrust),
                1.0 if attitude_id_result["command_roll_clipped"] else 0.0,
                1.0 if attitude_id_result["command_pitch_clipped"] else 0.0,
                1.0 if attitude_id_result["roll_rate_limited"] else 0.0,
                1.0 if attitude_id_result["pitch_rate_limited"] else 0.0,
                float(mode), phase_codes.get(self.flight_phase, -1.0),
                1.0 if failsafe else 0.0,
                1.0 if self.approach_abort else 0.0,
            ]))
        self.bounded_tracking_diagnostic_publishers[index].publish(
            Float64MultiArray(data=[
                now.to_sec(), float(sim_time), float(index + 1),
                1.0 if self.bounded_tracking_enabled else 0.0,
                1.0 if bounded_result["detector_confirmed"] else 0.0,
                float(bounded_result["detector_signal"]),
                float(bounded_result["detector_score"]),
                float(bounded_result["detector_mode_code"]),
                float(bounded_result["alpha_comp"]),
                float(bounded_result["e_chi"]),
                float(bounded_result["e_gamma"]),
                float(bounded_result["e_roll"]),
                float(bounded_result["e_pitch"]),
                float(bounded_result["delta_roll_raw"]),
                float(bounded_result["delta_pitch_raw"]),
                float(bounded_result["delta_roll"]),
                float(bounded_result["delta_pitch"]),
                float(roll_cmd_nominal), float(pitch_cmd_nominal),
                float(bounded_result["roll_cmd_final_pre_safety"]),
                float(bounded_result["pitch_cmd_final_pre_safety"]),
                float(roll), float(pitch),
                float(actual_roll), float(actual_alpha + actual_gamma),
                float(self.body_rates[index][0]),
                float(self.body_rates[index][2]),
                1.0 if attitude_id_result["command_roll_clipped"] else 0.0,
                1.0 if attitude_id_result["command_pitch_clipped"] else 0.0,
                1.0 if attitude_id_result["roll_rate_limited"] else 0.0,
                1.0 if attitude_id_result["pitch_rate_limited"] else 0.0,
                float(now.to_sec()),
                float(velocity_source_stamp.to_sec())
                if velocity_source_stamp is not None else float("nan"),
                float(now.to_sec()),
                float(bounded_result["detector_d_hat"]),
                float(bounded_result["detector_innovation"]),
                float(bounded_result["detector_threshold"]),
                float(bounded_result["detector_exit_threshold"]),
                float(bounded_result["detector_persistence"]),
                1.0 if bounded_result["detector_recovered"] else 0.0,
                float(bounded_result["detector_sigma"]),
                float(bounded_result["a0_p_hat"]),
                float(bounded_result["a0_r_hat"]),
                float(bounded_result["a0_e_p"]),
                float(bounded_result["a0_e_q"]),
                float(bounded_result["a0_e_r"]),
                float(bounded_result["a0_mu_p"]),
                float(bounded_result["a0_mu_r"]),
                float(bounded_result["a0_sigma_p"]),
                float(bounded_result["a0_sigma_r"]),
                float(bounded_result["a0_z_p"]),
                float(bounded_result["a0_z_r"]),
                float(bounded_result["v1_dhat_p"]),
                float(bounded_result["v1_dhat_r"]),
                float(bounded_result["j_raw"]),
                float(bounded_result["j_plot"]),
                float(bounded_result["detector_field_status"]),
            ]))

        if (index in LEADER_GATED_RECEIVERS
                and self.leader_forensic_publishers[index] is not None):
            # This controller path has no separate virtual-Leader DT in
            # resilient mode.  ``leader_est`` is therefore the last accepted
            # epoch-gated reference packet; prediction age/confidence are
            # explicit zeros/ones rather than fabricated DT telemetry.
            formation_sum = [0.0, 0.0, 0.0]
            formation_weight = 0.0
            for neighbor_actual, neighbor_reference, weight in neighbors:
                weight = max(0.0, float(weight))
                for axis in range(3):
                    formation_sum[axis] += weight * (
                        (actual_position[axis] - neighbor_actual[axis])
                        - (reference_position[axis] - neighbor_reference[axis]))
                formation_weight += weight
            eg_neighbor = tuple(
                value / formation_weight if formation_weight > 0.0 else 0.0
                for value in formation_sum)
            tracking_error_vector = tuple(
                actual_position[axis] - reference_position[axis]
                for axis in range(3))
            eg_leader = tracking_error_vector if index in LEADER_GATED_RECEIVERS \
                else (0.0, 0.0, 0.0)
            eg_total = tuple(a + b for a, b in zip(eg_neighbor, eg_leader))
            epos = tuple(-value for value in eg_total)
            correction = tuple(
                command - reference_value
                for command, reference_value in zip(
                    velocity_command, reference_velocity))
            correction_terms = decompose_correction(
                correction, reference["chi"], reference["gamma"])
            previous_speed = self.last_forensic_speed_command[index]
            previous_time = self.last_forensic_speed_time[index]
            desired_vdot = 0.0
            if previous_speed is not None and previous_time is not None:
                elapsed = now.to_sec() - previous_time
                if elapsed > 1.0e-9:
                    desired_vdot = (speed_command - previous_speed) / elapsed
            self.last_forensic_speed_command[index] = speed_command
            self.last_forensic_speed_time[index] = now.to_sec()
            raw = self.leader_raw_rows[index] or reference
            # ``reference`` is the causal guidance row selected above.  When
            # the leader link is healthy it is the freshly received row; during
            # a leader DoS it is the same row after
            # ``_predict_stale_reference`` propagation.  Log that actual
            # control input as the estimate instead of the last raw packet so
            # age/confidence and prediction error remain auditable.
            estimated = reference
            stale_age = max(0.0, float(sim_time) - float(raw["Time"]))
            prediction_age = min(stale_age, self.prediction_limit)
            prediction_confidence = (
                math.exp(-self.prediction_decay * stale_age)
                if mode == MODE_RESILIENT else 1.0
            )
            source_timestamp = self.reference_source_timestamps[index]
            receive_timestamp = self.reference_receive_timestamps[index]
            values = [
                now.to_sec(), float(sim_time), float(index + 1),
                float(self.forensic_sample_indices[index]),
                float(self.reference_epochs[index]),
                1.0 if self.experiment_active else 0.0,
                float(source_timestamp if source_timestamp is not None else now.to_sec()),
                float(receive_timestamp.to_sec()
                      if receive_timestamp is not None else now.to_sec()),
                float(self.reference_sequences[index]),
                float(self.reference_epochs[index]),
            ]
            values.extend(float(raw[field]) for field in
                          ("x", "y", "h", "V", "chi", "gamma"))
            values.extend(float(estimated[field]) for field in
                          ("x", "y", "h", "V", "chi", "gamma"))
            values.extend((float(prediction_age),
                           float(prediction_confidence)))
            values.extend(eg_neighbor)
            values.extend(eg_leader)
            values.extend(eg_total)
            values.extend(epos)
            values.extend((
                float(correction_terms["c_along"]),
                float(correction_terms["c_cross"]),
                float(correction_terms["c_normal"]),
                float(reference["V"]), float(speed_command),
                float(desired_vdot), float(applied_thrust),
                float(target.thrust),
            ))
            if len(values) != LEADER_FORENSIC_MESSAGE_LENGTH:
                raise RuntimeError(
                    "leader forensic schema has %d values; expected %d"
                    % (len(values), LEADER_FORENSIC_MESSAGE_LENGTH))
            self.forensic_sample_indices[index] += 1
            self.leader_forensic_publishers[index].publish(
                Float64MultiArray(data=values))

        if dt_speed_result is not None:
            pose_quaternion = pose.pose.orientation
            _roll_measured, pitch_measured, _yaw_measured = euler_from_quaternion((
                pose_quaternion.x, pose_quaternion.y,
                pose_quaternion.z, pose_quaternion.w,
            ))
            source_timestamp = (
                velocity_source_stamp.to_sec()
                if velocity_source_stamp is not None else 0.0
            )
            if source_timestamp <= 0.0:
                source_timestamp = now.to_sec()
            receive_timestamp = (
                velocity_receive_stamp.to_sec()
                if velocity_receive_stamp is not None else float("nan")
            )
            sample_index = self.dt_speed_sample_indices[index]
            self.dt_speed_sample_indices[index] += 1
            acceleration_time = now.to_sec()
            previous_speed = self.last_adapter_speeds[index]
            previous_time = self.last_adapter_speed_times[index]
            if previous_speed is not None and previous_time is not None:
                acceleration_dt = acceleration_time - previous_time
                if acceleration_dt > 1.0e-4:
                    raw_realized = ((actual_speed - previous_speed)
                                    / acceleration_dt)
                    self.filtered_realized_acceleration[index] = (
                        0.15 * raw_realized
                        + 0.85 * self.filtered_realized_acceleration[index])
            self.last_adapter_speeds[index] = actual_speed
            self.last_adapter_speed_times[index] = acceleration_time
            reason_codes = {
                "none": 0.0, "model_envelope_negative": 1.0,
                "model_envelope_positive": 2.0,
                "thrust_envelope": 3.0, "rate_limit_negative": 4.0,
                "rate_limit_positive": 5.0,
            }
            physical_limited = (target.thrust <= self.minimum_thrust + 1.0e-9
                                or target.thrust >= self.maximum_thrust - 1.0e-9)
            self.dt_speed_diagnostic_publishers[index].publish(
                Float64MultiArray(data=[
                    float(sim_time), source_timestamp, receive_timestamp,
                    now.to_sec(), float(round(reference["Time"] * self.update_rate)),
                    float(sample_index), float(reference["V"]), speed_command,
                    actual_speed, actual_speed - speed_command,
                    float(dt_speed_result["reference_speed_derivative"]),
                    float(dt_speed_result["desired_x2dot"][0]),
                    float(dt_speed_result["u_nom"][0]),
                    float(dt_speed_result["u_eff_cmd"][0]),
                    float(target.thrust), float(pitch_measured), actual_gamma,
                    float(actual_position[2]),
                    float(adapter_result.get("requested_acceleration", float("nan"))),
                    float(adapter_result.get("achievable_acceleration", float("nan"))
                          if adapter_result.get("achievable_acceleration") is not None
                          else float("nan")),
                    float(adapter_result.get("commanded_acceleration",
                                             adapter_result.get("achievable_acceleration",
                                                                float("nan")))
                          if adapter_result.get("achievable_acceleration") is not None
                          else float("nan")),
                    float(self.filtered_realized_acceleration[index]),
                    float(adapter_result.get("u_trim", float("nan"))),
                    float(adapter_result.get("u_dynamic", float("nan"))),
                    float(adapter_result.get("raw_thrust", float("nan"))),
                    float(target.thrust), float("nan"),
                    1.0 if adapter_result.get("model_envelope_limited", False) else 0.0,
                    0.0,
                    1.0 if adapter_result.get("rate_limited", False) else 0.0,
                    1.0 if adapter_result.get("limited", False) else 0.0,
                    1.0 if physical_limited else 0.0,
                    reason_codes.get(adapter_result.get("limit_reason", "none"), -1.0),
                    float(actual_alpha + actual_gamma),
                ])
            )

        # Experiment time is independent of a potentially DoS-stale Leader
        # reference.  This keeps telemetry causal and its time axis monotonic
        # while the controller still acts on the information it actually
        # received.
        time_value = float(sim_time)
        if self.experiment_active:
            self.nominal_publishers[index].publish(
                Float64MultiArray(data=[time_value] + list(nominal))
            )
            self.precompensated_publishers[index].publish(
                Float64MultiArray(data=[time_value] + list(precompensated))
            )
            self.applied_publishers[index].publish(
                Float64MultiArray(data=[time_value] + list(applied))
            )
            self.actuator_fault_diagnostic_publishers[index].publish(
                Float64MultiArray(data=(
                    [time_value, float(index + 1),
                     1.0 if fault_label_active else 0.0]
                    + [float(value) for value in nominal]
                    + [float(value) for value in rho]
                    + [float(value) for value in bias]
                    + [float(value) for value in applied]
                ))
            )
            self.oracle_fault_diagnostic_publishers[index].publish(
                Float64MultiArray(data=(
                    [time_value, float(index + 1),
                     1.0 if self.oracle_upper_bound_enabled else 0.0,
                     1.0 if oracle_active else 0.0,
                     1.0 if fault_label_active else 0.0,
                     1.0 if convention_a else 0.0]
                    + [float(value) for value in nominal]
                    + [float(value) for value in oracle_pre_raw]
                    + [float(value) for value in oracle_pre_limited]
                    + [float(value) for value in rho]
                    + [float(value) for value in bias]
                    + [float(value) for value in applied]
                    + [float(applied[channel] - nominal[channel])
                       for channel in range(3)]
                    + [1.0 if value else 0.0 for value in oracle_saturated]
                    + [1.0 if any(oracle_saturated) else 0.0,
                       1.0, 80.0, 0.35, float(self.applied_bank_limit),
                       float(self.graceful_degradation_uav_index + 1),
                       1.0 if degraded_lateral_active else 0.0,
                       float(formation_scale)]
                ))
            )
            if (self.fault_compensation_mode == "adaptive"
                    and self.adaptive_last_diagnostic[index] is not None):
                lam, bhat, ueff, residual, x2dot = (
                    self.adaptive_last_diagnostic[index]
                )
                self.fault_estimator_publishers[index].publish(
                    Float64MultiArray(data=(
                        [time_value, 1.0 if fault_label_active else 0.0]
                        + list(lam) + list(bhat) + list(ueff)
                        + list(residual) + list(x2dot)
                    ))
                )
            self.actual_state_publishers[index].publish(
                Float64MultiArray(
                    data=[
                        time_value, actual_position[0], actual_position[1],
                        actual_position[2], actual_speed, actual_chi,
                        actual_gamma, actual_roll, actual_alpha, 0.0,
                        tracking_error, formation_error, float(mode),
                    ]
                )
            )
            self.kinematics_publishers[index].publish(
                Float64MultiArray(
                    data=([time_value] + list(reference_velocity)
                          + list(reference_acceleration) + list(angular_rate)
                          + list(angular_acceleration))
                )
            )

    def _record_r9_setpoint_timing(self, index, controller_tick_time,
                                   target, controller_dt_ms, reused):
        """Buffer publication timing; never write or flush in the timer."""
        if not self.r9_diagnostics_enabled:
            return
        publish_time = rospy.Time.now().to_sec()
        previous = self.r9_last_setpoint_publish_times[index]
        interval_ms = (
            1000.0 * (publish_time - previous)
            if previous is not None else float("nan")
        )
        sequence = self.r9_setpoint_sequences[index]
        self.r9_setpoint_sequences[index] += 1
        self.r9_last_setpoint_publish_times[index] = publish_time
        roll_cmd, pitch_cmd, yaw_cmd = euler_from_quaternion((
            target.orientation.x, target.orientation.y,
            target.orientation.z, target.orientation.w,
        ))
        row = [
            index + 1, float(controller_tick_time), publish_time, interval_ms,
            1000.0 * (publish_time - float(controller_tick_time)), sequence,
            1 if reused else 0, float(roll_cmd), float(pitch_cmd),
            float(yaw_cmd),
            float(target.thrust), float(controller_dt_ms),
        ]
        with self.timing_rows_lock:
            self.setpoint_timing_rows.append(row)
            if len(self.setpoint_timing_rows) > 100000:
                del self.setpoint_timing_rows[:-100000]

    def _record_r9_control_execution(self, values):
        """Buffer one complete control-chain row and remember its command."""
        if not self.r9_diagnostics_enabled:
            return
        index = int(values["uav_id"]) - 1
        row = [values.get(name, "") for name in CONTROL_EXECUTION_COLUMNS]
        with self.timing_rows_lock:
            self.control_execution_rows.append(row)
            if len(self.control_execution_rows) > 100000:
                del self.control_execution_rows[:-100000]
        self.r9_last_control_execution[index] = dict(values)

    def _record_r13_control_chain(self, values):
        """Buffer only the small R13 sensitivity-test signal set."""
        if not self.r13_control_chain_diagnostics_enabled:
            return
        raw = (float(values.get("derivative_raw_x", float("nan"))),
               float(values.get("derivative_raw_y", float("nan"))))
        filtered = (float(values.get("derivative_filtered_x", float("nan"))),
                    float(values.get("derivative_filtered_y", float("nan"))))
        term = (float(values.get("derivative_term_x", float("nan"))),
                float(values.get("derivative_term_y", float("nan"))))
        values = dict(values)
        values["derivative_raw_norm"] = math.sqrt(sum(x * x for x in raw))
        values["derivative_filtered_norm"] = math.sqrt(sum(x * x for x in filtered))
        values["derivative_term_norm"] = math.sqrt(sum(x * x for x in term))
        row = [values.get(name, float("nan"))
               for name in R13_CONTROL_CHAIN_COLUMNS]
        with self.timing_rows_lock:
            self.r13_control_chain_rows.append(row)
            if len(self.r13_control_chain_rows) > 100000:
                del self.r13_control_chain_rows[:-100000]

    def _record_r14_velocity_command(self, values):
        """Buffer the R14 feedback-term decomposition without disk IO."""
        if not self.r14_velocity_command_diagnostics_enabled:
            return
        row = [values.get(name, float("nan"))
               for name in R14_VELOCITY_COMMAND_COLUMNS]
        with self.timing_rows_lock:
            self.r14_velocity_command_rows.append(row)
            if len(self.r14_velocity_command_rows) > 100000:
                del self.r14_velocity_command_rows[:-100000]

    def _record_r15_command_slew(self, values):
        """Buffer pre/post-slew command signals for the R15 single test."""
        if not self.r15_command_slew_diagnostics_enabled:
            return
        values = dict(values)
        for axis in ("x", "y", "z"):
            values["velocity_command_raw_" + axis] = values.get(
                "velocity_command_raw_r15_" + axis, float("nan"))
        values["formation_error_norm"] = math.sqrt(sum(
            float(values.get("formation_error_" + axis, float("nan"))) ** 2
            for axis in ("x", "y", "z")))
        row = [values.get(name, float("nan"))
               for name in R15_COMMAND_SLEW_COLUMNS]
        with self.timing_rows_lock:
            self.r15_command_slew_rows.append(row)
            if len(self.r15_command_slew_rows) > 100000:
                del self.r15_command_slew_rows[:-100000]

    def _record_r16_formation_deadband(self, values):
        """Buffer raw/effective formation errors for the R16 test."""
        if not self.r16_formation_deadband_diagnostics_enabled:
            return
        row = [values.get(name, float("nan"))
               for name in R16_FORMATION_DEADBAND_COLUMNS]
        with self.timing_rows_lock:
            self.r16_formation_deadband_rows.append(row)
            if len(self.r16_formation_deadband_rows) > 100000:
                del self.r16_formation_deadband_rows[:-100000]

    def _record_r17_1_speed_provenance(self, values):
        """Buffer opt-in Vref -> command -> ground-speed provenance."""
        if not self.r17_1_speed_provenance_enabled or not self.experiment_active:
            return
        row = [values.get(name, float("nan"))
               for name in R17_1_SPEED_PROVENANCE_COLUMNS]
        with self.timing_rows_lock:
            self.r17_1_speed_provenance_rows.append(row)
            if len(self.r17_1_speed_provenance_rows) > 100000:
                del self.r17_1_speed_provenance_rows[:-100000]

    def _record_r17_2_speed_demand(self, values):
        """Buffer opt-in stage-by-stage speed-demand decomposition."""
        if (not self.r17_2_speed_demand_decomposition_enabled
                or not self.experiment_active):
            return
        row = [values.get(name, float("nan"))
               for name in R17_2_SPEED_DEMAND_COLUMNS]
        with self.timing_rows_lock:
            self.r17_2_speed_demand_rows.append(row)
            if len(self.r17_2_speed_demand_rows) > 100000:
                del self.r17_2_speed_demand_rows[:-100000]

    def _record_r9_control_hold(self, index, now, sim_time,
                                controller_dt_ms, target):
        """Record a republished command without changing its control value."""
        if not self.r9_diagnostics_enabled:
            return
        previous = self.r9_last_control_execution[index]
        if previous is None:
            values = {name: float("nan") for name in CONTROL_EXECUTION_COLUMNS}
            values.update({
                "mission_time": float(sim_time), "ros_time": now.to_sec(),
                "uav_id": index + 1, "controller_dt_ms": controller_dt_ms,
                "control_updated": 0, "command_held": 1,
            })
        else:
            values = dict(previous)
            values.update({
                "mission_time": float(sim_time), "ros_time": now.to_sec(),
                "controller_dt_ms": controller_dt_ms,
                "control_updated": 0, "command_held": 1,
            })
        self._record_r9_control_execution(values)

    def _hold_last_commands(self, now, controller_dt_ms=float("nan"),
                            sim_time=0.0):
        """Publish the previous command without recomputing from old state."""
        with self.lock:
            commands = [copy.deepcopy(value) for value in self.last_control_targets]
        for index in self.controlled_uav_ids:
            command = commands[index]
            if command is None or self.setpoint_publishers[index] is None:
                continue
            command.header.stamp = now
            self.setpoint_publishers[index].publish(command)
            self._record_r9_setpoint_timing(
                index, now.to_sec(), command, controller_dt_ms, reused=True)
            self._record_r9_control_hold(
                index, now, sim_time, controller_dt_ms, command)

    @staticmethod
    def _r11d_mask_code(flags):
        """Encode UAV1..UAV4 boolean flags as a compact integer mask."""
        return sum((1 << index) for index, enabled in enumerate(flags)
                   if enabled)

    def _r11d_snapshot_facts(self, now, snapshots):
        """Return validity/age/skew facts for one immutable snapshot set.

        The existing ``state_alignment_max_age`` is the only validated
        freshness window in the controller.  R11-D deliberately reuses it as
        the group source-skew limit instead of introducing a new threshold.
        No signal filtering, prediction, or threshold widening occurs here.
        """
        now_seconds = now.to_sec()
        measurement_ages = [float("nan")] * len(UAV_NAMES)
        cache_ages = [float("nan")] * len(UAV_NAMES)
        valid_flags = [False] * len(UAV_NAMES)
        for index, snapshot in enumerate(snapshots):
            if snapshot is None:
                continue
            try:
                source_stamp = float(snapshot.stamp.to_sec())
                receive_time = float(snapshot.recv_time.to_sec())
                measurement_age = max(0.0, now_seconds - source_stamp)
                cache_age = max(0.0, now_seconds - receive_time)
                finite_values = (
                    source_stamp, receive_time,
                    float(snapshot.pose.pose.position.x),
                    float(snapshot.pose.pose.position.y),
                    float(snapshot.pose.pose.position.z),
                    float(snapshot.velocity.twist.linear.x),
                    float(snapshot.velocity.twist.linear.y),
                    float(snapshot.velocity.twist.linear.z),
                )
                finite = all(math.isfinite(value)
                             for value in finite_values)
                measurement_ages[index] = measurement_age
                cache_ages[index] = cache_age
                valid_flags[index] = bool(
                    finite
                    and measurement_age <= self.state_alignment_max_age
                    and cache_age <= self.state_alignment_max_age
                )
            except (AttributeError, TypeError, ValueError):
                continue
        finite_stamps = [
            float(snapshots[index].stamp.to_sec())
            for index in self.controlled_uav_ids
            if snapshots[index] is not None
            and math.isfinite(float(snapshots[index].stamp.to_sec()))
        ]
        source_skew = (
            max(finite_stamps) - min(finite_stamps)
            if len(finite_stamps) == len(self.controlled_uav_ids)
            else float("nan")
        )
        source_skew_ok = (
            math.isfinite(source_skew)
            and source_skew <= self.state_alignment_max_age
        )
        complete = all(
            snapshots[index] is not None for index in self.controlled_uav_ids
        )
        valid_complete = all(
            valid_flags[index] for index in self.controlled_uav_ids
        )
        return (measurement_ages, cache_ages, valid_flags, source_skew,
                complete, valid_complete, source_skew_ok)

    def _r11d_hold_reason(self, snapshots, valid_flags, source_skew,
                          source_skew_ok, complete, valid_complete,
                          has_new_complete_snapshot):
        """Classify a state-consumption HOLD without hiding its cause."""
        if not complete:
            return "MISSING_SNAPSHOT"
        if not valid_complete:
            # Distinguish finite-but-old data from malformed/non-finite data.
            for index in self.controlled_uav_ids:
                if snapshots[index] is None or not valid_flags[index]:
                    snapshot = snapshots[index]
                    if snapshot is None:
                        return "MISSING_SNAPSHOT"
                    try:
                        values = (
                            float(snapshot.stamp.to_sec()),
                            float(snapshot.recv_time.to_sec()),
                            float(snapshot.pose.pose.position.x),
                            float(snapshot.pose.pose.position.y),
                            float(snapshot.pose.pose.position.z),
                            float(snapshot.velocity.twist.linear.x),
                            float(snapshot.velocity.twist.linear.y),
                            float(snapshot.velocity.twist.linear.z),
                        )
                        if not all(math.isfinite(value) for value in values):
                            return "INVALID_STATE"
                    except (AttributeError, TypeError, ValueError):
                        return "INVALID_STATE"
                    return "STALE_MEASUREMENT"
        if not source_skew_ok:
            return "SOURCE_SKEW_TOO_LARGE"
        if (self.r11d_state_consumption_mode == "LEGACY_FRESH_SEQ_GATE"
                and not has_new_complete_snapshot):
            return "NO_NEW_SEQ"
        return "NONE"

    def _append_timing_row(self, index, now, snapshot, snapshot_generated,
                           control_updated, skip_no_new_state,
                           controller_exec_ms=None, seq_changed=None,
                           snapshot_reused=False, measurement_age_ms=None,
                           cache_age_ms=None, valid_state=None,
                           group_source_skew_ms=None, new_mask=0,
                           reuse_mask=0, valid_mask=0, hold_reason="NONE"):
        """Buffer one timing row without doing any file IO in a callback."""
        if snapshot is None:
            msg_stamp = snapshot_time = state_age_ms = snapshot_seq = ""
            source_stamp = receive_time = ""
            measurement_age = cache_age = ""
        else:
            msg_stamp = snapshot.stamp.to_sec()
            snapshot_time = snapshot.recv_time.to_sec()
            state_age_ms = 1000.0 * max(0.0, now.to_sec() - msg_stamp)
            snapshot_seq = snapshot.seq
            source_stamp = msg_stamp
            receive_time = snapshot_time
            measurement_age = (
                float(measurement_age_ms)
                if measurement_age_ms is not None else state_age_ms
            )
            cache_age = (
                float(cache_age_ms)
                if cache_age_ms is not None else
                1000.0 * max(0.0, now.to_sec() - snapshot_time)
            )
        row = [
            now.to_sec(), index + 1,
            msg_stamp,
            self.last_odom_callback_enter_ros[index] or "",
            self.last_odom_callback_exit_ros[index] or "",
            snapshot_time,
            (1000.0 * self.last_odom_msg_dt[index]
             if self.last_odom_msg_dt[index] is not None else ""),
            (1000.0 * self.last_odom_callback_dt[index]
             if self.last_odom_callback_dt[index] is not None else ""),
            (self.last_odom_callback_latency_ms[index]
             if self.last_odom_callback_latency_ms[index] is not None else ""),
            (self.last_odom_callback_exec_ms[index]
             if self.last_odom_callback_exec_ms[index] is not None else ""),
            snapshot_seq,
            1 if snapshot_generated else 0,
            now.to_sec(),
            state_age_ms,
            (controller_exec_ms if controller_exec_ms is not None else ""),
            1 if snapshot_generated else 0,
            1 if control_updated else 0,
            1 if skip_no_new_state else 0,
            "",
            (1 if seq_changed else 0) if seq_changed is not None else "",
            1 if snapshot_reused else 0,
            source_stamp,
            receive_time,
            measurement_age,
            cache_age,
            (1 if valid_state else 0) if valid_state is not None else "",
            (float(group_source_skew_ms)
             if group_source_skew_ms is not None else ""),
            int(new_mask), int(reuse_mask), int(valid_mask),
            str(hold_reason),
        ]
        with self.timing_rows_lock:
            self.timing_rows.append(row)
            # Four UAVs at 50 Hz for a 90 s run are only 18,000 rows.  Keep a
            # generous bound so an interrupted run cannot grow without limit.
            if len(self.timing_rows) > 50000:
                del self.timing_rows[:-50000]

    def _append_reference_timing_row(
            self, now, sim_time, source_timestamps, sequences,
            receive_timestamps, control_updated):
        now_seconds = now.to_sec()
        sources = [
            float(value) if value is not None else float("nan")
            for value in source_timestamps
        ]
        ages = [
            1000.0 * max(0.0, now_seconds - value)
            if math.isfinite(value) else float("nan")
            for value in sources
        ]
        receive_ages = [
            1000.0 * max(0.0, now_seconds - value.to_sec())
            if value is not None else float("nan")
            for value in receive_timestamps
        ]
        finite_sources = [value for value in sources if math.isfinite(value)]
        source_skew_ms = (
            1000.0 * (max(finite_sources) - min(finite_sources))
            if finite_sources else float("nan")
        )
        valid_sequences = [int(value) for value in sequences if value >= 0]
        sequence_delta = (
            max(valid_sequences) - min(valid_sequences)
            if valid_sequences else -1
        )
        same_group = bool(
            len(valid_sequences) == len(UAV_NAMES)
            and sequence_delta == 0
            and len(finite_sources) == len(UAV_NAMES)
            and source_skew_ms <= 1.0e-3
        )
        row = ([now_seconds, float(sim_time)] + sources
               + [int(value) for value in sequences] + ages + receive_ages
               + [source_skew_ms, sequence_delta, 1 if same_group else 0,
                  1 if control_updated else 0])
        with self.timing_rows_lock:
            self.reference_timing_rows.append(row)
            if len(self.reference_timing_rows) > 15000:
                del self.reference_timing_rows[:-15000]

    def _append_formation_timing_row(
            self, now, sim_time, uav_index, control_error, atomic_error,
            control_vector, atomic_vector):
        row = [
            now.to_sec(), float(sim_time), uav_index + 1,
            float(control_error), float(atomic_error),
            float(control_error - atomic_error),
        ] + list(control_vector) + list(atomic_vector)
        with self.timing_rows_lock:
            self.formation_timing_rows.append(row)
            if len(self.formation_timing_rows) > 50000:
                del self.formation_timing_rows[:-50000]

    def _append_network_timing_rows(
            self, now, sim_time, diagnostics, control_error, atomic_error):
        rows = []
        for item in diagnostics:
            rows.append([
                now.to_sec(), float(sim_time), item["receiver"] + 1,
                item["sender"] + 1, item["source_stamp"],
                item["source_sequence"], item["controller_receive_time"],
                item["measurement_age_ms"], item["transport_age_ms"],
                item["cache_age_ms"],
                1 if item["new_neighbor_state"] else 0,
            ] + list(item["raw_position"])
              + list(item["aligned_position"])
              + list(item["velocity"])
              + [item["self_source_stamp"], item["self_neighbor_skew_ms"],
                 item["neighbor_measurement_skew_ms"], float(control_error),
                 float(atomic_error), float(control_error - atomic_error)])
        with self.timing_rows_lock:
            self.network_timing_rows.extend(rows)
            if len(self.network_timing_rows) > 100000:
                del self.network_timing_rows[:-100000]

    def _record_r10_state_continuity(
            self, now, sim_time, index, snapshot, pose, velocity, offset):
        """Record raw MAVROS state continuity for one UAV at one tick.

        The continuity residual compares the measured raw-position delta
        against a trapezoidal velocity integral.  A large residual means the
        raw position jumped in a way velocity cannot explain; a small residual
        means the raw motion is physically consistent.  Aligned position is
        recorded but deliberately not used for the physical-continuity check.
        """
        if not self.r10_diagnostics_enabled:
            return
        now_seconds = now.to_sec()
        raw_local = self._pose_tuple(pose)
        velocity_vec = self._velocity_tuple(velocity)
        stamp = snapshot.stamp.to_sec()
        aligned_local = causal_align_position(
            raw_local, velocity_vec, stamp, now_seconds,
            self.state_alignment_max_age)
        raw_world = tuple(
            value + correction
            for value, correction in zip(raw_local, offset))
        aligned_world = tuple(
            value + correction
            for value, correction in zip(aligned_local, offset))
        alignment_requested_age = max(0.0, now_seconds - stamp)
        alignment_used_age = min(
            alignment_requested_age, self.state_alignment_max_age)
        alignment_clamped = (
            alignment_requested_age > self.state_alignment_max_age + 1.0e-12)

        previous = self.r10_previous_self_state[index]
        current = {
            "seq": int(snapshot.seq),
            "stamp": stamp,
            "raw_position": raw_world,
            "aligned_position": aligned_world,
            "velocity": velocity_vec,
        }
        nan = float("nan")
        source_seq_delta = nan
        source_stamp_delta_ms = nan
        delta_position = (nan, nan, nan)
        expected_delta = (nan, nan, nan)
        continuity_residual = (nan, nan, nan)
        continuity_residual_norm = nan
        if previous is not None:
            source_seq_delta = current["seq"] - previous["seq"]
            source_dt = stamp - previous["stamp"]
            if source_dt > 0.0:
                source_stamp_delta_ms = 1000.0 * source_dt
                delta_position = tuple(
                    current["raw_position"][axis]
                    - previous["raw_position"][axis]
                    for axis in range(3))
                expected_delta = tuple(
                    0.5 * (previous["velocity"][axis]
                           + current["velocity"][axis]) * source_dt
                    for axis in range(3))
                continuity_residual = tuple(
                    delta_position[axis] - expected_delta[axis]
                    for axis in range(3))
                continuity_residual_norm = math.sqrt(sum(
                    value * value for value in continuity_residual))

        row = [
            now_seconds, float(sim_time), index + 1,
            current["seq"], source_seq_delta, stamp,
            source_stamp_delta_ms,
            1000.0 * max(0.0, now_seconds - stamp),
        ] + list(raw_world) + list(aligned_world) + list(velocity_vec) \
          + list(delta_position) + list(expected_delta) \
          + list(continuity_residual) + [continuity_residual_norm,
            1000.0 * alignment_requested_age,
            1000.0 * alignment_used_age,
            1 if alignment_clamped else 0]
        with self.timing_rows_lock:
            self.state_continuity_rows.append(row)
            if len(self.state_continuity_rows) > 200000:
                del self.state_continuity_rows[:-200000]
        self.r10_previous_self_state[index] = current

    def _record_r10_formation_edges(
            self, now, sim_time, receiver, actual_positions, actual_velocities,
            neighbors, neighbor_diagnostics, guidance_references,
            reference_sequences, snapshot_sequences, state_snapshot_stamps,
            offsets, poses, velocities):
        """Decompose one receiver's formation error into per-edge rows.

        This is diagnostics-only: it never touches the control output.  It
        zips ``neighbors`` and ``neighbor_diagnostics``, which are appended in
        the same loop and same order inside ``_neighbor_samples``.
        """
        if not self.r10_diagnostics_enabled:
            return
        now_seconds = now.to_sec()

        # Self side, unified to the Excel/world mission frame (matching the
        # controller's _world_position).  raw/aligned/controller are kept
        # distinct so the analyzer cannot confuse them.
        self_raw_local = self._pose_tuple(poses[receiver])
        self_velocity = actual_velocities[receiver]
        self_stamp = state_snapshot_stamps[receiver].to_sec()
        self_alignment_requested_age = max(0.0, now_seconds - self_stamp)
        self_alignment_used_age = min(
            self_alignment_requested_age, self.state_alignment_max_age)
        self_aligned_local = causal_align_position(
            self_raw_local, self_velocity, self_stamp, now_seconds,
            self.state_alignment_max_age)
        self_offset = offsets[receiver]
        self_raw_world = tuple(
            value + correction
            for value, correction in zip(self_raw_local, self_offset))
        self_aligned_world = tuple(
            value + correction
            for value, correction in zip(self_aligned_local, self_offset))
        self_controller_world = tuple(actual_positions[receiver])
        self_alignment_delta = tuple(
            self_aligned_world[axis] - self_raw_world[axis]
            for axis in range(3))
        self_alignment_delta_norm = math.sqrt(sum(
            value * value for value in self_alignment_delta))

        self_seq = snapshot_sequences[receiver]
        self_reference = self._reference_position(
            guidance_references[receiver])
        self_reference_seq = reference_sequences[receiver]

        self_prev_source = self.r10_previous_network_source.get(
            ("self", receiver))
        self_seq_delta = (
            self_seq - self_prev_source[0]
            if self_prev_source is not None else float("nan"))
        self_stamp_delta_ms = (
            1000.0 * (self_stamp - self_prev_source[1])
            if self_prev_source is not None
            and self_stamp > self_prev_source[1] else float("nan"))
        self.r10_previous_network_source[("self", receiver)] = (
            self_seq, self_stamp)

        active_neighbor_count = sum(
            1 for _, _, weight in neighbors if weight > 0.0)
        total_weight = sum(
            max(0.0, float(weight)) for _, _, weight in neighbors)

        nan = float("nan")
        rows = []
        for sample, diag in zip(neighbors, neighbor_diagnostics):
            neighbor_position, neighbor_reference, weight = sample
            sender = diag["sender"]

            neighbor_raw_world = diag["raw_world_position"]
            neighbor_aligned_world = diag["aligned_world_position"]
            neighbor_controller_world = neighbor_position
            neighbor_velocity = diag["velocity"]

            neighbor_seq = diag["source_sequence"]
            neighbor_stamp = diag["source_stamp"]
            prev_neighbor_source = self.r10_previous_network_source.get(
                (sender, receiver))
            neighbor_seq_delta = (
                neighbor_seq - prev_neighbor_source[0]
                if prev_neighbor_source is not None else nan)
            neighbor_stamp_delta_ms = (
                1000.0 * (neighbor_stamp - prev_neighbor_source[1])
                if prev_neighbor_source is not None
                and neighbor_stamp > prev_neighbor_source[1] else nan)
            self.r10_previous_network_source[(sender, receiver)] = (
                neighbor_seq, neighbor_stamp)

            neighbor_alignment_delta = tuple(
                neighbor_aligned_world[axis] - neighbor_raw_world[axis]
                for axis in range(3))
            neighbor_alignment_delta_norm = math.sqrt(sum(
                value * value for value in neighbor_alignment_delta))

            relative_velocity = tuple(
                self_velocity[axis] - neighbor_velocity[axis]
                for axis in range(3))
            relative_velocity_norm = math.sqrt(sum(
                value * value for value in relative_velocity))

            neighbor_reference_seq = reference_sequences[sender]

            actual_relative = tuple(
                self_controller_world[axis] - neighbor_controller_world[axis]
                for axis in range(3))
            reference_relative = tuple(
                self_reference[axis] - neighbor_reference[axis]
                for axis in range(3))
            edge_error = tuple(
                actual_relative[axis] - reference_relative[axis]
                for axis in range(3))
            edge_error_norm = math.sqrt(sum(
                value * value for value in edge_error))
            weighted_edge_error = tuple(
                float(weight) * value for value in edge_error)

            edge_key = (receiver, sender)
            prev_edge = self.r10_previous_edge_state.get(edge_key)
            measured_delta = (nan, nan, nan)
            predicted_delta = (nan, nan, nan)
            motion_residual = (nan, nan, nan)
            motion_residual_norm = nan
            if prev_edge is not None:
                dt = now_seconds - prev_edge["time"]
                if dt > 0.0:
                    measured_delta = tuple(
                        actual_relative[axis]
                        - prev_edge["actual_relative"][axis]
                        for axis in range(3))
                    predicted_delta = tuple(
                        0.5 * (prev_edge["relative_velocity"][axis]
                               + relative_velocity[axis]) * dt
                        for axis in range(3))
                    motion_residual = tuple(
                        measured_delta[axis] - predicted_delta[axis]
                        for axis in range(3))
                    motion_residual_norm = math.sqrt(sum(
                        value * value for value in motion_residual))
            self.r10_previous_edge_state[edge_key] = {
                "time": now_seconds,
                "actual_relative": actual_relative,
                "relative_velocity": relative_velocity,
            }

            weight_val = max(0.0, float(weight))
            row = [
                now_seconds, float(sim_time), receiver + 1, sender + 1,
                weight_val, 1 if weight_val > 0.0 else 0,
                active_neighbor_count, total_weight,
                self_seq, neighbor_seq, self_stamp, neighbor_stamp,
                self_seq_delta, neighbor_seq_delta,
                self_stamp_delta_ms, neighbor_stamp_delta_ms,
            ] + list(self_raw_world) + list(neighbor_raw_world) \
              + list(self_aligned_world) + list(neighbor_aligned_world) \
              + list(self_alignment_delta) + [self_alignment_delta_norm] \
              + list(neighbor_alignment_delta) + [neighbor_alignment_delta_norm] \
              + list(self_velocity) + list(neighbor_velocity) \
              + list(relative_velocity) + [relative_velocity_norm] \
              + list(self_reference) + list(neighbor_reference) \
              + [self_reference_seq, neighbor_reference_seq] \
              + list(actual_relative) + list(reference_relative) \
              + list(edge_error) + [edge_error_norm] \
              + list(weighted_edge_error) \
              + [diag["measurement_age_ms"], diag["transport_age_ms"],
                 diag["cache_age_ms"],
                 diag["alignment_requested_age_ms"],
                 diag["alignment_used_age_ms"],
                 1 if diag["alignment_clamped"] else 0,
                 1 if diag["link_stale"] else 0,
                 1 if diag["predictor_active"] else 0,
                 diag["prediction_horizon_ms"],
                 1 if diag["new_neighbor_state"] else 0] \
              + list(self_controller_world) + list(neighbor_controller_world) \
              + list(measured_delta) + list(predicted_delta) \
              + list(motion_residual) + [motion_residual_norm]
            rows.append(row)

        with self.timing_rows_lock:
            self.formation_edge_rows.extend(rows)
            if len(self.formation_edge_rows) > 200000:
                del self.formation_edge_rows[:-200000]

    def _record_r10_2_alignment_phase(
            self, now, sim_time, tick_index, tick_parity, snapshots,
            new_flags, actual_positions, controller_dt_ms, control_updated):
        """Buffer one tick's odd/even alignment-phase signature for R10.2.

        One row per UAV per control tick.  The per-UAV columns (source/seq/
        callback timing and the causal-alignment delta) are read straight from
        the immutable snapshot, so the hold path and the update path emit the
        same row shape; ``actual_positions`` is None on a hold tick because
        the controller held its previous command instead of recomputing a
        position.  The four-UAV group signature is repeated on every row so
        the analyzer can study the all-four gate.
        """
        if not self.r10_2_diagnostics_enabled:
            return
        # ``controller_dt_ms`` is accepted but not written to this CSV: the
        # timer period is already recoverable from consecutive ``control_time``
        # values, and the spec schema keeps the per-tick controller-interval
        # signal out of the alignment-phase rows.
        now_seconds = now.to_sec()
        n = len(UAV_NAMES)
        nan = float("nan")

        global_seqs = [
            snapshots[index].seq if snapshots[index] is not None else nan
            for index in range(n)
        ]
        global_stamps = [
            snapshots[index].stamp.to_sec()
            if snapshots[index] is not None else nan
            for index in range(n)
        ]
        finite_stamps = [
            value for value in global_stamps if math.isfinite(value)
        ]
        global_skew_ms = (
            1000.0 * (max(finite_stamps) - min(finite_stamps))
            if finite_stamps else nan
        )
        new_mask = "".join(
            "1" if new_flags[index] else "0" for index in range(n)
        )
        command_held = 0 if control_updated else 1

        rows = []
        for index in range(n):
            snapshot = snapshots[index]
            if snapshot is None:
                continue
            stamp = snapshot.stamp.to_sec()
            recv = snapshot.recv_time.to_sec()
            raw_local = self._pose_tuple(snapshot.pose)
            velocity = self._velocity_tuple(snapshot.velocity)
            requested_age = max(0.0, now_seconds - stamp)
            used_age = min(requested_age, self.state_alignment_max_age)
            clamped = requested_age > self.state_alignment_max_age + 1.0e-12
            aligned_local = causal_align_position(
                raw_local, velocity, stamp, now_seconds,
                self.state_alignment_max_age)
            alignment_delta = tuple(
                aligned_local[axis] - raw_local[axis] for axis in range(3))
            alignment_delta_norm = math.sqrt(sum(
                value * value for value in alignment_delta))

            previous = self.r10_2_previous_snapshot[index]
            seq_delta = (
                snapshot.seq - previous[0]
                if previous is not None else nan)
            stamp_delta_ms = (
                1000.0 * (stamp - previous[1])
                if previous is not None and stamp > previous[1] else nan)
            self.r10_2_previous_snapshot[index] = (snapshot.seq, stamp)

            callback_enter = self.last_odom_callback_enter_ros[index]
            callback_exit = self.last_odom_callback_exit_ros[index]
            callback_latency = self.last_odom_callback_latency_ms[index]
            controller_after_callback_ms = (
                1000.0 * (now_seconds - callback_exit)
                if callback_exit is not None else nan)

            controller_position = (
                actual_positions[index]
                if actual_positions is not None
                and actual_positions[index] is not None
                else (nan, nan, nan))

            row = [
                now_seconds, float(sim_time), tick_index, tick_parity,
                index + 1,
                snapshot.seq, seq_delta,
                stamp, stamp_delta_ms,
                recv,
                1000.0 * (now_seconds - stamp),
                1000.0 * (now_seconds - recv),
                callback_enter if callback_enter is not None else nan,
                callback_exit if callback_exit is not None else nan,
                callback_latency if callback_latency is not None else nan,
                controller_after_callback_ms,
            ] + list(raw_local) + list(velocity) \
              + [1000.0 * requested_age, 1000.0 * used_age,
                 1 if clamped else 0] \
              + list(alignment_delta) + [alignment_delta_norm] \
              + list(controller_position) \
              + [1 if new_flags[index] else 0,
                 control_updated, command_held] \
              + global_seqs + global_stamps \
              + [global_skew_ms, new_mask]
            rows.append(row)

        with self.timing_rows_lock:
            self.alignment_phase_rows.extend(rows)
            if len(self.alignment_phase_rows) > 200000:
                del self.alignment_phase_rows[:-200000]

    def _record_r11_state_resample_rows(
            self, now, sim_time, raw_snapshots, resampled_snapshots,
            metadata):
        """Buffer raw-vs-consumed state facts for R11-B offline analysis."""
        rows = []
        for index in self.controlled_uav_ids:
            raw = raw_snapshots[index]
            consumed = resampled_snapshots[index]
            if raw is None or consumed is None:
                continue
            raw_stamp = raw.stamp.to_sec()
            consumed_stamp = consumed.stamp.to_sec()
            source_dt_ms = float("nan")
            alpha = float("nan")
            lower_seq = -1
            upper_seq = -1
            used_interpolation = 0
            history_clamped = 0
            if metadata is not None and metadata[index] is not None:
                detail = metadata[index]
                lower_seq = detail.lower_seq
                upper_seq = detail.upper_seq
                alpha = detail.alpha
                used_interpolation = int(detail.used_interpolation)
                history_clamped = int(detail.clamped_to_history)
                history = self.r11_state_resamplers[index].history
                if len(history) >= 2:
                    source_dt_ms = 1000.0 * (
                        history[-1].stamp - history[-2].stamp)
            raw_position = (
                raw.pose.pose.position.x,
                raw.pose.pose.position.y,
                raw.pose.pose.position.z,
            )
            consumed_position = (
                consumed.pose.pose.position.x,
                consumed.pose.pose.position.y,
                consumed.pose.pose.position.z,
            )
            raw_velocity = (
                raw.velocity.twist.linear.x,
                raw.velocity.twist.linear.y,
                raw.velocity.twist.linear.z,
            )
            consumed_velocity = (
                consumed.velocity.twist.linear.x,
                consumed.velocity.twist.linear.y,
                consumed.velocity.twist.linear.z,
            )
            rows.append([
                now.to_sec(), float(sim_time), index + 1,
                self.r11_state_fix_mode, raw.seq, raw_stamp,
                consumed_stamp,
                1000.0 * max(0.0, now.to_sec() - raw_stamp),
                1000.0 * max(0.0, now.to_sec() - consumed_stamp),
                source_dt_ms, alpha, lower_seq, upper_seq,
                used_interpolation, history_clamped,
            ] + list(raw_position) + list(consumed_position)
              + list(raw_velocity) + list(consumed_velocity))
        if rows:
            with self.timing_rows_lock:
                self.r11_state_resample_rows.extend(rows)
                if len(self.r11_state_resample_rows) > 200000:
                    del self.r11_state_resample_rows[:-200000]

    def _r12_compute_worker(self):
        """Consume only the newest coherent group; never build a backlog."""
        while not rospy.is_shutdown():
            self.r12_pending_event.wait(0.1)
            if rospy.is_shutdown():
                return
            with self.r12_pending_lock:
                group = self.r12_pending_group
                self.r12_pending_group = None
                self.r12_pending_event.clear()
                overwrite_count = self.r12_pending_overwrite_count
            if (group is None
                    or group.seq <= self.r12_last_processed_group_seq):
                continue
            compute_start_ros = rospy.Time.now().to_sec()
            compute_started = time.perf_counter()
            self.r12_staging_targets = [None] * len(UAV_NAMES)
            completed = self._compute_from_snapshots(
                rospy.Time.from_sec(compute_start_ros),
                snapshots_override=list(group.snapshots),
                coherent_meta=group,
            )
            compute_end_ros = rospy.Time.now().to_sec()
            compute_exec_ms = 1000.0 * (time.perf_counter() - compute_started)
            sync_dt_ms = (
                1000.0 * (group.t_sync - self.r12_last_compute_sync_stamp)
                if self.r12_last_compute_sync_stamp is not None else float("nan")
            )
            wall_dt_ms = (
                1000.0 * (compute_start_ros - self.r12_last_compute_wall)
                if self.r12_last_compute_wall is not None else float("nan")
            )
            self.r12_last_compute_sync_stamp = group.t_sync
            self.r12_last_compute_wall = compute_start_ros
            self.r12_last_processed_group_seq = group.seq
            if completed:
                staging = self.r12_staging_targets
                with self.lock:
                    for index in self.controlled_uav_ids:
                        if staging[index] is not None:
                            self.last_control_targets[index] = staging[index]
                    self.last_command_compute_time = compute_end_ros
                    self.last_command_sync_stamp = group.t_sync
                    self.last_command_group_seq = group.seq
            self.r12_staging_targets = None
            with self.timing_rows_lock:
                self.r12_compute_rows.append([
                    group.seq, group.t_sync, compute_start_ros,
                    compute_end_ros, compute_exec_ms, sync_dt_ms, wall_dt_ms,
                    overwrite_count,
                ])
                del self.r12_compute_rows[:-100000]

    def _r12_publish_latest_commands(self, _event):
        """Publish the latest complete command set at a stable independent rate."""
        now = rospy.Time.now()
        publish_time = now.to_sec()
        with self.lock:
            if not self.replay_active or not self.control_authority_active:
                return
            commands = [copy.deepcopy(value)
                        for value in self.last_control_targets]
            group_seq = self.last_command_group_seq
            compute_time = self.last_command_compute_time
            measurement_stamp = self.last_command_sync_stamp
            sim_time = self.sim_time
        if any(commands[index] is None for index in self.controlled_uav_ids):
            return
        interval_ms = (
            1000.0 * (publish_time - self.r12_last_publish_time)
            if self.r12_last_publish_time is not None else float("nan")
        )
        reused = int(group_seq == self.r12_last_published_group_seq)
        compute_age_ms = (
            1000.0 * max(0.0, publish_time - compute_time)
            if compute_time is not None else float("nan")
        )
        measurement_age_ms = (
            1000.0 * max(0.0, publish_time - measurement_stamp)
            if measurement_stamp is not None else float("nan")
        )
        for index in self.controlled_uav_ids:
            command = commands[index]
            command.header.stamp = now
            self.setpoint_publishers[index].publish(command)
            self._record_r9_setpoint_timing(
                index, publish_time, command, interval_ms, reused=bool(reused))
            if reused:
                self._record_r9_control_hold(
                    index, now, sim_time, interval_ms, command)
        with self.timing_rows_lock:
            self.r12_publish_rows.append([
                publish_time, interval_ms, group_seq, compute_age_ms,
                measurement_age_ms, reused,
            ])
            del self.r12_publish_rows[:-100000]
        self.r12_last_publish_time = publish_time
        self.r12_last_published_group_seq = group_seq

    def _write_timing_csv(self):
        """Flush the diagnostic timing buffer once, after ROS callbacks stop."""
        if not self.timing_output_dir:
            return
        try:
            os.makedirs(self.timing_output_dir, exist_ok=True)
            path = os.path.join(self.timing_output_dir,
                                "timing_diagnostics.csv")
            with self.timing_rows_lock:
                rows = list(self.timing_rows)
                network_rows = list(self.network_timing_rows)
                reference_rows = list(self.reference_timing_rows)
                formation_rows = list(self.formation_timing_rows)
                control_execution_rows = list(self.control_execution_rows)
                setpoint_timing_rows = list(self.setpoint_timing_rows)
                formation_edge_rows = list(self.formation_edge_rows)
                state_continuity_rows = list(self.state_continuity_rows)
                alignment_phase_rows = list(self.alignment_phase_rows)
                r11_state_resample_rows = list(self.r11_state_resample_rows)
                r11e_ingress_rows = list(self.r11e_ingress_rows)
                r13_control_chain_rows = list(self.r13_control_chain_rows)
                r14_velocity_command_rows = list(self.r14_velocity_command_rows)
                r15_command_slew_rows = list(self.r15_command_slew_rows)
                r16_formation_deadband_rows = list(
                    self.r16_formation_deadband_rows)
                paper_reference_graph_rows = list(
                    self.paper_reference_graph_rows)
                paper_edge_error_rows = list(self.paper_edge_error_rows)
                paper_link_weight_rows = list(self.paper_link_weight_rows)
                r17_1_speed_provenance_rows = list(
                    self.r17_1_speed_provenance_rows)
                r17_2_speed_demand_rows = list(
                    self.r17_2_speed_demand_rows)
                r12_coherent_rows = list(self.r12_coherent_rows)
                r12_compute_rows = list(self.r12_compute_rows)
                r12_publish_rows = list(self.r12_publish_rows)
            with open(path, "w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(STATE_CHAIN_TIMING_COLUMNS)
                writer.writerows(rows)
            r11_path = os.path.join(
                self.timing_output_dir,
                "r11_state_resample_diagnostics.csv")
            with open(r11_path, "w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(R11_STATE_RESAMPLE_COLUMNS)
                writer.writerows(r11_state_resample_rows)
            if self.r11e_ingress_enabled:
                r11e_path = os.path.join(
                    self.timing_output_dir, "r11e_controller_ingress.csv")
                with open(r11e_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R11E_INGRESS_COLUMNS)
                    writer.writerows(r11e_ingress_rows)
            if self.r12_event_driven_coherent_control:
                for filename, columns, diagnostic_rows in (
                        ("r12_coherent_snapshot.csv", R12_COHERENT_COLUMNS,
                         r12_coherent_rows),
                        ("r12_compute_timing.csv", R12_COMPUTE_COLUMNS,
                         r12_compute_rows),
                        ("r12_publish_timing.csv", R12_PUBLISH_COLUMNS,
                         r12_publish_rows)):
                    diagnostic_path = os.path.join(
                        self.timing_output_dir, filename)
                    with open(diagnostic_path, "w", newline="",
                              encoding="utf-8") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(columns)
                        writer.writerows(diagnostic_rows)
            for filename, columns, diagnostic_rows in (
                    ("network_timing_diagnostics.csv",
                     NETWORK_TIMING_COLUMNS, network_rows),
                    ("reference_timing_diagnostics.csv",
                     REFERENCE_TIMING_COLUMNS, reference_rows),
                    ("formation_timing_diagnostics.csv",
                     FORMATION_TIMING_COLUMNS, formation_rows)):
                diagnostic_path = os.path.join(
                    self.timing_output_dir, filename)
                with open(diagnostic_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(columns)
                    writer.writerows(diagnostic_rows)
            if self.r9_diagnostics_enabled:
                for filename, columns, diagnostic_rows in (
                        ("control_execution_diagnostics.csv",
                         CONTROL_EXECUTION_COLUMNS, control_execution_rows),
                        ("setpoint_timing_diagnostics.csv",
                         SETPOINT_TIMING_COLUMNS, setpoint_timing_rows)):
                    diagnostic_path = os.path.join(
                        self.timing_output_dir, filename)
                    with open(diagnostic_path, "w", newline="",
                              encoding="utf-8") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(columns)
                        writer.writerows(diagnostic_rows)
            if self.r13_control_chain_diagnostics_enabled:
                diagnostic_path = os.path.join(
                    self.timing_output_dir, "r13_control_chain.csv")
                with open(diagnostic_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R13_CONTROL_CHAIN_COLUMNS)
                    writer.writerows(r13_control_chain_rows)
            if self.r14_velocity_command_diagnostics_enabled:
                diagnostic_path = os.path.join(
                    self.timing_output_dir, "r14_velocity_command_terms.csv")
                with open(diagnostic_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R14_VELOCITY_COMMAND_COLUMNS)
                    writer.writerows(r14_velocity_command_rows)
            if self.r15_command_slew_diagnostics_enabled:
                diagnostic_path = os.path.join(
                    self.timing_output_dir, "r15_command_slew.csv")
                with open(diagnostic_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R15_COMMAND_SLEW_COLUMNS)
                    writer.writerows(r15_command_slew_rows)
            if self.r16_formation_deadband_diagnostics_enabled:
                diagnostic_path = os.path.join(
                    self.timing_output_dir, "r16_formation_deadband.csv")
                with open(diagnostic_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R16_FORMATION_DEADBAND_COLUMNS)
                    writer.writerows(r16_formation_deadband_rows)
            if self.paper_rftcc_mode == PAPER_GRAPH_ONLY:
                for filename, columns, diagnostic_rows in (
                        ("paper_reference_graph.csv",
                         PAPER_REFERENCE_GRAPH_COLUMNS,
                         paper_reference_graph_rows),
                        ("paper_edge_error.csv", PAPER_EDGE_ERROR_COLUMNS,
                         paper_edge_error_rows),
                        ("paper_link_weight.csv", PAPER_LINK_WEIGHT_COLUMNS,
                         paper_link_weight_rows)):
                    diagnostic_path = os.path.join(
                        self.timing_output_dir, filename)
                    with open(diagnostic_path, "w", newline="",
                              encoding="utf-8") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(columns)
                        writer.writerows(diagnostic_rows)
            if self.r17_1_speed_provenance_enabled:
                provenance_path = os.path.join(
                    self.timing_output_dir, "r17_1_speed_provenance.csv")
                with open(provenance_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R17_1_SPEED_PROVENANCE_COLUMNS)
                    writer.writerows(r17_1_speed_provenance_rows)
            if self.r17_2_speed_demand_decomposition_enabled:
                decomposition_path = os.path.join(
                    self.timing_output_dir,
                    "r17_2_speed_demand_decomposition.csv")
                with open(decomposition_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(R17_2_SPEED_DEMAND_COLUMNS)
                    writer.writerows(r17_2_speed_demand_rows)
            if self.r10_diagnostics_enabled:
                for filename, columns, diagnostic_rows in (
                        ("formation_edge_diagnostics.csv",
                         FORMATION_EDGE_COLUMNS, formation_edge_rows),
                        ("state_continuity_diagnostics.csv",
                         STATE_CONTINUITY_COLUMNS, state_continuity_rows)):
                    diagnostic_path = os.path.join(
                        self.timing_output_dir, filename)
                    with open(diagnostic_path, "w", newline="",
                              encoding="utf-8") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(columns)
                        writer.writerows(diagnostic_rows)
            if self.r10_2_diagnostics_enabled:
                diagnostic_path = os.path.join(
                    self.timing_output_dir,
                    "alignment_phase_diagnostics.csv")
                with open(diagnostic_path, "w", newline="",
                          encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(ALIGNMENT_PHASE_COLUMNS)
                    writer.writerows(alignment_phase_rows)
            rospy.loginfo("State-chain timing CSV written: %s (%d rows)",
                          path, len(rows))
        except Exception as error:  # pragma: no cover - shutdown diagnostics
            rospy.logwarn("Could not write state-chain timing CSV: %s", error)

    def _update(self, _event):
        return self._compute_from_snapshots(rospy.Time.now())

    def _compute_from_snapshots(
            self, now, snapshots_override=None, coherent_meta=None):
        """Run the unchanged controller from legacy or R12 coherent states."""
        update_started = time.perf_counter()
        self.timer_callback_count += 1
        with self.lock:
            if not self.replay_active or not self.control_authority_active:
                return False
            self.state_timer_cycles += 1
            tick_index = self.r10_2_tick_index
            self.r10_2_tick_index += 1
            tick_parity = tick_index % 2
            # Frequency synchronization fix: measure the shared formation and
            # control clock in simulation time.  The actual control law keeps
            # its strict configured dt; these samples are diagnostic only.
            now_seconds = now.to_sec()
            controller_dt_ms = float("nan")
            if (self.last_controller_ros_time is not None
                    and now_seconds > self.last_controller_ros_time):
                controller_dt_ms = 1000.0 * (
                    now_seconds - self.last_controller_ros_time)
                self.controller_period_samples.append(
                    now_seconds - self.last_controller_ros_time)
                del self.controller_period_samples[:-250]
            self.last_controller_ros_time = now_seconds
            mode = self.mode
            sim_time = self.sim_time
            references = copy.deepcopy(self.references)
            reference_stamps = list(self.reference_stamps)
            reference_kinematics = copy.deepcopy(self.reference_kinematics)
            reference_epochs = list(self.reference_epochs)
            reference_source_timestamps = list(
                self.reference_source_timestamps)
            reference_sequences = list(self.reference_sequences)
            reference_receive_timestamps = list(
                self.reference_receive_timestamps)
            formal_row0_kinematics = copy.deepcopy(
                self.formal_row0_kinematics)
            experiment_start_ros_time = self.experiment_start_ros_time
            handoff_references = copy.deepcopy(self.handoff_references)
            handoff_poses = [
                copy.deepcopy(value) for value in self.handoff_poses
            ]
            network_states = copy.deepcopy(self.network_states)
            virtual_leader_reference = copy.deepcopy(
                self.virtual_leader_reference)
            paper_physical_links = dict(self.paper_physical_links)
            paper_leader_links = list(self.paper_leader_links)
            extended_states = [
                copy.deepcopy(value) for value in self.extended_states
            ]
            experiment_active = self.experiment_active

        # Frequency synchronization fix: take one immutable snapshot per UAV
        # outside the main lock.  A timer tick with no new complete snapshot
        # holds its previous command; it never recomputes the control law from
        # an old position/velocity pair.
        r12_override = snapshots_override is not None
        with self.state_lock:
            raw_snapshots = (
                list(snapshots_override) if r12_override else [
                    self.latest_state_snapshots[index]
                    for index in range(len(UAV_NAMES))
                ]
            )
            snapshot_sequences = (
                [snapshot.seq if snapshot is not None else -1
                 for snapshot in raw_snapshots]
                if r12_override else list(self.state_snapshot_sequences)
            )
            last_used_sequences = list(self.last_used_snapshot_sequences)
        snapshots = list(raw_snapshots)
        controlled_snapshots = [
            snapshots[index] for index in self.controlled_uav_ids
        ]
        new_flags = [
            snapshots[index] is not None
            and snapshot_sequences[index] != last_used_sequences[index]
            for index in range(len(UAV_NAMES))
        ]
        (measurement_ages, cache_ages, valid_flags, source_skew,
         complete_from_facts, valid_complete_snapshot,
         source_skew_ok) = self._r11d_snapshot_facts(now, snapshots)
        have_complete_snapshot = all(
            snapshot is not None for snapshot in controlled_snapshots
        )
        # ``complete_from_facts`` uses the same controlled-UAV set and is
        # retained as a diagnostic consistency check, while this explicit
        # expression preserves the legacy path's exact semantics.
        have_complete_snapshot = bool(have_complete_snapshot
                                      and complete_from_facts)
        has_new_complete_snapshot = have_complete_snapshot and all(
            snapshot_sequences[index] != last_used_sequences[index]
            for index in self.controlled_uav_ids
        )
        if r12_override:
            state_ready = bool(
                have_complete_snapshot and valid_complete_snapshot
                and source_skew_ok)
        elif self.r11d_state_consumption_mode == "LATEST_VALID_SNAPSHOT":
            state_ready = bool(
                have_complete_snapshot and valid_complete_snapshot
                and source_skew_ok
            )
        else:
            # Baseline_M keeps the R11-C all-four fresh-seq gate unchanged.
            state_ready = bool(has_new_complete_snapshot)
        if state_ready:
            reuse_flags = [
                bool(valid_flags[index] and not new_flags[index])
                for index in range(len(UAV_NAMES))
            ]
            hold_reason = "NONE"
        else:
            reuse_flags = [False] * len(UAV_NAMES)
            if self.r11d_state_consumption_mode == "LATEST_VALID_SNAPSHOT":
                hold_reason = self._r11d_hold_reason(
                    snapshots, valid_flags, source_skew, source_skew_ok,
                    have_complete_snapshot, valid_complete_snapshot,
                    has_new_complete_snapshot)
            elif not have_complete_snapshot:
                hold_reason = "MISSING_SNAPSHOT"
            else:
                hold_reason = "NO_NEW_SEQ"
        if not state_ready:
            self._append_reference_timing_row(
                now, sim_time, reference_source_timestamps,
                reference_sequences, reference_receive_timestamps, False)
            with self.state_lock:
                for index in self.controlled_uav_ids:
                    if (not have_complete_snapshot
                            or snapshot_sequences[index]
                            == last_used_sequences[index]):
                        self.state_skip_count[index] += 1
                    self._append_timing_row(
                        index, now, snapshots[index],
                        bool(new_flags[index]), False, True,
                        seq_changed=bool(new_flags[index]),
                        snapshot_reused=False,
                        measurement_age_ms=(
                            1000.0 * measurement_ages[index]
                            if math.isfinite(measurement_ages[index])
                            else None),
                        cache_age_ms=(
                            1000.0 * cache_ages[index]
                            if math.isfinite(cache_ages[index]) else None),
                        valid_state=bool(valid_flags[index]),
                        group_source_skew_ms=(
                            1000.0 * source_skew
                            if math.isfinite(source_skew) else None),
                        new_mask=self._r11d_mask_code(new_flags),
                        reuse_mask=self._r11d_mask_code(reuse_flags),
                        valid_mask=self._r11d_mask_code(valid_flags),
                        hold_reason=hold_reason)
            self._publish_snapshot_diagnostics(
                now, snapshots, new_flags, control_updated=False,
                reuse_flags=reuse_flags, valid_flags=valid_flags,
                measurement_ages=measurement_ages, cache_ages=cache_ages,
                source_skew=source_skew, hold_reason=hold_reason)
            self._record_r11_state_resample_rows(
                now, sim_time, raw_snapshots, snapshots, None)
            self._record_r10_2_alignment_phase(
                now, sim_time, tick_index, tick_parity, snapshots, new_flags,
                None, controller_dt_ms, control_updated=0)
            if not r12_override:
                self._hold_last_commands(now, controller_dt_ms, sim_time)
            return False

        self._append_reference_timing_row(
            now, sim_time, reference_source_timestamps,
            reference_sequences, reference_receive_timestamps, True)

        with self.state_lock:
            self.last_used_snapshot_sequences = list(snapshot_sequences)
            for index in self.controlled_uav_ids:
                snapshot = snapshots[index]
                state_age = max(0.0, now.to_sec() - snapshot.stamp.to_sec())
                ages = self.state_age_samples[index]
                ages.append(state_age)
                del ages[:-5000]
            stamps = [
                snapshots[index].stamp.to_sec()
                for index in self.controlled_uav_ids
            ]
            if stamps:
                skew = max(stamps) - min(stamps)
                self.state_inter_uav_skew_samples.append(skew)
                del self.state_inter_uav_skew_samples[:-5000]
            for index in self.controlled_uav_ids:
                self.state_control_update_count[index] += 1
            if (not r12_override
                    and self.r11_state_fix_mode == "TIMESTAMP_RESAMPLE"):
                resampled = []
                resample_metadata = []
                for index, raw_snapshot in enumerate(raw_snapshots):
                    fixed_snapshot, metadata = self._r11_resampled_snapshot(
                        index, raw_snapshot)
                    resampled.append(fixed_snapshot)
                    resample_metadata.append(metadata)
                snapshots = resampled
            else:
                resample_metadata = None
        self._record_r11_state_resample_rows(
            now, sim_time, raw_snapshots, snapshots, resample_metadata)
        poses = [
            copy.deepcopy(snapshot.pose) if snapshot is not None else None
            for snapshot in snapshots
        ]
        velocities = [
            copy.deepcopy(snapshot.velocity) if snapshot is not None else None
            for snapshot in snapshots
        ]
        velocity_receive_stamps = [
            snapshot.recv_time if snapshot is not None else None
            for snapshot in snapshots
        ]
        state_snapshot_stamps = [
            snapshot.stamp if snapshot is not None else None
            for snapshot in snapshots
        ]
        self._publish_snapshot_diagnostics(
            now, snapshots, new_flags, control_updated=True,
            reuse_flags=reuse_flags, valid_flags=valid_flags,
            measurement_ages=measurement_ages, cache_ages=cache_ages,
            source_skew=source_skew, hold_reason=hold_reason)

        # A timer callback can take its snapshot just before the crossing
        # callback acquires the lock.  Repair that snapshot locally as well as
        # in the shared cache, otherwise one stale PRETRACK command could be
        # emitted after the formal boundary.
        if experiment_start_ros_time is not None and now.to_sec() >= (
                experiment_start_ros_time - 1.0e-6):
            for index in LEADER_GATED_RECEIVERS:
                source_timestamp = reference_source_timestamps[index]
                stale_snapshot = (
                    reference_epochs[index] != FORMAL_EPOCH
                    or source_timestamp is None
                    or source_timestamp < experiment_start_ros_time - 1.0e-6
                )
                if stale_snapshot and self.excel_row0[index] is not None:
                    references[index] = copy.deepcopy(self.excel_row0[index])
                    if formal_row0_kinematics[index] is not None:
                        reference_kinematics[index] = copy.deepcopy(
                            formal_row0_kinematics[index])
                    reference_stamps[index] = now
                    reference_epochs[index] = FORMAL_EPOCH
                    reference_source_timestamps[index] = (
                        experiment_start_ros_time)

        if any(
            extended_states[index].vtol_state != ExtendedState.VTOL_STATE_FW
            for index in self.controlled_uav_ids
        ):
            rospy.logerr_throttle(
                1.0,
                "Attitude targets blocked: a controlled VTOL is not in fixed-wing state",
            )
            return

        if any(
            references[index] is None
            or reference_kinematics[index] is None
            or poses[index] is None
            or velocities[index] is None
            for index in self.controlled_uav_ids
        ):
            rospy.logwarn_throttle(
                2.0, "Controller is waiting for its references and plant states"
            )
            return
        if any(
            handoff_references[index] is None or handoff_poses[index] is None
            for index in self.controlled_uav_ids
        ):
            rospy.logwarn_throttle(
                2.0,
                "Controller is waiting for the atomic Excel/physical handoff snapshot",
            )
            return
        offsets = self._calibrate_offsets(handoff_references, handoff_poses)
        if any(offsets[index] is None for index in self.controlled_uav_ids):
            return

        actual_positions = [None] * len(UAV_NAMES)
        actual_velocities = [None] * len(UAV_NAMES)
        for index in self.controlled_uav_ids:
            actual_positions[index] = self._world_position(
                poses[index], velocities[index], offsets[index], now.to_sec(),
                self.state_alignment_max_age,
            )
            actual_velocities[index] = self._velocity_tuple(velocities[index])
        self._record_r10_2_alignment_phase(
            now, sim_time, tick_index, tick_parity, snapshots, new_flags,
            actual_positions, controller_dt_ms, control_updated=1)
        reference_freshness = [
            stamp is not None and (now - stamp).to_sec() <= self.link_timeout
            for stamp in reference_stamps
        ]
        guidance_references = []
        for reference, fresh in zip(references, reference_freshness):
            guidance_references.append(
                self._predict_stale_reference(reference, sim_time, fresh, mode)
                if reference is not None else None
            )
        if self.paper_rftcc_mode == PAPER_GRAPH_ONLY:
            if virtual_leader_reference is None:
                rospy.logwarn_throttle(
                    2.0, "PAPER_GRAPH_ONLY waiting for unique virtual leader")
                return False
            guidance_references = [
                authoritative_follower_row(
                    virtual_leader_reference, index,
                    guidance_references[index],
                )
                for index in range(len(UAV_NAMES))
            ]

        dt_speed_results = (
            self._dt_speed_results(sim_time, guidance_references,
                                   actual_positions, actual_velocities, poses)
            if experiment_active else [None] * len(UAV_NAMES)
        )

        if self.paper_rftcc_mode == PAPER_GRAPH_ONLY:
            leader_position = tuple(
                float(virtual_leader_reference[field])
                for field in ("x", "y", "h")
            )
            leader_speed = float(virtual_leader_reference["V"])
            leader_chi = float(virtual_leader_reference["chi"])
            leader_gamma = float(virtual_leader_reference["gamma"])
            leader_velocity = (
                leader_speed * math.cos(leader_gamma) * math.cos(leader_chi),
                leader_speed * math.cos(leader_gamma) * math.sin(leader_chi),
                leader_speed * math.sin(leader_gamma),
            )
            paper_dt = (
                controller_dt_ms / 1000.0
                if math.isfinite(controller_dt_ms)
                and controller_dt_ms > 0.0
                else 1.0 / self.update_rate
            )
            try:
                paper_result = self.paper_graph_core.step(
                    sim_time,
                    actual_positions,
                    actual_velocities,
                    leader_position,
                    leader_velocity,
                    paper_physical_links,
                    paper_leader_links,
                    paper_dt,
                )
            except (ValueError, RuntimeError) as error:
                rospy.logerr("PAPER_GRAPH_ONLY diagnostic aborted: %s", error)
                return False
            with self.timing_rows_lock:
                self.last_paper_graph_errors = [
                    item["eg_total"] for item in paper_result["reference_rows"]
                ]
                for item in paper_result["reference_rows"]:
                    vectors = (
                        item["leader_position"], item["D_i0"],
                        item["reference_position"], item["actual_position"],
                        item["paper_tracking_error"], item["eg_neighbor"],
                        item["eg_leader"], item["eg_total"],
                    )
                    self.paper_reference_graph_rows.append([
                        float(sim_time), item["uav_id"] + 1,
                    ] + [component for vector in vectors for component in vector])
                for item in paper_result["edge_rows"]:
                    vectors = (
                        item["D_ij"], item["neighbor_actual"],
                        item["neighbor_virtual"], item["edge_error"],
                    )
                    self.paper_edge_error_rows.append([
                        float(sim_time), item["receiver"] + 1,
                        item["sender"] + 1, item["a_actual"], item["a_hat"],
                        item["a_hat_dot"],
                    ] + [component for vector in vectors for component in vector]
                      + [1 if item["dos_active"] else 0])
                for item in paper_result["link_rows"]:
                    self.paper_link_weight_rows.append([
                        float(sim_time), item["receiver"] + 1,
                        item["sender"] + 1, item["a_actual"], item["a_hat"],
                        item["ea"], item["a_hat_dot"], PAPER_LINK_P,
                        PAPER_LINK_Q, PAPER_LINK_C1, PAPER_LINK_C2,
                    ])

        for receiver in self.controlled_uav_ids:
            uav_started = time.perf_counter()
            neighbors, neighbor_diagnostics = self._neighbor_samples(
                receiver,
                now,
                mode,
                guidance_references,
                offsets,
                network_states,
                state_snapshot_stamps[receiver].to_sec(),
            )
            if len(self.controlled_uav_ids) == len(UAV_NAMES):
                metric_neighbors = [
                    (
                        actual_positions[sender],
                        self._reference_position(guidance_references[sender]),
                        1.0,
                    )
                    for sender in range(len(UAV_NAMES))
                    if sender != receiver
                ]
            else:
                # In distributed mode formation telemetry must use the same
                # network-delivered neighbor samples as the control law.
                metric_neighbors = [
                    (position, reference, 1.0)
                    for position, reference, _weight in neighbors
                ]
            reference_position = self._reference_position(
                guidance_references[receiver])
            control_error_vector = self._formation_error_vector(
                reference_position, actual_positions[receiver], neighbors)
            atomic_error_vector = self._formation_error_vector(
                reference_position, actual_positions[receiver], metric_neighbors)
            control_error = math.sqrt(sum(
                value * value for value in control_error_vector))
            atomic_error = math.sqrt(sum(
                value * value for value in atomic_error_vector))
            self._append_formation_timing_row(
                now, sim_time, receiver, control_error, atomic_error,
                control_error_vector, atomic_error_vector)
            self._append_network_timing_rows(
                now, sim_time, neighbor_diagnostics,
                control_error, atomic_error)
            if self.r10_diagnostics_enabled:
                # Diagnostics-only decomposition: buffers, never control.
                self._record_r10_state_continuity(
                    now, sim_time, receiver, snapshots[receiver],
                    poses[receiver], velocities[receiver], offsets[receiver])
                self._record_r10_formation_edges(
                    now, sim_time, receiver, actual_positions,
                    actual_velocities, neighbors, neighbor_diagnostics,
                    guidance_references, reference_sequences,
                    snapshot_sequences, state_snapshot_stamps, offsets,
                    poses, velocities)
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
                dt_speed_results[receiver],
                velocities[receiver].header.stamp,
                velocity_receive_stamps[receiver],
                control_error_vector=control_error_vector,
                controller_dt_ms=controller_dt_ms,
            )

            completed = time.perf_counter()
            uav_exec_ms = 1000.0 * (completed - uav_started)
            self.controller_exec_samples[receiver].append(
                uav_exec_ms / 1000.0)
            del self.controller_exec_samples[receiver][:-5000]
            period_ms = 0.0
            if self.last_update_monotonic[receiver] is not None:
                period_ms = 1000.0 * (
                    completed - self.last_update_monotonic[receiver]
                )
            self.last_update_monotonic[receiver] = completed
            self.timing_publishers[receiver].publish(
                Float64MultiArray(
                    data=[
                        now.to_sec(),
                        1000.0 * (completed - update_started),
                        period_ms,
                    ]
                )
            )
            self._append_timing_row(
                receiver, now, snapshots[receiver], True, True, False,
                controller_exec_ms=uav_exec_ms,
                seq_changed=bool(new_flags[receiver]),
                snapshot_reused=bool(reuse_flags[receiver]),
                measurement_age_ms=(
                    1000.0 * measurement_ages[receiver]
                    if math.isfinite(measurement_ages[receiver]) else None),
                cache_age_ms=(
                    1000.0 * cache_ages[receiver]
                    if math.isfinite(cache_ages[receiver]) else None),
                valid_state=bool(valid_flags[receiver]),
                group_source_skew_ms=(
                    1000.0 * source_skew
                    if math.isfinite(source_skew) else None),
                new_mask=self._r11d_mask_code(new_flags),
                reuse_mask=self._r11d_mask_code(reuse_flags),
                valid_mask=self._r11d_mask_code(valid_flags),
                hold_reason=hold_reason)
        total_exec_ms = 1000.0 * (time.perf_counter() - update_started)
        self.controller_total_exec_samples.append(total_exec_ms / 1000.0)
        del self.controller_total_exec_samples[:-5000]
        return True

    @staticmethod
    def _period_summary(samples):
        if not samples:
            return None
        mean = sum(samples) / len(samples)
        variance = sum((value - mean) ** 2 for value in samples) / len(samples)
        return mean, min(samples), max(samples), math.sqrt(variance)

    @staticmethod
    def _percentile(samples, percentile):
        if not samples:
            return float("nan")
        values = sorted(float(value) for value in samples)
        if len(values) == 1:
            return values[0]
        position = (len(values) - 1) * float(percentile) / 100.0
        lower = int(math.floor(position))
        upper = int(math.ceil(position))
        if lower == upper:
            return values[lower]
        fraction = position - lower
        return values[lower] + fraction * (values[upper] - values[lower])

    def _publish_snapshot_diagnostics(
            self, now, snapshots, new_flags, control_updated,
            reuse_flags=None, valid_flags=None, measurement_ages=None,
            cache_ages=None, source_skew=float("nan"), hold_reason="NONE"):
        """Publish per-UAV snapshot/consumption facts for R11-D analysis."""
        reuse_flags = (list(reuse_flags) if reuse_flags is not None
                       else [False] * len(UAV_NAMES))
        valid_flags = (list(valid_flags) if valid_flags is not None
                       else [snapshot is not None for snapshot in snapshots])
        measurement_ages = (list(measurement_ages)
                            if measurement_ages is not None
                            else [float("nan")] * len(UAV_NAMES))
        cache_ages = (list(cache_ages) if cache_ages is not None
                      else [float("nan")] * len(UAV_NAMES))
        new_mask = self._r11d_mask_code(new_flags)
        reuse_mask = self._r11d_mask_code(reuse_flags)
        valid_mask = self._r11d_mask_code(valid_flags)
        hold_reason_code = R11D_HOLD_REASON_CODES.get(str(hold_reason),
                                                        R11D_HOLD_REASON_CODES["INVALID_STATE"])
        with self.state_lock:
            source_periods = [
                list(values) for values in self.state_period_samples
            ]
            stamps = [
                snapshot.stamp.to_sec() if snapshot is not None else float("nan")
                for snapshot in snapshots
            ]
        finite_stamps = [
            value for index, value in enumerate(stamps)
            if index in self.controlled_uav_ids and math.isfinite(value)
        ]
        global_skew_ms = (
            1000.0 * (max(finite_stamps) - min(finite_stamps))
            if finite_stamps else float("nan")
        )
        for index in self.controlled_uav_ids:
            snapshot = snapshots[index]
            if snapshot is None:
                values = [
                    now.to_sec(), float(index + 1), -1.0, float("nan"),
                    float("nan"), float("nan"), float("nan"), 0.0,
                    1.0 if control_updated else 0.0,
                    0.0 if control_updated else 1.0,
                    float("nan"), float("nan"), float("nan"),
                    global_skew_ms,
                    float("nan"), float("nan"), float("nan"),
                    float("nan"), float("nan"), float("nan"),
                    0.0, 0.0, float("nan"), float("nan"),
                    float("nan"), float("nan"), 0.0,
                    float(new_mask), float(reuse_mask), float(valid_mask),
                    float(hold_reason_code),
                ]
            else:
                state_dt_ms = (
                    1000.0 * source_periods[index][-1]
                    if source_periods[index] else float("nan")
                )
                values = [
                    now.to_sec(), float(index + 1), float(snapshot.seq),
                    snapshot.stamp.to_sec(),
                    snapshot.recv_time.to_sec(),
                    1000.0 * max(0.0, now.to_sec() - snapshot.stamp.to_sec()),
                    state_dt_ms, 1.0 if new_flags[index] else 0.0,
                    1.0 if control_updated else 0.0,
                    0.0 if control_updated else 1.0,
                    snapshot.pose_stamp.to_sec(),
                    snapshot.velocity_stamp.to_sec(),
                    1000.0 * abs(
                        snapshot.pose_stamp.to_sec()
                        - snapshot.velocity_stamp.to_sec()),
                    global_skew_ms,
                    float(snapshot.pose.pose.position.x),
                    float(snapshot.pose.pose.position.y),
                    float(snapshot.pose.pose.position.z),
                    float(snapshot.velocity.twist.linear.x),
                    float(snapshot.velocity.twist.linear.y),
                    float(snapshot.velocity.twist.linear.z),
                    1.0 if new_flags[index] else 0.0,
                    1.0 if reuse_flags[index] else 0.0,
                    float(measurement_ages[index]) * 1000.0
                    if math.isfinite(float(measurement_ages[index]))
                    else float("nan"),
                    float(cache_ages[index]) * 1000.0
                    if math.isfinite(float(cache_ages[index]))
                    else float("nan"),
                    snapshot.stamp.to_sec(), snapshot.recv_time.to_sec(),
                    1.0 if valid_flags[index] else 0.0,
                    float(new_mask), float(reuse_mask), float(valid_mask),
                    float(hold_reason_code),
                ]
            publisher = self.state_snapshot_diagnostic_publishers[index]
            if publisher is not None:
                publisher.publish(Float64MultiArray(data=values))

    def _timing_report_callback(self, _event):
        """Run timing diagnostics outside the fixed-rate control callback."""
        if rospy.is_shutdown():
            return
        self._report_timing(rospy.Time.now().to_sec())

    def _arm_control_timer(self, _event):
        """Start the 50 Hz control timer on a complete-state phase."""
        if (self._control_timer_armed or self._control_timer_arming
                or rospy.is_shutdown()):
            return
        with self.state_lock:
            complete = all(
                self.latest_state_snapshots[index] is not None
                for index in self.controlled_uav_ids
            )
        if not complete:
            return
        self._control_timer_arming = True
        # The source callbacks are phase-staggered by roughly 4 ms.  Give the
        # newest member one additional 8 ms scheduling margin, then start the
        # steady 20 ms timer.  This changes only the initial phase; after it
        # starts, the configured 50 Hz period is exact.
        self.timer_arm_oneshot = rospy.Timer(
            rospy.Duration(1.0 / self.update_rate + 0.008),
            self._start_control_timer,
            oneshot=True,
        )
        if self.timer_bootstrap is not None:
            self.timer_bootstrap.shutdown()
            self.timer_bootstrap = None

    def _start_control_timer(self, _event):
        if self._control_timer_armed or rospy.is_shutdown():
            return
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.update_rate), self._update
        )
        self._control_timer_armed = True
        self._control_timer_arming = False
        self.timer_arm_oneshot = None
        rospy.loginfo(
            "State-chain control timer armed after first complete snapshot at %.3f s; %.1f Hz",
            rospy.Time.now().to_sec(), self.update_rate,
        )

    def _report_timing(self, now_seconds):
        """Log the six state-chain rates and jitter once per ROS second."""
        with self.lock:
            if (self.last_timing_report_ros_time is not None
                    and now_seconds - self.last_timing_report_ros_time < 1.0):
                return
            previous_report_time = self.last_timing_report_ros_time
            self.last_timing_report_ros_time = now_seconds
            # All timing arrays are bounded, but take only a recent window so
            # the 1 Hz report remains cheap even during a long run.
            recent = 250
            controller = list(self.controller_period_samples[-recent:])
            states = [list(values[-recent:]) for values in self.state_period_samples]
            callbacks = [list(values[-recent:]) for values in self.callback_period_samples]
            callback_costs = [list(values[-recent:]) for values in self.callback_exec_samples]
            controller_costs = [list(values[-recent:]) for values in self.controller_exec_samples]
        summaries = [self._period_summary(controller)] + [
            self._period_summary(values) for values in states
        ]
        if summaries[0] is None or any(value is None for value in summaries[1:]):
            return
        cmean, cmin, cmax, cstd = summaries[0]
        elapsed = (now_seconds - previous_report_time
                   if previous_report_time is not None
                   and now_seconds > previous_report_time else None)
        timer_count = self.timer_callback_count
        snapshot_count = list(self.snapshot_generated_count)
        callback_count = list(self.odom_callback_count)
        updates = list(self.state_control_update_count)
        def delta_rate(current, previous, duration):
            if duration is None or duration <= 0.0:
                return float("nan")
            return (float(current) - float(previous)) / duration

        rospy.loginfo(
            "[Timing F6] timer target=%.2fHz actual=%.2fHz "
            "dt mean/min/max/std=%.3f/%.3f/%.3f/%.3f ms count=%d",
            self.update_rate, 1.0 / cmean, 1000.0 * cmean,
            1000.0 * cmin, 1000.0 * cmax, 1000.0 * cstd, timer_count,
        )
        for index, (mean, minimum, maximum, std) in enumerate(summaries[1:]):
            callback_summary = self._period_summary(callbacks[index])
            callback_rate = (1.0 / callback_summary[0]
                             if callback_summary is not None else float("nan"))
            snapshot_rate = (1.0 / mean if mean > 0.0 else float("nan"))
            previous_counts = self.last_timing_report_counts
            snapshot_delta_rate = delta_rate(
                snapshot_count[index], previous_counts["snapshot"][index], elapsed)
            control_delta_rate = delta_rate(
                updates[index], previous_counts["update"][index], elapsed)
            callback_delta_rate = delta_rate(
                callback_count[index], previous_counts["odom"][index], elapsed)
            callback_cost = callback_costs[index]
            controller_cost = controller_costs[index]
            source_rate = snapshot_rate
            rospy.loginfo(
                "[Timing F1/F2/F3/F4/F5/F6] UAV%d source=%.2fHz "
                "topic=%.2fHz callback=%.2fHz callback_window=%.2fHz "
                "snapshot=%.2fHz snapshot_window=%.2fHz control_window=%.2fHz "
                "dt mean/std/p95/p99/max=%.3f/%.3f/%.3f/%.3f/%.3f ms "
                "cb_cost_p95/p99/max=%.3f/%.3f/%.3f ms "
                "ctrl_cost_p95/p99/max=%.3f/%.3f/%.3f ms",
                index + 1, source_rate, snapshot_rate, callback_rate,
                callback_delta_rate, snapshot_rate, snapshot_delta_rate,
                control_delta_rate,
                1000.0 * mean, 1000.0 * std,
                1000.0 * self._percentile(states[index], 95.0),
                1000.0 * self._percentile(states[index], 99.0),
                1000.0 * maximum,
                1000.0 * self._percentile(callback_cost, 95.0),
                1000.0 * self._percentile(callback_cost, 99.0),
                1000.0 * max(callback_cost) if callback_cost else float("nan"),
                1000.0 * self._percentile(controller_cost, 95.0),
                1000.0 * self._percentile(controller_cost, 99.0),
                1000.0 * max(controller_cost) if controller_cost else float("nan"),
            )
            if callback_summary is not None:
                rospy.loginfo(
                    "[Timing UAV%d callback] dt mean/std/p95/p99/max=%.3f/%.3f/%.3f/%.3f/%.3f ms; "
                    "latency p95/p99/max=%.3f/%.3f/%.3f ms",
                    index + 1,
                    1000.0 * callback_summary[0],
                    1000.0 * callback_summary[3],
                    1000.0 * self._percentile(callbacks[index], 95.0),
                    1000.0 * self._percentile(callbacks[index], 99.0),
                    1000.0 * callback_summary[2],
                    1000.0 * self._percentile(self.callback_latency_samples[index], 95.0),
                    1000.0 * self._percentile(self.callback_latency_samples[index], 99.0),
                    1000.0 * max(self.callback_latency_samples[index])
                    if self.callback_latency_samples[index] else float("nan"),
                )
        with self.state_lock:
            ages = [list(values[-250:]) for values in self.state_age_samples]
            skew = list(self.state_inter_uav_skew_samples[-250:])
            timer_cycles = self.timer_callback_count
            skips = list(self.state_skip_count)
            old_recompute = list(self.state_old_recomputation_count)
            matched = list(self.state_matched_pair_count)
            unmatched = list(self.state_unmatched_drop_count)
        for index in self.controlled_uav_ids:
            values = ages[index]
            if not values:
                continue
            age_mean = sum(values) / len(values)
            rospy.loginfo(
                "[Timing] UAV%d state_age ms mean/std/p95/p99/max=%.3f/%.3f/%.3f/%.3f/%.3f; "
                "timer/update/skip/old-recompute=%d/%d/%d/%d matched/unmatched=%d/%d",
                index + 1,
                1000.0 * age_mean,
                1000.0 * math.sqrt(sum(
                    (value - age_mean) ** 2 for value in values
                ) / len(values)),
                1000.0 * self._percentile(values, 95.0),
                1000.0 * self._percentile(values, 99.0),
                1000.0 * max(values), timer_cycles, updates[index],
                skips[index], old_recompute[index], matched[index],
                unmatched[index],
            )
        if skew:
            rospy.loginfo(
                "[Timing] global inter-UAV state skew ms mean/p95/max=%.3f/%.3f/%.3f",
                1000.0 * (sum(skew) / len(skew)),
                1000.0 * self._percentile(skew, 95.0),
                1000.0 * max(skew),
            )
        self.last_timing_report_counts = {
            "timer": timer_count,
            "odom": callback_count,
            "snapshot": snapshot_count,
            "update": updates,
        }


def main():
    rospy.init_node("resilient_trajectory_controller")
    ResilientTrajectoryController()
    rospy.spin()


if __name__ == "__main__":
    main()
