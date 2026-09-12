#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R11-A diagnostic recorder: capture the raw state chain on one timeline.

This node records, for every UAV, one row per fixed-rate snapshot carrying the
full upstream->downstream state chain required to answer "which layer first
contains a stable ~25 Hz component":

    Gazebo ground truth  (/gazebo/model_states, world ENU)
        -> PX4 body velocity (/plane_N/mavros/local_position/velocity_local, FLU)
        -> MAVROS odom       (/plane_N/mavros/local_position/odom, ENU + body twist)
        -> controller raw    (verbatim odom position copy + ENU-rotated velocity)
        -> controller aligned + formation error (/uavN/actual_state)

Frame convention (R11 handoff section 9):
  - Gazebo model_states pose/twist are world ENU (the controller's target frame).
  - MAVROS local_position/odom position is local ENU; its twist.twist.linear is
    expressed in the child frame (base_link, FLU) and is rotated here through the
    odometry quaternion into ENU, matching the controller's own convention.
  - velocity_local is recorded unrotated (body FLU) as the "pre-frame-transform"
    view that lets the analyzer separate a body-frame oscillation from a
    frame-transform artifact.
  - controller_raw position is a *verbatim copy* of the MAVROS odom position
    (the controller's ``_pose_tuple`` returns pose.pose.position unchanged), and
    controller_raw velocity is the same ENU-rotated twist; they are recorded as
    separate columns so the analyzer can confirm the copy introduces no content.

This node is diagnostic-only: it subscribes and writes one CSV, publishes
nothing, and never touches the controller or any command path.
"""

import csv
import math
import os
import threading

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray
from tf.transformations import quaternion_matrix

from uav_sim.excel_workbook import UAV_NAMES

# ---------------------------------------------------------------------------
# Column layout (narrow: one row per UAV per snapshot tick).
# ---------------------------------------------------------------------------
RECORD_COLUMNS = (
    "mission_time", "ros_time", "uav_id",
    # Gazebo ground truth (world ENU).
    "gazebo_x", "gazebo_y", "gazebo_z",
    "gazebo_vx", "gazebo_vy", "gazebo_vz",
    "gazebo_qx", "gazebo_qy", "gazebo_qz", "gazebo_qw",
    "gazebo_stamp",
    # PX4 body-frame velocity (velocity_local, FLU, unrotated).
    "px4_vlocal_x", "px4_vlocal_y", "px4_vlocal_z",
    "px4_vlocal_stamp",
    # MAVROS local_position/odom (ENU position, child-frame twist -> ENU).
    "mavros_x", "mavros_y", "mavros_z",
    "mavros_vx", "mavros_vy", "mavros_vz",
    "mavros_qx", "mavros_qy", "mavros_qz", "mavros_qw",
    "mavros_stamp", "mavros_seq",
    # Controller raw snapshot (verbatim position + ENU-rotated velocity).
    "controller_raw_x", "controller_raw_y", "controller_raw_z",
    "controller_raw_vx", "controller_raw_vy", "controller_raw_vz",
    "controller_snapshot_stamp", "controller_snapshot_seq",
    # Controller aligned position + formation error (from /uavN/actual_state).
    "controller_aligned_x", "controller_aligned_y", "controller_aligned_z",
    "formation_error",
)

# actual_state Float64MultiArray layout (resilient_trajectory_controller.py):
# [time, x, y, z, speed, chi, gamma, roll, alpha, 0, tracking_err, form_err, mode]
ACTUAL_FORMATION_ERROR_INDEX = 11
ACTUAL_POSITION_START = 1  # x, y, z

# Gazebo model name for each UAV (0-based) matches spawn_px4_vtol_sitl.py.
MODEL_BY_INDEX = {
    index: "standard_vtol_%d" % index for index in range(len(UAV_NAMES))
}


def _rotate_body_to_local(orientation_xyzw, vector):
    """Rotate a child/body-frame vector into the quaternion's frame (ENU).

    ``orientation_xyzw`` is a plain (x, y, z, w) tuple, ``vector`` a 3-tuple.
    """
    rotation = quaternion_matrix((
        float(orientation_xyzw[0]), float(orientation_xyzw[1]),
        float(orientation_xyzw[2]), float(orientation_xyzw[3]),
    ))[:3, :3]
    local = rotation.dot((float(vector[0]), float(vector[1]), float(vector[2])))
    return float(local[0]), float(local[1]), float(local[2])


class RawStateChainRecorder:
    def __init__(self):
        self.lock = threading.Lock()
        raw_out = rospy.get_param("~output_dir", "")
        self.output_dir = (
            os.path.abspath(os.path.expanduser(str(raw_out)))
            if raw_out else ""
        )
        if not self.output_dir:
            self.output_dir = os.getcwd()
        self.rate_hz = float(rospy.get_param("~rate_hz", 200.0))
        self.sample_interval = 1.0 / max(1.0, self.rate_hz)

        self.mission_time = 0.0

        # Gazebo ground truth caches (filled by /gazebo/model_states).
        self.gazebo_name_index = {}
        self.gazebo_pose = [None] * len(UAV_NAMES)
        self.gazebo_twist = [None] * len(UAV_NAMES)
        self.gazebo_stamp = [None] * len(UAV_NAMES)

        # MAVROS odom caches (ENU position + body twist + quaternion).
        self.odom_position = [None] * len(UAV_NAMES)
        self.odom_twist = [None] * len(UAV_NAMES)
        self.odom_orientation = [None] * len(UAV_NAMES)
        self.odom_stamp = [None] * len(UAV_NAMES)
        self.odom_seq = [None] * len(UAV_NAMES)

        # PX4 velocity_local cache (body FLU, unrotated).
        self.vlocal_linear = [None] * len(UAV_NAMES)
        self.vlocal_stamp = [None] * len(UAV_NAMES)

        # Controller actual_state cache (aligned position + formation error).
        self.aligned_position = [None] * len(UAV_NAMES)
        self.formation_error = [None] * len(UAV_NAMES)

        self.path = os.path.join(self.output_dir, "raw_state_chain_r11.csv")
        self.stream = None
        self.writer = None
        self.rows_since_flush = 0
        self._open_csv()

        rospy.Subscriber(
            "/gazebo/model_states", ModelStates, self._model_states_callback,
            queue_size=5,
        )
        rospy.Subscriber("/uav_sim/sim_time", Float64, self._sim_time_callback,
                         queue_size=10)
        for index, name in enumerate(UAV_NAMES):
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/odom" % index,
                Odometry,
                self._odom_callback,
                callback_args=index,
                queue_size=50,
            )
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/velocity_local" % index,
                TwistStamped,
                self._vlocal_callback,
                callback_args=index,
                queue_size=50,
            )
            rospy.Subscriber(
                "/%s/actual_state" % name.lower(),
                Float64MultiArray,
                self._actual_callback,
                callback_args=index,
                queue_size=50,
            )
        self.timer = rospy.Timer(
            rospy.Duration(self.sample_interval), self._snapshot_tick
        )
        rospy.on_shutdown(self._close_csv)
        rospy.loginfo(
            "R11 raw-state-chain recorder started: rate=%.1f Hz, out=%s",
            self.rate_hz, self.path,
        )

    # -- CSV plumbing -------------------------------------------------------
    def _open_csv(self):
        os.makedirs(self.output_dir, exist_ok=True)
        self.stream = open(self.path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.stream)
        self.writer.writerow(RECORD_COLUMNS)
        self.rows_since_flush = 0

    def _flush_if_due(self):
        self.rows_since_flush += 1
        if self.rows_since_flush >= 1000:
            self.stream.flush()
            self.rows_since_flush = 0

    def _close_csv(self):
        with self.lock:
            if self.stream is not None:
                self.stream.flush()
                self.stream.close()
                self.stream = None
                self.writer = None

    # -- Callbacks ----------------------------------------------------------
    def _sim_time_callback(self, message):
        self.mission_time = float(message.data)

    def _model_states_callback(self, message):
        with self.lock:
            # Rebuild the name->index map on every callback: the VTOLs are
            # spawned dynamically, so the first callback (which may arrive
            # before any aircraft exist) cannot be cached as authoritative.
            self.gazebo_name_index = {
                str(name): i for i, name in enumerate(message.name)
            }
            for index in range(len(UAV_NAMES)):
                model = MODEL_BY_INDEX[index]
                gz_index = self.gazebo_name_index.get(model)
                if gz_index is None or gz_index >= len(message.pose):
                    continue
                self.gazebo_pose[index] = (
                    float(message.pose[gz_index].position.x),
                    float(message.pose[gz_index].position.y),
                    float(message.pose[gz_index].position.z),
                )
                self.gazebo_twist[index] = (
                    float(message.twist[gz_index].linear.x),
                    float(message.twist[gz_index].linear.y),
                    float(message.twist[gz_index].linear.z),
                )
                # gazebo_msgs/ModelStates carries no header; use ROS receive
                # time as the gazebo stamp (only used for coarse per-layer
                # timing context, not for spectral resampling).
                self.gazebo_stamp[index] = rospy.Time.now().to_sec()

    def _odom_callback(self, message, index):
        position = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            float(message.pose.pose.position.z),
        )
        twist = (
            float(message.twist.twist.linear.x),
            float(message.twist.twist.linear.y),
            float(message.twist.twist.linear.z),
        )
        orientation = (
            float(message.pose.pose.orientation.x),
            float(message.pose.pose.orientation.y),
            float(message.pose.pose.orientation.z),
            float(message.pose.pose.orientation.w),
        )
        with self.lock:
            self.odom_position[index] = position
            self.odom_twist[index] = twist
            self.odom_orientation[index] = orientation
            self.odom_stamp[index] = message.header.stamp.to_sec()
            self.odom_seq[index] = int(message.header.seq)

    def _vlocal_callback(self, message, index):
        linear = (
            float(message.twist.linear.x),
            float(message.twist.linear.y),
            float(message.twist.linear.z),
        )
        with self.lock:
            self.vlocal_linear[index] = linear
            self.vlocal_stamp[index] = message.header.stamp.to_sec()

    def _actual_callback(self, message, index):
        if len(message.data) <= ACTUAL_FORMATION_ERROR_INDEX:
            return
        with self.lock:
            self.aligned_position[index] = (
                float(message.data[ACTUAL_POSITION_START]),
                float(message.data[ACTUAL_POSITION_START + 1]),
                float(message.data[ACTUAL_POSITION_START + 2]),
            )
            self.formation_error[index] = float(
                message.data[ACTUAL_FORMATION_ERROR_INDEX]
            )

    # -- Fixed-rate snapshot -------------------------------------------------
    def _snapshot_tick(self, _event):
        now_seconds = rospy.Time.now().to_sec()
        mission_time = self.mission_time
        with self.lock:
            rows = []
            for index in range(len(UAV_NAMES)):
                nan = float("nan")
                gazebo_pose = self.gazebo_pose[index] or (nan, nan, nan)
                gazebo_twist = self.gazebo_twist[index] or (nan, nan, nan)
                odom_position = self.odom_position[index] or (nan, nan, nan)
                odom_twist = self.odom_twist[index] or (nan, nan, nan)
                odom_orientation = self.odom_orientation[index]
                vlocal = self.vlocal_linear[index] or (nan, nan, nan)
                aligned = self.aligned_position[index] or (nan, nan, nan)

                # MAVROS odom child-frame twist rotated into ENU (controller
                # convention).  Falls back to the raw body twist if the odometry
                # quaternion has not arrived yet.
                if odom_orientation is not None:
                    mavros_v = _rotate_body_to_local(odom_orientation, odom_twist)
                else:
                    mavros_v = odom_twist
                # Controller raw is the verbatim position copy plus the same
                # ENU-rotated velocity the controller stores in its snapshot.
                controller_raw_pos = odom_position
                controller_raw_vel = mavros_v

                gz_stamp = self.gazebo_stamp[index]
                mavros_stamp = self.odom_stamp[index]
                mavros_seq = self.odom_seq[index]
                vlocal_stamp = self.vlocal_stamp[index]

                rows.append([
                    mission_time, now_seconds, index + 1,
                    gazebo_pose[0], gazebo_pose[1], gazebo_pose[2],
                    gazebo_twist[0], gazebo_twist[1], gazebo_twist[2],
                    odom_orientation[0] if odom_orientation else nan,
                    odom_orientation[1] if odom_orientation else nan,
                    odom_orientation[2] if odom_orientation else nan,
                    odom_orientation[3] if odom_orientation else nan,
                    gz_stamp if gz_stamp is not None else nan,
                    vlocal[0], vlocal[1], vlocal[2],
                    vlocal_stamp if vlocal_stamp is not None else nan,
                    odom_position[0], odom_position[1], odom_position[2],
                    mavros_v[0], mavros_v[1], mavros_v[2],
                    odom_orientation[0] if odom_orientation else nan,
                    odom_orientation[1] if odom_orientation else nan,
                    odom_orientation[2] if odom_orientation else nan,
                    odom_orientation[3] if odom_orientation else nan,
                    mavros_stamp if mavros_stamp is not None else nan,
                    mavros_seq if mavros_seq is not None else nan,
                    controller_raw_pos[0], controller_raw_pos[1],
                    controller_raw_pos[2],
                    controller_raw_vel[0], controller_raw_vel[1],
                    controller_raw_vel[2],
                    mavros_stamp if mavros_stamp is not None else nan,
                    mavros_seq if mavros_seq is not None else nan,
                    aligned[0], aligned[1], aligned[2],
                    self.formation_error[index]
                    if self.formation_error[index] is not None else nan,
                ])
            if self.writer is not None:
                self.writer.writerows(rows)
                self._flush_if_due()


def main():
    rospy.init_node("record_raw_state_chain_r11")
    RawStateChainRecorder()
    rospy.spin()


if __name__ == "__main__":
    main()
