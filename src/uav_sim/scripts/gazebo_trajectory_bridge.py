#!/usr/bin/env python3
"""Send Excel trajectories to PX4 OFFBOARD without writing Gazebo poses."""

import copy
import math
import threading
import time

import rospy
from gazebo_msgs.srv import GetModelState, GetWorldProperties
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from uav_sim.excel_workbook import UAV_NAMES


MODEL_BY_UAV = {
    name: "standard_vtol_%d" % index for index, name in enumerate(UAV_NAMES)
}
MODEL_NAMES = tuple(MODEL_BY_UAV.values())


def rotate_body_to_world(orientation, vector):
    """Rotate an FLU body vector into the Gazebo/ROS ENU world frame."""
    qx = float(orientation.x)
    qy = float(orientation.y)
    qz = float(orientation.z)
    qw = float(orientation.w)
    vx, vy, vz = (float(value) for value in vector)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return vx, vy, vz
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    # Quaternion-vector rotation: v' = v + w(2 q x v) + q x (2 q x v).
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def quaternion_yaw(orientation):
    """Return ROS ENU yaw from a geometry_msgs quaternion."""
    qx = float(orientation.x)
    qy = float(orientation.y)
    qz = float(orientation.z)
    qw = float(orientation.w)
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


class Px4TrajectoryController:
    """Track world-frame Excel position/velocity targets through the configured PX4s."""

    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.latest_commands = [None] * len(UAV_NAMES)
        self.local_poses = [None] * len(UAV_NAMES)
        self.world_to_local_offsets = [None] * len(UAV_NAMES)
        self.setpoint_publishers = []

        for index, uav_name in enumerate(UAV_NAMES):
            namespace = "/plane_%d/mavros" % index
            self.setpoint_publishers.append(
                rospy.Publisher(
                    namespace + "/setpoint_raw/local",
                    PositionTarget,
                    queue_size=20,
                )
            )
            rospy.Subscriber(
                namespace + "/local_position/pose",
                PoseStamped,
                self._local_pose_callback,
                callback_args=index,
                queue_size=10,
            )
            rospy.Subscriber(
                "/%s/odom" % uav_name.lower(),
                Odometry,
                self._trajectory_callback,
                callback_args=index,
                queue_size=20,
            )

        rospy.Subscriber(
            "/uav_sim/replay_active",
            Bool,
            self._active_callback,
            queue_size=1,
        )
        rospy.loginfo("Waiting for all physical Gazebo VTOL models")
        rospy.wait_for_service("/gazebo/get_world_properties")
        rospy.wait_for_service("/gazebo/get_model_state")
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState, persistent=True
        )
        self._wait_for_aircraft()

        update_rate = float(rospy.get_param("~update_rate", 200.0))
        if update_rate <= 0.0:
            raise ValueError("~update_rate must be positive")
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / update_rate), self._publish_setpoints
        )
        rospy.loginfo(
            "PX4 physical trajectory controller ready at %.1f Hz; "
            "/gazebo/set_model_state is not used",
            update_rate,
        )

    def _wait_for_aircraft(self):
        get_world = rospy.ServiceProxy(
            "/gazebo/get_world_properties", GetWorldProperties
        )
        while not rospy.is_shutdown():
            try:
                model_names = set(get_world().model_names)
                if all(name in model_names for name in MODEL_NAMES):
                    return
            except rospy.ServiceException:
                pass
            time.sleep(0.1)

    def _active_callback(self, message):
        active = bool(message.data)
        with self.lock:
            if active and not self.active:
                # PX4 local coordinates are relative to each aircraft's EKF
                # origin, while the workbook uses absolute Gazebo world xyz.
                # Recalibrate this translation at the start of every run.
                self.world_to_local_offsets = [None] * len(UAV_NAMES)
                self.latest_commands = [None] * len(UAV_NAMES)
            self.active = active
        if active:
            rospy.loginfo("Excel replay now drives PX4 OFFBOARD trajectory targets")
        else:
            rospy.loginfo("PX4 Excel trajectory stream paused")

    def _local_pose_callback(self, message, index):
        with self.lock:
            self.local_poses[index] = copy.deepcopy(message)

    def _trajectory_callback(self, message, index):
        with self.lock:
            if self.active:
                self.latest_commands[index] = copy.deepcopy(message)

    def _calibrate_offset(self, index):
        with self.lock:
            local_pose = copy.deepcopy(self.local_poses[index])
            active = self.active
        if not active or local_pose is None:
            return None
        try:
            world_state = self.get_model_state(MODEL_NAMES[index], "world")
        except rospy.ServiceException as error:
            rospy.logwarn_throttle(2.0, "Gazebo model-state read failed: %s", error)
            self.get_model_state = rospy.ServiceProxy(
                "/gazebo/get_model_state", GetModelState, persistent=True
            )
            return None
        if not world_state.success:
            return None
        offset = (
            world_state.pose.position.x - local_pose.pose.position.x,
            world_state.pose.position.y - local_pose.pose.position.y,
            world_state.pose.position.z - local_pose.pose.position.z,
        )
        with self.lock:
            if self.active and self.world_to_local_offsets[index] is None:
                self.world_to_local_offsets[index] = offset
                rospy.loginfo(
                    "plane_%d world-to-PX4-local offset: (%.3f, %.3f, %.3f)",
                    index,
                    offset[0],
                    offset[1],
                    offset[2],
                )
            return self.world_to_local_offsets[index]

    def _make_setpoint(self, command, offset):
        pose = command.pose.pose
        twist = command.twist.twist
        velocity = rotate_body_to_world(
            pose.orientation,
            (twist.linear.x, twist.linear.y, twist.linear.z),
        )

        target = PositionTarget()
        target.header.stamp = rospy.Time.now()
        target.header.frame_id = "map"
        target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        # Position, velocity and yaw are active. PX4 generates aerodynamic
        # roll/pitch/thrust commands from this continuously moving target.
        target.type_mask = (
            PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW_RATE
        )
        target.position.x = pose.position.x - offset[0]
        target.position.y = pose.position.y - offset[1]
        target.position.z = pose.position.z - offset[2]
        target.velocity.x = velocity[0]
        target.velocity.y = velocity[1]
        target.velocity.z = velocity[2]
        target.yaw = quaternion_yaw(pose.orientation)
        return target

    def _publish_setpoints(self, _event):
        with self.lock:
            if not self.active:
                return
            commands = [copy.deepcopy(command) for command in self.latest_commands]
            offsets = list(self.world_to_local_offsets)

        for index, command in enumerate(commands):
            if command is None:
                continue
            offset = offsets[index]
            if offset is None:
                offset = self._calibrate_offset(index)
            if offset is None:
                continue
            self.setpoint_publishers[index].publish(
                self._make_setpoint(command, offset)
            )


def main():
    rospy.init_node("px4_trajectory_controller")
    Px4TrajectoryController()
    rospy.spin()


if __name__ == "__main__":
    main()
