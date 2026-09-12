#!/usr/bin/env python3
"""Gate directed inter-aircraft state links according to the Excel DoS matrix."""

import copy
import threading

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64MultiArray

from uav_sim.excel_workbook import UAV_NAMES
from uav_sim.trajectory import causal_align_position

LEADER_RECEIVERS = (1, 2)  # zero-based UAV2 and UAV3


class DosLinkEmulator:
    def __init__(self):
        self.lock = threading.Lock()
        self.replay_active = False
        self.poses = [None] * len(UAV_NAMES)
        self.velocities = [None] * len(UAV_NAMES)
        self.links = [
            [sender != receiver for receiver in range(len(UAV_NAMES))]
            for sender in range(len(UAV_NAMES))
        ]
        self.last_effective_links = None
        self.leader_links = [
            receiver in LEADER_RECEIVERS
            for receiver in range(len(UAV_NAMES))
        ]
        self.leader_references = [None] * len(UAV_NAMES)
        self.last_effective_leader_links = None
        self.publishers = {}
        self.leader_reference_publishers = {}
        self.effective_status_publisher = rospy.Publisher(
            "/uav_sim/network/effective_link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )
        self.effective_leader_status_publisher = rospy.Publisher(
            "/uav_sim/network/effective_leader_link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )

        for sender in range(len(UAV_NAMES)):
            namespace = "/plane_%d/mavros/local_position" % sender
            rospy.Subscriber(
                namespace + "/pose",
                PoseStamped,
                self._pose_callback,
                callback_args=sender,
                queue_size=20,
            )
            rospy.Subscriber(
                namespace + "/velocity_local",
                TwistStamped,
                self._velocity_callback,
                callback_args=sender,
                queue_size=20,
            )
            for receiver in range(len(UAV_NAMES)):
                if sender == receiver:
                    continue
                topic = "/uav_sim/network/uav%d_to_uav%d/odom" % (
                    sender + 1,
                    receiver + 1,
                )
                self.publishers[(sender, receiver)] = rospy.Publisher(
                    topic, Odometry, queue_size=10
                )
        for receiver in LEADER_RECEIVERS:
            rospy.Subscriber(
                "/uav_sim/leader/uav%d/state_raw" % (receiver + 1),
                Float64MultiArray,
                self._leader_reference_callback,
                callback_args=receiver,
                queue_size=20,
            )
            self.leader_reference_publishers[receiver] = rospy.Publisher(
                "/uav%d/state" % (receiver + 1),
                Float64MultiArray,
                queue_size=20,
            )

        rospy.Subscriber(
            "/uav_sim/link_status",
            Float64MultiArray,
            self._link_callback,
            queue_size=2,
        )
        rospy.Subscriber(
            "/uav_sim/leader_link_status",
            Float64MultiArray,
            self._leader_link_callback,
            queue_size=2,
        )
        rospy.Subscriber(
            "/uav_sim/replay_active",
            Bool,
            self._active_callback,
            queue_size=1,
        )
        update_rate = float(rospy.get_param("~update_rate", 50.0))
        if update_rate <= 0.0:
            raise ValueError("~update_rate must be positive")
        self.state_alignment_max_age = float(rospy.get_param(
            "~state_alignment_max_age", 2.5 / update_rate
        ))
        if self.state_alignment_max_age < 0.0:
            raise ValueError("~state_alignment_max_age cannot be negative")
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / update_rate), self._publish_links
        )
        rospy.loginfo(
            "DoS link emulator ready for %d directed aircraft nodes at %.1f Hz",
            len(UAV_NAMES),
            update_rate,
        )

    def _active_callback(self, message):
        with self.lock:
            self.replay_active = bool(message.data)

    def _pose_callback(self, message, sender):
        with self.lock:
            self.poses[sender] = copy.deepcopy(message)

    def _velocity_callback(self, message, sender):
        with self.lock:
            self.velocities[sender] = copy.deepcopy(message)

    def _leader_reference_callback(self, message, receiver):
        with self.lock:
            self.leader_references[receiver] = copy.deepcopy(message)

    def _leader_link_callback(self, message):
        if len(message.data) != len(UAV_NAMES):
            rospy.logwarn_throttle(
                2.0,
                "Ignoring leader link vector with %d values; expected %d",
                len(message.data),
                len(UAV_NAMES),
            )
            return
        links = [
            receiver in LEADER_RECEIVERS and float(value) >= 0.5
            for receiver, value in enumerate(message.data)
        ]
        with self.lock:
            self.leader_links = links

    def _link_callback(self, message):
        expected = len(UAV_NAMES) ** 2
        if len(message.data) != expected:
            rospy.logwarn_throttle(
                2.0,
                "Ignoring link matrix with %d values; expected %d",
                len(message.data),
                expected,
            )
            return
        matrix = []
        for sender in range(len(UAV_NAMES)):
            row = []
            for receiver in range(len(UAV_NAMES)):
                value = message.data[sender * len(UAV_NAMES) + receiver]
                row.append(sender != receiver and float(value) >= 0.5)
            matrix.append(row)
        with self.lock:
            self.links = matrix

    @staticmethod
    def _effective_links(replay_active, links, poses):
        return [
            [
                bool(
                    replay_active
                    and sender != receiver
                    and links[sender][receiver]
                    and poses[sender] is not None
                )
                for receiver in range(len(UAV_NAMES))
            ]
            for sender in range(len(UAV_NAMES))
        ]

    def _publish_links(self, _event):
        with self.lock:
            replay_active = self.replay_active
            poses = [copy.deepcopy(value) for value in self.poses]
            velocities = [copy.deepcopy(value) for value in self.velocities]
            links = [list(row) for row in self.links]
            leader_links = list(self.leader_links)
            leader_references = [
                copy.deepcopy(value) for value in self.leader_references
            ]

        effective_links = self._effective_links(
            replay_active, links, poses
        )
        flattened = [
            1.0 if effective_links[sender][receiver] else 0.0
            for sender in range(len(UAV_NAMES))
            for receiver in range(len(UAV_NAMES))
        ]
        if flattened != self.last_effective_links:
            self.effective_status_publisher.publish(
                Float64MultiArray(data=flattened)
            )
            self.last_effective_links = flattened

        effective_leader_links = [
            bool(
                replay_active
                and receiver in LEADER_RECEIVERS
                and leader_links[receiver]
                and leader_references[receiver] is not None
            )
            for receiver in range(len(UAV_NAMES))
        ]
        flattened_leader = [
            1.0 if value else 0.0 for value in effective_leader_links
        ]
        if flattened_leader != self.last_effective_leader_links:
            self.effective_leader_status_publisher.publish(
                Float64MultiArray(data=flattened_leader)
            )
            self.last_effective_leader_links = flattened_leader

        if not replay_active:
            return

        for receiver, publisher in self.leader_reference_publishers.items():
            if effective_leader_links[receiver]:
                publisher.publish(leader_references[receiver])

        stamp = rospy.Time.now()
        for (sender, receiver), publisher in self.publishers.items():
            if not effective_links[sender][receiver]:
                continue
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "plane_%d/local_enu" % sender
            odom.child_frame_id = "plane_%d/base_link" % sender
            odom.pose.pose = poses[sender].pose
            if velocities[sender] is not None:
                odom.twist.twist = velocities[sender].twist
                position = poses[sender].pose.position
                linear = velocities[sender].twist.linear
                sample_time = poses[sender].header.stamp.to_sec()
                if sample_time <= 0.0:
                    sample_time = stamp.to_sec()
                aligned = causal_align_position(
                    (position.x, position.y, position.z),
                    (linear.x, linear.y, linear.z),
                    sample_time,
                    stamp.to_sec(),
                    self.state_alignment_max_age,
                )
                odom.pose.pose.position.x = aligned[0]
                odom.pose.pose.position.y = aligned[1]
                odom.pose.pose.position.z = aligned[2]
            publisher.publish(odom)


def main():
    rospy.init_node("dos_link_emulator")
    DosLinkEmulator()
    rospy.spin()


if __name__ == "__main__":
    main()
