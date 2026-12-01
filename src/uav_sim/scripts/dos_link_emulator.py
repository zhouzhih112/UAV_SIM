#!/usr/bin/env python3
"""Gate directed inter-aircraft state links according to the Excel DoS matrix."""

import copy
import csv
import os
import threading

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64MultiArray

from uav_sim.excel_workbook import UAV_NAMES
from uav_sim.hil_atomic_frame import (
    body_to_local_velocity, causal_align, encode as encode_atomic_frame,
)

LEADER_RECEIVERS = (1, 2)  # zero-based UAV2 and UAV3
RELAY_TIMING_COLUMNS = (
    "relay_publish_time", "sender_id", "receiver_id", "source_stamp",
    "source_sequence", "relay_receive_time", "relay_cache_age_ms",
    "new_source_state", "frame_id", "child_frame_id",
)


class DosLinkEmulator:
    def __init__(self):
        self.lock = threading.Lock()
        self.replay_active = False
        # One MAVROS Odometry callback is the indivisible network state.  In
        # particular, pose and twist always retain the same measurement stamp.
        self.odometry = [None] * len(UAV_NAMES)
        self.odometry_receive_times = [None] * len(UAV_NAMES)
        self.last_published_source_keys = {}
        self.relay_timing_rows = []
        raw_timing_output_dir = rospy.get_param("~timing_output_dir", "")
        self.timing_output_dir = (
            os.path.abspath(os.path.expanduser(str(raw_timing_output_dir)))
            if raw_timing_output_dir else ""
        )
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
        self.atomic_frame_publishers = {}
        self.atomic_frame_enabled = bool(rospy.get_param(
            "~atomic_hil_frames", False))
        self.atomic_frame_epoch = 0
        self.leader_reference_publishers = {}
        self.effective_status_publisher = rospy.Publisher(
            "/uav_sim/network/effective_link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )
        self.global_atomic_frame_publisher = (
            rospy.Publisher(
                "/uav_sim/hil/atomic_state_frame",
                Float64MultiArray, queue_size=2)
            if self.atomic_frame_enabled else None
        )
        self.effective_leader_status_publisher = rospy.Publisher(
            "/uav_sim/network/effective_leader_link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )

        for sender in range(len(UAV_NAMES)):
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/odom" % sender,
                Odometry,
                self._odometry_callback,
                callback_args=sender,
                queue_size=1,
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
        if self.atomic_frame_enabled:
            for receiver in range(len(UAV_NAMES)):
                self.atomic_frame_publishers[receiver] = rospy.Publisher(
                    "/hil/uav%d/atomic_state_frame" % (receiver + 1),
                    Float64MultiArray, queue_size=2)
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
        rospy.on_shutdown(self._write_timing_csv)
        rospy.loginfo(
            "DoS link emulator ready for %d directed atomic-odom nodes at "
            "%.1f Hz; shared HIL atomic frames=%s",
            len(UAV_NAMES), update_rate, self.atomic_frame_enabled,
        )

    def _aligned_atomic_records(self, odometry, target_stamp):
        """Return all available states projected to one causal timestamp."""
        records = []
        for message in odometry:
            if message is None:
                records.append(None)
                continue
            quaternion = message.pose.pose.orientation
            quaternion_tuple = (
                quaternion.x, quaternion.y, quaternion.z, quaternion.w)
            body = message.twist.twist.linear
            local_velocity = body_to_local_velocity(
                (body.x, body.y, body.z), quaternion_tuple)
            position = message.pose.pose.position
            source_stamp = message.header.stamp.to_sec()
            if source_stamp <= 0.0:
                source_stamp = target_stamp
            aligned_position = causal_align(
                (position.x, position.y, position.z), local_velocity,
                source_stamp, target_stamp, self.state_alignment_max_age)
            records.append({
                "source_stamp": source_stamp,
                "source_seq": int(message.header.seq),
                "position": aligned_position,
                "velocity": local_velocity,
                "quaternion": quaternion_tuple,
            })
        return records

    def _publish_atomic_frames(self, odometry, effective_links, now):
        if not self.atomic_frame_enabled:
            return
        self.atomic_frame_epoch += 1
        target_stamp = now.to_sec()
        records = self._aligned_atomic_records(odometry, target_stamp)
        self.global_atomic_frame_publisher.publish(Float64MultiArray(
            data=encode_atomic_frame(
                self.atomic_frame_epoch, target_stamp, records)))
        for receiver, publisher in self.atomic_frame_publishers.items():
            filtered = []
            for sender, record in enumerate(records):
                available = (
                    sender == receiver or effective_links[sender][receiver])
                filtered.append(record if available else None)
            publisher.publish(Float64MultiArray(data=encode_atomic_frame(
                self.atomic_frame_epoch, target_stamp, filtered)))

    def _active_callback(self, message):
        with self.lock:
            self.replay_active = bool(message.data)

    def _odometry_callback(self, message, sender):
        received_at = rospy.Time.now()
        with self.lock:
            self.odometry[sender] = copy.deepcopy(message)
            self.odometry_receive_times[sender] = received_at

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
    def _effective_links(replay_active, links, odometry):
        return [
            [
                bool(
                    replay_active
                    and sender != receiver
                    and links[sender][receiver]
                    and odometry[sender] is not None
                )
                for receiver in range(len(UAV_NAMES))
            ]
            for sender in range(len(UAV_NAMES))
        ]

    def _publish_links(self, _event):
        with self.lock:
            replay_active = self.replay_active
            odometry = [copy.deepcopy(value) for value in self.odometry]
            receive_times = list(self.odometry_receive_times)
            links = [list(row) for row in self.links]
            leader_links = list(self.leader_links)
            leader_references = [
                copy.deepcopy(value) for value in self.leader_references
            ]

        effective_links = self._effective_links(
            replay_active, links, odometry
        )
        relay_publish_time = rospy.Time.now()
        # This is the synchronization boundary: all four measurements are
        # projected to one target timestamp and serialized in one receiver-
        # specific packet. The own-state record is always present; unavailable
        # neighbor records follow the existing DoS link mask.
        self._publish_atomic_frames(
            odometry, effective_links, relay_publish_time)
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

        for (sender, receiver), publisher in self.publishers.items():
            if not effective_links[sender][receiver]:
                continue
            # Forward the complete MAVROS measurement unchanged.  The source
            # stamp is measurement time, not relay publication time; downstream
            # alignment therefore has one unambiguous clock origin.
            message = odometry[sender]
            publisher.publish(message)
            source_stamp = message.header.stamp.to_sec()
            source_key = (int(message.header.seq), source_stamp)
            link = (sender, receiver)
            new_source_state = source_key != self.last_published_source_keys.get(link)
            self.last_published_source_keys[link] = source_key
            receive_time = receive_times[sender]
            receive_seconds = (
                receive_time.to_sec() if receive_time is not None else float("nan")
            )
            self.relay_timing_rows.append([
                relay_publish_time.to_sec(), sender + 1, receiver + 1,
                source_stamp, int(message.header.seq), receive_seconds,
                (1000.0 * max(
                    0.0, relay_publish_time.to_sec() - receive_seconds
                ) if receive_time is not None else float("nan")),
                1 if new_source_state else 0,
                str(message.header.frame_id), str(message.child_frame_id),
            ])
        if len(self.relay_timing_rows) > 100000:
            del self.relay_timing_rows[:-100000]

    def _write_timing_csv(self):
        if not self.timing_output_dir:
            return
        try:
            os.makedirs(self.timing_output_dir, exist_ok=True)
            path = os.path.join(
                self.timing_output_dir, "network_relay_timing.csv"
            )
            with self.lock:
                rows = list(self.relay_timing_rows)
            with open(path, "w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(RELAY_TIMING_COLUMNS)
                writer.writerows(rows)
            rospy.loginfo("Network relay timing CSV written: %s (%d rows)",
                          path, len(rows))
        except Exception as error:  # pragma: no cover - shutdown diagnostics
            rospy.logwarn("Could not write network relay timing CSV: %s", error)


def main():
    rospy.init_node("dos_link_emulator")
    DosLinkEmulator()
    rospy.spin()


if __name__ == "__main__":
    main()
