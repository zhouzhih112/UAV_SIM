#!/usr/bin/env python3
"""Low-interference upstream state-chain diagnostic.

This node is intentionally observational.  It never republishes odometry,
never interpolates/extrapolates it, and never sends a flight command.  It
measures the MAVROS odom callback path in a separate process and, when the
MAVROS raw stream topic is available, counts LOCAL_POSITION_NED (msgid 32)
frames before they enter the ROS odom plugin.
"""

import csv
import os
import threading
import time

import rospy
from mavros_msgs.msg import Mavlink
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray


UAV_COUNT = 4
RAW_MSG_ID = 32  # MAVLink LOCAL_POSITION_NED
FRAME_COLUMNS = (
    "ros_time", "uav_id", "msg_stamp", "callback_enter_time",
    "callback_exit_time", "msg_dt_ms", "callback_dt_ms",
    "callback_latency_ms", "callback_exec_ms", "raw_local_position_count",
)
SUMMARY_COLUMNS = (
    "ros_time", "uav_id", "raw_local_position_rate_hz",
    "odom_source_stamp_rate_hz", "odom_callback_rate_hz",
    "controller_timing_rate_hz", "odom_msg_count", "raw_msg_count",
    "controller_timing_count",
)


class StateChainDiagnostic:
    def __init__(self):
        self.output_dir = os.path.abspath(os.path.expanduser(str(
            rospy.get_param("~output_dir", "/tmp/uav_state_chain_diagnostic"))))
        self.uav_ids = tuple(int(value) for value in rospy.get_param(
            "~uav_ids", [0, 1, 2, 3]))
        self.raw_count = [0] * UAV_COUNT
        self.odom_count = [0] * UAV_COUNT
        self.controller_count = [0] * UAV_COUNT
        self.last_raw_count = [0] * UAV_COUNT
        self.last_odom_count = [0] * UAV_COUNT
        self.last_controller_count = [0] * UAV_COUNT
        self.last_report_ros = None
        self.last_odom_source = [None] * UAV_COUNT
        self.last_odom_enter = [None] * UAV_COUNT
        self.odom_source_dts = [[] for _ in range(UAV_COUNT)]
        self.odom_callback_dts = [[] for _ in range(UAV_COUNT)]
        self.odom_callback_costs = [[] for _ in range(UAV_COUNT)]
        self.rows = []
        self.summary_rows = []
        self.lock = threading.Lock()
        self.subscribers = []
        for index in self.uav_ids:
            self.subscribers.append(rospy.Subscriber(
                "/plane_%d/mavros/local_position/odom" % index,
                Odometry, self._odom_callback, callback_args=index,
                queue_size=1))
            self.subscribers.append(rospy.Subscriber(
                "/plane_%d/mavros/mavlink/from" % index,
                Mavlink, self._mavlink_callback, callback_args=index,
                queue_size=200))
            # The controller historically used /hil/... in ordinary SITL and
            # some runs use /uavN/...; subscribing to both is read-only.
            for topic in ("/hil/uav%d/controller_timing" % (index + 1),
                          "/uav%d/controller_timing" % (index + 1)):
                self.subscribers.append(rospy.Subscriber(
                    topic, Float64MultiArray, self._controller_callback,
                    callback_args=index, queue_size=100))
        self.summary_timer = rospy.Timer(rospy.Duration(1.0), self._summary)
        rospy.on_shutdown(self._flush)
        rospy.loginfo("State-chain diagnostic observing %s", self.uav_ids)

    def _mavlink_callback(self, message, index):
        if int(getattr(message, "msgid", -1)) == RAW_MSG_ID:
            self.raw_count[index] += 1

    def _controller_callback(self, _message, index):
        self.controller_count[index] += 1

    def _odom_callback(self, message, index):
        started = time.perf_counter()
        enter = rospy.Time.now().to_sec()
        source = message.header.stamp.to_sec()
        previous_source = self.last_odom_source[index]
        previous_enter = self.last_odom_enter[index]
        msg_dt = source - previous_source if previous_source is not None and source > previous_source else None
        callback_dt = enter - previous_enter if previous_enter is not None and enter > previous_enter else None
        self.last_odom_source[index] = source
        self.last_odom_enter[index] = enter
        self.odom_count[index] += 1
        if msg_dt is not None:
            self.odom_source_dts[index].append(msg_dt)
            del self.odom_source_dts[index][:-5000]
        if callback_dt is not None:
            self.odom_callback_dts[index].append(callback_dt)
            del self.odom_callback_dts[index][:-5000]
        exit_time = rospy.Time.now().to_sec()
        cost_ms = 1000.0 * (time.perf_counter() - started)
        self.odom_callback_costs[index].append(cost_ms / 1000.0)
        del self.odom_callback_costs[index][:-5000]
        with self.lock:
            self.rows.append([
                exit_time, index + 1, source, enter, exit_time,
                1000.0 * msg_dt if msg_dt is not None else "",
                1000.0 * callback_dt if callback_dt is not None else "",
                1000.0 * (enter - source) if source > 0.0 else "",
                cost_ms, self.raw_count[index],
            ])

    @staticmethod
    def _rate(delta, elapsed):
        return float(delta) / elapsed if elapsed and elapsed > 0.0 else float("nan")

    def _summary(self, _event):
        now = rospy.Time.now().to_sec()
        if self.last_report_ros is None:
            self.last_report_ros = now
            return
        elapsed = now - self.last_report_ros
        self.last_report_ros = now
        for index in self.uav_ids:
            raw_rate = self._rate(self.raw_count[index] - self.last_raw_count[index], elapsed)
            odom_rate = self._rate(self.odom_count[index] - self.last_odom_count[index], elapsed)
            controller_rate = self._rate(self.controller_count[index] - self.last_controller_count[index], elapsed)
            source_rate = (1.0 / (sum(self.odom_source_dts[index]) / len(self.odom_source_dts[index]))
                           if self.odom_source_dts[index] else float("nan"))
            rospy.loginfo(
                "[Upstream F1/F2/F3] UAV%d raw_LOCAL_POSITION_NED=%.2fHz "
                "odom_source=%.2fHz odom_callback=%.2fHz controller_timing=%.2fHz "
                "counts raw/odom/controller=%d/%d/%d",
                index + 1, raw_rate, source_rate, odom_rate, controller_rate,
                self.raw_count[index], self.odom_count[index],
                self.controller_count[index])
            row = [now, index + 1, raw_rate, source_rate, odom_rate,
                   controller_rate, self.odom_count[index],
                   self.raw_count[index], self.controller_count[index]]
            with self.lock:
                self.summary_rows.append(row)
            self.last_raw_count[index] = self.raw_count[index]
            self.last_odom_count[index] = self.odom_count[index]
            self.last_controller_count[index] = self.controller_count[index]

    def _flush(self):
        os.makedirs(self.output_dir, exist_ok=True)
        with self.lock:
            rows = list(self.rows)
            summaries = list(self.summary_rows)
        with open(os.path.join(self.output_dir, "upstream_timing.csv"),
                  "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(FRAME_COLUMNS)
            writer.writerows(rows)
        with open(os.path.join(self.output_dir, "upstream_summary_1s.csv"),
                  "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(SUMMARY_COLUMNS)
            writer.writerows(summaries)
        rospy.loginfo("Upstream timing CSV written: %s (%d frames)",
                      self.output_dir, len(rows))


def main():
    rospy.init_node("state_chain_diagnostic")
    StateChainDiagnostic()
    rospy.spin()


if __name__ == "__main__":
    main()
