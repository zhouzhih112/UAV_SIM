#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Export GUI-run MAVROS/PX4 feedback with the MATLAB workbook columns."""

import csv
import datetime
import os
import threading

import rospy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64MultiArray

from uav_sim.excel_workbook import (
    COLUMNS,
    LINK_NAMES,
    UAV_NAMES,
    write_numeric_workbook,
)


ACTUAL_MESSAGE_SIZE = 13


class GazeboActualRecorder:
    def __init__(self):
        self.lock = threading.Lock()
        self.output_root = os.path.abspath(
            os.path.expanduser(
                rospy.get_param(
                    "~output_root", "~/uav_sim_results/gui_exports"
                )
            )
        )
        self.active = False
        self.run_dir = None
        self.rows = [[] for _ in UAV_NAMES]
        self.writers = []
        self.streams = []
        self.body_rates = [(0.0, 0.0, 0.0) for _ in UAV_NAMES]
        self.applied_controls = [None for _ in UAV_NAMES]
        self.fault_flags = [False for _ in UAV_NAMES]
        self.dos_flags = [False for _ in UAV_NAMES]
        self.link_status = [
            [sender != receiver for receiver in range(len(UAV_NAMES))]
            for sender in range(len(UAV_NAMES))
        ]
        self.communication_rows = []

        for index, name in enumerate(UAV_NAMES):
            lower = name.lower()
            rospy.Subscriber(
                "/%s/actual_state" % lower,
                Float64MultiArray,
                self._actual_callback,
                callback_args=index,
                queue_size=200,
            )
            rospy.Subscriber(
                "/%s/control/applied" % lower,
                Float64MultiArray,
                self._control_callback,
                callback_args=index,
                queue_size=200,
            )
            rospy.Subscriber(
                "/plane_%d/mavros/imu/data" % index,
                Imu,
                self._imu_callback,
                callback_args=index,
                queue_size=200,
            )
            rospy.Subscriber(
                "/%s/fault_flag" % lower,
                Bool,
                self._fault_callback,
                callback_args=index,
                queue_size=20,
            )
            rospy.Subscriber(
                "/%s/dos_flag" % lower,
                Bool,
                self._dos_callback,
                callback_args=index,
                queue_size=20,
            )
        rospy.Subscriber(
            "/uav_sim/link_status",
            Float64MultiArray,
            self._link_callback,
            queue_size=10,
        )
        rospy.Subscriber(
            "/uav_sim/replay_active",
            Bool,
            self._active_callback,
            queue_size=2,
        )
        rospy.on_shutdown(self.shutdown)

    def _start(self):
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.run_dir = os.path.join(self.output_root, "gui_%s" % timestamp)
        os.makedirs(self.run_dir, exist_ok=False)
        self.rows = [[] for _ in UAV_NAMES]
        self.communication_rows = []
        self.writers = []
        self.streams = []
        for name in UAV_NAMES:
            path = os.path.join(
                self.run_dir, "%s_gazebo_actual.csv" % name.lower()
            )
            stream = open(path, "w", newline="", encoding="utf-8")
            writer = csv.writer(stream)
            writer.writerow(COLUMNS)
            self.streams.append(stream)
            self.writers.append(writer)
        self.active = True
        rospy.loginfo(
            "Gazebo actual-state recorder started: %s", self.run_dir
        )

    def _finish(self):
        if not self.active:
            return
        self.active = False
        for stream in self.streams:
            stream.flush()
            stream.close()
        self.streams = []
        sheets = [
            (name, COLUMNS, tuple(self.rows[index]))
            for index, name in enumerate(UAV_NAMES)
        ]
        if self.communication_rows:
            sheets.append(
                (
                    "Communication_Links",
                    ("Time",) + LINK_NAMES,
                    tuple(self.communication_rows),
                )
            )
        path = os.path.join(self.run_dir, "gazebo_actual_states.xlsx")
        if any(self.rows):
            write_numeric_workbook(path, sheets)
            rospy.loginfo("Gazebo actual-state workbook saved: %s", path)
        else:
            rospy.logwarn("Gazebo recorder stopped without actual samples")

    def _active_callback(self, message):
        with self.lock:
            requested = bool(message.data)
            if requested and not self.active:
                self._start()
            elif not requested and self.active:
                self._finish()

    def _actual_callback(self, message, index):
        if len(message.data) != ACTUAL_MESSAGE_SIZE:
            return
        values = tuple(float(value) for value in message.data)
        with self.lock:
            if not self.active:
                return
            control = self.applied_controls[index]
            if control is None:
                control = (0.0, 0.0, 0.0)
            rates = self.body_rates[index]
            row = (
                values[0], values[1], values[2], values[3],
                values[4], values[5], values[6],
                -values[7], values[8], values[9],
                rates[0], rates[1], rates[2],
                control[0], control[1], control[2],
                1.0 if self.fault_flags[index] else 0.0,
                1.0 if self.dos_flags[index] else 0.0,
            )
            self.rows[index].append(row)
            self.writers[index].writerow(row)
            if index == 0:
                link_values = []
                for name in LINK_NAMES:
                    sender = int(name[1]) - 1
                    receiver = int(name[2]) - 1
                    link_values.append(
                        1.0 if self.link_status[sender][receiver] else 0.0
                    )
                self.communication_rows.append(
                    (values[0],) + tuple(link_values)
                )

    def _control_callback(self, message, index):
        if len(message.data) == 4:
            with self.lock:
                self.applied_controls[index] = tuple(
                    float(value) for value in message.data[1:]
                )

    def _imu_callback(self, message, index):
        angular = message.angular_velocity
        with self.lock:
            self.body_rates[index] = (
                float(angular.x), -float(angular.y), -float(angular.z)
            )

    def _fault_callback(self, message, index):
        with self.lock:
            self.fault_flags[index] = bool(message.data)

    def _dos_callback(self, message, index):
        with self.lock:
            self.dos_flags[index] = bool(message.data)

    def _link_callback(self, message):
        size = len(UAV_NAMES)
        if len(message.data) != size * size:
            return
        with self.lock:
            self.link_status = [
                [
                    bool(message.data[sender * size + receiver] >= 0.5)
                    for receiver in range(size)
                ]
                for sender in range(size)
            ]

    def shutdown(self):
        with self.lock:
            try:
                self._finish()
            except (OSError, ValueError) as error:
                rospy.logerr("Gazebo actual-state export failed: %s", error)


def main():
    rospy.init_node("gazebo_actual_recorder")
    GazeboActualRecorder()
    rospy.spin()


if __name__ == "__main__":
    main()
