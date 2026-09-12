#!/usr/bin/env python3
"""R11-E state-ingress throughput recorder.

This node is intentionally independent of the controller.  It subscribes to
the MAVROS odometry streams with a generous queue and keeps only bounded,
in-memory rows while the experiment is running.  It writes CSV files once at
shutdown, so recorder disk latency cannot be mistaken for controller ingress
latency.  The controller's own memory-only callback/commit trace is written by
``resilient_trajectory_controller.py`` as ``r11e_controller_ingress.csv``.
"""

import csv
import glob
import math
import os
import threading
import time

import rospy
from nav_msgs.msg import Odometry

from uav_sim.excel_workbook import UAV_NAMES


RAW_COLUMNS = (
    "uav_id", "mavros_msg_seq", "mavros_source_stamp",
    "mavros_receive_ros_time", "mavros_receive_wall_time",
    "source_interarrival_ms", "receive_interarrival_ms", "seq_gap",
    "mavros_x", "mavros_y", "mavros_z",
    "mavros_vx", "mavros_vy", "mavros_vz",
)
SYSTEM_COLUMNS = (
    "ros_time", "wall_time", "load1", "load5", "load15",
    "controller_pid", "controller_cpu_pct", "controller_threads",
    "recorder_cpu_pct", "recorder_threads", "cpu_count",
)


def _read_proc_stat(pid):
    """Return (utime+stime ticks, thread count) for a process."""
    try:
        with open("/proc/%d/stat" % int(pid), "r", encoding="utf-8") as stream:
            text = stream.read().split()
        # fields 14/15 are utime/stime; field 20 is the thread count.
        return float(text[13]) + float(text[14]), int(text[19])
    except (OSError, IndexError, ValueError):
        return None, None


def _find_controller_pid():
    for path in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            with open(path, "rb") as stream:
                command = stream.read().replace(b"\x00", b" ").decode(
                    "utf-8", "ignore")
            if "resilient_trajectory_controller.py" in command:
                return int(path.split("/")[2])
        except (OSError, ValueError):
            continue
    return None


class IngressPipelineRecorder:
    def __init__(self):
        raw_dir = rospy.get_param("~output_dir", "")
        self.output_dir = os.path.abspath(os.path.expanduser(str(raw_dir)))
        if not self.output_dir:
            self.output_dir = os.getcwd()
        self.queue_size = int(rospy.get_param("~subscriber_queue_size", 200))
        self.max_rows = int(rospy.get_param("~max_rows", 200000))
        self.raw_rows = []
        self.system_rows = []
        self.lock = threading.Lock()
        self.last_source = [None] * len(UAV_NAMES)
        self.last_receive_ros = [None] * len(UAV_NAMES)
        self.controller_pid = None
        self._last_proc_ticks = None
        self._last_proc_wall = None
        self._open_time = time.time()
        for index in range(len(UAV_NAMES)):
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/odom" % index,
                Odometry, self._odom_callback, callback_args=index,
                queue_size=self.queue_size,
            )
        self.system_timer = rospy.Timer(rospy.Duration(1.0), self._system_tick)
        rospy.on_shutdown(self._flush)
        rospy.loginfo(
            "R11-E ingress recorder ready: queue_size=%d output=%s",
            self.queue_size, self.output_dir,
        )

    def _odom_callback(self, message, index):
        # Keep this callback deliberately narrow: no deep copy, transform,
        # ROS logging, or file IO.  The independent receive stream is the
        # publish-layer proxy used to detect controller-side starvation.
        receive_ros = rospy.Time.now().to_sec()
        receive_wall = time.time()
        source = message.header.stamp.to_sec()
        seq = int(getattr(message.header, "seq", -1))
        previous_source = self.last_source[index]
        previous_receive = self.last_receive_ros[index]
        source_dt = (1000.0 * (source - previous_source)
                     if previous_source is not None and source > previous_source
                     else "")
        receive_dt = (1000.0 * (receive_ros - previous_receive)
                      if previous_receive is not None and receive_ros > previous_receive
                      else "")
        previous_seq = getattr(self, "last_seq", [None] * len(UAV_NAMES))[index]
        seq_gap = (seq - previous_seq - 1
                   if previous_seq is not None and seq >= previous_seq
                   else "")
        self.last_source[index] = source
        self.last_receive_ros[index] = receive_ros
        if not hasattr(self, "last_seq"):
            self.last_seq = [None] * len(UAV_NAMES)
        self.last_seq[index] = seq
        self.raw_rows.append([
            index + 1, seq, source, receive_ros, receive_wall,
            source_dt, receive_dt, seq_gap,
            message.pose.pose.position.x,
            message.pose.pose.position.y,
            message.pose.pose.position.z,
            message.twist.twist.linear.x,
            message.twist.twist.linear.y,
            message.twist.twist.linear.z,
        ])
        if len(self.raw_rows) > self.max_rows:
            del self.raw_rows[:-self.max_rows]

    def _system_tick(self, _event):
        wall = time.time()
        ros_time = rospy.Time.now().to_sec()
        try:
            load1, load5, load15 = os.getloadavg()
        except OSError:
            load1 = load5 = load15 = float("nan")
        if self.controller_pid is None:
            self.controller_pid = _find_controller_pid()
        controller_ticks, controller_threads = (
            _read_proc_stat(self.controller_pid)
            if self.controller_pid is not None else (None, None)
        )
        cpu_count = os.cpu_count() or 1
        controller_cpu = float("nan")
        if (controller_ticks is not None and self._last_proc_ticks is not None
                and self._last_proc_wall is not None):
            delta_ticks = controller_ticks - self._last_proc_ticks
            delta_wall = wall - self._last_proc_wall
            # Linux USER_HZ is normally 100; use sysconf when available.
            hz = float(os.sysconf("SC_CLK_TCK"))
            if delta_wall > 0.0 and delta_ticks >= 0.0:
                controller_cpu = 100.0 * delta_ticks / hz / delta_wall
        self._last_proc_ticks = controller_ticks
        self._last_proc_wall = wall
        recorder_ticks, recorder_threads = _read_proc_stat(os.getpid())
        recorder_cpu = float("nan")
        if (recorder_ticks is not None and hasattr(self, "_last_rec_ticks")
                and wall > self._last_rec_wall):
            hz = float(os.sysconf("SC_CLK_TCK"))
            recorder_cpu = 100.0 * (recorder_ticks - self._last_rec_ticks) / hz / (
                wall - self._last_rec_wall)
        self._last_rec_ticks = recorder_ticks
        self._last_rec_wall = wall
        self.system_rows.append([
            ros_time, wall, load1, load5, load15,
            self.controller_pid if self.controller_pid is not None else "",
            controller_cpu,
            controller_threads if controller_threads is not None else "",
            recorder_cpu,
            recorder_threads if recorder_threads is not None else "",
            cpu_count,
        ])
        if len(self.system_rows) > 10000:
            del self.system_rows[:-10000]

    def _write_csv(self, name, columns, rows):
        path = os.path.join(self.output_dir, name)
        with open(path, "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(rows)
        return path

    def _flush(self):
        os.makedirs(self.output_dir, exist_ok=True)
        with self.lock:
            raw_rows = list(self.raw_rows)
            system_rows = list(self.system_rows)
        raw_path = self._write_csv("r11e_mavros_receive.csv", RAW_COLUMNS,
                                   raw_rows)
        system_path = self._write_csv("r11e_system_metrics.csv",
                                      SYSTEM_COLUMNS, system_rows)
        rospy.loginfo("R11-E ingress CSV written: %s (%d rows)",
                      raw_path, len(raw_rows))
        rospy.loginfo("R11-E system CSV written: %s (%d rows)",
                      system_path, len(system_rows))


if __name__ == "__main__":
    rospy.init_node("record_ingress_pipeline_r11e")
    IngressPipelineRecorder()
    rospy.spin()
