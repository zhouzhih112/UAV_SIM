#!/usr/bin/env python3
import time

import rospy
import rospkg
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from std_msgs.msg import String
from tf.transformations import quaternion_from_euler

from uav_sim.excel_workbook import DEFAULT_WORKBOOK, load_workbook
from uav_sim.trajectory import (
    make_vtol_takeoff_profile,
    row_to_body_rates,
    row_to_body_velocity,
    row_to_rpy,
    sample_takeoff,
)


def make_odom_msg(row, x, y, z, roll, pitch, yaw):
    odom = Odometry()
    odom.pose.pose.position.x = float(x)
    odom.pose.pose.position.y = float(y)
    odom.pose.pose.position.z = float(z)
    q = quaternion_from_euler(float(roll), float(pitch), float(yaw))
    odom.pose.pose.orientation = Quaternion(*q)
    linear_x, linear_y, linear_z = row_to_body_velocity(row)
    angular_x, angular_y, angular_z = row_to_body_rates(row)
    odom.twist.twist.linear.x = linear_x
    odom.twist.twist.linear.y = linear_y
    odom.twist.twist.linear.z = linear_z
    odom.twist.twist.angular.x = angular_x
    odom.twist.twist.angular.y = angular_y
    odom.twist.twist.angular.z = angular_z
    return odom


def publish_pose(publisher, name, row, pose):
    odom = make_odom_msg(row, *pose)
    odom.header.stamp = rospy.Time.now()
    odom.header.frame_id = "world"
    odom.child_frame_id = name.lower() + "/base_link"
    publisher.publish(odom)


def main():
    rospy.init_node("publish_trajectories")
    pkg = rospkg.RosPack().get_path("uav_sim")
    excel = rospy.get_param("~excel_path", pkg + "/data/" + DEFAULT_WORKBOOK)
    rate_hz = float(rospy.get_param("~publish_rate", 200.0))
    loop = bool(rospy.get_param("~loop_trajectory", False))
    ground_z = float(rospy.get_param("~ground_z", 1.0))
    takeoff_height = float(rospy.get_param("~takeoff_height", 50.0))
    takeoff_duration = float(rospy.get_param("~takeoff_duration", 8.0))
    motor_spool_duration = float(rospy.get_param("~motor_spool_duration", 1.5))
    if rate_hz <= 0.0 or takeoff_duration <= 0.0 or motor_spool_duration < 0.0:
        rospy.logerr(
            "publish_rate and takeoff_duration must be positive; "
            "motor_spool_duration cannot be negative"
        )
        return
    if takeoff_height <= ground_z:
        rospy.logerr("takeoff_height must exceed ground_z")
        return

    rospy.loginfo("Loading Excel: %s", excel)
    try:
        sheets = load_workbook(excel)
    except Exception as e:
        rospy.logerr("Failed to read excel: %s", e)
        return

    pubs = {}
    phase_pub = rospy.Publisher(
        "/uav_sim/flight_phase", String, queue_size=1, latch=True
    )
    data = {}
    for name, rows in sheets.items():
        topic = "/{}/odom".format(name.lower())
        pubs[name] = rospy.Publisher(topic, Odometry, queue_size=10)
        data[name] = rows
        rospy.loginfo("Prepared %s rows for %s -> %s", len(rows), name, topic)

    rate = rospy.Rate(rate_hz)
    profiles = {
        name: make_vtol_takeoff_profile(
            rows[0], ground_z, takeoff_height, takeoff_duration
        )
        for name, rows in data.items()
    }
    phase_pub.publish(String(data="takeoff"))
    rospy.loginfo(
        "Vertically taking off to %.1f m before replaying absolute Excel poses",
        takeoff_height,
    )
    spool_start = time.monotonic()
    while not rospy.is_shutdown() and time.monotonic() - spool_start < motor_spool_duration:
        for name, rows in data.items():
            publish_pose(pubs[name], name, rows[0], sample_takeoff(profiles[name], 0.0))
        rate.sleep()

    takeoff_start = time.monotonic()
    while not rospy.is_shutdown():
        elapsed = time.monotonic() - takeoff_start
        progress = min(1.0, elapsed / takeoff_duration)
        for name, rows in data.items():
            publish_pose(
                pubs[name], name, rows[0], sample_takeoff(profiles[name], progress)
            )
        if progress >= 1.0:
            break
        rate.sleep()

    phase_pub.publish(String(data="cruise"))
    rospy.loginfo("Takeoff complete; starting Excel replay with the puller rotor")
    idx = 0
    max_len = max(len(rows) for rows in data.values())

    while not rospy.is_shutdown():
        for name, rows in data.items():
            if idx >= len(rows):
                if loop:
                    row_index = idx % len(rows)
                else:
                    row_index = len(rows) - 1
            else:
                row_index = idx
            row = rows[row_index]
            roll, pitch, yaw = row_to_rpy(row)
            publish_pose(
                pubs[name],
                name,
                row,
                (row["x"], row["y"], row["h"], roll, pitch, yaw),
            )

        idx += 1
        if idx >= max_len and not loop:
            rospy.loginfo("Finished publishing trajectories (no-loop mode).")
            break
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
