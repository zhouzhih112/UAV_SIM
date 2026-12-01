#!/usr/bin/env python3
"""Spawn PX4 Standard VTOL visuals at GUI-provided vertical launch points."""

import copy
import os

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import PoseStamped

from uav_sim.excel_workbook import UAV_NAMES
from uav_sim.model_sdf import prepare_px4_vtol_sdf


MODEL_NAMES = tuple(name.lower() for name in UAV_NAMES)


def main():
    rospy.init_node("spawn_px4_vtol_models")
    default_path = os.path.join(
        os.path.expanduser("~"),
        "PX4-Autopilot",
        "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/standard_vtol/standard_vtol.sdf",
    )
    sdf_path = rospy.get_param("~vtol_sdf", default_path)
    if not os.path.isfile(sdf_path):
        rospy.logfatal("PX4 Standard VTOL SDF not found: %s", sdf_path)
        raise SystemExit(1)

    poses = {}
    for name in MODEL_NAMES:
        message = rospy.wait_for_message(
            "/%s/command_pose" % name, PoseStamped, timeout=120.0
        )
        poses[name] = copy.deepcopy(message.pose)

    model_xml = prepare_px4_vtol_sdf(sdf_path)
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)

    for name in MODEL_NAMES:
        response = spawn_model(name, model_xml, "/%s" % name, poses[name], "world")
        if not response.success:
            rospy.logfatal(
                "Failed to spawn PX4 Standard VTOL %s: %s",
                name,
                response.status_message,
            )
            raise SystemExit(1)
        rospy.loginfo("Spawned PX4 fixed-wing VTOL model: %s", name)


if __name__ == "__main__":
    main()
