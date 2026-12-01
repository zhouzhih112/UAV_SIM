#!/usr/bin/env python3
"""Run one UAV's resilient control law on its assigned physical board."""

import socket
import importlib.util
import os

import rospkg
import rospy

from uav_sim.hil_config import BOARD_CONFIG, UNASSIGNED_IPS, board_for_ip, validate_uav_id


def _controller_class():
    """Load the existing controller implementation from this ROS package."""
    package_root = rospkg.RosPack().get_path("uav_sim")
    source_path = os.path.join(
        package_root, "scripts", "resilient_trajectory_controller.py"
    )
    spec = importlib.util.spec_from_file_location(
        "uav_sim_resilient_trajectory_controller", source_path
    )
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot load controller source at %s" % source_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.ResilientTrajectoryController


def _local_ipv4_addresses():
    addresses = set()
    try:
        for item in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            addresses.add(item[4][0])
    except socket.gaierror:
        pass
    return addresses


def resolve_assignment():
    configured_ip = str(rospy.get_param("~local_ip", "")).strip()
    candidates = [configured_ip] if configured_ip else sorted(_local_ipv4_addresses())
    for ip_address in candidates:
        if ip_address in UNASSIGNED_IPS:
            raise RuntimeError("This board is not assigned to HIL experiment.")
        config = board_for_ip(ip_address)
        if config is not None:
            requested_id = validate_uav_id(
                rospy.get_param("~uav_id", config["uav_id"])
            )
            if requested_id != config["uav_id"]:
                raise RuntimeError(
                    "%s is fixed to UAV%d (uav_id=%d), not uav_id=%d"
                    % (
                        ip_address,
                        config["uav_id"] + 1,
                        config["uav_id"],
                        requested_id,
                    )
                )
            return ip_address, config
    raise RuntimeError(
        "No assigned HIL address found. Expected one of: %s"
        % ", ".join(sorted(BOARD_CONFIG))
    )


def main():
    rospy.init_node("resilient_board_controller")
    ip_address, config = resolve_assignment()
    execution_mode = str(rospy.get_param(
        "/uav_sim/hil/execution_mode", "unconfigured"
    )).strip().lower()
    if execution_mode not in ("phase2_uav1", "hil4_shadow", "hil4_active"):
        raise RuntimeError(
            "Board controller requires phase2_uav1, hil4_shadow, or "
            "hil4_active; host reports %s" % execution_mode
        )
    if execution_mode == "phase2_uav1" and config["uav_id"] != 0:
        raise RuntimeError("phase2_uav1 permits only the UAV1 board")
    rospy.loginfo(
        "Starting physical controller for %s on %s (%s), execution_mode=%s",
        config["uav_name"],
        ip_address,
        config["board_type"],
        execution_mode,
    )
    _controller_class()(
        controlled_uav_ids=[config["uav_id"]],
        hil_board_mode=True,
    )
    rospy.spin()


if __name__ == "__main__":
    main()
