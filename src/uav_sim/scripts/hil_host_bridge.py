#!/usr/bin/env python3
"""Bridge host PX4/reference topics to physical-board HIL endpoints."""

import copy

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, ExtendedState
from std_msgs.msg import Float64MultiArray, String

from uav_sim.hil_config import validate_uav_id


def _parse_uav_ids(value):
    if isinstance(value, (list, tuple)):
        values = value
    else:
        values = str(value).replace(",", " ").split()
    result = []
    for value_item in values:
        uav_id = validate_uav_id(value_item)
        if uav_id not in result:
            result.append(uav_id)
    if not result:
        raise ValueError("~uav_ids must select at least one UAV")
    return result


class HilHostBridge:
    """Forward plant inputs and board outputs without computing control."""

    def __init__(self):
        self.uav_ids = _parse_uav_ids(rospy.get_param("~uav_ids", "0"))
        self.execution_mode = str(rospy.get_param(
            "~execution_mode", "phase2_uav1"
        )).strip().lower()
        valid_modes = ("phase2_uav1", "hil4_shadow", "hil4_active")
        if self.execution_mode not in valid_modes:
            raise ValueError(
                "~execution_mode must be one of: %s" % ", ".join(valid_modes)
            )
        default_forward = self.execution_mode in ("phase2_uav1", "hil4_active")
        self.forward_commands = bool(rospy.get_param(
            "~forward_commands", default_forward
        ))
        if self.execution_mode == "hil4_shadow" and self.forward_commands:
            raise ValueError("HIL4_SHADOW must not forward board commands to PX4")
        if self.execution_mode == "hil4_active":
            if self.uav_ids != [0, 1, 2, 3]:
                raise ValueError("HIL4_ACTIVE requires uav_ids=0,1,2,3")
            if not self.forward_commands:
                raise ValueError("HIL4_ACTIVE requires command forwarding")
        self.publishers = {}
        self.subscribers = []
        self.command_receive_counts = {uav_id: 0 for uav_id in self.uav_ids}
        self.status_publisher = rospy.Publisher(
            "/uav_sim/hil/bridge_status", String, queue_size=1, latch=True
        )

        for uav_id in self.uav_ids:
            hil_prefix = "/hil/uav%d" % (uav_id + 1)
            mavros_prefix = "/plane_%d/mavros" % uav_id
            routes = (
                (
                    mavros_prefix + "/local_position/pose",
                    hil_prefix + "/pose",
                    PoseStamped,
                    "pose",
                ),
                (
                    mavros_prefix + "/local_position/velocity_local",
                    hil_prefix + "/velocity",
                    TwistStamped,
                    "velocity",
                ),
                (
                    mavros_prefix + "/extended_state",
                    hil_prefix + "/extended_state",
                    ExtendedState,
                    "extended_state",
                ),
                (
                    "/uav%d/state" % (uav_id + 1),
                    hil_prefix + "/reference",
                    Float64MultiArray,
                    "reference",
                ),
            )
            for source, destination, message_type, route_name in routes:
                key = (uav_id, route_name)
                self.publishers[key] = rospy.Publisher(
                    destination, message_type, queue_size=20
                )
                self.subscribers.append(
                    rospy.Subscriber(
                        source,
                        message_type,
                        self._forward,
                        callback_args=key,
                        queue_size=20,
                    )
                )

            if self.forward_commands:
                command_publisher = rospy.Publisher(
                    mavros_prefix + "/setpoint_raw/attitude",
                    AttitudeTarget,
                    queue_size=20,
                )
                self.publishers[(uav_id, "px4_control")] = command_publisher
            self.subscribers.append(
                rospy.Subscriber(
                    hil_prefix + "/control",
                    AttitudeTarget,
                    self._board_control,
                    callback_args=uav_id,
                    queue_size=20,
                )
            )

        self.status_publisher.publish(String(data=(
            "%s; uav_ids=%s; forward_commands=%s"
            % (self.execution_mode, ",".join(str(value) for value in self.uav_ids),
               str(self.forward_commands).lower())
        )))
        rospy.loginfo(
            "HIL host bridge mode=%s routes plant/reference for UAV ids %s; "
            "board command forwarding=%s; no control law runs in this node",
            self.execution_mode, self.uav_ids, self.forward_commands,
        )

    def _forward(self, message, key):
        self.publishers[key].publish(copy.deepcopy(message))

    def _board_control(self, message, uav_id):
        """Observe every board output, forwarding only in an ACTIVE mode.

        SHADOW deliberately creates no PX4 command publisher, which makes the
        single-authority guarantee visible in the ROS graph rather than
        relying on a callback-time conditional alone.
        """
        self.command_receive_counts[uav_id] += 1
        if self.forward_commands:
            self.publishers[(uav_id, "px4_control")].publish(
                copy.deepcopy(message)
            )


def main():
    rospy.init_node("hil_host_bridge")
    HilHostBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
