#!/usr/bin/env python3
"""Receive MATLAB ACO paths over TCP and publish one nav_msgs/Path per UAV."""

import json
import socketserver
import threading

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from aco_swarm_bridge.task_protocol import TaskProtocolError, normalize_message


class _ThreadingTcpServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


class _TaskRequestHandler(socketserver.StreamRequestHandler):
    def handle(self):
        max_line_bytes = self.server.dispatcher.max_message_bytes
        while not rospy.is_shutdown():
            raw_line = self.rfile.readline(max_line_bytes + 1)
            if not raw_line:
                return
            if len(raw_line) > max_line_bytes:
                self._reply(False, error="message exceeds byte limit")
                return
            try:
                payload = json.loads(raw_line.decode("utf-8"))
                published = self.server.dispatcher.handle_payload(payload)
                self._reply(True, published=published)
            except (UnicodeDecodeError, json.JSONDecodeError,
                    TaskProtocolError) as exc:
                self._reply(False, error=str(exc))
            except Exception as exc:  # Keep one bad TCP client from killing ROS.
                rospy.logerr("Unexpected dispatcher error: %s", exc)
                self._reply(False, error="internal dispatcher error")

    def _reply(self, ok, **fields):
        response = {"ok": ok}
        response.update(fields)
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))
        self.wfile.flush()


class TaskDispatcher:
    def __init__(self):
        self.uav_count = rospy.get_param("~uav_count", 8)
        self.bind_address = rospy.get_param("~bind_address", "0.0.0.0")
        self.tcp_port = rospy.get_param("~tcp_port", 15000)
        self.default_frame = rospy.get_param("~frame_id", "map")
        self.max_waypoints = rospy.get_param("~max_waypoints", 10000)
        self.max_message_bytes = rospy.get_param(
            "~max_message_bytes", 4 * 1024 * 1024)
        self.enable_ros_ingress = rospy.get_param(
            "~enable_ros_ingress", True)

        if self.uav_count < 1:
            raise ValueError("~uav_count must be greater than zero")
        if self.tcp_port < 1 or self.tcp_port > 65535:
            raise ValueError("~tcp_port must be within 1..65535")

        self.publishers = []
        self.subscribers = []
        for uav_id in range(self.uav_count):
            output_topic = "/uav{}/task_path".format(uav_id)
            self.publishers.append(
                rospy.Publisher(output_topic, Path, queue_size=1, latch=True))
            if self.enable_ros_ingress:
                input_topic = "/matlab/uav{}/task_path".format(uav_id)
                self.subscribers.append(rospy.Subscriber(
                    input_topic, Path, self._ros_path_callback,
                    callback_args=uav_id, queue_size=1))

        self._server = _ThreadingTcpServer(
            (self.bind_address, self.tcp_port), _TaskRequestHandler)
        self._server.dispatcher = self
        self._server_thread = threading.Thread(
            target=self._server.serve_forever,
            name="aco-task-tcp-server",
            daemon=True)

    def start(self):
        self._server_thread.start()
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo(
            "task_dispatcher ready: tcp=%s:%d, UAVs=0..%d",
            self.bind_address, self.tcp_port, self.uav_count - 1)

    def shutdown(self):
        self._server.shutdown()
        self._server.server_close()

    def handle_payload(self, payload):
        tasks = normalize_message(
            payload, self.uav_count, self.max_waypoints,
            self.default_frame)
        published = []
        for task in tasks:
            path = self._build_path(task)
            self.publishers[task["uav_id"]].publish(path)
            published.append({
                "uav_id": task["uav_id"],
                "waypoint_count": len(task["waypoints"]),
                "topic": "/uav{}/task_path".format(task["uav_id"]),
            })
            rospy.loginfo(
                "Published %d waypoints for UAV %d on %s",
                len(task["waypoints"]), task["uav_id"],
                published[-1]["topic"])
        return published

    def _build_path(self, task):
        stamp = rospy.Time.now()
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = task["frame_id"]
        for x, y, z in task["waypoints"]:
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = task["frame_id"]
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def _ros_path_callback(self, path, uav_id):
        if not path.poses:
            rospy.logwarn("Ignored empty ROS path for UAV %d", uav_id)
            return
        path.header.stamp = rospy.Time.now()
        if not path.header.frame_id:
            path.header.frame_id = self.default_frame
        self.publishers[uav_id].publish(path)


def main():
    rospy.init_node("task_dispatcher_node")
    try:
        dispatcher = TaskDispatcher()
        dispatcher.start()
        rospy.spin()
    except (OSError, ValueError) as exc:
        rospy.logfatal("Unable to start task_dispatcher_node: %s", exc)
        raise SystemExit(2)


if __name__ == "__main__":
    main()
