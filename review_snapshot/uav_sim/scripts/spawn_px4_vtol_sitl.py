#!/usr/bin/env python3
"""Launch the configured PX4 SITL Standard VTOL instances concurrently."""

import os
import signal
import subprocess
import threading
import time

import rospy
import rospkg
import yaml
from gazebo_msgs.srv import GetWorldProperties
from mavros_msgs.msg import State

from uav_sim.excel_workbook import DEFAULT_WORKBOOK, UAV_NAMES, load_workbook
from uav_sim.vtol_dynamics_profile import apply_profile_to_sdf, load_profiles


def build_spawn_command(
    index,
    x,
    y,
    z,
    yaw,
    sdf_path,
    px4_root,
    load_gimbal_controllers=False,
    spawn_model=True,
    package_root=None,
):
    launch_target = (
        os.path.join(package_root, "launch", "spawn_px4_vtol_instance.launch")
        if package_root else "spawn_px4_vtol_instance.launch"
    )
    return [
        "roslaunch",
    ] + ([] if package_root else ["uav_sim"]) + [
        launch_target,
        "ID:=%d" % index,
        "x:=%.9f" % x,
        "y:=%.9f" % y,
        "z:=%.9f" % z,
        "yaw:=%.9f" % yaw,
        "vehicle:=standard_vtol",
        "sdf:=%s" % sdf_path,
        "fcu_url:=udp://:%d@localhost:%d" % (14540 + index, 14580 + index),
        "px4_root:=%s" % px4_root,
        "load_gimbal_controllers:=%s"
        % str(bool(load_gimbal_controllers)).lower(),
        "spawn_model:=%s" % str(bool(spawn_model)).lower(),
    ]


class Px4VtolSitlSpawner:
    def __init__(self):
        self.children = []
        self.children_by_index = {}
        self.fcu_connected = [False] * len(UAV_NAMES)
        self.state_subscribers = []
        for index in range(len(UAV_NAMES)):
            self.state_subscribers.append(
                rospy.Subscriber(
                    "/plane_%d/mavros/state" % index,
                    State,
                    self._state_callback,
                    callback_args=index,
                    queue_size=1,
                )
            )
        rospy.on_shutdown(self.shutdown)
        rospy.set_param("/uav_sim/physical_backend_ready", False)
        rospy.set_param("/uav_sim/spawned_count", 0)

    def _state_callback(self, message, index):
        self.fcu_connected[index] = bool(message.connected)

    def _get_model_names(self, timeout=3.0):
        """Query Gazebo without allowing one stalled service call to block forever."""
        result = {}

        def call_service():
            try:
                get_world = rospy.ServiceProxy(
                    "/gazebo/get_world_properties", GetWorldProperties
                )
                result["names"] = get_world().model_names
            except Exception as error:  # ROS transport failures vary by shutdown state.
                result["error"] = error

        thread = threading.Thread(target=call_service, daemon=True)
        thread.start()
        thread.join(timeout)
        if thread.is_alive():
            return None
        if "error" in result:
            raise result["error"]
        return result.get("names", [])

    def _raise_if_any_child_exited(self):
        failed = [
            (index, child.returncode)
            for index, child in sorted(self.children_by_index.items())
            if child.poll() is not None
        ]
        if failed:
            raise RuntimeError(
                "PX4 launch exited before all models were ready: %s"
                % ", ".join(
                    "plane_%d(code=%s)" % (index, code)
                    for index, code in failed
                )
            )

    def _wait_for_all_models(self, model_names, timeout=90.0):
        deadline = time.monotonic() + timeout
        last_names = []
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            self._raise_if_any_child_exited()
            try:
                names = self._get_model_names()
                if names is None:
                    time.sleep(0.1)
                    continue
                last_names = names
                ready = [name for name in model_names if name in names]
                rospy.set_param("/uav_sim/spawned_count", len(ready))
                if len(ready) == len(model_names):
                    return
            except rospy.ServiceException:
                pass
            time.sleep(0.1)
        missing = [name for name in model_names if name not in last_names]
        raise RuntimeError(
            "Timed out waiting for Gazebo models: %s" % ", ".join(missing)
        )

    def _wait_for_all_fcus(self, timeout=90.0):
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            failed = [
                index
                for index, child in sorted(self.children_by_index.items())
                if child.poll() is not None
            ]
            if failed:
                raise RuntimeError(
                    "PX4 launch exited before MAVROS connected: %s"
                    % ", ".join("plane_%d" % index for index in failed)
                )
            if all(self.fcu_connected):
                return
            time.sleep(0.2)
        missing = [
            "plane_%d" % index
            for index, connected in enumerate(self.fcu_connected)
            if not connected
        ]
        raise RuntimeError(
            "Timed out waiting for MAVROS connection: %s" % ", ".join(missing)
        )

    def spawn_all(self):
        package_root = rospkg.RosPack().get_path("uav_sim")
        models_root = rospkg.RosPack().get_path("models")
        excel_path = rospy.get_param(
            "~excel_path", os.path.join(package_root, "data", DEFAULT_WORKBOOK)
        )
        ground_z = float(rospy.get_param("~ground_z", 0.0))
        px4_root = os.path.abspath(
            os.path.expanduser(rospy.get_param("~px4_root", "~/PX4-Autopilot"))
        )
        px4_work_root = os.path.abspath(
            os.path.expanduser(
                rospy.get_param("~px4_work_root", "~/.ros/uav_sim_px4")
            )
        )
        model_profile = str(rospy.get_param("~model_profile", "standard"))
        profile_config_path = os.path.abspath(
            os.path.expanduser(
                rospy.get_param(
                    "~model_profile_config",
                    os.path.join(package_root, "config", "vtol_dynamics_profiles.yaml"),
                )
            )
        )
        profile_document = load_profiles(profile_config_path)
        px4_binary = os.path.join(
            px4_root, "build", "px4_sitl_default", "bin", "px4"
        )
        if not os.path.isfile(px4_binary) or not os.access(px4_binary, os.X_OK):
            raise RuntimeError("PX4 SITL executable is missing: %s" % px4_binary)
        load_gimbal_controllers = bool(
            rospy.get_param("~load_gimbal_controllers", False)
        )
        preloaded_models = bool(rospy.get_param("~preloaded_models", False))
        workbook = load_workbook(excel_path)
        if preloaded_models:
            rospy.loginfo(
                "Using four VTOL models preloaded by the Gazebo world; "
                "runtime spawn services are disabled to preserve lockstep"
            )

        launches = []
        for index, uav_name in enumerate(UAV_NAMES):
            row = workbook[uav_name][0]
            sdf_path = os.path.join(
                models_root,
                "models",
                "standard_vtol_gimbal",
                "vtol_%d.sdf" % index,
            )
            if not os.path.isfile(sdf_path):
                raise RuntimeError("Generated PX4 VTOL SDF is missing: %s" % sdf_path)

            if model_profile != "standard":
                profile_directory = os.path.join(
                    px4_work_root, "model_profiles", model_profile
                )
                os.makedirs(profile_directory, exist_ok=True)
                profiled_path = os.path.join(
                    profile_directory, "vtol_%d.sdf" % index
                )
                profiled_xml, profile_report = apply_profile_to_sdf(
                    sdf_path, model_profile, profile_document
                )
                with open(profiled_path, "w", encoding="utf-8") as stream:
                    stream.write(profiled_xml)
                sdf_path = profiled_path
                if index == 0:
                    report_path = os.path.join(
                        profile_directory, "resolved_profile.yaml"
                    )
                    with open(report_path, "w", encoding="utf-8") as stream:
                        yaml.safe_dump(
                            profile_report,
                            stream,
                            allow_unicode=True,
                            sort_keys=False,
                        )
                    rospy.loginfo(
                        "VTOL dynamics profile %s resolved at %s",
                        model_profile,
                        report_path,
                    )

            command = build_spawn_command(
                index,
                float(row["x"]),
                float(row["y"]),
                ground_z,
                float(row["chi"]),
                sdf_path,
                px4_root,
                load_gimbal_controllers,
                not preloaded_models,
                package_root,
            )
            environment = os.environ.copy()
            # The user's shell is also used by other PX4 projects and may
            # contain an Iris model selection. Do not let those values leak
            # into this Standard VTOL launch.
            for variable in (
                "PX4_GAZEBO_MODEL",
                "PX4_GAZEBO_SDF",
                "PX4_GAZEBO_WORLD",
                "PX4_GZ_MODEL",
                "PX4_GZ_MODEL_NAME",
                "PX4_GZ_WORLD",
                "PX4_SIM_MODEL_NAME",
                "PX4_SYS_AUTOSTART_ID",
            ):
                environment.pop(variable, None)
            environment["ROS_NAMESPACE"] = "plane_%d" % index
            launches.append((index, uav_name, command, environment, row))

        # Start every PX4/roslaunch process before waiting for any individual
        # model. With Gazebo lockstep enabled, sequential waiting can leave the
        # first PX4 blocked while the remaining simulator peers do not exist.
        for index, uav_name, command, environment, row in launches:
            rospy.loginfo(
                "Launching PX4 SITL plane_%d (%s, dynamics=%s) at world "
                "(%.2f, %.2f, %.2f)",
                index,
                uav_name,
                model_profile,
                row["x"],
                row["y"],
                ground_z,
            )
            child = subprocess.Popen(
                command,
                env=environment,
                start_new_session=True,
            )
            self.children.append(child)
            self.children_by_index[index] = child

        rospy.loginfo(
            "All %d PX4 launch requests issued concurrently; waiting for Gazebo models",
            len(UAV_NAMES),
        )
        rospy.wait_for_service("/gazebo/get_world_properties")
        self._wait_for_all_models(
            ["standard_vtol_%d" % index for index in range(len(UAV_NAMES))]
        )
        rospy.loginfo(
            "All %d Gazebo VTOL models are spawned; waiting for MAVROS",
            len(UAV_NAMES),
        )
        self._wait_for_all_fcus()
        rospy.set_param("/uav_sim/physical_backend_ready", True)
        rospy.loginfo(
            "All %d physical PX4 fixed-wing VTOL instances are ready",
            len(UAV_NAMES),
        )

    def shutdown(self):
        for child in reversed(self.children):
            if child.poll() is None:
                try:
                    os.killpg(os.getpgid(child.pid), signal.SIGINT)
                except (ProcessLookupError, PermissionError):
                    pass
        for child in reversed(self.children):
            if child.poll() is None:
                try:
                    child.wait(timeout=8.0)
                except subprocess.TimeoutExpired:
                    child.terminate()


def main():
    rospy.init_node("spawn_px4_vtol_sitl")
    spawner = Px4VtolSitlSpawner()
    try:
        spawner.spawn_all()
    except Exception as error:
        rospy.logfatal("Failed to launch physical PX4 VTOL swarm: %s", error)
        raise SystemExit(1)
    rospy.spin()


if __name__ == "__main__":
    main()
