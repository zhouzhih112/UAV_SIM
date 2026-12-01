#!/usr/bin/env python3
"""Start Gazebo Classic's GUI without initializing online Fuel servers."""

import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rospy
from gazebo_msgs.srv import GetWorldProperties

from uav_sim.excel_workbook import UAV_NAMES


CONFIG_RELATIVE_PATHS = (
    os.path.join(".ignition", "fuel", "config.yaml"),
    os.path.join(".gz", "fuel", "config.yaml"),
)

EXPECTED_MODELS = tuple(
    "standard_vtol_%d" % index for index in range(len(UAV_NAMES))
)


def prepare_offline_home(home_path=None):
    """Create an isolated Gazebo home containing empty Fuel server lists."""
    if home_path is None:
        home_path = os.path.join(
            tempfile.gettempdir(), "uav_sim_gzclient_%d" % os.getuid()
        )
    home_path = os.path.abspath(home_path)
    cache_path = os.path.join(home_path, "fuel_cache")
    gazebo_path = os.path.join(home_path, ".gazebo")
    os.makedirs(cache_path, exist_ok=True)
    os.makedirs(gazebo_path, exist_ok=True)

    contents = (
        "---\n"
        "servers: []\n"
        "cache:\n"
        "  path: %s\n" % cache_path
    )
    for relative_path in CONFIG_RELATIVE_PATHS:
        config_path = os.path.join(home_path, relative_path)
        os.makedirs(os.path.dirname(config_path), exist_ok=True)
        with open(config_path, "w", encoding="utf-8") as stream:
            stream.write(contents)
    return home_path, cache_path


def prepare_offline_environment(home_path=None, base_environment=None):
    """Return an environment which makes Fuel read the isolated config."""
    offline_home, cache_path = prepare_offline_home(home_path)
    environment = dict(
        os.environ if base_environment is None else base_environment
    )
    # ignition-fuel-tools4 resolves ~/.ignition/fuel/config.yaml from HOME.
    # Creating the file without changing HOME leaves it using the system
    # default server and can trigger a libignition-common3 logging crash when
    # the network request fails.
    environment["HOME"] = offline_home
    environment["GAZEBO_MODEL_DATABASE_URI"] = ""
    environment.setdefault("GAZEBO_MASTER_URI", "http://127.0.0.1:11345")
    environment["IGN_FUEL_CACHE_PATH"] = cache_path
    for variable in (
        "ALL_PROXY",
        "HTTP_PROXY",
        "HTTPS_PROXY",
        "all_proxy",
        "http_proxy",
        "https_proxy",
    ):
        environment.pop(variable, None)
    return environment, offline_home


def wait_for_models(model_names=EXPECTED_MODELS, timeout=120.0):
    """Wait until gzserver can return a complete initial scene to gzclient."""
    service_name = "/gazebo/get_world_properties"
    rospy.wait_for_service(service_name, timeout=timeout)
    get_world = rospy.ServiceProxy(service_name, GetWorldProperties)
    deadline = time.monotonic() + timeout
    missing = list(model_names)
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        try:
            present = set(get_world().model_names)
            missing = [name for name in model_names if name not in present]
            if not missing:
                return
        except rospy.ServiceException:
            pass
        time.sleep(0.2)
    if rospy.is_shutdown():
        raise SystemExit(0)
    raise RuntimeError(
        "Timed out waiting for Gazebo models: %s" % ", ".join(missing)
    )


def main():
    rospy.init_node("gazebo_gui_launcher")
    print(
        "[uav_sim] Waiting for all %d VTOL models before opening Gazebo GUI"
        % len(UAV_NAMES)
    )
    sys.stdout.flush()
    wait_for_models()

    environment, offline_home = prepare_offline_environment()
    arguments = ["gzclient"] + [
        argument for argument in sys.argv[1:] if ":=" not in argument
    ]
    print(
        "[uav_sim] All %d VTOL models are present; starting Gazebo GUI "
        "on %s" % (len(UAV_NAMES), environment["GAZEBO_MASTER_URI"])
    )
    sys.stdout.flush()
    process = subprocess.Popen(
        arguments,
        env=environment,
        stderr=subprocess.PIPE,
        universal_newlines=True,
        bufsize=1,
    )
    stderr_path = os.path.join(offline_home, "gzclient-stderr.log")

    def stop_client(signum, _frame):
        if process.poll() is None:
            process.send_signal(signum)

    signal.signal(signal.SIGINT, stop_client)
    signal.signal(signal.SIGTERM, stop_client)

    def forward_stderr():
        with open(stderr_path, "w", encoding="utf-8") as log_stream:
            for line in process.stderr:
                log_stream.write(line)
                log_stream.flush()
                sys.stderr.write(line)
                sys.stderr.flush()

    stderr_thread = threading.Thread(target=forward_stderr, daemon=True)
    stderr_thread.start()
    return_code = process.wait()
    stderr_thread.join(timeout=1.0)
    if return_code < 0:
        sys.stderr.write(
            "[uav_sim] gzclient terminated by signal %d; details: %s\n"
            % (-return_code, stderr_path)
        )
        sys.stderr.flush()
    raise SystemExit(return_code)


if __name__ == "__main__":
    main()
