#!/usr/bin/env python3
"""Start one PX4 Gazebo Classic SITL instance from an absolute PX4 path."""

import os
import sys


def main():
    # roslaunch appends __name/__log remapping arguments after the three
    # positional arguments. Only reject calls that are missing our inputs.
    if len(sys.argv) < 4:
        raise SystemExit("usage: run_px4_sitl.py PX4_ROOT INSTANCE VEHICLE")

    px4_root = os.path.abspath(os.path.expanduser(sys.argv[1]))
    instance = int(sys.argv[2])
    vehicle = sys.argv[3]
    build_root = os.path.join(px4_root, "build", "px4_sitl_default")
    binary = os.path.join(build_root, "bin", "px4")
    etc_path = os.path.join(build_root, "etc")
    startup = os.path.join(etc_path, "init.d-posix", "rcS")

    if not os.path.isfile(binary) or not os.access(binary, os.X_OK):
        raise SystemExit("PX4 SITL executable not found: %s" % binary)
    if not os.path.isfile(startup):
        raise SystemExit("PX4 SITL startup script not found: %s" % startup)

    environment = os.environ.copy()
    environment["PX4_HOME"] = px4_root
    environment["PX4_SYS_AUTOSTART"] = "1040"
    environment["PX4_SIM_MODEL"] = "gazebo-classic_standard_vtol"
    environment["PX4_ESTIMATOR"] = "ekf2"

    work_root = os.path.abspath(
        os.path.expanduser(
            environment.get(
                "ACO_SWARM_PX4_WORK_ROOT",
                os.path.join(os.getcwd(), "aco_swarm_px4"),
            )
        )
    )
    work_directory = os.path.join(work_root, "sitl_%s_%d" % (vehicle, instance))
    os.makedirs(work_directory, exist_ok=True)

    command = [
        binary,
        etc_path,
        "-s",
        "etc/init.d-posix/rcS",
        "-i",
        str(instance),
        "-w",
        work_directory,
        "-d",
    ]
    os.execve(binary, command, environment)


if __name__ == "__main__":
    main()
