#!/usr/bin/env python3
"""Password-safe SSH deployment and lifecycle management for HIL boards."""

import argparse
import getpass
import ipaddress
import os
import posixpath
import shlex
import socket
import subprocess
import time

try:
    import paramiko
except ImportError:  # Allow an actionable error on hosts without the package.
    paramiko = None

from uav_sim.hil_config import BOARD_CONFIG, HOST_IP, ROS_MASTER_URI, board_for_ip


class RemoteBoardError(RuntimeError):
    def __init__(self, category, message):
        super().__init__(message)
        self.category = category


class RemoteBoardManager:
    """Manage one assigned board without retaining credentials on disk."""

    SESSION_NAME = "uav_controller"
    PID_FILE = "/tmp/uav_controller.pid"
    LOG_FILE = "/tmp/uav_controller.log"

    def __init__(self, ip_address=None, username=None, timeout=5.0,
                 matlab_dt_mode="OFF", speed_actuation_mode="legacy_linear",
                 matlab_dt_channel_calibration_file=""):
        self.ip_address = None
        self.username = None
        self.timeout = float(timeout)
        self.client = None
        self.workspace = None
        self.matlab_dt_mode = str(matlab_dt_mode).strip().upper()
        if self.matlab_dt_mode not in ("OFF", "SHADOW", "ACTIVE"):
            raise RemoteBoardError(
                "CONFIG", "matlab_dt_mode must be OFF, SHADOW, or ACTIVE"
            )
        self.speed_actuation_mode = str(speed_actuation_mode).strip()
        if not self.speed_actuation_mode:
            raise RemoteBoardError(
                "CONFIG", "speed_actuation_mode must not be empty"
            )
        self.matlab_dt_channel_calibration_file = str(
            matlab_dt_channel_calibration_file
        ).strip()
        if (self.matlab_dt_mode == "ACTIVE"
                and not self.matlab_dt_channel_calibration_file):
            raise RemoteBoardError(
                "CONFIG",
                "ACTIVE requires --matlab-dt-channel-calibration-file",
            )
        if ip_address is not None:
            self._set_target(ip_address, username)

    def _set_target(self, ip_address, username=None):
        canonical_ip = str(ipaddress.ip_address(str(ip_address)))
        config = board_for_ip(canonical_ip)
        if config is None:
            raise RemoteBoardError(
                "UNASSIGNED", "%s is not assigned to the HIL experiment" % canonical_ip
            )
        expected_user = config["username"]
        if username is not None and str(username) != expected_user:
            raise RemoteBoardError(
                "USERNAME",
                "%s requires username %s" % (canonical_ip, expected_user),
            )
        self.ip_address = canonical_ip
        self.username = expected_user

    def test_connection(self):
        if self.ip_address is None:
            raise RemoteBoardError("CONFIG", "board target is not configured")
        result = subprocess.run(
            ["ping", "-c", "1", "-W", "1", self.ip_address],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        if result.returncode != 0:
            raise RemoteBoardError(
                "NETWORK_UNREACHABLE", "%s did not answer ping" % self.ip_address
            )
        try:
            with socket.create_connection((self.ip_address, 22), self.timeout):
                pass
        except (OSError, socket.timeout) as error:
            raise RemoteBoardError(
                "SSH_PORT_UNREACHABLE",
                "%s:22 is not reachable: %s" % (self.ip_address, error),
            )
        return True

    def connect(self, ip_address=None, username=None, password=None):
        if ip_address is not None:
            self._set_target(ip_address, username)
        if self.ip_address is None:
            raise RemoteBoardError("CONFIG", "board target is not configured")
        if password is None:
            raise RemoteBoardError("AUTH", "password must be supplied at runtime")
        if paramiko is None:
            raise RemoteBoardError("DEPENDENCY", "python3-paramiko is not installed")
        self.test_connection()
        client = paramiko.SSHClient()
        client.load_system_host_keys()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                hostname=self.ip_address,
                username=self.username,
                password=password,
                timeout=self.timeout,
                auth_timeout=self.timeout,
                banner_timeout=self.timeout,
                look_for_keys=False,
                allow_agent=False,
            )
        except paramiko.AuthenticationException as error:
            raise RemoteBoardError(
                "LOGIN_FAILED", "%s authentication failed" % self.ip_address
            ) from error
        except (paramiko.SSHException, OSError, socket.timeout) as error:
            raise RemoteBoardError(
                "SSH_CONNECTION_FAILED",
                "%s SSH connection failed: %s" % (self.ip_address, error),
            ) from error
        self.client = client
        return True

    def execute(self, command, timeout=None, check=True):
        if self.client is None:
            raise RemoteBoardError("NOT_CONNECTED", "SSH connection is not open")
        try:
            _stdin, stdout, stderr = self.client.exec_command(
                command, timeout=timeout or self.timeout
            )
            exit_code = stdout.channel.recv_exit_status()
            output = stdout.read().decode("utf-8", "replace")
            error_output = stderr.read().decode("utf-8", "replace")
        except (paramiko.SSHException, socket.timeout) as error:
            raise RemoteBoardError(
                "REMOTE_EXECUTION_FAILED", "remote command failed: %s" % error
            ) from error
        if check and exit_code != 0:
            raise RemoteBoardError(
                "REMOTE_COMMAND_FAILED",
                "command exited %d: %s" % (exit_code, error_output.strip()),
            )
        return {
            "exit_code": exit_code,
            "stdout": output,
            "stderr": error_output,
        }

    def _ensure_remote_directory(self, remote_directory):
        self.execute("mkdir -p %s" % shlex.quote(remote_directory))

    def upload_file(self, local_path, remote_path):
        if self.client is None:
            raise RemoteBoardError("NOT_CONNECTED", "SSH connection is not open")
        local_path = os.path.abspath(os.path.expanduser(local_path))
        if not os.path.isfile(local_path):
            raise RemoteBoardError("LOCAL_FILE", "missing local file: %s" % local_path)
        self._ensure_remote_directory(posixpath.dirname(remote_path))
        try:
            sftp = self.client.open_sftp()
            try:
                sftp.put(local_path, remote_path)
                sftp.chmod(remote_path, os.stat(local_path).st_mode & 0o777)
            finally:
                sftp.close()
        except (OSError, paramiko.SSHException) as error:
            raise RemoteBoardError(
                "UPLOAD_FAILED", "upload to %s failed: %s" % (remote_path, error)
            ) from error
        return remote_path

    def discover_workspace(self):
        result = self.execute(
            "for d in $HOME/catkin_ws $HOME/ros_ws $HOME/ws; do "
            "test -f \"$d/devel/setup.bash\" && { printf '%s\\n' \"$d\"; exit 0; }; "
            "done; exit 1",
            check=False,
        )
        if result["exit_code"] != 0:
            raise RemoteBoardError("ROS_NOT_READY", "no built catkin workspace found")
        self.workspace = result["stdout"].strip().splitlines()[0]
        return self.workspace

    def check_environment(self):
        workspace = self.discover_workspace()
        command = (
            "bash -lc %s"
            % shlex.quote(
                "source /opt/ros/noetic/setup.bash && "
                "source %s/devel/setup.bash && "
                "python3 -c 'import rospy' && "
                "hostname && uname -m && python3 --version"
                % workspace
            )
        )
        result = self.execute(command)
        return {"workspace": workspace, "details": result["stdout"].strip()}

    def _controller_shell_command(self):
        config = BOARD_CONFIG[self.ip_address]
        workspace = self.workspace or self.discover_workspace()
        return (
            "source /opt/ros/noetic/setup.bash && "
            "source {workspace}/devel/setup.bash && "
            "unset ROS_HOSTNAME && "
            "export ROS_MASTER_URI={master} && export ROS_IP={ip} && "
            "exec roslaunch uav_sim hil_board.launch "
            "uav_id:={uav_id} uav_name:={uav_name} "
            "node_name:=resilient_controller_uav{uav_number} local_ip:={ip} "
            "matlab_dt_mode:={matlab_dt_mode} "
            "speed_actuation_mode:={speed_actuation_mode} "
            "matlab_dt_channel_calibration_file:={calibration_file}"
        ).format(
            workspace=shlex.quote(workspace),
            master=shlex.quote(ROS_MASTER_URI),
            ip=shlex.quote(self.ip_address),
            uav_id=config["uav_id"],
            uav_number=config["uav_id"] + 1,
            uav_name=shlex.quote(config["uav_name"]),
            matlab_dt_mode=shlex.quote(self.matlab_dt_mode),
            speed_actuation_mode=shlex.quote(self.speed_actuation_mode),
            calibration_file=shlex.quote(self.matlab_dt_channel_calibration_file),
        )

    def stop_controller(self):
        self.execute(
            "tmux kill-session -t {session} >/dev/null 2>&1 || true; "
            "if test -f {pid}; then kill $(cat {pid}) >/dev/null 2>&1 || true; "
            "rm -f {pid}; fi".format(
                session=shlex.quote(self.SESSION_NAME),
                pid=shlex.quote(self.PID_FILE),
            ),
            check=False,
        )

    def start_controller(self):
        self.stop_controller()
        controller = self._controller_shell_command()
        has_tmux = self.execute("command -v tmux", check=False)["exit_code"] == 0
        if has_tmux:
            command = "tmux new-session -d -s %s %s" % (
                shlex.quote(self.SESSION_NAME),
                shlex.quote("bash -lc %s" % shlex.quote(controller)),
            )
            backend = "tmux"
        else:
            command = (
                "nohup setsid bash -lc %s >%s 2>&1 < /dev/null & "
                "echo $! >%s"
                % (
                    shlex.quote(controller),
                    shlex.quote(self.LOG_FILE),
                    shlex.quote(self.PID_FILE),
                )
            )
            backend = "nohup"
        self.execute(command)
        time.sleep(0.5)
        status = self.get_controller_status()
        if not status["running"]:
            raise RemoteBoardError(
                "CONTROLLER_START_FAILED", "controller exited during startup"
            )
        status["backend"] = backend
        return status

    def get_controller_status(self):
        result = self.execute(
            "if tmux has-session -t {session} >/dev/null 2>&1; then "
            "echo tmux; tmux list-panes -t {session} -F '#{{pane_pid}}'; "
            "elif test -f {pid} && kill -0 $(cat {pid}) 2>/dev/null; then "
            "echo nohup; cat {pid}; else echo stopped; fi".format(
                session=shlex.quote(self.SESSION_NAME),
                pid=shlex.quote(self.PID_FILE),
            ),
            check=False,
        )
        lines = result["stdout"].strip().splitlines()
        backend = lines[0] if lines else "stopped"
        return {
            "running": backend in ("tmux", "nohup"),
            "backend": backend,
            "pid": int(lines[1]) if len(lines) > 1 and lines[1].isdigit() else None,
        }

    def get_log(self, lines=100):
        count = max(1, min(int(lines), 5000))
        result = self.execute(
            "tail -n %d %s 2>/dev/null || true"
            % (count, shlex.quote(self.LOG_FILE)),
            check=False,
        )
        return result["stdout"]

    def get_system_status(self):
        result = self.execute(
            "date -Ins; awk '{print $1, $2, $3}' /proc/loadavg; "
            "df -Pk $HOME | tail -1; uptime -p",
            check=False,
        )
        return result["stdout"].strip()

    def close(self):
        if self.client is not None:
            self.client.close()
            self.client = None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ip", choices=sorted(BOARD_CONFIG))
    parser.add_argument(
        "action", choices=("check", "status", "start", "stop", "log")
    )
    parser.add_argument(
        "--matlab-dt-mode", choices=("OFF", "SHADOW", "ACTIVE"),
        default="OFF",
    )
    parser.add_argument(
        "--speed-actuation-mode", default="legacy_linear",
        help="must match the host controller speed_actuation_mode",
    )
    parser.add_argument(
        "--matlab-dt-channel-calibration-file", default="",
        help="required for ACTIVE: absolute path to calibrated a_nom/b_nom YAML",
    )
    arguments = parser.parse_args()
    manager = RemoteBoardManager(
        arguments.ip, matlab_dt_mode=arguments.matlab_dt_mode,
        speed_actuation_mode=arguments.speed_actuation_mode,
        matlab_dt_channel_calibration_file=(
            arguments.matlab_dt_channel_calibration_file
        ),
    )
    password = getpass.getpass(
        "%s@%s SSH password: " % (manager.username, manager.ip_address)
    )
    try:
        manager.connect(password=password)
        if arguments.action == "check":
            print(manager.check_environment())
        elif arguments.action == "status":
            print(manager.get_controller_status())
            print(manager.get_system_status())
        elif arguments.action == "start":
            manager.check_environment()
            print(manager.start_controller())
        elif arguments.action == "stop":
            manager.stop_controller()
            print(manager.get_controller_status())
        else:
            print(manager.get_log())
    except RemoteBoardError as error:
        parser.error("%s: %s" % (error.category, error))
    finally:
        password = None
        manager.close()


if __name__ == "__main__":
    main()
