#!/usr/bin/env bash
set -euo pipefail

host_ip="192.168.1.100"
if ! ip -o -4 address show | awk '{print $4}' | cut -d/ -f1 | grep -Fxq "${host_ip}"; then
  echo "HIL host address ${host_ip} is not configured on this computer." >&2
  exit 1
fi

package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace_dir="$(cd "${package_dir}/../.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${workspace_dir}/devel/setup.bash"
unset ROS_HOSTNAME
export ROS_MASTER_URI="http://${host_ip}:11311"
export ROS_IP="${host_ip}"

exec roslaunch uav_sim hil_host.launch "$@"
