#!/usr/bin/env bash
# ROS Noetic's generated environment hooks may probe variables before they
# define them, so nounset must only be enabled after both setup files load.
set -eo pipefail

assigned_ip=""
while read -r candidate; do
  case "${candidate}" in
    192.168.1.103|192.168.1.104|192.168.1.105|192.168.1.106)
      assigned_ip="${candidate}"
      break
      ;;
  esac
done < <(ip -o -4 address show | awk '{print $4}' | cut -d/ -f1)

case "${assigned_ip}" in
    192.168.1.105) uav_id=0; uav_name=UAV1; node_name=resilient_controller_uav1 ;;
    192.168.1.106) uav_id=1; uav_name=UAV2; node_name=resilient_controller_uav2 ;;
  192.168.1.103) uav_id=2; uav_name=UAV3; node_name=resilient_controller_uav3 ;;
  192.168.1.104) uav_id=3; uav_name=UAV4; node_name=resilient_controller_uav4 ;;
  *)
    if ip -o -4 address show | grep -Eq '192\.168\.1\.(101|102)/'; then
      echo "This board is not assigned to HIL experiment." >&2
    else
      echo "No assigned HIL board address found." >&2
    fi
    exit 1
    ;;
esac

package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace_dir="$(cd "${package_dir}/../.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${workspace_dir}/devel/setup.bash"
set -u
unset ROS_HOSTNAME
# The replacement NVIDIA boards may not have a catkin-generated Python
# install yet.  Keep the package's source modules importable without changing
# the controller or requiring a full workspace rebuild just to start SHADOW.
export PYTHONPATH="${package_dir}/src${PYTHONPATH:+:${PYTHONPATH}}"
export ROS_MASTER_URI="http://192.168.1.100:11311"
export ROS_IP="${assigned_ip}"

exec roslaunch uav_sim hil_board.launch \
  uav_id:="${uav_id}" uav_name:="${uav_name}" node_name:="${node_name}" \
  local_ip:="${assigned_ip}" "$@"
