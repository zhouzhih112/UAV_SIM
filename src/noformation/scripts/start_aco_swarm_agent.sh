#!/bin/bash
# 启动 aco_swarm_bridge 包内的独立任务智能体，不修改或调用 leader_control。
# 用法: bash start_aco_swarm_agent.sh <UAV_ID> <UAV_COUNT>

set -o errexit
set -o pipefail

UAV_ID="${1:-}"
UAV_COUNT="${2:-}"
if [[ ! "$UAV_COUNT" =~ ^[0-9]+$ ]] || (( UAV_COUNT < 1 )); then
    echo "用法: $0 <UAV_ID> <UAV_COUNT>" >&2
    exit 2
fi
if [[ ! "$UAV_ID" =~ ^[0-9]+$ ]] || (( UAV_ID < 0 || UAV_ID >= UAV_COUNT )); then
    echo "UAV_ID 必须在 0..$((UAV_COUNT - 1))，当前值: $UAV_ID" >&2
    exit 2
fi

SWARM_MASTER_IP="${SWARM_MASTER_IP:-192.168.1.100}"
SWARM_WS="${SWARM_WS:-$HOME/catkin_ws}"

if [[ ! -r /opt/ros/noetic/setup.bash ]]; then
    echo "未找到 ROS Noetic: /opt/ros/noetic/setup.bash" >&2
    exit 1
fi
if [[ ! -r "$SWARM_WS/devel/setup.bash" ]]; then
    echo "未找到已编译工作区: $SWARM_WS/devel/setup.bash" >&2
    echo "请先在 $SWARM_WS 执行 catkin_make --pkg aco_swarm_bridge。" >&2
    exit 1
fi

source /opt/ros/noetic/setup.bash
source "$SWARM_WS/devel/setup.bash"

SWARM_LOCAL_IP="${SWARM_LOCAL_IP:-$(ip -4 route get "$SWARM_MASTER_IP" 2>/dev/null | awk '{for (i=1; i<=NF; i++) if ($i=="src") {print $(i+1); exit}}')}"
if [[ -z "$SWARM_LOCAL_IP" ]]; then
    echo "无法确定连接 $SWARM_MASTER_IP 的本机 IPv4 地址。" >&2
    echo "可指定 SWARM_LOCAL_IP 后重新运行。" >&2
    exit 1
fi

export ROS_MASTER_URI="http://${SWARM_MASTER_IP}:11311"
export ROS_IP="$SWARM_LOCAL_IP"
unset ROS_HOSTNAME

echo "启动 ACO UAV-$UAV_ID/$UAV_COUNT: ROS_MASTER_URI=$ROS_MASTER_URI, ROS_IP=$ROS_IP"
exec rosrun aco_swarm_bridge aco_swarm_agent_node \
    __name:="aco_swarm_agent_${UAV_ID}" \
    _uav_id:="$UAV_ID" \
    _uav_count:="$UAV_COUNT" \
    _task_waypoint_tolerance:="${TASK_WAYPOINT_TOLERANCE:-2.0}"
