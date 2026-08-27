#!/usr/bin/env bash

set -u
set -o pipefail

LOCAL_CPP="/home/lu/catkin_ws/src/leader_control/src/swarm_agent_node.cpp"
REMOTE_TMP="/tmp/swarm_agent_node.cpp.deploy_new"

SSH_OPTIONS=(
    -o "ConnectTimeout=8"
    -o "StrictHostKeyChecking=accept-new"
)

# 格式：SSH用户名 IP地址 密码
BOARDS=(
    "kickpi 192.168.1.101 kickpi"
    "kickpi 192.168.1.102 kickpi"
    "nvidia 192.168.1.103 1"
    "nvidia 192.168.1.104 1"
    "nvidia 192.168.1.105 1"
    "nvidia 192.168.1.106 1"
)

if ! command -v sshpass >/dev/null 2>&1; then
    echo "错误：没有安装 sshpass。"
    echo "请先执行：sudo apt install sshpass"
    exit 1
fi

if [[ ! -f "$LOCAL_CPP" ]]; then
    echo "错误：找不到本地源码：$LOCAL_CPP"
    exit 1
fi

LOCAL_SHA="$(sha256sum "$LOCAL_CPP" | awk '{print $1}')"
FAILED_BOARDS=()

deploy_one_board() {
    local ssh_user="$1"
    local board_ip="$2"
    local password="$3"
    local target="${ssh_user}@${board_ip}"

    echo
    echo "============================================================"
    echo "正在部署：$target"
    echo "目标文件：自动查找现有 swarm_agent_node.cpp"
    echo "============================================================"

    if ! SSHPASS="$password" sshpass -e scp \
        "${SSH_OPTIONS[@]}" \
        "$LOCAL_CPP" \
        "$target:$REMOTE_TMP"; then
        echo "上传失败：$target"
        return 1
    fi

    if ! SSHPASS="$password" sshpass -e ssh \
        "${SSH_OPTIONS[@]}" \
        "$target" \
        bash -s -- "$REMOTE_TMP" "$LOCAL_SHA" <<'REMOTE_SCRIPT'
set -euo pipefail

REMOTE_TMP="$1"
EXPECTED_SHA="$2"
REMOTE_CPP=""

# 优先使用标准 Catkin 源码路径，同时兼容板端可能存在的旧目录结构。
CANDIDATES=(
    "$HOME/catkin_ws/src/leader_control/src/swarm_agent_node.cpp"
    "$HOME/catkin_ws/src/leader_control/swarm_agent_node.cpp"
    "$HOME/catkin_ws/leader_control/src/swarm_agent_node.cpp"
    "$HOME/catkin_ws/leader_control/swarm_agent_node.cpp"
)

for candidate in "${CANDIDATES[@]}"; do
    if [[ -f "$candidate" ]]; then
        REMOTE_CPP="$candidate"
        break
    fi
done

if [[ -z "$REMOTE_CPP" && -d "$HOME/catkin_ws" ]]; then
    REMOTE_CPP="$(find "$HOME/catkin_ws" \
        -type f \
        -name "swarm_agent_node.cpp" \
        -not -path "*/build/*" \
        -not -path "*/devel/*" \
        -print -quit)"
fi

if [[ -z "$REMOTE_CPP" ]]; then
    echo "错误：在 $HOME/catkin_ws 中没有找到现有 swarm_agent_node.cpp" >&2
    rm -f -- "$REMOTE_TMP"
    exit 2
fi

REMOTE_DIR="$(dirname "$REMOTE_CPP")"
BACKUP="${REMOTE_CPP}.bak.$(date +%Y%m%d_%H%M%S)"

if [[ ! -d "$REMOTE_DIR" ]]; then
    echo "错误：远端目录不存在：$REMOTE_DIR" >&2
    rm -f -- "$REMOTE_TMP"
    exit 3
fi

UPLOADED_SHA="$(sha256sum "$REMOTE_TMP" | awk '{print $1}')"
if [[ "$UPLOADED_SHA" != "$EXPECTED_SHA" ]]; then
    echo "错误：上传文件 SHA256 不一致，拒绝替换。" >&2
    rm -f -- "$REMOTE_TMP"
    exit 4
fi

if [[ -f "$REMOTE_CPP" ]]; then
    cp -p -- "$REMOTE_CPP" "$BACKUP"
    echo "旧文件已备份：$BACKUP"
fi

rm -f -- "$REMOTE_CPP"
install -m 0644 "$REMOTE_TMP" "$REMOTE_CPP"
rm -f -- "$REMOTE_TMP"

INSTALLED_SHA="$(sha256sum "$REMOTE_CPP" | awk '{print $1}')"
if [[ "$INSTALLED_SHA" != "$EXPECTED_SHA" ]]; then
    echo "错误：替换后的 SHA256 校验失败。" >&2
    exit 5
fi

echo "替换成功：$REMOTE_CPP"
echo "SHA256：$INSTALLED_SHA"
REMOTE_SCRIPT
    then
        echo "远端替换失败：$target"
        return 1
    fi

    return 0
}

for board in "${BOARDS[@]}"; do
    read -r ssh_user board_ip password <<<"$board"
    if ! deploy_one_board "$ssh_user" "$board_ip" "$password"; then
        FAILED_BOARDS+=("${ssh_user}@${board_ip}")
    fi
done

echo
if (( ${#FAILED_BOARDS[@]} > 0 )); then
    echo "以下板子部署失败：${FAILED_BOARDS[*]}"
    exit 1
fi

echo "六块板子的 swarm_agent_node.cpp 均已替换并校验成功。"
