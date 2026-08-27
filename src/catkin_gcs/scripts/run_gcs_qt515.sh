#!/usr/bin/env bash
set -euo pipefail

readonly GCS_VENV="/home/lu/.venvs/catkin_gcs_qt515"
readonly GCS_ENTRY="/home/lu/catkin_ws/src/catkin_gcs/scripts/main_gcs.py"

if [[ ! -x "${GCS_VENV}/bin/python" ]]; then
    echo "Qt 5.15 GCS 环境不存在：${GCS_VENV}" >&2
    echo "请先安装 requirements-qt515.txt。" >&2
    exit 1
fi

source /opt/ros/noetic/setup.bash
source /home/lu/catkin_ws/devel/setup.bash

# Do not expose ~/.local's GUI-enabled OpenCV or the system Qt 5.12 PyQt5.
export PYTHONNOUSERSITE=1
unset QT_PLUGIN_PATH
unset QT_QPA_PLATFORM_PLUGIN_PATH
export QT_QPA_PLATFORM=xcb

exec "${GCS_VENV}/bin/python" "${GCS_ENTRY}" "$@"
