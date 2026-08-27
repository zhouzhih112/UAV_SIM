#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Standalone PyQt5 ground station for the ACO swarm bridge."""

import json
import glob
import os
import signal
import shutil
import socket
import subprocess
import sys
import time

from PyQt5.QtCore import QProcess, QRectF, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QButtonGroup,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGraphicsScene,
    QGraphicsView,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QStackedWidget,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

import rosgraph
import rosnode
import rospkg
import rospy
from mavros_msgs.msg import State
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image

from aco_swarm_bridge.task_protocol import TaskProtocolError, normalize_message


PACKAGE_ROOT = rospkg.RosPack().get_path("aco_swarm_bridge")
DEFAULT_TASK_FILE = os.path.join(
    PACKAGE_ROOT, "matlab", "aco", "output", "aco_paths.json"
)
MATLAB_ACO_DIR = os.path.join(PACKAGE_ROOT, "matlab", "aco")
DEFAULT_WORLD_PATH = (
    "/home/lu/catkin_ws/src/mrs_gazebo_common_resources/worlds/village_recon.sdf"
)
PX4_HOME = "/home/lu/PX4-Autopilot"
GRID_CELLS = 40
DEFAULT_AREA_KM = 5.0
DEFAULT_ALTITUDE_M = 30.0
DEFAULT_SPAWN_SPACING_M = 10.0
SPAWN_GRID = (
    (6, 6),
    (6, 7),
    (6, 5),
    (5, 7),
    (5, 6),
    (5, 5),
    (4, 6),
    (4, 7),
)


def find_matlab_executable():
    """Find MATLAB even when a desktop launcher did not inherit shell PATH."""
    candidates = [
        os.environ.get("MATLAB_BIN", ""),
        shutil.which("matlab") or "",
        os.path.expanduser("~/matlab/bin/matlab"),
    ]
    candidates.extend(
        sorted(
            glob.glob("/usr/local/MATLAB/R*/bin/matlab")
            + glob.glob("/opt/MATLAB/R*/bin/matlab"),
            reverse=True,
        )
    )
    for candidate in candidates:
        if not candidate:
            continue
        candidate = os.path.abspath(os.path.expanduser(candidate))
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return None

COLORS = {
    "bg": "#0F111A",
    "panel": "#1A1C26",
    "panel_alt": "#12141D",
    "border": "#2C3E50",
    "blue": "#3498DB",
    "blue_dark": "#2980B9",
    "green": "#2ECC71",
    "green_dark": "#27AE60",
    "yellow": "#F1C40F",
    "orange": "#E67E22",
    "purple": "#9B59B6",
    "purple_dark": "#8E44AD",
    "red": "#E74C3C",
    "red_dark": "#C0392B",
    "text": "#E0E0E0",
    "muted": "#7F8C8D",
}


class SendTaskThread(QThread):
    completed = pyqtSignal(bool, str)

    def __init__(self, payload, host, port, timeout_s, parent=None):
        super().__init__(parent)
        self.payload = payload
        self.host = host
        self.port = port
        self.timeout_s = timeout_s

    def run(self):
        try:
            wire = (json.dumps(self.payload, separators=(",", ":")) + "\n").encode(
                "utf-8"
            )
            with socket.create_connection(
                (self.host, self.port), self.timeout_s
            ) as connection:
                connection.sendall(wire)
                reply = connection.makefile("rb").readline()
            if not reply:
                raise RuntimeError("dispatcher 未返回 ACK")
            decoded = json.loads(reply.decode("utf-8"))
            if not decoded.get("ok"):
                raise RuntimeError(decoded.get("error", "dispatcher 拒绝任务"))
            self.completed.emit(True, json.dumps(decoded, ensure_ascii=False))
        except Exception as exc:
            self.completed.emit(False, str(exc))


class PathPreview(QGraphicsView):
    PALETTE = [
        "#3498DB",
        "#2ECC71",
        "#F1C40F",
        "#E67E22",
        "#9B59B6",
        "#1ABC9C",
        "#E74C3C",
        "#5DADE2",
    ]

    def __init__(self, parent=None):
        super().__init__(parent)
        self._tasks = []
        self.setScene(QGraphicsScene(self))
        self.setRenderHint(QPainter.Antialiasing, True)
        self.setBackgroundBrush(QColor("#0B0D14"))
        self.setMinimumHeight(300)
        self.setToolTip("ACO全局ENU路径预览；圆点为起点，方块为终点")

    def set_tasks(self, tasks):
        self._tasks = tasks
        self.redraw()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit_scene()

    def _fit_scene(self):
        if not self.scene().items():
            return
        bounds = self.scene().itemsBoundingRect().adjusted(-20, -20, 20, 20)
        self.scene().setSceneRect(bounds)
        self.fitInView(bounds, Qt.KeepAspectRatio)

    def redraw(self):
        scene = self.scene()
        scene.clear()
        if not self._tasks:
            label = scene.addText("尚未载入 ACO 路径")
            label.setDefaultTextColor(QColor(COLORS["muted"]))
            self._fit_scene()
            return

        all_xy = [
            (point[0], point[1])
            for task in self._tasks
            for point in task["waypoints"]
        ]
        min_x = min(point[0] for point in all_xy)
        max_x = max(point[0] for point in all_xy)
        min_y = min(point[1] for point in all_xy)
        max_y = max(point[1] for point in all_xy)
        span = max(max_x - min_x, max_y - min_y, 1.0)
        margin = span * 0.08
        scene.addRect(
            QRectF(min_x - margin, -max_y - margin, span + 2 * margin, span + 2 * margin),
            QPen(QColor(COLORS["border"]), 0),
        )

        axis_pen = QPen(QColor("#34495E"), 0)
        if min_x <= 0 <= max_x:
            scene.addLine(0, -max_y - margin, 0, -min_y + margin, axis_pen)
        if min_y <= 0 <= max_y:
            scene.addLine(min_x - margin, 0, max_x + margin, 0, axis_pen)

        for task in self._tasks:
            uav_id = task["uav_id"]
            color = QColor(self.PALETTE[uav_id % len(self.PALETTE)])
            points = task["waypoints"]
            pen = QPen(color, max(span / 180.0, 0.8))
            pen.setCosmetic(True)
            for first, second in zip(points, points[1:]):
                scene.addLine(first[0], -first[1], second[0], -second[1], pen)

            radius = max(span / 90.0, 1.2)
            start = points[0]
            end = points[-1]
            scene.addEllipse(
                start[0] - radius,
                -start[1] - radius,
                radius * 2,
                radius * 2,
                QPen(color, 0),
                QBrush(color),
            )
            scene.addRect(
                end[0] - radius,
                -end[1] - radius,
                radius * 2,
                radius * 2,
                QPen(color, 0),
                QBrush(color),
            )
            label = scene.addText("UAV%d" % uav_id)
            label.setDefaultTextColor(color)
            label.setPos(start[0] + radius, -start[1] + radius)
            label.setFlag(label.ItemIgnoresTransformations, True)
        self._fit_scene()


class AcoSwarmConsole(QMainWindow):
    state_signal = pyqtSignal(int, bool, bool, str)
    pose_signal = pyqtSignal(int, float, float, float)
    task_signal = pyqtSignal(int, int)
    camera_signal = pyqtSignal(int, object)

    def __init__(self, owned_roscore=None):
        super().__init__()
        self.owned_roscore = owned_roscore
        self.launch_process = None
        self.matlab_process = None
        self.send_thread = None
        self.loaded_payload = None
        self.loaded_tasks = []
        self.ros_subscribers = {}
        self.ros_connected = False
        self.node_names = set()
        self.monitored_uav_ids = set(range(8))
        self.state_seen = {uav_id: 0.0 for uav_id in self.monitored_uav_ids}
        self.states = {uav_id: None for uav_id in self.monitored_uav_ids}
        self.poses = {uav_id: None for uav_id in self.monitored_uav_ids}
        self.task_counts = {uav_id: 0 for uav_id in self.monitored_uav_ids}
        self.camera_seen = {uav_id: 0.0 for uav_id in self.monitored_uav_ids}
        self.camera_last_emit = {uav_id: 0.0 for uav_id in self.monitored_uav_ids}
        self.camera_frames = {uav_id: None for uav_id in self.monitored_uav_ids}
        self.camera_tiles = {}
        self.camera_image_labels = {}
        self.camera_status_labels = {}
        self.status_rows = {}
        self.close_without_prompt = False
        self.scene_ready = False

        self.setWindowTitle("ACO无人机集群任务控制台")
        self.resize(1500, 920)
        self._build_ui()
        self._connect_ros()
        self._load_task_file(DEFAULT_TASK_FILE, quiet=True)

        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self._refresh_runtime_status)
        self.status_timer.start(1500)
        self._refresh_runtime_status()
        self.log("[系统] 独立 ACO 控制台启动完成；未修改 catkin_gcs。")

    def _build_ui(self):
        self.setStyleSheet(
            """
            QMainWindow, QWidget#Root { background-color: #0F111A; color: #E0E0E0; }
            QFrame#TopNav { background-color: #1A1C26; border-bottom: 2px solid #2980B9; }
            QPushButton#NavBtn { background: transparent; color: #7F8C8D; font-size: 18px;
                font-weight: bold; padding: 14px 30px; border: none; border-bottom: 3px solid transparent; }
            QPushButton#NavBtn:checked { color: white; background: #24313C; border-bottom: 3px solid #3498DB; }
            QPushButton#NavBtn:hover:!checked { color: #BDC3C7; background: #1E222D; }
            QGroupBox { border: 1px solid #2C3E50; border-radius: 7px; margin-top: 14px;
                padding: 18px 12px 12px; font-size: 16px; font-weight: bold; color: #5DADE2; }
            QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; }
            QLineEdit, QSpinBox, QDoubleSpinBox { background: #121212; color: #E0E0E0;
                border: 1px solid #34495E; border-radius: 4px; padding: 7px; min-height: 28px; }
            QTableWidget { background: #121212; color: #E0E0E0; gridline-color: #34495E;
                border: 1px solid #34495E; selection-background-color: #2980B9; }
            QHeaderView::section { background: #24313C; color: #5DADE2; font-weight: bold;
                border: 1px solid #34495E; padding: 7px; }
            QPushButton { min-height: 42px; border-radius: 5px; padding: 0 16px;
                color: white; font-size: 15px; font-weight: bold; }
            QPushButton:disabled { background: #3B414B; color: #7F8C8D; }
            QSplitter::handle { background: #2C3E50; }
            """
        )

        root = QWidget()
        root.setObjectName("Root")
        self.setCentralWidget(root)
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(0)

        nav = QFrame()
        nav.setObjectName("TopNav")
        nav.setFixedHeight(66)
        nav_layout = QHBoxLayout(nav)
        nav_layout.setContentsMargins(22, 0, 22, 0)
        title = QLabel("ACO SWARM GCS")
        title.setStyleSheet(
            "color: #3498DB; font-size: 22px; font-weight: 900; margin-right: 28px;"
        )
        nav_layout.addWidget(title)

        self.nav_group = QButtonGroup(self)
        self.nav_group.setExclusive(True)
        for index, text in enumerate(("任务规划与仿真", "摄像头载荷")):
            button = QPushButton(text)
            button.setObjectName("NavBtn")
            button.setCheckable(True)
            button.setAccessibleName(text)
            if index == 0:
                button.setChecked(True)
            self.nav_group.addButton(button, index)
            nav_layout.addWidget(button)
        nav_layout.addStretch()

        self.master_badge = QLabel("ROS MASTER 检测中")
        self.master_badge.setStyleSheet(
            "color: #F1C40F; border: 1px solid #F1C40F; border-radius: 4px; padding: 7px 14px; font-weight: bold;"
        )
        nav_layout.addWidget(self.master_badge)
        root_layout.addWidget(nav)

        dashboard = QWidget()
        dashboard.setObjectName("Root")
        dashboard_layout = QVBoxLayout(dashboard)
        dashboard_layout.setContentsMargins(0, 0, 0, 16)
        dashboard_layout.setSpacing(8)

        setup_row = QSplitter(Qt.Horizontal)
        scene_page = self._build_scene_page()
        runtime_page = self._build_runtime_page()
        scene_page.setMinimumHeight(700)
        runtime_page.setMinimumHeight(700)
        setup_row.addWidget(scene_page)
        setup_row.addWidget(runtime_page)
        setup_row.setSizes([820, 680])
        setup_row.setMinimumHeight(700)
        dashboard_layout.addWidget(setup_row)

        task_page = self._build_task_page()
        task_page.setMinimumHeight(620)
        dashboard_layout.addWidget(task_page)
        status_page = self._build_status_page()
        status_page.setMinimumHeight(390)
        dashboard_layout.addWidget(status_page)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(dashboard)

        self.stack = QStackedWidget()
        self.stack.addWidget(scroll)
        self.stack.addWidget(self._build_camera_page())
        self.nav_group.buttonClicked[int].connect(self.stack.setCurrentIndex)
        root_layout.addWidget(self.stack, 1)

        log_frame = QFrame()
        log_frame.setFixedHeight(150)
        log_frame.setStyleSheet(
            "background: #050505; border-top: 1px solid #2C3E50;"
        )
        log_layout = QVBoxLayout(log_frame)
        log_layout.setContentsMargins(14, 8, 14, 8)
        header = QLabel("系统实时遥测与调度日志 (System Terminal)")
        header.setStyleSheet(
            "color: #7F8C8D; font-size: 13px; font-weight: bold;"
        )
        log_layout.addWidget(header)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.document().setMaximumBlockCount(500)
        self.log_view.setStyleSheet(
            "background: #050505; color: #2ECC71; font-family: 'Consolas','Monospace'; font-size: 13px; border: none;"
        )
        log_layout.addWidget(self.log_view)
        root_layout.addWidget(log_frame)

    def _build_scene_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(14)

        heading = QFrame()
        heading.setStyleSheet(
            "QFrame { background: #182433; border: 1px solid #2563EB; border-radius: 8px; }"
        )
        heading_layout = QHBoxLayout(heading)
        heading_layout.setContentsMargins(18, 14, 18, 14)
        heading_text = QVBoxLayout()
        title = QLabel("5 km × 5 km 多无人机搜索场景")
        title.setStyleSheet("color: #FFFFFF; font-size: 24px; font-weight: 800; border: none;")
        subtitle = QLabel(
            "先确认地图、搜索尺度、无人机数量和出生点，再进入仿真。参数会同步用于 Gazebo、ROS 与 MATLAB ACO。"
        )
        subtitle.setWordWrap(True)
        subtitle.setStyleSheet("color: #B8C7D9; font-size: 14px; border: none;")
        heading_text.addWidget(title)
        heading_text.addWidget(subtitle)
        heading_layout.addLayout(heading_text, 1)
        self.scene_badge = QLabel("待确认")
        self.scene_badge.setAlignment(Qt.AlignCenter)
        self.scene_badge.setMinimumWidth(110)
        self._set_scene_badge(False)
        heading_layout.addWidget(self.scene_badge)
        layout.addWidget(heading)

        config_group = QGroupBox("场景参数")
        config_layout = QGridLayout(config_group)
        config_layout.setHorizontalSpacing(12)
        config_layout.setVerticalSpacing(10)

        config_layout.addWidget(QLabel("Gazebo世界"), 0, 0)
        self.world_path_edit = QLineEdit(DEFAULT_WORLD_PATH)
        self.world_path_edit.setReadOnly(True)
        self.world_path_edit.setToolTip("支持 Gazebo Classic 的 .world 或 .sdf 世界文件")
        config_layout.addWidget(self.world_path_edit, 0, 1, 1, 5)
        browse_world = self._button("选择地图", COLORS["blue_dark"], self.select_world_file)
        browse_world.setMaximumWidth(140)
        config_layout.addWidget(browse_world, 0, 6)

        config_layout.addWidget(QLabel("搜索区域"), 1, 0)
        self.area_km_spin = QDoubleSpinBox()
        self.area_km_spin.setRange(0.4, 20.0)
        self.area_km_spin.setDecimals(1)
        self.area_km_spin.setSingleStep(0.5)
        self.area_km_spin.setSuffix(" km × km")
        self.area_km_spin.setValue(DEFAULT_AREA_KM)
        self.area_km_spin.setToolTip("正方形任务区域边长；默认5公里")
        config_layout.addWidget(self.area_km_spin, 1, 1)

        config_layout.addWidget(QLabel("ACO栅格"), 1, 2)
        grid_value = QLabel("40 × 40")
        grid_value.setStyleSheet("color: #FFFFFF; font-size: 16px; font-weight: bold;")
        config_layout.addWidget(grid_value, 1, 3)

        config_layout.addWidget(QLabel("栅格分辨率"), 1, 4)
        self.cell_size_label = QLabel("125.0 m/格")
        self.cell_size_label.setStyleSheet("color: #60A5FA; font-size: 16px; font-weight: bold;")
        config_layout.addWidget(self.cell_size_label, 1, 5)

        config_layout.addWidget(QLabel("任务高度"), 2, 0)
        self.altitude_spin = QDoubleSpinBox()
        self.altitude_spin.setRange(10.0, 200.0)
        self.altitude_spin.setDecimals(1)
        self.altitude_spin.setSuffix(" m")
        self.altitude_spin.setValue(DEFAULT_ALTITUDE_M)
        config_layout.addWidget(self.altitude_spin, 2, 1)

        config_layout.addWidget(QLabel("无人机"), 2, 2)
        self.uav_count_spin = QSpinBox()
        self.uav_count_spin.setRange(1, 8)
        self.uav_count_spin.setValue(8)
        self.uav_count_spin.setSuffix(" 架 Standard VTOL")
        self.uav_count_spin.setToolTip("支持 UAV0 到 UAV7；修改后下一次启动按该数量创建系统")
        config_layout.addWidget(self.uav_count_spin, 2, 3)

        config_layout.addWidget(QLabel("坐标系"), 2, 4)
        frame_value = QLabel("全局 ENU / map")
        frame_value.setStyleSheet("color: #FFFFFF; font-size: 16px; font-weight: bold;")
        config_layout.addWidget(frame_value, 2, 5)
        layout.addWidget(config_group)

        self.spawn_group = QGroupBox("无人机出生点（物理编队间距10m）")
        spawn_layout = QVBoxLayout(self.spawn_group)
        self.spawn_table = QTableWidget(0, 4)
        self.spawn_table.setHorizontalHeaderLabels(("UAV", "X / m", "Y / m", "Z / m"))
        self.spawn_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.spawn_table.setSelectionMode(QTableWidget.NoSelection)
        self.spawn_table.verticalHeader().setVisible(False)
        self.spawn_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.spawn_table.setMinimumHeight(260)
        self.spawn_table.setMaximumHeight(260)
        spawn_layout.addWidget(self.spawn_table)
        layout.addWidget(self.spawn_group, 1)

        actions = QHBoxLayout()
        self.configure_scene_button = self._button(
            "布置并检查仿真场景", COLORS["blue_dark"], self.configure_scene
        )
        next_button = self._button(
            "布置并开始完整仿真", COLORS["green_dark"], self.start_configured_simulation
        )
        actions.addWidget(self.configure_scene_button, 2)
        actions.addWidget(next_button, 2)
        layout.addLayout(actions)

        self.area_km_spin.valueChanged.connect(self._scene_parameters_changed)
        self.altitude_spin.valueChanged.connect(self._scene_parameters_changed)
        self.uav_count_spin.valueChanged.connect(self._uav_count_changed)
        self._refresh_scene_values()
        return page

    def _cell_size_m(self):
        return self.area_km_spin.value() * 1000.0 / GRID_CELLS

    def _map_origin_m(self):
        # Grid point (6,6) is UAV0 at world (0,0), matching map-4 starts.
        origin = -5.0 * self._cell_size_m()
        return origin, origin

    def _set_scene_badge(self, ready):
        self.scene_badge.setText("场景就绪" if ready else "参数待确认")
        color = COLORS["green"] if ready else COLORS["yellow"]
        self.scene_badge.setStyleSheet(
            "color: %s; border: 1px solid %s; border-radius: 5px; "
            "padding: 8px 12px; font-weight: bold;" % (color, color)
        )

    def _refresh_scene_values(self):
        cell_size = self._cell_size_m()
        origin_x, origin_y = self._map_origin_m()
        uav_count = self.uav_count_spin.value()
        self.cell_size_label.setText("%.1f m/格" % cell_size)
        if hasattr(self, "planning_context_label"):
            self.planning_context_label.setText(
                "当前规划：%d机｜%.1f km × %.1f km｜40 × 40栅格｜%.1f m/格｜高度 %.1f m"
                % (
                    uav_count,
                    self.area_km_spin.value(),
                    self.area_km_spin.value(),
                    cell_size,
                    self.altitude_spin.value(),
                )
            )
        self.spawn_table.setRowCount(uav_count)
        self.spawn_group.setTitle("%d机出生点（物理编队间距10m，与搜索栅格尺度解耦）" % uav_count)
        for uav_id, (grid_x, grid_y) in enumerate(SPAWN_GRID[:uav_count]):
            world_x = (grid_x - SPAWN_GRID[0][0]) * DEFAULT_SPAWN_SPACING_M
            world_y = (grid_y - SPAWN_GRID[0][1]) * DEFAULT_SPAWN_SPACING_M
            values = ("UAV%d" % uav_id, "%.1f" % world_x, "%.1f" % world_y, "0.5")
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.spawn_table.setItem(uav_id, column, item)

    def _scene_parameters_changed(self, _value=None):
        self.scene_ready = False
        self._set_scene_badge(False)
        self._refresh_scene_values()

    def _uav_count_changed(self, count):
        self._scene_parameters_changed()
        desired_ids = set(range(count))
        for uav_id in sorted(desired_ids - self.monitored_uav_ids):
            self._add_uav_monitor(uav_id, subscribe=True)
        for uav_id in sorted(self.monitored_uav_ids - desired_ids, reverse=True):
            self._remove_uav_monitor(uav_id, announce=False)
        if hasattr(self, "add_uav_id_spin"):
            self.add_uav_id_spin.setValue(min(7, count))
        if self.launch_process and self.launch_process.state() != QProcess.NotRunning:
            self.log("[配置] 无人机数量已改为%d；仿真正在运行，停止并重新启动后生效。" % count)
        else:
            self.log("[配置] 无人机数量已改为%d，下次启动将创建 UAV0–UAV%d。" % (count, count - 1))

    def select_world_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择Gazebo世界文件",
            os.path.dirname(self.world_path_edit.text()),
            "Gazebo世界 (*.sdf *.world);;所有文件 (*)",
        )
        if path:
            self.world_path_edit.setText(path)
            self._scene_parameters_changed()

    def configure_scene(self, show_dialog=True):
        problems = []
        world_path = self.world_path_edit.text().strip()
        if not os.path.isfile(world_path):
            problems.append("Gazebo世界文件不存在：%s" % world_path)
        px4_binary = os.path.join(PX4_HOME, "build", "px4_sitl_default", "bin", "px4")
        if not os.path.isfile(px4_binary):
            problems.append("PX4 SITL尚未编译：%s" % px4_binary)
        if problems:
            self.scene_ready = False
            self._set_scene_badge(False)
            message = "\n".join(problems)
            self.log("[场景] 检查失败：%s" % message.replace("\n", "；"))
            if show_dialog:
                QMessageBox.critical(self, "场景资源不可用", message)
            return False

        self.scene_ready = True
        self._set_scene_badge(True)
        origin_x, origin_y = self._map_origin_m()
        self.log(
            "[场景] 已布置%d机、%.1f km × %.1f km，40×40栅格，%.1f m/格，原点(%.1f, %.1f)m。"
            % (
                self.uav_count_spin.value(),
                self.area_km_spin.value(),
                self.area_km_spin.value(),
                self._cell_size_m(),
                origin_x,
                origin_y,
            )
        )
        self.log("[场景] 世界文件：%s" % world_path)
        return True

    def start_configured_simulation(self):
        if self.configure_scene(show_dialog=True):
            self.start_full_system()

    def _build_runtime_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(14)

        metrics = QGridLayout()
        metrics.setSpacing(12)
        self.metric_labels = {}
        for column, (key, title) in enumerate(
            (("gazebo", "Gazebo"), ("dispatcher", "任务分发器"), ("mavros", "MAVROS连接"), ("paths", "已接收路径"))
        ):
            frame = QFrame()
            frame.setStyleSheet(
                "QFrame { background: #1A1C26; border: 1px solid #2C3E50; border-radius: 7px; }"
            )
            box = QVBoxLayout(frame)
            label = QLabel(title)
            label.setStyleSheet("color: #7F8C8D; font-size: 14px; border: none;")
            value = QLabel("检测中")
            value.setStyleSheet(
                "color: #F1C40F; font-size: 22px; font-weight: bold; border: none;"
            )
            box.addWidget(label)
            box.addWidget(value)
            self.metric_labels[key] = value
            metrics.addWidget(frame, column // 2, column % 2)
        layout.addLayout(metrics)

        splitter = QSplitter(Qt.Vertical)
        launch_group = QGroupBox("启动方式")
        launch_layout = QVBoxLayout(launch_group)
        hint = QLabel(
            "推荐点击“开始完整仿真”。系统按场景中的无人机数量加载 PX4、MAVROS、\n"
            "任务分发器和 ACO agent。按钮变灰表示正在启动，请等待连接数达到设定数量。"
        )
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #BDC3C7; font-size: 14px;")
        launch_layout.addWidget(hint)

        self.btn_full = self._button("开始完整仿真（推荐）", COLORS["green_dark"], self.start_full_system)
        self.btn_sim = self._button("只启动场景与PX4", COLORS["blue_dark"], self.start_simulation)
        self.btn_bridge = self._button("只启动ACO接口", COLORS["purple_dark"], self.start_bridge)
        self.btn_stop = self._button("停止当前仿真", COLORS["red_dark"], self.stop_managed_process)
        self.btn_stop.setEnabled(False)
        for button in (self.btn_full, self.btn_sim, self.btn_bridge, self.btn_stop):
            launch_layout.addWidget(button)
        launch_layout.addStretch()
        splitter.addWidget(launch_group)

        workflow_group = QGroupBox("本页完成标准")
        workflow_layout = QVBoxLayout(workflow_group)
        workflow = QLabel(
            "1  Gazebo：运行中\n\n"
            "2  任务分发器：在线\n\n"
            "3  MAVROS连接：达到场景设定数量\n\n"
            "达到以上状态后，进入“3  ACO任务”运行规划并下发。\n\n"
            "如果提示已有Gazebo，请先停止旧的 roslaunch，而不是重复启动。"
        )
        workflow.setStyleSheet("color: #E0E0E0; font-size: 17px; line-height: 1.6;")
        workflow_layout.addWidget(workflow)
        workflow_layout.addStretch()
        splitter.addWidget(workflow_group)
        splitter.setSizes([320, 260])
        layout.addWidget(splitter, 1)
        return page

    def _build_task_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)

        source_group = QGroupBox("ACO规划结果")
        source_layout = QGridLayout(source_group)
        source_layout.addWidget(QLabel("JSON路径"), 0, 0)
        self.task_file_edit = QLineEdit(DEFAULT_TASK_FILE)
        self.task_file_edit.setReadOnly(True)
        self.task_file_edit.setToolTip("MATLAB导出的 aco_paths.json")
        source_layout.addWidget(self.task_file_edit, 0, 1, 1, 4)
        browse = self._button("选择JSON", COLORS["blue_dark"], self.select_task_file)
        browse.setMaximumWidth(150)
        source_layout.addWidget(browse, 0, 5)

        self.run_matlab_button = self._button(
            "1  运行MATLAB生成路径", COLORS["purple_dark"], self.run_matlab_aco
        )
        source_layout.addWidget(self.run_matlab_button, 1, 0, 1, 2)
        reload_button = self._button("2  重新载入结果", COLORS["blue_dark"], self.reload_task_file)
        source_layout.addWidget(reload_button, 1, 2, 1, 2)
        self.send_button = self._button("3  下发当前任务", COLORS["green_dark"], self.send_tasks)
        source_layout.addWidget(self.send_button, 1, 4, 1, 2)
        self.planning_context_label = QLabel()
        self.planning_context_label.setStyleSheet(
            "color: #93C5FD; background: #172033; border: 1px solid #2C3E50; "
            "border-radius: 4px; padding: 8px; font-weight: bold;"
        )
        source_layout.addWidget(self.planning_context_label, 2, 0, 1, 6)
        self._refresh_scene_values()
        layout.addWidget(source_group)

        network_group = QGroupBox("分发器连接")
        network_layout = QHBoxLayout(network_group)
        network_layout.addWidget(QLabel("主机"))
        self.host_edit = QLineEdit(os.environ.get("ACO_DISPATCHER_HOST", "127.0.0.1"))
        network_layout.addWidget(self.host_edit, 2)
        network_layout.addWidget(QLabel("端口"))
        self.port_spin = QSpinBox()
        self.port_spin.setRange(1, 65535)
        self.port_spin.setValue(int(os.environ.get("ACO_DISPATCHER_PORT", "15000")))
        network_layout.addWidget(self.port_spin)
        network_layout.addWidget(QLabel("超时/s"))
        self.timeout_spin = QDoubleSpinBox()
        self.timeout_spin.setRange(1.0, 60.0)
        self.timeout_spin.setValue(10.0)
        network_layout.addWidget(self.timeout_spin)
        self.task_summary = QLabel("尚未载入")
        self.task_summary.setStyleSheet("color: #F1C40F; font-weight: bold;")
        network_layout.addWidget(self.task_summary, 2)
        layout.addWidget(network_group)

        splitter = QSplitter(Qt.Horizontal)
        table_group = QGroupBox("每机任务摘要")
        table_layout = QVBoxLayout(table_group)
        self.path_table = QTableWidget(0, 5)
        self.path_table.setHorizontalHeaderLabels(("UAV", "航点数", "坐标系", "起点", "终点"))
        self.path_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.path_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.path_table.verticalHeader().setVisible(False)
        self.path_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        table_layout.addWidget(self.path_table)
        splitter.addWidget(table_group)

        map_group = QGroupBox("任务路径预览（全局ENU）")
        map_layout = QVBoxLayout(map_group)
        self.path_preview = PathPreview()
        map_layout.addWidget(self.path_preview)
        splitter.addWidget(map_group)
        splitter.setSizes([620, 780])
        layout.addWidget(splitter, 1)
        return page

    def _build_status_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(18, 16, 18, 16)
        status_group = QGroupBox("已接入无人机实时状态")
        status_layout = QVBoxLayout(status_group)
        self.status_table = QTableWidget(0, 9)
        self.status_table.setHorizontalHeaderLabels(
            ("UAV", "MAVROS", "解锁", "模式", "X/m", "Y/m", "Z/m", "任务航点", "更新时间")
        )
        self.status_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.status_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.status_table.verticalHeader().setVisible(False)
        self.status_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._rebuild_status_table()
        status_layout.addWidget(self.status_table)
        help_label = QLabel(
            "状态判定同时显示文字和颜色：在线/离线、已解锁/未解锁，避免只依赖颜色。"
        )
        help_label.setStyleSheet("color: #7F8C8D; font-size: 13px;")
        status_layout.addWidget(help_label)
        layout.addWidget(status_group)
        return page

    def _build_camera_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(18, 14, 18, 14)
        layout.setSpacing(12)

        camera_group = QGroupBox("摄像头载荷与目标识别预览")
        camera_layout = QVBoxLayout(camera_group)
        camera_layout.setSpacing(10)
        info_row = QHBoxLayout()
        topic_hint = QLabel("载荷输入：/plane_X/gimbal/camera/image_raw")
        topic_hint.setStyleSheet("color: #93C5FD; font-weight: bold;")
        info_row.addWidget(topic_hint)
        info_row.addStretch()
        self.camera_summary = QLabel("图像在线 0 / 8｜目标识别：待接入")
        self.camera_summary.setStyleSheet(
            "color: #F1C40F; border: 1px solid #665A18; border-radius: 4px; padding: 6px 10px;"
        )
        info_row.addWidget(self.camera_summary)
        camera_layout.addLayout(info_row)

        controls = QFrame()
        controls.setStyleSheet(
            "QFrame { background: #121823; border: 1px solid #2C3E50; border-radius: 6px; }"
        )
        controls_layout = QHBoxLayout(controls)
        controls_layout.setContentsMargins(12, 8, 12, 8)
        controls_layout.addWidget(QLabel("添加无人机载荷"))
        self.add_uav_id_spin = QSpinBox()
        self.add_uav_id_spin.setRange(0, 7)
        self.add_uav_id_spin.setValue(7)
        self.add_uav_id_spin.setPrefix("UAV ")
        self.add_uav_id_spin.setToolTip("输入已经在ROS中启动的无人机ID")
        controls_layout.addWidget(self.add_uav_id_spin)
        add_button = self._button("＋ 添加并订阅", COLORS["blue_dark"], self._add_uav_from_control)
        add_button.setToolTip("新增载荷卡片并订阅该无人机的状态、任务和摄像头话题")
        controls_layout.addWidget(add_button)
        controls_layout.addStretch()
        scroll_tip = QLabel("鼠标滚轮/滚动条浏览全部载荷；每张卡片可独立移除")
        scroll_tip.setStyleSheet("color: #7F8C8D; border: none;")
        controls_layout.addWidget(scroll_tip)
        camera_layout.addWidget(controls)

        self.camera_wall_widget = QWidget()
        self.camera_wall_widget.setObjectName("CameraWall")
        self.camera_wall = QGridLayout(self.camera_wall_widget)
        self.camera_wall.setContentsMargins(4, 4, 4, 4)
        self.camera_wall.setSpacing(10)
        self.camera_wall.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        for uav_id in sorted(self.monitored_uav_ids):
            self._create_camera_tile(uav_id)
        self._reflow_camera_tiles()

        self.camera_scroll = QScrollArea()
        self.camera_scroll.setWidgetResizable(True)
        self.camera_scroll.setFrameShape(QFrame.NoFrame)
        self.camera_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.camera_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.camera_scroll.setWidget(self.camera_wall_widget)
        self.camera_scroll.setMinimumHeight(430)
        camera_layout.addWidget(self.camera_scroll, 1)

        future_hint = QLabel(
            "识别接口预留：后续可在画面上叠加检测框、类别、置信度，并汇总每架无人机目标数量。"
        )
        future_hint.setWordWrap(True)
        future_hint.setStyleSheet("color: #7F8C8D; font-size: 13px;")
        camera_layout.addWidget(future_hint)
        layout.addWidget(camera_group, 1)
        return page

    def _create_camera_tile(self, uav_id):
        if uav_id in self.camera_tiles:
            return
        tile = QFrame()
        tile.setMinimumWidth(285)
        tile.setMinimumHeight(225)
        tile.setStyleSheet(
            "QFrame { background: #111827; border: 1px solid #334155; border-radius: 6px; }"
        )
        tile_layout = QVBoxLayout(tile)
        tile_layout.setContentsMargins(8, 8, 8, 8)
        tile_layout.setSpacing(6)

        header = QHBoxLayout()
        status = QLabel("UAV%d  ·  等待图像" % uav_id)
        status.setStyleSheet("color: #94A3B8; font-weight: bold; border: none;")
        header.addWidget(status, 1)
        remove_button = QPushButton("移除")
        remove_button.setAccessibleName("移除 UAV%d 载荷" % uav_id)
        remove_button.setToolTip("仅移除此监控卡片，不会关闭无人机或PX4")
        remove_button.setFixedSize(58, 28)
        remove_button.setStyleSheet(
            "QPushButton { min-height: 26px; padding: 0 8px; background: transparent; "
            "color: #E74C3C; border: 1px solid #E74C3C; font-size: 12px; } "
            "QPushButton:hover { background: #E74C3C; color: white; }"
        )
        remove_button.clicked.connect(lambda _checked=False, uid=uav_id: self._remove_uav_monitor(uid))
        header.addWidget(remove_button)

        image_label = QLabel("摄像头未上线\n/plane_%d/gimbal/camera/image_raw" % uav_id)
        image_label.setAlignment(Qt.AlignCenter)
        image_label.setWordWrap(True)
        image_label.setMinimumSize(260, 165)
        image_label.setStyleSheet(
            "background: #05070A; color: #64748B; border: 1px solid #263244; border-radius: 4px;"
        )
        tile_layout.addLayout(header)
        tile_layout.addWidget(image_label, 1)
        self.camera_tiles[uav_id] = tile
        self.camera_status_labels[uav_id] = status
        self.camera_image_labels[uav_id] = image_label

    def _reflow_camera_tiles(self):
        if not hasattr(self, "camera_wall"):
            return
        while self.camera_wall.count():
            self.camera_wall.takeAt(0)
        columns = 4
        if hasattr(self, "camera_scroll"):
            columns = max(1, min(4, self.camera_scroll.viewport().width() // 300))
        for index, uav_id in enumerate(sorted(self.camera_tiles)):
            self.camera_wall.addWidget(
                self.camera_tiles[uav_id], index // columns, index % columns
            )
        for column in range(columns):
            self.camera_wall.setColumnStretch(column, 1)

    def _add_uav_from_control(self):
        uav_id = self.add_uav_id_spin.value()
        if uav_id in self.monitored_uav_ids:
            self.log("[载荷] UAV%d 已在监控列表中。" % uav_id)
            return
        self._add_uav_monitor(uav_id, subscribe=True)
        if uav_id + 1 > self.uav_count_spin.value():
            self.uav_count_spin.setValue(uav_id + 1)
        self.add_uav_id_spin.setValue(min(7, uav_id + 1))
        self.log("[载荷] 已添加 UAV%d，并订阅状态、任务和摄像头话题。" % uav_id)

    def _add_uav_monitor(self, uav_id, subscribe=True):
        self.monitored_uav_ids.add(uav_id)
        self.state_seen[uav_id] = 0.0
        self.states[uav_id] = None
        self.poses[uav_id] = None
        self.task_counts[uav_id] = 0
        self.camera_seen[uav_id] = 0.0
        self.camera_last_emit[uav_id] = 0.0
        self.camera_frames[uav_id] = None
        self._create_camera_tile(uav_id)
        self._reflow_camera_tiles()
        self._rebuild_status_table()
        if subscribe and self.ros_connected:
            self._subscribe_uav(uav_id)

    def _remove_uav_monitor(self, uav_id, announce=True):
        subscribers = self.ros_subscribers.pop(uav_id, [])
        for subscriber in subscribers:
            subscriber.unregister()
        self.monitored_uav_ids.discard(uav_id)
        tile = self.camera_tiles.pop(uav_id, None)
        if tile is not None:
            self.camera_wall.removeWidget(tile)
            tile.deleteLater()
        self.camera_image_labels.pop(uav_id, None)
        self.camera_status_labels.pop(uav_id, None)
        self.state_seen.pop(uav_id, None)
        self.states.pop(uav_id, None)
        self.poses.pop(uav_id, None)
        self.task_counts.pop(uav_id, None)
        self.camera_seen.pop(uav_id, None)
        self.camera_last_emit.pop(uav_id, None)
        self.camera_frames.pop(uav_id, None)
        self._reflow_camera_tiles()
        self._rebuild_status_table()
        if announce:
            self.log("[载荷] 已移除 UAV%d 监控卡片；飞行进程不受影响。" % uav_id)

    def _rebuild_status_table(self):
        if not hasattr(self, "status_table"):
            return
        cached = {
            uav_id: (
                self.states.get(uav_id),
                self.poses.get(uav_id),
                self.task_counts.get(uav_id, 0),
                self.state_seen.get(uav_id, 0.0),
            )
            for uav_id in self.monitored_uav_ids
        }
        ids = sorted(self.monitored_uav_ids)
        self.status_table.setRowCount(len(ids))
        self.status_rows = {uav_id: row for row, uav_id in enumerate(ids)}
        for row, uav_id in enumerate(ids):
            state, pose, task_count, seen = cached[uav_id]
            connected = bool(state and state[0])
            values = [
                "UAV%d" % uav_id,
                "在线" if connected else "离线",
                "已解锁" if state and state[1] else ("未解锁" if state else "--"),
                state[2] if state else "--",
                "%.2f" % pose[0] if pose else "--",
                "%.2f" % pose[1] if pose else "--",
                "%.2f" % pose[2] if pose else "--",
                str(task_count),
                time.strftime("%H:%M:%S") if seen else "--",
            ]
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.status_table.setItem(row, column, item)
            self._set_status_cell(uav_id, 1, values[1], connected)

    def _button(self, text, background, callback):
        button = QPushButton(text)
        button.setAccessibleName(text)
        button.setStyleSheet(
            "QPushButton { background-color: %s; } QPushButton:hover { background-color: %s; }"
            % (background, COLORS["blue"] if background != COLORS["red_dark"] else COLORS["red"])
        )
        button.clicked.connect(callback)
        return button

    def _connect_ros(self):
        self.state_signal.connect(self._apply_state)
        self.pose_signal.connect(self._apply_pose)
        self.task_signal.connect(self._apply_task)
        self.camera_signal.connect(self._apply_camera)
        self.ros_connected = True
        for uav_id in sorted(self.monitored_uav_ids):
            self._subscribe_uav(uav_id)

    def _subscribe_uav(self, uav_id):
        if uav_id in self.ros_subscribers:
            return
        self.ros_subscribers[uav_id] = [
            rospy.Subscriber(
                "/plane_%d/mavros/state" % uav_id,
                State,
                self._state_callback,
                callback_args=uav_id,
                queue_size=1,
            ),
            rospy.Subscriber(
                "/plane_%d/mavros/local_position/pose" % uav_id,
                PoseStamped,
                self._pose_callback,
                callback_args=uav_id,
                queue_size=1,
            ),
            rospy.Subscriber(
                "/uav%d/task_path" % uav_id,
                Path,
                self._task_callback,
                callback_args=uav_id,
                queue_size=1,
            ),
            rospy.Subscriber(
                "/plane_%d/gimbal/camera/image_raw" % uav_id,
                Image,
                self._camera_callback,
                callback_args=uav_id,
                queue_size=1,
                buff_size=8 * 1024 * 1024,
            ),
        ]

    def _state_callback(self, message, uav_id):
        self.state_signal.emit(uav_id, message.connected, message.armed, message.mode)

    def _pose_callback(self, message, uav_id):
        position = message.pose.position
        self.pose_signal.emit(uav_id, position.x, position.y, position.z)

    def _task_callback(self, message, uav_id):
        self.task_signal.emit(uav_id, len(message.poses))

    def _camera_callback(self, message, uav_id):
        if uav_id not in self.camera_last_emit:
            return
        now = time.monotonic()
        if now - self.camera_last_emit[uav_id] < 0.25:
            return
        self.camera_last_emit[uav_id] = now
        self.camera_signal.emit(uav_id, message)

    def _apply_state(self, uav_id, connected, armed, mode):
        if uav_id not in self.monitored_uav_ids:
            return
        self.state_seen[uav_id] = time.monotonic()
        self.states[uav_id] = (connected, armed, mode)
        self._set_status_cell(uav_id, 1, "在线" if connected else "未连接", connected)
        self._set_status_cell(uav_id, 2, "已解锁" if armed else "未解锁", armed)
        row = self.status_rows[uav_id]
        self.status_table.item(row, 3).setText(mode or "UNKNOWN")
        self.status_table.item(row, 8).setText(time.strftime("%H:%M:%S"))

    def _apply_pose(self, uav_id, x_value, y_value, z_value):
        if uav_id not in self.monitored_uav_ids:
            return
        self.poses[uav_id] = (x_value, y_value, z_value)
        row = self.status_rows[uav_id]
        for column, value in zip((4, 5, 6), (x_value, y_value, z_value)):
            self.status_table.item(row, column).setText("%.2f" % value)

    def _apply_task(self, uav_id, count):
        if uav_id not in self.monitored_uav_ids:
            return
        self.task_counts[uav_id] = count
        row = self.status_rows[uav_id]
        self.status_table.item(row, 7).setText(str(count))
        self.status_table.item(row, 7).setForeground(
            QColor(COLORS["green"] if count else COLORS["muted"])
        )

    def _apply_camera(self, uav_id, message):
        if uav_id not in self.camera_image_labels:
            return
        encoding = message.encoding.lower()
        try:
            if encoding == "rgb8":
                image = QImage(
                    message.data,
                    message.width,
                    message.height,
                    message.step,
                    QImage.Format_RGB888,
                ).copy()
            elif encoding == "bgr8":
                image = QImage(
                    message.data,
                    message.width,
                    message.height,
                    message.step,
                    QImage.Format_RGB888,
                ).rgbSwapped().copy()
            elif encoding in ("rgba8", "bgra8"):
                image = QImage(
                    message.data,
                    message.width,
                    message.height,
                    message.step,
                    QImage.Format_RGBA8888,
                )
                if encoding == "bgra8":
                    image = image.rgbSwapped()
                image = image.copy()
            elif encoding in ("mono8", "8uc1"):
                image = QImage(
                    message.data,
                    message.width,
                    message.height,
                    message.step,
                    QImage.Format_Grayscale8,
                ).copy()
            else:
                self.camera_status_labels[uav_id].setText(
                    "UAV%d  ·  不支持编码 %s" % (uav_id, message.encoding)
                )
                self.camera_status_labels[uav_id].setStyleSheet(
                    "color: #E67E22; font-weight: bold; border: none;"
                )
                return
        except (TypeError, ValueError) as exc:
            self.log("[摄像头] UAV%d 图像转换失败：%s" % (uav_id, exc))
            return

        self.camera_seen[uav_id] = time.monotonic()
        self.camera_frames[uav_id] = image
        label = self.camera_image_labels[uav_id]
        label.setText("")
        label.setPixmap(
            QPixmap.fromImage(image).scaled(
                label.size(), Qt.KeepAspectRatio, Qt.FastTransformation
            )
        )
        self.camera_status_labels[uav_id].setText(
            "UAV%d  ·  在线  %d×%d  %s"
            % (uav_id, message.width, message.height, message.encoding)
        )
        self.camera_status_labels[uav_id].setStyleSheet(
            "color: #2ECC71; font-weight: bold; border: none;"
        )

    def _set_status_cell(self, uav_id, column, text, positive):
        row = self.status_rows.get(uav_id)
        if row is None:
            return
        item = self.status_table.item(row, column)
        if item is None:
            return
        item.setText(text)
        item.setForeground(QColor(COLORS["green"] if positive else COLORS["red"]))

    def _refresh_runtime_status(self):
        master_online = rosgraph.is_master_online()
        if master_online:
            self.master_badge.setText("ROS MASTER 在线")
            self.master_badge.setStyleSheet(
                "color: #2ECC71; border: 1px solid #2ECC71; border-radius: 4px; padding: 7px 14px; font-weight: bold;"
            )
            try:
                self.node_names = set(rosnode.get_node_names())
            except Exception:
                self.node_names = set()
        else:
            self.node_names = set()
            self.master_badge.setText("ROS MASTER 离线")
            self.master_badge.setStyleSheet(
                "color: #E74C3C; border: 1px solid #E74C3C; border-radius: 4px; padding: 7px 14px; font-weight: bold;"
            )

        gazebo = "/gazebo" in self.node_names
        dispatcher = "/task_dispatcher_node" in self.node_names
        now = time.monotonic()
        connected = 0
        for uav_id in sorted(self.monitored_uav_ids):
            state = self.states.get(uav_id)
            fresh = state is not None and now - self.state_seen[uav_id] < 4.0
            if fresh and state[0]:
                connected += 1
            elif not fresh:
                self._set_status_cell(uav_id, 1, "离线", False)
        path_count = sum(1 for count in self.task_counts.values() if count > 0)
        camera_online = sum(
            1 for stamp in self.camera_seen.values() if now - stamp < 2.0
        )
        for uav_id, stamp in self.camera_seen.items():
            if stamp > 0.0 and now - stamp >= 2.0:
                self.camera_status_labels[uav_id].setText("UAV%d  ·  图像中断" % uav_id)
                self.camera_status_labels[uav_id].setStyleSheet(
                    "color: #E67E22; font-weight: bold; border: none;"
                )
        monitored_count = len(self.monitored_uav_ids)
        self.camera_summary.setText(
            "图像在线 %d / %d｜目标识别：待接入"
            % (camera_online, monitored_count)
        )
        self.camera_summary.setStyleSheet(
            "color: %s; border: 1px solid %s; border-radius: 4px; padding: 6px 10px;"
            % (
                COLORS["green"] if camera_online == monitored_count and monitored_count else COLORS["yellow"],
                COLORS["green"] if camera_online == monitored_count and monitored_count else "#665A18",
            )
        )
        self._set_metric("gazebo", "运行中" if gazebo else "未运行", gazebo)
        self._set_metric("dispatcher", "在线" if dispatcher else "离线", dispatcher)
        self._set_metric(
            "mavros", "%d / %d" % (connected, monitored_count),
            connected == monitored_count and monitored_count > 0,
        )
        self._set_metric(
            "paths", "%d / %d" % (path_count, monitored_count),
            path_count == monitored_count and monitored_count > 0,
        )

    def _set_metric(self, key, text, positive):
        label = self.metric_labels[key]
        label.setText(text)
        label.setStyleSheet(
            "color: %s; font-size: 22px; font-weight: bold; border: none;"
            % (COLORS["green"] if positive else COLORS["yellow"])
        )

    def select_task_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择ACO路径JSON", os.path.dirname(self.task_file_edit.text()), "JSON文件 (*.json)"
        )
        if path:
            self._load_task_file(path)

    def reload_task_file(self):
        self._load_task_file(self.task_file_edit.text())

    def _load_task_file(self, path, quiet=False):
        try:
            with open(path, "r", encoding="utf-8") as stream:
                payload = json.load(stream)
            uav_count = self.uav_count_spin.value()
            tasks = normalize_message(payload, uav_count)
            ids = {task["uav_id"] for task in tasks}
            missing = sorted(set(range(uav_count)) - ids)
            self.loaded_payload = payload
            self.loaded_tasks = sorted(tasks, key=lambda task: task["uav_id"])
            self.task_file_edit.setText(path)
            self._render_task_summary()
            if missing:
                self.task_summary.setText(
                    "有效路径 %d / %d；缺少 %s" % (len(tasks), uav_count, missing)
                )
                self.task_summary.setStyleSheet("color: #F1C40F; font-weight: bold;")
            else:
                total_points = sum(len(task["waypoints"]) for task in tasks)
                self.task_summary.setText(
                    "%d机路径有效，共 %d 个航点" % (uav_count, total_points)
                )
                self.task_summary.setStyleSheet("color: #2ECC71; font-weight: bold;")
            if not quiet:
                self.log("[任务] 已载入 %s" % path)
        except (OSError, ValueError, TaskProtocolError) as exc:
            self.loaded_payload = None
            self.loaded_tasks = []
            self.path_table.setRowCount(0)
            self.path_preview.set_tasks([])
            self.task_summary.setText("载入失败")
            self.task_summary.setStyleSheet("color: #E74C3C; font-weight: bold;")
            if not quiet:
                QMessageBox.critical(
                    self, "路径文件错误",
                    "%s\n\n请检查JSON格式和当前无人机数量。" % exc,
                )
            self.log("[错误] 路径文件载入失败：%s" % exc)

    def _render_task_summary(self):
        self.path_table.setRowCount(len(self.loaded_tasks))
        for row, task in enumerate(self.loaded_tasks):
            points = task["waypoints"]
            values = (
                "UAV%d" % task["uav_id"],
                str(len(points)),
                task["frame_id"],
                "%.1f, %.1f, %.1f" % tuple(points[0]),
                "%.1f, %.1f, %.1f" % tuple(points[-1]),
            )
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.path_table.setItem(row, column, item)
        self.path_preview.set_tasks(self.loaded_tasks)

    def send_tasks(self):
        if not self.loaded_payload:
            QMessageBox.warning(self, "没有任务", "请先载入有效的 ACO JSON 文件。")
            return
        ids = {task["uav_id"] for task in self.loaded_tasks}
        uav_count = self.uav_count_spin.value()
        expected_ids = set(range(uav_count))
        if ids != expected_ids:
            QMessageBox.warning(
                self, "任务不完整",
                "当前配置为%d架，必须包含 UAV0 到 UAV%d 的路径。"
                % (uav_count, uav_count - 1),
            )
            return
        self.send_button.setEnabled(False)
        self.send_button.setText("正在下发...")
        self.send_thread = SendTaskThread(
            self.loaded_payload,
            self.host_edit.text().strip(),
            self.port_spin.value(),
            self.timeout_spin.value(),
            self,
        )
        self.send_thread.completed.connect(self._task_send_finished)
        self.send_thread.start()
        self.log("[任务] 正在向 dispatcher 下发%d机路径..." % uav_count)

    def _task_send_finished(self, success, message):
        self.send_button.setEnabled(True)
        self.send_button.setText("3  下发当前任务")
        if success:
            self.log("[任务] 下发成功，dispatcher ACK：%s" % message)
            QMessageBox.information(
                self, "任务已下发",
                "%d架无人机路径已发送成功。" % self.uav_count_spin.value(),
            )
        else:
            self.log("[错误] 任务下发失败：%s" % message)
            QMessageBox.critical(
                self,
                "任务下发失败",
                "%s\n\n请确认 task_dispatcher 在线且主机、端口正确。" % message,
            )
        self.send_thread.deleteLater()
        self.send_thread = None

    def start_full_system(self):
        self._start_launch("aco_swarm_full_8.launch", needs_free_gazebo=True)

    def start_simulation(self):
        self._start_launch("aco_swarm_sitl_8.launch", needs_free_gazebo=True)

    def start_bridge(self):
        self._start_launch("aco_swarm_system.launch", needs_free_gazebo=False)

    def _start_launch(self, launch_file, needs_free_gazebo):
        if self.launch_process and self.launch_process.state() != QProcess.NotRunning:
            QMessageBox.warning(self, "系统正在运行", "请先停止本界面已启动的系统。")
            return
        if needs_free_gazebo and not self.scene_ready and not self.configure_scene(show_dialog=True):
            return
        if needs_free_gazebo and "/gazebo" in self.node_names:
            QMessageBox.warning(
                self,
                "检测到已有Gazebo",
                "已有 Gazebo 正在运行。请先在原启动终端按 Ctrl-C，避免端口冲突。",
            )
            return
        self.launch_process = QProcess(self)
        self.launch_process.setProcessChannelMode(QProcess.MergedChannels)
        self.launch_process.readyReadStandardOutput.connect(self._drain_launch_output)
        self.launch_process.finished.connect(self._launch_finished)
        self.launch_process.errorOccurred.connect(
            lambda error: self.log("[错误] roslaunch 启动失败：%s" % error)
        )
        launch_arguments = ["aco_swarm_bridge", launch_file]
        launch_arguments.append("uav_count:=%d" % self.uav_count_spin.value())
        if needs_free_gazebo:
            launch_arguments.extend(
                [
                    "world_path:=%s" % self.world_path_edit.text().strip(),
                    "spawn_spacing:=%.6f" % DEFAULT_SPAWN_SPACING_M,
                ]
            )
        self.launch_process.start("roslaunch", launch_arguments)
        self._set_launch_buttons(False)
        self.btn_stop.setEnabled(True)
        self.log("[启动] roslaunch aco_swarm_bridge %s" % launch_file)
        if needs_free_gazebo:
            self.log(
                "[启动] %d机物理出生点间距：%.1f m；搜索栅格：%.1f m/格。"
                % (
                    self.uav_count_spin.value(),
                    DEFAULT_SPAWN_SPACING_M,
                    self._cell_size_m(),
                )
            )

    def _drain_launch_output(self):
        if not self.launch_process:
            return
        text = bytes(self.launch_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace"
        )
        important = [
            line.strip()
            for line in text.splitlines()
            if any(token in line for token in ("ERROR", "FATAL", "WARN", "ready", "Ready"))
        ]
        for line in important[-8:]:
            self.log("[ROS] %s" % line)

    def _launch_finished(self, exit_code, _status):
        self.log("[系统] roslaunch 已退出，退出码 %d。" % exit_code)
        self._set_launch_buttons(True)
        self.btn_stop.setEnabled(False)
        self.launch_process = None

    def stop_managed_process(self):
        if not self.launch_process or self.launch_process.state() == QProcess.NotRunning:
            return
        self.log("[系统] 正在停止本界面启动的 roslaunch...")
        self.launch_process.terminate()
        QTimer.singleShot(5000, self._force_stop_launch)

    def _force_stop_launch(self):
        if self.launch_process and self.launch_process.state() != QProcess.NotRunning:
            self.log("[警告] roslaunch 未及时退出，正在终止该托管进程。")
            self.launch_process.kill()

    def _set_launch_buttons(self, enabled):
        for button in (self.btn_full, self.btn_sim, self.btn_bridge):
            button.setEnabled(enabled)

    def run_matlab_aco(self):
        if self.matlab_process and self.matlab_process.state() != QProcess.NotRunning:
            QMessageBox.information(self, "ACO正在运行", "MATLAB ACO 任务仍在计算。")
            return
        matlab_bin = find_matlab_executable()
        if not matlab_bin:
            QMessageBox.information(
                self,
                "未找到MATLAB命令",
                "未找到可执行的 MATLAB。可设置 MATLAB_BIN，或在 MATLAB 中执行：\n\n"
                "cd('%s');\naco_cfg = aco_default_config();\nrun('ysACOmain.m');\n\n"
                "计算结束后点击“重新载入结果”。" % MATLAB_ACO_DIR,
            )
            return
        cell_size = self._cell_size_m()
        origin_x, origin_y = self._map_origin_m()
        map_name = "%s_%.1fkm" % (
            os.path.splitext(os.path.basename(self.world_path_edit.text()))[0],
            self.area_km_spin.value(),
        )
        matlab_command = (
            "cd('%s'); aco_cfg = aco_default_config(); "
            "aco_cfg.map_name = '%s'; "
            "aco_cfg.map_origin_m = [%.12g, %.12g]; "
            "aco_cfg.meters_per_cell = %.12g; "
            "aco_cfg.flight_altitude_m = %.12g; "
            "aco_cfg.uav_count = %d; "
            "run('ysACOmain.m');"
            % (
                MATLAB_ACO_DIR.replace("'", "''"),
                map_name.replace("'", "''"),
                origin_x,
                origin_y,
                cell_size,
                self.altitude_spin.value(),
                self.uav_count_spin.value(),
            )
        )
        self.matlab_process = QProcess(self)
        self.matlab_process.setProcessChannelMode(QProcess.MergedChannels)
        self.matlab_process.readyReadStandardOutput.connect(self._drain_matlab_output)
        self.matlab_process.finished.connect(self._matlab_finished)
        self.matlab_process.errorOccurred.connect(
            lambda error: self.log("[错误] MATLAB启动失败：%s" % error)
        )
        self.matlab_process.start(matlab_bin, ["-batch", matlab_command])
        self.run_matlab_button.setEnabled(False)
        self.run_matlab_button.setText("ACO计算中...")
        self.log("[ACO] MATLAB 已启动：%s" % matlab_bin)
        self.log(
            "[ACO] 正在计算%d机任务路径：%.1f km × %.1f km，%.1f m/格。"
            % (
                self.uav_count_spin.value(),
                self.area_km_spin.value(),
                self.area_km_spin.value(),
                cell_size,
            )
        )

    def _drain_matlab_output(self):
        if not self.matlab_process:
            return
        output = bytes(self.matlab_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace"
        )
        lines = [line.strip() for line in output.splitlines() if line.strip()]
        for line in lines[-8:]:
            self.log("[MATLAB] %s" % line)

    def _matlab_finished(self, exit_code, _status):
        self.run_matlab_button.setEnabled(True)
        self.run_matlab_button.setText("1  运行MATLAB生成路径")
        if exit_code == 0:
            self.log("[ACO] 计算完成，正在重新载入输出JSON。")
            self._load_task_file(DEFAULT_TASK_FILE)
        else:
            self.log("[错误] MATLAB ACO 退出码：%d" % exit_code)
            QMessageBox.critical(self, "ACO计算失败", "MATLAB退出码：%d，请查看MATLAB日志。" % exit_code)
        self.matlab_process = None

    def log(self, message):
        timestamp = time.strftime("%H:%M:%S")
        self.log_view.appendPlainText("[%s] %s" % (timestamp, message))
        self.log_view.verticalScrollBar().setValue(
            self.log_view.verticalScrollBar().maximum()
        )

    def closeEvent(self, event):
        managed_running = self.launch_process and self.launch_process.state() != QProcess.NotRunning
        if not self.close_without_prompt:
            text = "确定退出独立 ACO 控制台吗？"
            if managed_running:
                text += "\n\n本界面启动的 roslaunch 将同时停止。"
            choice = QMessageBox.question(
                self, "退出确认", text, QMessageBox.Yes | QMessageBox.No, QMessageBox.No
            )
            if choice != QMessageBox.Yes:
                event.ignore()
                return
        if managed_running:
            self.launch_process.terminate()
            self.launch_process.waitForFinished(3000)
            if self.launch_process.state() != QProcess.NotRunning:
                self.launch_process.kill()
        if self.matlab_process and self.matlab_process.state() != QProcess.NotRunning:
            self.matlab_process.terminate()
        rospy.signal_shutdown("ACO GUI closed")
        if self.owned_roscore and self.owned_roscore.poll() is None:
            self.owned_roscore.terminate()
        event.accept()

    def request_terminal_shutdown(self):
        """Close cleanly when the launching terminal sends SIGINT/SIGTERM."""
        self.close_without_prompt = True
        self.close()


def ensure_ros_master():
    if rosgraph.is_master_online():
        return None
    process = subprocess.Popen(
        ["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    for _ in range(50):
        if rosgraph.is_master_online():
            return process
        time.sleep(0.1)
    process.terminate()
    raise RuntimeError("roscore 启动超时")


def main():
    owned_roscore = ensure_ros_master()
    rospy.init_node("aco_swarm_gui", anonymous=True, disable_signals=True)
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    app.setFont(QFont("Microsoft YaHei", 10))
    window = AcoSwarmConsole(owned_roscore=owned_roscore)
    signal.signal(signal.SIGINT, lambda *_args: window.request_terminal_shutdown())
    signal.signal(signal.SIGTERM, lambda *_args: window.request_terminal_shutdown())
    window.showMaximized()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
