#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Replay fixed-wing VTOL Excel data with a GCS-style PyQt5 console."""

import os
from bisect import bisect_right
from collections import deque
import math
import signal
import subprocess
import sys
import threading
import time

import rospy
import rospkg
import yaml
from gazebo_msgs.srv import GetWorldProperties
from geometry_msgs.msg import Quaternion
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from nav_msgs.msg import Odometry
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication,
    QAbstractItemView,
    QComboBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)
from std_msgs.msg import Bool, Float64, Float64MultiArray, String, UInt8
from tf.transformations import quaternion_from_euler

from uav_sim.excel_workbook import (
    COLUMNS, DEFAULT_WORKBOOK, UAV_NAMES, load_communication_links, load_workbook,
)
from uav_sim.paper_scenario import schedule_state, validate_scenario_config
from uav_sim.preloaded_vtol_world import prepare_preloaded_vtol_world
from uav_sim.trajectory import row_to_body_rates, row_to_body_velocity, row_to_rpy


try:
    PACKAGE_ROOT = rospkg.RosPack().get_path("uav_sim")
except rospkg.ResourceNotFound:
    PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))

WORLD_OPTIONS = {
    "村庄侦察 - Task Planning": os.path.join(PACKAGE_ROOT, "worlds", "village_recon.sdf"),
}
PHYSICAL_MODEL_NAMES = tuple(
    "standard_vtol_%d" % index for index in range(len(UAV_NAMES))
)
DISTURBANCE_PLOT_FIELDS = (
    ("V", "V ref / actual"),
    ("chi", "chi ref / actual"),
    ("h", "h ref / actual"),
    ("tracking_error", "tracking error (m)"),
    ("formation_error", "formation error (m)"),
)
# Use one fixed paper-comparison scale instead of letting each run autoscale
# its errors.  Exact RMSE/max values remain visible on the result page.
ERROR_PLOT_Y_MAX_M = 20.0
# PX4 trajectory controller runs at 50 Hz.  The Excel workbook remains a
# 200 Hz reference database, but the GUI publishes only the newest reference
# sample for each controller cycle instead of replaying every skipped row.
REFERENCE_PUBLISH_INTERVAL_MS = 20
GUI_REFRESH_INTERVAL_MS = 50
PLOT_REFRESH_INTERVAL_S = 0.2
ACTUAL_STATE_FIELDS = (
    "Time", "x", "y", "h", "V", "chi", "gamma", "mu", "alpha",
    "beta", "tracking_error", "formation_error", "controller_mode",
)
CONTROLLER_MODES = (
    ("仅前馈（无闭环补偿）", 0),
    ("普通协同控制（无容错）", 1),
    ("容错抗DoS控制", 2),
)
HIL_EXECUTION_MODES = (
    ("SIL（主机控制）", "sil"),
    ("HIL4 SHADOW（板端计算、不接管）", "hil4_shadow"),
    ("HIL4 ACTIVE（四板接管）", "hil4_active"),
    ("HIL1 兼容模式（仅 UAV1）", "phase2_uav1"),
)
PAPER_SCENARIOS = (
    ("正常基线", "nominal"),
    ("仅 DoS 攻击", "dos_only"),
    ("仅执行器故障", "fault_only"),
    ("DoS + 执行器故障", "combined"),
)
VTOL_MODEL_PROFILES = (
    ("PX4 标准模型（约 5 kg）", "standard"),
    ("MATLAB 质量等效模型（25 kg）", "matlab_25kg_scaled"),
)


def cleanup_stale_uav_sim_processes():
    """Stop only stale PX4 processes created by this uav_sim GUI."""
    try:
        process_table = subprocess.check_output(
            ["ps", "-eo", "pid=,pgid=,args="],
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except (OSError, subprocess.SubprocessError):
        process_table = ""

    own_pid = os.getpid()
    own_group = os.getpgrp()
    groups = set()
    for line in process_table.splitlines():
        fields = line.strip().split(None, 2)
        if len(fields) != 3:
            continue
        try:
            pid, process_group = int(fields[0]), int(fields[1])
        except ValueError:
            continue
        command = fields[2]
        is_instance_launch = (
            "roslaunch uav_sim spawn_px4_vtol_instance.launch" in command
        )
        is_uav_sim_px4 = (
            "/PX4-Autopilot/build/px4_sitl_default/bin/px4" in command
            and (
                "/.ros/uav_sim_px4/" in command
                or "/sitl_standard_vtol_" in command
                or "/px4/sitl_standard_vtol_" in command
            )
        )
        if (is_instance_launch or is_uav_sim_px4) and pid != own_pid:
            if process_group > 1 and process_group != own_group:
                groups.add(process_group)

    for process_group in groups:
        try:
            os.killpg(process_group, signal.SIGINT)
        except (ProcessLookupError, PermissionError):
            pass

    deadline = time.monotonic() + 2.0
    while groups and time.monotonic() < deadline:
        alive = set()
        for process_group in groups:
            try:
                os.killpg(process_group, 0)
                alive.add(process_group)
            except (ProcessLookupError, PermissionError):
                pass
        groups = alive
        if groups:
            time.sleep(0.05)

    for process_group in groups:
        try:
            os.killpg(process_group, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass

    for index in range(len(UAV_NAMES)):
        socket_path = "/tmp/px4-sock-%d" % index
        try:
            os.unlink(socket_path)
        except FileNotFoundError:
            pass
        except OSError as error:
            rospy.logwarn("Could not remove stale PX4 socket %s: %s", socket_path, error)

LEADER_GATED_RECEIVERS = (1, 2)  # zero-based UAV2 and UAV3
LEADER_DOS_WINDOWS = {
    1: (15.0, 22.0),  # a02: Leader -> UAV2
    2: (65.0, 71.0),  # a03: Leader -> UAV3
}
TOPOLOGY_NODE_LABELS = ("Leader",) + UAV_NAMES


class CommunicationTopologyWidget(QWidget):
    """Draw the directed links that are actually forwarded by the ROS gate."""

    NODE_POSITIONS = (
        (0.50, 0.12),
        (0.18, 0.42),
        (0.82, 0.42),
        (0.18, 0.78),
        (0.82, 0.78),
    )

    def __init__(self, labels, colors, parent=None):
        super().__init__(parent)
        self.labels = tuple(labels)
        self.colors = tuple(colors)
        self.node_count = len(self.labels)
        self.base_links = tuple(
            tuple(False for _ in self.labels) for _ in self.labels
        )
        self.current_links = tuple(
            tuple(None for _ in self.labels) for _ in self.labels
        )
        self.live = False
        self.setMinimumHeight(285)
        self.setAccessibleName("ROS 实际通信拓扑")

    def _normalise_matrix(self, matrix, default=None):
        if matrix is None:
            return tuple(
                tuple(default for _ in self.labels) for _ in self.labels
            )
        return tuple(
            tuple(matrix[row][column] for column in range(self.node_count))
            for row in range(self.node_count)
        )

    def set_link_states(self, base_links, current_links, live=False):
        state = (
            self._normalise_matrix(base_links, False),
            self._normalise_matrix(current_links, None),
            bool(live),
        )
        if state == (self.base_links, self.current_links, self.live):
            return
        self.base_links, self.current_links, self.live = state
        self.update()

    @staticmethod
    def _point_add(point, x, y):
        return QPointF(point.x() + x, point.y() + y)

    def _draw_directed_link(self, painter, sender, receiver, centers):
        start_center = centers[sender]
        end_center = centers[receiver]
        dx = end_center.x() - start_center.x()
        dy = end_center.y() - start_center.y()
        distance = max(math.hypot(dx, dy), 1.0)
        ux, uy = dx / distance, dy / distance
        nx, ny = -uy, ux
        radius = 30.0
        offset = 7.0
        start = self._point_add(
            start_center, ux * radius + nx * offset, uy * radius + ny * offset
        )
        end = self._point_add(
            end_center, -ux * radius + nx * offset, -uy * radius + ny * offset
        )
        status = self.current_links[sender][receiver]
        if status is True:
            color = QColor("#22C55E")
            pen = QPen(color, 3.0, Qt.SolidLine, Qt.RoundCap)
        elif status is False:
            color = QColor("#EF4444")
            pen = QPen(color, 3.0, Qt.DashLine, Qt.RoundCap)
        else:
            color = QColor("#64748B")
            pen = QPen(color, 2.0, Qt.DotLine, Qt.RoundCap)
        painter.setPen(pen)

        if status is False:
            middle = QPointF((start.x() + end.x()) / 2.0, (start.y() + end.y()) / 2.0)
            gap = 11.0
            painter.drawLine(
                start, self._point_add(middle, -ux * gap, -uy * gap)
            )
            painter.drawLine(
                self._point_add(middle, ux * gap, uy * gap), end
            )
            cross = 7.0
            painter.setPen(QPen(color, 3.0, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(
                self._point_add(middle, -cross, -cross),
                self._point_add(middle, cross, cross),
            )
            painter.drawLine(
                self._point_add(middle, -cross, cross),
                self._point_add(middle, cross, -cross),
            )
        else:
            painter.drawLine(start, end)

        arrow_size = 11.0
        arrow = QPolygonF(
            [
                end,
                self._point_add(
                    end,
                    -ux * arrow_size + nx * arrow_size * 0.55,
                    -uy * arrow_size + ny * arrow_size * 0.55,
                ),
                self._point_add(
                    end,
                    -ux * arrow_size - nx * arrow_size * 0.55,
                    -uy * arrow_size - ny * arrow_size * 0.55,
                ),
            ]
        )
        painter.setBrush(color)
        painter.setPen(QPen(color, 1.0))
        painter.drawPolygon(arrow)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        panel = QRectF(4.0, 4.0, self.width() - 8.0, self.height() - 8.0)
        painter.setPen(QPen(QColor("#2C3E50"), 1.0))
        painter.setBrush(QColor("#111827"))
        painter.drawRoundedRect(panel, 6.0, 6.0)

        graph_left = 18.0
        graph_top = 16.0
        graph_width = max(180.0, self.width() - 36.0)
        graph_height = max(150.0, self.height() - 62.0)
        centers = [
            QPointF(
                graph_left + x_fraction * graph_width,
                graph_top + y_fraction * graph_height,
            )
            for x_fraction, y_fraction in self.NODE_POSITIONS
        ]

        for sender in range(self.node_count):
            for receiver in range(self.node_count):
                if sender != receiver and self.base_links[sender][receiver]:
                    self._draw_directed_link(painter, sender, receiver, centers)

        label_font = QFont("Microsoft YaHei", 11)
        label_font.setBold(True)
        painter.setFont(label_font)
        for index, center in enumerate(centers):
            painter.setPen(QPen(QColor(self.colors[index]), 3.0))
            painter.setBrush(QColor("#0F172A"))
            painter.drawEllipse(center, 30.0, 30.0)
            painter.setPen(QColor("#F8FAFC"))
            painter.drawText(
                QRectF(center.x() - 29.0, center.y() - 15.0, 58.0, 30.0),
                Qt.AlignCenter,
                self.labels[index],
            )

        painter.setFont(QFont("Microsoft YaHei", 10))
        painter.setPen(QColor("#94A3B8"))
        if not any(any(row) for row in self.base_links):
            source_text = "未加载 Communication_Links"
        elif self.live:
            source_text = "LIVE ROS 转发状态  ·  绿=传输  红×=DoS断链"
        else:
            source_text = "Excel 计划拓扑  ·  开始任务后切换为 ROS 实际状态"
        painter.drawText(
            QRectF(12.0, self.height() - 42.0, self.width() - 24.0, 30.0),
            Qt.AlignCenter,
            source_text,
        )


class UavExcelSimGui(QMainWindow):
    load_finished = pyqtSignal(str, object, object)

    GREEN = "#22C55E"
    RED = "#EF4444"
    GRAY = "#64748B"
    UAV_COLORS = {
        "UAV1": "#38BDF8",
        "UAV2": "#F59E0B",
        "UAV3": "#C084FC",
        "UAV4": "#34D399",
    }

    STAGE_LABELS = {
        "empty": "等待飞行数据",
        "imported": "数据已加载",
        "launching": "场景加载中",
        "models_ready": "固定翼 VTOL 待起飞",
        "taking_off": "垂直爬升中",
        "airborne": "已到达 50 m",
        "transitioning": "固定翼转换中",
        "replaying": "轨迹执行中",
        "returning": "恢复多旋翼中",
        "completed": "轨迹执行完成",
    }

    def __init__(self):
        super().__init__()
        self.setWindowTitle("固定翼 VTOL 集群 Excel 飞行仿真")
        self.resize(1600, 1000)
        self.setMinimumSize(1180, 780)

        self.data = None
        self.communication_data = []
        self.communication_times = []
        self.communication_index = None
        self.last_paper_schedule = None
        self.communication_cells = {}
        self.base_link_matrix = [
            [False for _ in UAV_NAMES] for _ in UAV_NAMES
        ]
        self.effective_link_status = None
        self.effective_link_stamp = 0.0
        self.effective_leader_link_status = None
        self.effective_leader_link_stamp = 0.0
        self.last_leader_link_schedule = None
        self.reference_clock_lock = threading.RLock()
        self.indices = {name: 0 for name in UAV_NAMES}
        self.playing = False
        self.playback_speed = 1.0
        self.loading = False
        self.sim_time = 0.0
        self.last_gui_sim_time = 0.0
        self.start_time = 0.0
        self.end_time = 0.0
        self.ros_anchor = 0.0
        self.sim_anchor = 0.0
        self.stage = "empty"
        self.backend_process = None
        self.backend_ready = False
        self.taking_off = False
        self.last_takeoff_update = 0.0
        self.last_spawned_count = -1
        self.physical_takeoff_progress = 0.0
        self.physical_takeoff_complete = False
        self.fixed_wing_ready = False
        self.flight_phase = "idle"
        self.transition_pending = False
        self.return_pending = False
        self.trajectory_completed = False
        self.last_spawned_count = -1
        self.telemetry_lock = threading.Lock()
        self.actual_history = {
            name: deque(maxlen=20000) for name in UAV_NAMES
        }
        self.result_accumulators = {
            name: {
                "samples": 0,
                "tracking_sum_sq": 0.0,
                "tracking_max": 0.0,
                "height_sum_sq": 0.0,
                "height_max_abs": 0.0,
                "height_signed_sum": 0.0,
                "formation_sum_sq": 0.0,
                "formation_max": 0.0,
            }
            for name in UAV_NAMES
        }
        self.odom_publishers = {}
        self.reference_publishers = {}
        self.state_publishers = {}
        self.fault_publishers = {}
        self.dos_publishers = {}
        for index, name in enumerate(UAV_NAMES):
            namespace = "/%s" % name.lower()
            self.odom_publishers[name] = rospy.Publisher(
                namespace + "/odom", Odometry, queue_size=50
            )
            self.reference_publishers[name] = rospy.Publisher(
                namespace + "/reference", Odometry, queue_size=50
            )
            state_topic = (
                "/uav_sim/leader/%s/state_raw" % name.lower()
                if index in LEADER_GATED_RECEIVERS
                else namespace + "/state"
            )
            self.state_publishers[name] = rospy.Publisher(
                state_topic, Float64MultiArray, queue_size=50
            )
            self.fault_publishers[name] = rospy.Publisher(
                namespace + "/fault_flag", Bool, queue_size=10
            )
            self.dos_publishers[name] = rospy.Publisher(
                namespace + "/dos_flag", Bool, queue_size=10
            )
            rospy.Subscriber(
                namespace + "/actual_state",
                Float64MultiArray,
                self._actual_state_callback,
                callback_args=name,
                queue_size=50,
            )
        self.takeoff_command_publisher = rospy.Publisher(
            "/uav_sim/takeoff_height", Float64, queue_size=1
        )
        self.replay_active_publisher = rospy.Publisher(
            "/uav_sim/replay_active", Bool, queue_size=1, latch=True
        )
        self.sim_time_publisher = rospy.Publisher(
            "/uav_sim/sim_time", Float64, queue_size=2
        )
        self.link_status_publisher = rospy.Publisher(
            "/uav_sim/link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )
        rospy.Subscriber(
            "/uav_sim/network/effective_link_status",
            Float64MultiArray,
            self._effective_link_callback,
            queue_size=2,
        )
        self.leader_link_status_publisher = rospy.Publisher(
            "/uav_sim/leader_link_status",
            Float64MultiArray,
            queue_size=1,
            latch=True,
        )
        rospy.Subscriber(
            "/uav_sim/network/effective_leader_link_status",
            Float64MultiArray,
            self._effective_leader_link_callback,
            queue_size=2,
        )
        self.controller_mode_publisher = rospy.Publisher(
            "/uav_sim/controller_mode", UInt8, queue_size=1, latch=True
        )
        rospy.Subscriber(
            "/uav_sim/takeoff_progress",
            Float64,
            self._takeoff_progress_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/takeoff_complete",
            Bool,
            self._takeoff_complete_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/fixed_wing_ready",
            Bool,
            self._fixed_wing_ready_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            "/uav_sim/flight_phase",
            String,
            self._flight_phase_callback,
            queue_size=1,
        )
        self.replay_active_publisher.publish(Bool(data=False))

        default_excel = rospy.get_param(
            "~excel_path", os.path.join(PACKAGE_ROOT, "data", DEFAULT_WORKBOOK)
        )
        self.paper_mode = bool(rospy.get_param("~paper_mode", True))
        self.paper_scenario = str(
            rospy.get_param("~scenario", "combined")
        ).strip().lower()
        self.model_profile = str(
            rospy.get_param("~model_profile", "standard")
        ).strip()
        scenario_config_path = os.path.abspath(
            os.path.expanduser(
                rospy.get_param(
                    "~scenario_config",
                    os.path.join(PACKAGE_ROOT, "config", "paper_scenarios.yaml"),
                )
            )
        )
        self.paper_config = None
        if self.paper_mode:
            raw_config = rospy.get_param("/uav_sim/paper", None)
            if raw_config is None:
                with open(scenario_config_path, encoding="utf-8") as stream:
                    raw_config = yaml.safe_load(stream)
            self.paper_config = validate_scenario_config(raw_config)
            schedule_state(self.paper_config, self.paper_scenario, 0.0)
        configured_evaluation_start = (
            self.paper_config["experiment"].get("evaluation_start_time", 0.0)
            if self.paper_config is not None
            else 0.0
        )
        self.evaluation_start_time = max(
            0.0,
            float(
                rospy.get_param(
                    "~evaluation_start_time", configured_evaluation_start
                )
            ),
        )
        self.reference_times = []
        self.minimum_separation = float("inf")
        self.gazebo_gui = bool(rospy.get_param("~gazebo_gui", True))
        legacy_hil_mode = bool(rospy.get_param("~hil_mode", False))
        self.hil_execution_mode = str(rospy.get_param(
            "~hil_execution_mode",
            "phase2_uav1" if legacy_hil_mode else "sil",
        )).strip().lower()
        valid_hil_modes = ("sil", "phase2_uav1", "hil4_shadow", "hil4_active")
        if self.hil_execution_mode not in valid_hil_modes:
            raise ValueError(
                "hil_execution_mode must be one of: %s"
                % ", ".join(valid_hil_modes)
            )
        self.hil_mode = self.hil_execution_mode != "sil"
        self.controller_common_config = str(rospy.get_param(
            "~controller_common_config",
            os.path.join(PACKAGE_ROOT, "config", "resilient_controller_common.yaml"),
        ))
        self.longitudinal_actuation_config = str(rospy.get_param(
            "~longitudinal_actuation_config",
            os.path.join(PACKAGE_ROOT, "config", "longitudinal_actuation.yaml"),
        ))
        self.speed_actuation_mode = str(rospy.get_param(
            "~speed_actuation_mode", "legacy_linear"
        )).strip().lower()
        self.r11c_state_source_mode = str(rospy.get_param(
            "~r11c_state_source_mode", "OFF"
        )).strip().upper()
        self.r11c_source_feedback_rate = float(rospy.get_param(
            "~r11c_source_feedback_rate", 125.0
        ))
        self.auto_load_excel = bool(
            rospy.get_param("~auto_load_excel", True)
        )
        self.indicators = {}
        self.indicator_states = {}
        self.initial_position_vars = {}
        self.plot_lines = {}
        self.plot_cursors = []
        self.last_plot_update = 0.0
        self.last_result_update = 0.0
        self.last_clock_label_update = 0.0
        self._last_status = ""
        self._closing = False
        self._build_ui(default_excel)
        self._publish_controller_mode()
        self.load_finished.connect(self._finish_load)
        self.playback_timer = QTimer(self)
        self.playback_timer.setInterval(GUI_REFRESH_INTERVAL_MS)
        self.playback_timer.timeout.connect(self._playback_tick)
        self.playback_timer.start()
        self.reference_timer = rospy.Timer(
            rospy.Duration(REFERENCE_PUBLISH_INTERVAL_MS / 1000.0),
            self._reference_publish_tick,
        )
        self.set_status("请导入包含 UAV1-UAV4 的固定翼 VTOL Excel 飞行数据")
        if self.auto_load_excel and os.path.isfile(default_excel):
            QTimer.singleShot(0, lambda: self.load_file(default_excel))

    def _metric_card(self, title, value, tone):
        card = QFrame()
        card.setObjectName("MetricCard")
        card.setProperty("tone", tone)
        card.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        card.setFixedHeight(92)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 10, 14, 10)
        layout.setSpacing(4)
        title_label = QLabel(title)
        title_label.setObjectName("MetricTitle")
        value_label = QLabel(value)
        value_label.setObjectName("MetricValue")
        value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(title_label)
        layout.addWidget(value_label)
        return card, value_label

    def _build_ui(self, default_excel):
        # ==========================================
        # 1. 采用 view_task.py 风格：暗黑工业风 + 大字号宽选项卡
        # ==========================================
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #0F111A;
                color: #E2E8F0;
                font-family: 'Microsoft YaHei', 'Segoe UI', sans-serif;
                font-size: 25px;
            }
            QLabel { background: transparent; }
            QFrame#TopNav {
                background-color: #1A1C26;
                border-bottom: 1px solid #2C3E50;
            }
            QLabel#Brand {
                color: #F8FAFC;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 28px;
                font-weight: 700;
            }
            QLabel#Subtitle { color: #7F8C8D; font-size: 20px; font-weight: 500; }
            QLabel#BackendBadge, QLabel#StageBadge {
                border: 1px solid #2C3E50;
                border-radius: 6px;
                padding: 6px 12px;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 20px;
                font-weight: 600;
            }
            QLabel#BackendBadge { background: #1A1C26; color: #94A3B8; border-color: #2C3E50; }
            QLabel#BackendBadge[tone="success"] {
                background: rgba(34, 197, 94, 0.12); color: #4ADE80; border-color: #15803D;
            }
            QLabel#BackendBadge[tone="warning"] {
                background: rgba(245, 158, 11, 0.12); color: #FBBF24; border-color: #B45309;
            }
            QLabel#StageBadge {
                background: #1A1C26; color: #38BDF8; border-color: #2980B9;
            }
            QLabel#StageBadge[tone="success"] {
                background: rgba(34, 197, 94, 0.12); color: #4ADE80; border-color: #15803D;
            }
            QLabel#StageBadge[tone="warning"] {
                background: rgba(245, 158, 11, 0.12); color: #FBBF24; border-color: #B45309;
            }

            /* 🌟 核心修改点：大字号宽 Tab 标签页风格 */
            QTabWidget::pane {
                border: 1px solid #2C3E50;
                border-top: 1px solid #2C3E50;
                background-color: #1A1C26;
                border-radius: 4px;
            }
            QTabBar::tab {
                background: #0F111A;
                color: #7F8C8D;
                font-size: 27px;
                height: 54px;
                width: 140px;
                padding: 5px 10px;
                font-weight: bold;
                border: 1px solid #2C3E50;
                border-bottom: none;
                border-top-left-radius: 4px;
                border-top-right-radius: 4px;
            }
            QTabBar::tab:selected {
                background: #2980B9;
                color: white;
            }
            QTabBar::tab:hover:!selected {
                background: #1E222D;
                color: #BDC3C7;
            }

            QScrollArea { background: #0F111A; border: 0; }
            QScrollArea > QWidget > QWidget { background: #0F111A; }
            QScrollBar:vertical {
                background: #0B101B;
                width: 8px;
                margin: 0;
                border: 0;
            }
            QScrollBar::handle:vertical {
                background: #2C3E50;
                min-height: 32px;
                border-radius: 4px;
            }
            QScrollBar::handle:vertical:hover { background: #34495E; }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
                height: 0; background: transparent;
            }

            QFrame#MetricCard {
                background: #1A1C26;
                border: 1px solid #2C3E50;
                border-left: 3px solid #2980B9;
                border-radius: 6px;
            }
            QFrame#MetricCard[tone="success"] { border-left-color: #22C55E; }
            QFrame#MetricCard[tone="warning"] { border-left-color: #F59E0B; }
            QFrame#MetricCard[tone="neutral"] { border-left-color: #7F8C8D; }
            QLabel#MetricTitle {
                color: #7F8C8D;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 20px;
                font-weight: 700;
            }
            QLabel#MetricValue {
                color: #F8FAFC;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 25px;
                font-weight: 600;
            }

            QGroupBox {
                background: #1A1C26;
                border: 1px solid #2C3E50;
                border-radius: 6px;
                margin-top: 15px;
                padding-top: 25px;
                color: #BDC3C7;
                font-size: 22px;
                font-weight: bold;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 15px;
                padding: 0 8px;
                color: #38BDF8;
                background: #1A1C26;
            }

            QLineEdit, QComboBox {
                min-height: 44px;
                background-color: #0F111A;
                color: #FFFFFF;
                border: 1px solid #2C3E50;
                border-radius: 4px;
                padding: 4px 10px;
                selection-background-color: #2980B9;
            }
            QLineEdit:hover, QComboBox:hover { border-color: #34495E; }
            QLineEdit:focus, QComboBox:focus {
                border: 1px solid #2980B9;
                background-color: #1A1C26;
            }
            QLineEdit:read-only { color: #7F8C8D; background-color: #141722; border-color: #2C3E50; }
            QComboBox QAbstractItemView {
                background-color: #1A1C26;
                color: #F8FAFC;
                border: 1px solid #2C3E50;
                selection-background-color: #2980B9;
            }

            QPushButton {
                min-height: 48px;
                background-color: #2C3E50;
                color: #FFFFFF;
                border: 1px solid #34495E;
                border-radius: 4px;
                font-weight: bold;
                padding: 5px 15px;
            }
            QPushButton:hover { background-color: #34495E; border-color: #38BDF8; }
            QPushButton:focus { border: 1px solid #38BDF8; }
            QPushButton:pressed { background-color: #2980B9; }
            QPushButton:disabled {
                background-color: #141722; color: #475569; border-color: #2C3E50;
            }
            QPushButton[stepState="active"] {
                background-color: #2980B9; border-color: #38BDF8; color: #FFFFFF;
            }
            QPushButton[stepState="done"] {
                background-color: #14532D; border-color: #166534; color: #ECFDF5;
            }
            QPushButton#TakeoffButton { background-color: #D35400; border-color: #E67E22; }
            QPushButton#TakeoffButton:hover { background-color: #E67E22; }
            QPushButton#StartButton { background-color: #27AE60; border-color: #2ECC71; }
            QPushButton#StartButton:hover { background-color: #2ECC71; }
            QPushButton#PauseButton {
                background-color: transparent; color: #FBBF24; border: 1px solid #A16207;
            }
            QPushButton#PauseButton:hover { background-color: rgba(245, 158, 11, 0.1); }
            QPushButton#ResetButton {
                background-color: transparent; color: #CBD5E1; border: 1px solid #475569;
            }
            QPushButton#ResetButton:hover { background-color: rgba(203, 213, 225, 0.1); }
            QPushButton#TakeoffButton:disabled, QPushButton#StartButton:disabled,
            QPushButton#PauseButton:disabled, QPushButton#ResetButton:disabled {
                background-color: #141722;
                color: #475569;
                border-color: #2C3E50;
            }
            QPushButton#ExitButton {
                min-height: 44px;
                background-color: transparent;
                color: #F87171;
                border: 1px solid #7F1D1D;
                border-radius: 4px;
                padding: 4px 12px;
            }
            QPushButton#ExitButton:hover { background-color: #7F1D1D; color: #FFFFFF; }

            QLabel#WorkflowStep {
                color: #7F8C8D;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 20px;
                font-weight: 700;
            }
            QLabel#WorkflowStep[stepState="active"] { color: #38BDF8; }
            QLabel#WorkflowStep[stepState="done"] { color: #4ADE80; }
            QLabel#ControllerHint { color: #7F8C8D; font-size: 22px; }
            QLabel#TelemetryValue {
                color: #F8FAFC;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-weight: 600;
            }
            QLabel#StatePill {
                background: #0F111A;
                color: #7F8C8D;
                border: 1px solid #2C3E50;
                border-radius: 4px;
                padding: 4px 8px;
                font-weight: 600;
                font-size: 22px;
            }
            QProgressBar {
                min-height: 28px;
                max-height: 28px;
                background: #0F111A;
                color: #F8FAFC;
                border: 1px solid #2C3E50;
                border-radius: 7px;
                text-align: center;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 18px;
                font-weight: 600;
            }
            QProgressBar::chunk { background: #2980B9; border-radius: 6px; }

            QTableWidget {
                background-color: #0F111A;
                alternate-background-color: #141722;
                color: #E2E8F0;
                gridline-color: #2C3E50;
                border: 1px solid #2C3E50;
                border-radius: 4px;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 28px;
            }
            QHeaderView::section {
                background-color: #1A1C26;
                color: #7F8C8D;
                min-height: 65px;
                border: 0;
                border-right: 1px solid #2C3E50;
                border-bottom: 1px solid #2C3E50;
                font-size: 28px;
                font-weight: bold;
            }

            QTextEdit#SystemLog {
                background-color: #0A0C12;
                color: #A7F3D0;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 22px;
                border: 1px solid #2C3E50;
                border-radius: 4px;
                padding: 6px;
            }
            QFrame#LogPanel {
                background-color: #0F111A; border-top: 1px solid #2C3E50;
            }
            QLabel#LogTitle {
                color: #7F8C8D;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 20px;
                font-weight: 700;
            }
            QLabel#StatusMessage { color: #FBBF24; font-size: 20px; font-weight: 600; }
            QToolTip {
                background: #1A1C26; color: #F8FAFC; border: 1px solid #2C3E50; padding: 6px; border-radius: 4px;
            }
        """)

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        nav_frame = QFrame()
        nav_frame.setObjectName("TopNav")
        nav_frame.setFixedHeight(96)
        nav_layout = QHBoxLayout(nav_frame)
        nav_layout.setContentsMargins(20, 0, 20, 0)
        nav_layout.setSpacing(12)
        identity_layout = QVBoxLayout()
        identity_layout.setContentsMargins(0, 0, 0, 0)
        identity_layout.setSpacing(1)
        brand = QLabel("UAV MISSION CONTROL")
        brand.setObjectName("Brand")
        subtitle = QLabel("4 × PX4 固定翼 VTOL  ·  Excel 参考轨迹  ·  通信与故障监测")
        subtitle.setObjectName("Subtitle")
        identity_layout.addWidget(brand)
        identity_layout.addWidget(subtitle)
        self.backend_badge = QLabel("BACKEND  OFFLINE")
        self.backend_badge.setObjectName("BackendBadge")
        self.backend_badge.setFixedHeight(50)
        self.stage_label = QLabel(self.STAGE_LABELS["empty"])
        self.stage_label.setObjectName("StageBadge")
        self.stage_label.setFixedHeight(50)
        exit_button = QPushButton("终止并退出")
        exit_button.setObjectName("ExitButton")
        exit_button.setFixedHeight(52)
        exit_button.setToolTip("结束当前仿真后端并关闭任务控制台")
        exit_button.clicked.connect(self.close)
        nav_layout.addLayout(identity_layout)
        nav_layout.addStretch()
        nav_layout.addWidget(self.backend_badge)
        nav_layout.addWidget(self.stage_label)
        nav_layout.addWidget(exit_button)
        main_layout.addWidget(nav_frame)

        # ==========================================
        # 2. 挂载 25px 大宽标签选项卡及事件触发
        # ==========================================
        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(False)
        control_page = QWidget()
        curve_page = QWidget()
        result_page = QWidget()
        self.tabs.addTab(control_page, "飞行控制")
        self.tabs.addTab(curve_page, "轨迹曲线")
        self.tabs.addTab(result_page, "实验结果")
        
        # 🌟 连接切页热更新逻辑
        self.tabs.currentChanged.connect(self.on_tab_changed)
        main_layout.addWidget(self.tabs, stretch=1)

        control_page_layout = QVBoxLayout(control_page)
        control_page_layout.setContentsMargins(0, 0, 0, 0)
        control_scroll = QScrollArea()
        control_scroll.setWidgetResizable(True)
        control_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        control_scroll.setAccessibleName("飞行控制仪表盘")
        control_content = QWidget()
        control_scroll.setWidget(control_content)
        control_page_layout.addWidget(control_scroll)

        control_layout = QVBoxLayout(control_content)
        control_layout.setContentsMargins(16, 12, 16, 12)
        control_layout.setSpacing(10)

        metric_layout = QHBoxLayout()
        metric_layout.setSpacing(10)
        data_card, self.data_metric_label = self._metric_card(
            "DATA SOURCE", "等待导入", "neutral"
        )
        fleet_card, self.fleet_metric_label = self._metric_card(
            "PHYSICAL FLEET", "0 / %d READY" % len(UAV_NAMES), "neutral"
        )
        phase_card, self.phase_metric_label = self._metric_card(
            "FLIGHT PHASE", "待命", "warning"
        )
        time_card, self.timeline_metric_label = self._metric_card(
            "EXCEL TIMELINE", "-- s", "neutral"
        )
        for card in (data_card, fleet_card, phase_card, time_card):
            metric_layout.addWidget(card)
        control_layout.addLayout(metric_layout)

        file_group = QGroupBox("任务数据")
        file_layout = QHBoxLayout(file_group)
        file_layout.setContentsMargins(14, 18, 14, 12)
        file_layout.addWidget(QLabel("Excel 数据"))
        self.path_edit = QLineEdit(default_excel)
        self.path_edit.setPlaceholderText("选择包含 UAV1–UAV4 与通信矩阵的 .xlsx 工作簿")
        self.path_edit.setAccessibleName("Excel 数据文件路径")
        file_layout.addWidget(self.path_edit, stretch=1)
        import_button = QPushButton("导入 Excel")
        import_button.setAccessibleName("导入 Excel 飞行数据")
        import_button.clicked.connect(self.choose_file)
        file_layout.addWidget(import_button)
        control_layout.addWidget(file_group)

        scene_group = QGroupBox("仿真场景与固定翼 VTOL 参数")
        scene_layout = QGridLayout(scene_group)
        scene_layout.setContentsMargins(14, 18, 14, 12)
        scene_layout.setHorizontalSpacing(12)
        scene_layout.setVerticalSpacing(8)
        scene_layout.addWidget(QLabel("仿真场景"), 0, 0)
        self.world_combo = QComboBox()
        self.world_combo.addItems(list(WORLD_OPTIONS))
        self.world_combo.setAccessibleName("Gazebo 仿真场景")
        scene_layout.addWidget(self.world_combo, 0, 1)
        scene_layout.addWidget(QLabel("地面 z / m"), 0, 2)
        # standard_vtol.sdf already places the airframe at z=0.246 m.  An
        # additional 0.8 m include offset makes it free-fall while the PX4 EKF
        # is initialising, which produces persistent velocity/height/attitude
        # preflight failures after the impact.
        self.ground_z_edit = QLineEdit("0.0")
        self.ground_z_edit.setAccessibleName("Gazebo 地面高度")
        scene_layout.addWidget(self.ground_z_edit, 0, 3)
        scene_layout.addWidget(QLabel("目标高度 / m"), 0, 4)
        self.takeoff_height_edit = QLineEdit("50.0")
        self.takeoff_height_edit.setReadOnly(True)
        self.takeoff_height_edit.setToolTip("固定翼 VTOL 必须先垂直爬升到 50 m")
        scene_layout.addWidget(self.takeoff_height_edit, 0, 5)
        scene_layout.addWidget(QLabel("起飞控制"), 1, 0)
        self.takeoff_duration_edit = QLineEdit("PX4 OFFBOARD")
        self.takeoff_duration_edit.setReadOnly(True)
        scene_layout.addWidget(self.takeoff_duration_edit, 1, 1)
        scene_layout.addWidget(QLabel("起降构型"), 1, 2)
        self.takeoff_mode_edit = QLineEdit("原地垂直起降 (VTOL)")
        self.takeoff_mode_edit.setReadOnly(True)
        scene_layout.addWidget(self.takeoff_mode_edit, 1, 3)
        scene_layout.addWidget(QLabel("论文实验场景"), 1, 4)
        self.paper_scenario_combo = QComboBox()
        for text, value in PAPER_SCENARIOS:
            self.paper_scenario_combo.addItem(text, value)
        scenario_index = self.paper_scenario_combo.findData(self.paper_scenario)
        self.paper_scenario_combo.setCurrentIndex(max(0, scenario_index))
        self.paper_scenario_combo.setEnabled(self.paper_mode)
        self.paper_scenario_combo.setAccessibleName("论文攻击与故障实验场景")
        self.paper_scenario_combo.currentIndexChanged.connect(
            self._paper_scenario_changed
        )
        scene_layout.addWidget(self.paper_scenario_combo, 1, 5)
        scene_layout.addWidget(QLabel("动力学模型"), 2, 0)
        self.model_profile_combo = QComboBox()
        for text, value in VTOL_MODEL_PROFILES:
            self.model_profile_combo.addItem(text, value)
        profile_index = self.model_profile_combo.findData(self.model_profile)
        self.model_profile_combo.setCurrentIndex(max(0, profile_index))
        self.model_profile_combo.setAccessibleName("Gazebo VTOL 动力学模型")
        self.model_profile_combo.setToolTip(
            "25 kg 等效模型同步缩放惯量、气动力和电机能力；原模型不会被覆盖"
        )
        scene_layout.addWidget(self.model_profile_combo, 2, 1, 1, 2)
        model_note = QLabel("切换仅在生成新场景前生效")
        model_note.setObjectName("MutedLabel")
        scene_layout.addWidget(model_note, 2, 3, 1, 3)
        for column in range(6):
            scene_layout.setColumnStretch(column, 1)
        control_layout.addWidget(scene_group)

        operation_group = QGroupBox("任务执行序列")
        operation_layout = QGridLayout(operation_group)
        operation_layout.setContentsMargins(14, 18, 14, 12)
        operation_layout.setHorizontalSpacing(12)
        operation_layout.setVerticalSpacing(8)

        self.workflow_step_labels = []
        for column, text in enumerate(
            ("01  构建场景", "02  垂直起飞", "03  轨迹任务")
        ):
            label = QLabel(text)
            label.setObjectName("WorkflowStep")
            label.setProperty("stepState", "pending")
            self.workflow_step_labels.append(label)
            operation_layout.addWidget(label, 0, column)

        self.scene_button = QPushButton("生成 VTOL 场景")
        self.scene_button.clicked.connect(self.start_scene)
        self.scene_button.setEnabled(False)
        self.takeoff_button = QPushButton("垂直起飞至 50 m")
        self.takeoff_button.setObjectName("TakeoffButton")
        self.takeoff_button.clicked.connect(self.takeoff)
        self.takeoff_button.setEnabled(False)
        self.start_button = QPushButton("转换并执行轨迹")
        self.start_button.setObjectName("StartButton")
        self.start_button.clicked.connect(self.start_simulation)
        self.start_button.setEnabled(False)
        self.workflow_buttons = (
            self.scene_button, self.takeoff_button, self.start_button,
        )
        for column, button in enumerate(self.workflow_buttons):
            button.setMinimumHeight(40)
            button.setProperty("stepState", "pending")
            operation_layout.addWidget(button, 1, column)
            operation_layout.setColumnStretch(column, 2)

        action_label = QLabel("运行控制")
        action_label.setObjectName("WorkflowStep")
        operation_layout.addWidget(action_label, 0, 3)
        action_panel = QWidget()
        action_panel.setStyleSheet("background: transparent;")
        action_layout = QHBoxLayout(action_panel)
        action_layout.setContentsMargins(0, 0, 0, 0)
        action_layout.setSpacing(8)
        self.pause_button = QPushButton("暂停")
        self.pause_button.setObjectName("PauseButton")
        self.pause_button.clicked.connect(self.pause)
        self.pause_button.setEnabled(False)
        self.reset_button = QPushButton("复位")
        self.reset_button.setObjectName("ResetButton")
        self.reset_button.clicked.connect(self.reset)
        action_layout.addWidget(self.pause_button)
        action_layout.addWidget(self.reset_button)
        operation_layout.addWidget(action_panel, 1, 3)
        operation_layout.setColumnStretch(3, 1)

        self.takeoff_progress_bar = QProgressBar()
        self.takeoff_progress_bar.setRange(0, 100)
        self.takeoff_progress_bar.setValue(0)
        self.takeoff_progress_bar.setFormat("起飞进度  %p%")
        self.takeoff_progress_bar.setAccessibleName("VTOL 垂直起飞进度")
        operation_layout.addWidget(self.takeoff_progress_bar, 2, 0, 1, 4)

        operation_layout.addWidget(QLabel("回放倍率"), 3, 0)
        self.speed_combo = QComboBox()
        self.speed_combo.addItems(("1.0",))
        self.speed_combo.setCurrentText("1.0")
        self.speed_combo.currentTextChanged.connect(
            self._playback_speed_changed
        )
        operation_layout.addWidget(self.speed_combo, 3, 1)
        operation_layout.addWidget(QLabel("Gazebo / ROS 时间"), 3, 2)
        self.ros_time_label = QLabel("-- s")
        self.ros_time_label.setObjectName("TelemetryValue")
        self.ros_time_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        operation_layout.addWidget(self.ros_time_label, 3, 3)
        self.excel_time_label = QLabel("Excel  -- s")
        self.excel_time_label.setVisible(False)
        operation_layout.addWidget(QLabel("控制器模式"), 4, 0)
        self.controller_mode_combo = QComboBox()
        for text, value in CONTROLLER_MODES:
            self.controller_mode_combo.addItem(text, value)
        self.controller_mode_combo.setCurrentIndex(2)
        self.controller_mode_combo.currentIndexChanged.connect(
            self._controller_mode_changed
        )
        self.controller_mode_combo.setAccessibleName("飞行控制器模式")
        operation_layout.addWidget(self.controller_mode_combo, 4, 1)
        controller_hint = QLabel(
            "相同故障与 DoS 时序下切换模式，比较实线实际状态和误差曲线"
        )
        controller_hint.setObjectName("ControllerHint")
        operation_layout.addWidget(controller_hint, 4, 2, 1, 2)
        operation_layout.addWidget(QLabel("控制计算位置"), 5, 0)
        self.hil_execution_mode_combo = QComboBox()
        for text, value in HIL_EXECUTION_MODES:
            self.hil_execution_mode_combo.addItem(text, value)
        selected_hil_index = self.hil_execution_mode_combo.findData(
            self.hil_execution_mode
        )
        self.hil_execution_mode_combo.setCurrentIndex(max(selected_hil_index, 0))
        self.hil_execution_mode_combo.currentIndexChanged.connect(
            self._hil_execution_mode_changed
        )
        self.hil_execution_mode_combo.setAccessibleName("SIL 与四板 HIL 切换")
        operation_layout.addWidget(self.hil_execution_mode_combo, 5, 1)
        hil_hint = QLabel("切换仅在生成场景前生效；ACTIVE 会关闭主机四机控制器")
        hil_hint.setObjectName("ControllerHint")
        operation_layout.addWidget(hil_hint, 5, 2, 1, 2)
        control_layout.addWidget(operation_group)

        status_group = QGroupBox("编队初始状态与实时安全标志")
        status_layout = QVBoxLayout(status_group)
        status_layout.setContentsMargins(12, 18, 12, 12)
        self.status_table = QTableWidget(len(UAV_NAMES), 6)
        self.status_table.setAlternatingRowColors(True)
        self.status_table.setHorizontalHeaderLabels(
            ("VTOL 节点", "x(0) / m", "y(0) / m", "h(0) / m", "执行器故障", "DoS 链路")
        )
        self.status_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.status_table.verticalHeader().setVisible(False)
        self.status_table.verticalHeader().setDefaultSectionSize(55)
        self.status_table.setMinimumHeight(285)
        self.status_table.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.status_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.status_table.setSelectionMode(QAbstractItemView.NoSelection)

        for row_number, name in enumerate(UAV_NAMES):
            name_item = QTableWidgetItem("UAV %02d" % (row_number + 1))
            name_item.setTextAlignment(Qt.AlignCenter)
            self.status_table.setItem(row_number, 0, name_item)
            position_vars = {}
            for column_number, coordinate in enumerate(("x", "y", "h"), start=1):
                label = QLabel("--")
                label.setAlignment(Qt.AlignCenter)
                label.setObjectName("TelemetryValue")
                self.status_table.setCellWidget(row_number, column_number, label)
                position_vars[coordinate] = label
            fault = QLabel("等待数据")
            dos = QLabel("等待数据")
            for indicator in (fault, dos):
                indicator.setAlignment(Qt.AlignCenter)
                indicator.setMinimumHeight(44)
                indicator.setObjectName("StatePill")
            self.status_table.setCellWidget(row_number, 4, fault)
            self.status_table.setCellWidget(row_number, 5, dos)
            self.initial_position_vars[name] = position_vars
            self.indicators[name] = {"fault": fault, "dos": dos}
            self.indicator_states[name] = {"fault": object(), "dos": object()}
        status_layout.addWidget(self.status_table)

        communication_group = QGroupBox("编队实际通信拓扑  ·  TX → RX")
        communication_group.setMinimumWidth(420)
        communication_layout = QVBoxLayout(communication_group)
        communication_layout.setContentsMargins(12, 18, 12, 12)
        self.communication_topology = CommunicationTopologyWidget(
            TOPOLOGY_NODE_LABELS,
            ("#E2E8F0",)
            + tuple(self.UAV_COLORS[name] for name in UAV_NAMES),
        )
        communication_layout.addWidget(self.communication_topology)

        # Retain the matrix model as a hidden diagnostic surface for tests and
        # for code that inspects individual a_ij values. The operator-facing
        # view above shows only structural links and their live ROS state.
        self.communication_table = QTableWidget(len(UAV_NAMES), len(UAV_NAMES))
        self.communication_table.setObjectName("CommunicationMatrix")
        self.communication_table.setHorizontalHeaderLabels(
            tuple("RX %d" % (index + 1) for index in range(len(UAV_NAMES)))
        )
        self.communication_table.setVerticalHeaderLabels(
            tuple("TX %d" % (index + 1) for index in range(len(UAV_NAMES)))
        )
        self.communication_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.Stretch
        )
        self.communication_table.verticalHeader().setSectionResizeMode(
            QHeaderView.Stretch
        )
        self.communication_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.communication_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.communication_table.setMinimumHeight(285)
        self.communication_table.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        for sender in range(len(UAV_NAMES)):
            for receiver in range(len(UAV_NAMES)):
                item = QTableWidgetItem()
                item.setTextAlignment(Qt.AlignCenter)
                item.setFlags(Qt.ItemIsEnabled)
                self.communication_table.setItem(sender, receiver, item)
                self.communication_cells[(sender, receiver)] = item
                self._paint_communication_cell(sender, receiver, None)
        self.communication_table.setVisible(False)

        communication_group.setToolTip(
            "绿色实线：ROS 正在转发；红色断线：DoS 已停止该方向的话题转发"
        )

        monitor_layout = QHBoxLayout()
        monitor_layout.setSpacing(10)
        monitor_layout.addWidget(status_group, stretch=3)
        monitor_layout.addWidget(communication_group, stretch=2)
        control_layout.addLayout(monitor_layout, stretch=1)

        curve_layout = QVBoxLayout(curve_page)
        curve_layout.setContentsMargins(16, 12, 16, 12)
        plot_group = QGroupBox(
            "闭环响应  ·  虚线 Excel 参考 / 实线 PX4 实际 / 橙色 DoS / 红色故障"
        )
        plot_layout = QVBoxLayout(plot_group)
        plot_layout.setContentsMargins(10, 18, 10, 10)
        curve_layout.addWidget(plot_group)
        self.figure = Figure(figsize=(12.5, 7.2), dpi=100, constrained_layout=True)
        self.figure.patch.set_facecolor("#0F111A")
        self.x_axis = self.figure.add_subplot(511)
        self.y_axis = self.figure.add_subplot(512, sharex=self.x_axis)
        self.z_axis = self.figure.add_subplot(513, sharex=self.x_axis)
        self.velocity_axis = self.figure.add_subplot(514, sharex=self.x_axis)
        self.heading_axis = self.figure.add_subplot(515, sharex=self.x_axis)
        self.plot_canvas = FigureCanvas(self.figure)
        self.plot_canvas.setAccessibleName("Excel 参考与 PX4 实际状态对比曲线")
        plot_layout.addWidget(self.plot_canvas)
        self._prepare_empty_plots()

        result_layout = QVBoxLayout(result_page)
        result_layout.setContentsMargins(16, 12, 16, 12)
        result_layout.setSpacing(10)
        result_cards = QHBoxLayout()
        result_cards.setSpacing(10)
        scenario_card, self.result_scenario_label = self._metric_card(
            "PAPER SCENARIO", "等待数据", "warning"
        )
        tracking_card, self.result_tracking_label = self._metric_card(
            "MEAN TRACKING RMSE", "-- m", "neutral"
        )
        height_card, self.result_height_label = self._metric_card(
            "MEAN HEIGHT RMSE", "-- m", "neutral"
        )
        formation_card, self.result_formation_label = self._metric_card(
            "MEAN FORMATION RMSE", "-- m", "neutral"
        )
        separation_card, self.result_separation_label = self._metric_card(
            "MIN SEPARATION", "-- m", "success"
        )
        for card in (
            scenario_card, tracking_card, height_card, formation_card,
            separation_card
        ):
            result_cards.addWidget(card)
        result_layout.addLayout(result_cards)

        result_group = QGroupBox("四机闭环性能  ·  实际状态相对完整名义参考")
        result_group_layout = QVBoxLayout(result_group)
        result_group_layout.setContentsMargins(12, 18, 12, 12)
        self.result_table = QTableWidget(len(UAV_NAMES), 8)
        self.result_table.setHorizontalHeaderLabels(
            (
                "UAV", "样本数", "跟踪 RMSE / m", "最大跟踪误差 / m",
                "高度 RMSE / m", "最大高度偏差 / m",
                "编队 RMSE / m", "最大编队误差 / m",
            )
        )
        self.result_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.result_table.verticalHeader().setVisible(False)
        self.result_table.verticalHeader().setDefaultSectionSize(58)
        self.result_table.setAlternatingRowColors(True)
        self.result_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.result_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.result_table.setAccessibleName("四架无人机论文性能指标表")
        for row_number, name in enumerate(UAV_NAMES):
            for column in range(self.result_table.columnCount()):
                text = name if column == 0 else "--"
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                item.setFlags(Qt.ItemIsEnabled)
                self.result_table.setItem(row_number, column, item)
        result_group_layout.addWidget(self.result_table)
        result_layout.addWidget(result_group)

        event_group = QGroupBox("当前攻击、故障与论文结论")
        event_layout = QVBoxLayout(event_group)
        event_layout.setContentsMargins(14, 18, 14, 12)
        self.result_event_label = QLabel("DoS：无  |  执行器故障：无")
        self.result_event_label.setObjectName("TelemetryValue")
        self.result_event_label.setWordWrap(True)
        self.result_event_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.result_conclusion_label = QLabel(
            "完成轨迹后，这里会给出四机平均 RMSE、最大误差和最小实际间距。"
        )
        self.result_conclusion_label.setObjectName("ControllerHint")
        self.result_conclusion_label.setWordWrap(True)
        self.result_conclusion_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        event_layout.addWidget(self.result_event_label)
        event_layout.addWidget(self.result_conclusion_label)
        result_layout.addWidget(event_group)
        result_layout.addStretch()

        log_frame = QFrame()
        log_frame.setObjectName("LogPanel")
        log_frame.setFixedHeight(180)
        log_layout = QVBoxLayout(log_frame)
        log_layout.setContentsMargins(16, 8, 16, 8)
        log_layout.setSpacing(6)
        log_header = QHBoxLayout()
        log_title = QLabel("SYSTEM EVENT STREAM")
        log_title.setObjectName("LogTitle")
        self.status_label = QLabel("")
        self.status_label.setObjectName("StatusMessage")
        self.status_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        log_header.addWidget(log_title)
        log_header.addStretch()
        log_header.addWidget(self.status_label)
        log_layout.addLayout(log_header)
        self.log_text = QTextEdit()
        self.log_text.setObjectName("SystemLog")
        self.log_text.setReadOnly(True)
        self.log_text.setAccessibleName("仿真调度与遥测事件日志")
        log_layout.addWidget(self.log_text)
        main_layout.addWidget(log_frame)

        QWidget.setTabOrder(self.path_edit, import_button)
        QWidget.setTabOrder(import_button, self.world_combo)
        QWidget.setTabOrder(self.world_combo, self.model_profile_combo)
        QWidget.setTabOrder(self.model_profile_combo, self.ground_z_edit)
        QWidget.setTabOrder(self.ground_z_edit, self.scene_button)
        QWidget.setTabOrder(self.scene_button, self.takeoff_button)
        QWidget.setTabOrder(self.takeoff_button, self.start_button)
        QWidget.setTabOrder(self.start_button, self.pause_button)
        QWidget.setTabOrder(self.hil_execution_mode_combo, self.scene_button)
        QWidget.setTabOrder(self.pause_button, self.reset_button)
        QWidget.setTabOrder(self.reset_button, self.controller_mode_combo)
        QWidget.setTabOrder(self.controller_mode_combo, self.paper_scenario_combo)
        self._refresh_dashboard_state()

    # ==========================================
    # 3. 跨模块切页数据热更新引擎
    # ==========================================
    def on_tab_changed(self, index):
        """用户点击切换不同 Tab 选项卡时，自动同步对应界面的图表比例和缩放"""
        if index == 0:
            pass
        elif index == 1:
            if hasattr(self, 'plot_canvas'):
                self.plot_canvas.draw_idle()
        elif index == 2:
            self._update_result_page(force=True)

    @staticmethod
    def _set_style_property(widget, name, value):
        if widget.property(name) == value:
            return
        widget.setProperty(name, value)
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.update()

    def _refresh_dashboard_state(self):
        stage_text = self.STAGE_LABELS.get(self.stage, self.stage)
        self.stage_label.setText(stage_text)
        stage_tone = "warning" if self.stage in (
            "launching", "taking_off", "transitioning", "returning"
        ) else "success" if self.stage in (
            "models_ready", "airborne", "replaying", "completed"
        ) else "neutral"
        self._set_style_property(self.stage_label, "tone", stage_tone)

        if self.backend_ready:
            backend_text, backend_tone = "BACKEND  ONLINE", "success"
        elif self.stage == "launching":
            backend_text, backend_tone = "BACKEND  CONNECTING", "warning"
        else:
            backend_text, backend_tone = "BACKEND  OFFLINE", "neutral"
        self.backend_badge.setText(backend_text)
        self._set_style_property(self.backend_badge, "tone", backend_tone)

        if self.loading:
            self.data_metric_label.setText("正在校验")
        elif self.data:
            self.data_metric_label.setText("%d / %d SHEETS" % (
                len(self.data), len(UAV_NAMES)
            ))
        else:
            self.data_metric_label.setText("等待导入")

        if self.backend_ready:
            spawned_count = len(UAV_NAMES)
        else:
            spawned_count = max(0, min(len(UAV_NAMES), self.last_spawned_count))
        self.fleet_metric_label.setText(
            "%d / %d READY" % (spawned_count, len(UAV_NAMES))
        )
        self.phase_metric_label.setText(stage_text)

        progress = int(round(100.0 * self.physical_takeoff_progress))
        if self.physical_takeoff_complete or self.stage in (
            "airborne", "transitioning", "replaying", "returning", "completed"
        ):
            progress = 100
        self.takeoff_progress_bar.setValue(max(0, min(100, progress)))

        if self.stage == "empty":
            step_states = ("pending", "pending", "pending")
        elif self.stage in ("imported", "launching"):
            step_states = ("active", "pending", "pending")
        elif self.stage in ("models_ready", "taking_off"):
            step_states = ("done", "active", "pending")
        elif self.trajectory_completed:
            step_states = ("done", "done", "done")
        else:
            step_states = ("done", "done", "active")
        for label, button, state in zip(
            self.workflow_step_labels, self.workflow_buttons, step_states
        ):
            self._set_style_property(label, "stepState", state)
            self._set_style_property(button, "stepState", state)

    def _prepare_empty_plots(self):
        for axis, (field, label) in zip(
            self._plot_axes(), DISTURBANCE_PLOT_FIELDS
        ):
            axis.set_ylabel(label, fontsize=12)
            if field in ("tracking_error", "formation_error"):
                axis.set_ylim(0.0, ERROR_PLOT_Y_MAX_M)
        self.heading_axis.set_xlabel("Excel Time (s)", fontsize=12)
        for axis in self._plot_axes():
            axis.set_facecolor("#0F111A")
            axis.tick_params(colors="#7F8C8D", labelsize=12)
            axis.xaxis.label.set_color("#BDC3C7")
            axis.yaxis.label.set_color("#BDC3C7")
            for spine in axis.spines.values():
                spine.set_color("#2C3E50")
            axis.grid(True, color="#2C3E50", alpha=0.35, linestyle=":")
        self.plot_canvas.draw_idle()

    def _plot_axes(self):
        return (self.x_axis, self.y_axis, self.z_axis, self.velocity_axis, self.heading_axis)

    def _initialize_data_plots(self):
        for axis in self._plot_axes():
            axis.clear()
        self._prepare_empty_plots()

        axis_by_field = {
            field: axis
            for axis, (field, _label) in zip(
                self._plot_axes(), DISTURBANCE_PLOT_FIELDS
            )
        }
        self.plot_lines = {field: {} for field in axis_by_field}
        for name in UAV_NAMES:
            color = self.UAV_COLORS[name]
            for field, axis in axis_by_field.items():
                lines = {}
                if field in ("V", "chi", "h"):
                    reference_line, = axis.plot(
                        [],
                        [],
                        color=color,
                        linewidth=1.0,
                        linestyle="--",
                        alpha=0.68,
                        label="%s ref" % name,
                    )
                    lines["reference"] = reference_line
                    actual_label = "%s actual" % name
                else:
                    actual_label = name
                actual_line, = axis.plot(
                    [],
                    [],
                    color=color,
                    linewidth=1.55,
                    label=actual_label,
                )
                lines["actual"] = actual_line
                self.plot_lines[field][name] = lines

        if self.paper_mode and self.paper_config:
            options = self.paper_config["scenarios"][self.paper_scenario]
            events = []
            if options["dos_enabled"]:
                events.extend(
                    (
                        event["start"], event["end"], "#F59E0B",
                        "%s %s→%s" % (
                            event["id"], event["source"], event["receiver"]
                        ),
                    )
                    for event in self.paper_config.get("dos_events", [])
                )
            if options["faults_enabled"]:
                fault = self.paper_config.get("fault", {})
                configured_events = self.paper_config.get("fault_events", [])
                events.extend((
                    event["start"], event["end"], "#EF4444",
                    "%s effective fault" % event["uav"].upper(),
                ) for event in configured_events)
                if not configured_events and fault.get("enabled", False):
                    events.append((
                        fault["start_time"], fault["end_time"], "#EF4444",
                        "UAV%d CH%d Fault" % (
                            fault["uav_id"], fault["channel"]),
                    ))
            for event_index, (start, end, color, label) in enumerate(events):
                for axis in self._plot_axes():
                    axis.axvspan(start, end, color=color, alpha=0.09)
                self.x_axis.text(
                    start,
                    0.98 - 0.06 * (event_index % 6),
                    label,
                    color=color,
                    fontsize=9,
                    rotation=90,
                    va="top",
                    ha="left",
                    transform=self.x_axis.get_xaxis_transform(),
                )
        else:
            for name in UAV_NAMES:
                rows = self.data[name]
                for flag, color, event_name in (
                    ("DoS_Flag", "#F59E0B", "DoS"),
                    ("Fault_Flag", "#EF4444", "Fault"),
                ):
                    for start, end in self._active_windows(rows, flag):
                        for axis in self._plot_axes():
                            axis.axvspan(start, end, color=color, alpha=0.09)
                        self.x_axis.text(
                            start,
                            0.96 - 0.075 * UAV_NAMES.index(name),
                            "%s %s" % (name, event_name),
                            color=color,
                            fontsize=11,
                            rotation=90,
                            va="top",
                            ha="left",
                            transform=self.x_axis.get_xaxis_transform(),
                        )

        for axis in axis_by_field.values():
            axis.set_xlim(
                max(self.start_time, self.evaluation_start_time),
                self.end_time,
            )
            legend = axis.legend(loc="upper right", ncol=len(UAV_NAMES), fontsize=11)
            legend.get_frame().set_facecolor("#1A1C26")
            legend.get_frame().set_edgecolor("#2C3E50")
            for label in legend.get_texts():
                label.set_color("#E2E8F0")

        self._update_plot_limits()

        self.plot_cursors = [
            axis.axvline(self.sim_time, color="#FBBF24", linewidth=1.2, alpha=0.9)
            for axis in self._plot_axes()
        ]
        self.plot_canvas.draw_idle()

    def _update_progressive_plots(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_plot_update < PLOT_REFRESH_INTERVAL_S:
            return
        self.last_plot_update = now
        with self.reference_clock_lock:
            visible_indices = dict(self.indices)
            current_sim_time = self.sim_time
        for name in UAV_NAMES:
            index = visible_indices[name]
            rows = self.data[name] if self.data else []
            step = max(1, index // 3000)
            visible_rows = [
                row
                for row in rows[:index:step]
                if row["Time"] >= self.evaluation_start_time - 1e-9
            ]
            times = [row["Time"] for row in visible_rows]
            for field, _label in DISTURBANCE_PLOT_FIELDS:
                if field in ("V", "chi", "h") and field in self.plot_lines:
                    self.plot_lines[field][name]["reference"].set_data(
                        times,
                        [
                            self._plot_value(name, row, field)
                            for row in visible_rows
                        ],
                    )
        with self.telemetry_lock:
            histories = {
                name: list(history) for name, history in self.actual_history.items()
            }
        for name, history in histories.items():
            step = max(1, len(history) // 3000)
            visible = history[::step]
            actual_times = [row["Time"] for row in visible]
            for field, _label in DISTURBANCE_PLOT_FIELDS:
                self.plot_lines[field][name]["actual"].set_data(
                    actual_times, [row[field] for row in visible]
                )
        for cursor in self.plot_cursors:
            cursor.set_xdata([current_sim_time, current_sim_time])
        if self.plot_lines:
            for field, axis in zip(
                (field for field, _label in DISTURBANCE_PLOT_FIELDS),
                self._plot_axes(),
            ):
                axis.relim()
                axis.autoscale_view(scalex=False, scaley=True)
                if field in ("tracking_error", "formation_error"):
                    axis.set_ylim(0.0, ERROR_PLOT_Y_MAX_M)
            self.plot_canvas.draw_idle()

    def _plot_value(self, name, row, field):
        return row[field]

    @staticmethod
    def _active_windows(rows, flag):
        windows = []
        start = None
        for row in rows:
            active = bool(row[flag])
            if active and start is None:
                start = row["Time"]
            elif not active and start is not None:
                windows.append((start, row["Time"]))
                start = None
        if start is not None:
            windows.append((start, rows[-1]["Time"]))
        return windows

    def _update_plot_limits(self):
        if not self.data:
            return
        axes = {
            field: axis
            for axis, (field, _label) in zip(
                self._plot_axes(), DISTURBANCE_PLOT_FIELDS
            )
        }
        for field, axis in axes.items():
            if field in ("V", "chi", "h"):
                values = [
                    self._plot_value(name, row, field)
                    for name in UAV_NAMES
                    for row in self.data[name]
                ]
                value_min, value_max = min(values), max(values)
                margin = max((value_max - value_min) * 0.05, 1e-3)
                axis.set_ylim(value_min - margin, value_max + margin)
            else:
                axis.set_ylim(0.0, ERROR_PLOT_Y_MAX_M)
        self.plot_canvas.draw_idle()

    def _actual_state_callback(self, message, name):
        if len(message.data) != len(ACTUAL_STATE_FIELDS):
            rospy.logwarn_throttle(
                2.0,
                "%s actual_state has %d values; expected %d",
                name,
                len(message.data),
                len(ACTUAL_STATE_FIELDS),
            )
            return
        row = {
            field: float(value)
            for field, value in zip(ACTUAL_STATE_FIELDS, message.data)
        }
        # Error components always use the complete nominal reference.  The
        # controller may correctly hold stale packets during DoS, while the
        # publication ruler and recorded height error keep advancing.
        reference = None
        if self.data and self.reference_times:
            reference_index = bisect_right(
                self.reference_times, row["Time"] + 1e-9
            ) - 1
            reference_index = max(
                0, min(reference_index, len(self.reference_times) - 1)
            )
            reference = self.data[name][reference_index]
            row["height_error"] = row["h"] - reference["h"]
            row["horizontal_error"] = math.hypot(
                row["x"] - reference["x"], row["y"] - reference["y"]
            )
            if self.paper_mode:
                row["tracking_error"] = math.hypot(
                    row["horizontal_error"], row["height_error"]
                )
        else:
            row["height_error"] = 0.0
            row["horizontal_error"] = row["tracking_error"]
        # Keep controlling the C2 connector, but begin displayed curves and
        # publication statistics only after its declared convergence time.
        if row["Time"] < self.evaluation_start_time - 1e-9:
            return
        with self.telemetry_lock:
            history = self.actual_history[name]
            if history and row["Time"] < history[-1]["Time"] - 1e-9:
                history.clear()
            history.append(row)
            complete_fleet_sample = all(
                self.actual_history[uav_name] for uav_name in UAV_NAMES
            )
            if self.paper_mode and self.data and complete_fleet_sample:
                receiver_reference_index = bisect_right(
                    self.reference_times, row["Time"] + 1e-9
                ) - 1
                receiver_reference_index = max(
                    0, min(receiver_reference_index, len(self.reference_times) - 1)
                )
                receiver_reference = self.data[name][receiver_reference_index]
                receiver_position = (row["x"], row["y"], row["h"])
                receiver_desired = (
                    receiver_reference["x"],
                    receiver_reference["y"],
                    receiver_reference["h"],
                )
                formation_sum = [0.0, 0.0, 0.0]
                neighbor_count = 0
                for neighbor_name in UAV_NAMES:
                    if neighbor_name == name:
                        continue
                    neighbor = self.actual_history[neighbor_name][-1]
                    neighbor_reference = self.data[neighbor_name][receiver_reference_index]
                    neighbor_position = (
                        neighbor["x"], neighbor["y"], neighbor["h"]
                    )
                    neighbor_desired = (
                        neighbor_reference["x"],
                        neighbor_reference["y"],
                        neighbor_reference["h"],
                    )
                    for axis in range(3):
                        formation_sum[axis] += (
                            (receiver_position[axis] - neighbor_position[axis])
                            - (receiver_desired[axis] - neighbor_desired[axis])
                        )
                    neighbor_count += 1
                row["formation_error"] = math.sqrt(
                    sum(
                        (value / neighbor_count) ** 2
                        for value in formation_sum
                    )
                )
            # In paper mode, do not mix the first few asynchronous callbacks
            # (when not all four vehicles have telemetry yet) into the metrics.
            if not self.paper_mode or complete_fleet_sample:
                accumulator = self.result_accumulators[name]
                accumulator["samples"] += 1
                accumulator["tracking_sum_sq"] += row["tracking_error"] ** 2
                accumulator["tracking_max"] = max(
                    accumulator["tracking_max"], row["tracking_error"]
                )
                accumulator["height_sum_sq"] += row["height_error"] ** 2
                accumulator["height_max_abs"] = max(
                    accumulator["height_max_abs"], abs(row["height_error"])
                )
                accumulator["height_signed_sum"] += row["height_error"]
                accumulator["formation_sum_sq"] += row["formation_error"] ** 2
                accumulator["formation_max"] = max(
                    accumulator["formation_max"], row["formation_error"]
                )
            if complete_fleet_sample:
                latest_positions = [
                    (
                        self.actual_history[uav_name][-1]["x"],
                        self.actual_history[uav_name][-1]["y"],
                        self.actual_history[uav_name][-1]["h"],
                    )
                    for uav_name in UAV_NAMES
                ]
                for left in range(len(latest_positions)):
                    for right in range(left + 1, len(latest_positions)):
                        self.minimum_separation = min(
                            self.minimum_separation,
                            math.sqrt(
                                sum(
                                    (latest_positions[left][axis]
                                     - latest_positions[right][axis]) ** 2
                                    for axis in range(3)
                                )
                            ),
                        )

    def _paper_schedule_at(self, sim_time):
        if self.paper_mode and self.paper_config:
            return schedule_state(
                self.paper_config, self.paper_scenario, sim_time
            )
        return None

    def _paper_scenario_changed(self, _index):
        selected = self.paper_scenario_combo.currentData()
        if selected is None or selected == self.paper_scenario:
            return
        with self.reference_clock_lock:
            playing = self.playing
        if playing or self.transition_pending or self.taking_off:
            previous = self.paper_scenario_combo.findData(self.paper_scenario)
            self.paper_scenario_combo.blockSignals(True)
            self.paper_scenario_combo.setCurrentIndex(previous)
            self.paper_scenario_combo.blockSignals(False)
            QMessageBox.warning(
                self,
                "实验正在运行",
                "论文场景只能在轨迹开始前切换；请先暂停并复位。",
            )
            return
        self.paper_scenario = str(selected)
        self.last_paper_schedule = None
        self.communication_index = None
        if self.data:
            self._initialize_data_plots()
            # Results from two paper scenarios must never share one metric
            # accumulator.  Reset only the replay/statistics; the Gazebo
            # backend and the already spawned physical models remain alive.
            self.reset()
        else:
            self._update_communication_matrix(force=True)
            self._update_result_page(force=True)
        self.set_status(
            "论文场景已切换为：%s；运行时由统一 YAML 在线注入。"
            % self.paper_scenario_combo.currentText()
        )

    def _result_metrics(self):
        with self.telemetry_lock:
            accumulators = {
                name: dict(values)
                for name, values in self.result_accumulators.items()
            }
            minimum_separation = self.minimum_separation
        metrics = {}
        for name in UAV_NAMES:
            values = accumulators[name]
            count = values["samples"]
            metrics[name] = {
                "samples": count,
                "tracking_rmse": (
                    math.sqrt(values["tracking_sum_sq"] / count)
                    if count else None
                ),
                "tracking_max": values["tracking_max"] if count else None,
                "height_rmse": (
                    math.sqrt(values["height_sum_sq"] / count)
                    if count else None
                ),
                "height_max_abs": values["height_max_abs"] if count else None,
                "height_mean_signed": (
                    values["height_signed_sum"] / count if count else None
                ),
                "formation_rmse": (
                    math.sqrt(values["formation_sum_sq"] / count)
                    if count else None
                ),
                "formation_max": values["formation_max"] if count else None,
            }
        return metrics, minimum_separation

    def _update_result_page(self, force=False):
        if not hasattr(self, "result_table"):
            return
        now = time.monotonic()
        if not force and now - self.last_result_update < 0.2:
            return
        self.last_result_update = now
        scenario_text = (
            self.paper_scenario_combo.currentText()
            if self.paper_mode else "Excel 原始标志"
        )
        self.result_scenario_label.setText(scenario_text)
        with self.reference_clock_lock:
            current_sim_time = self.sim_time
        schedule = self._paper_schedule_at(current_sim_time)
        if schedule is None:
            event_text = "事件由 Excel Fault_Flag / DoS_Flag 与通信矩阵驱动"
        else:
            dos = ", ".join(schedule["active_dos"]) or "无"
            faults = ", ".join(
                name.upper() for name in schedule["active_faults"]
            ) or "无"
            event_text = "DoS：%s  |  执行器故障：%s" % (dos, faults)
        self.result_event_label.setText(event_text)

        metrics, minimum_separation = self._result_metrics()
        tracking_values = []
        height_values = []
        formation_values = []
        total_samples = 0
        for row_number, name in enumerate(UAV_NAMES):
            metric = metrics[name]
            total_samples += metric["samples"]
            values = (
                name,
                str(metric["samples"]),
                "%.3f" % metric["tracking_rmse"] if metric["tracking_rmse"] is not None else "--",
                "%.3f" % metric["tracking_max"] if metric["tracking_max"] is not None else "--",
                "%.3f" % metric["height_rmse"] if metric["height_rmse"] is not None else "--",
                "%.3f" % metric["height_max_abs"] if metric["height_max_abs"] is not None else "--",
                "%.3f" % metric["formation_rmse"] if metric["formation_rmse"] is not None else "--",
                "%.3f" % metric["formation_max"] if metric["formation_max"] is not None else "--",
            )
            for column, value in enumerate(values):
                self.result_table.item(row_number, column).setText(value)
            if metric["tracking_rmse"] is not None:
                tracking_values.append(metric["tracking_rmse"])
            if metric["height_rmse"] is not None:
                height_values.append(metric["height_rmse"])
            if metric["formation_rmse"] is not None:
                formation_values.append(metric["formation_rmse"])
        self.result_tracking_label.setText(
            "%.3f m" % (sum(tracking_values) / len(tracking_values))
            if tracking_values else "-- m"
        )
        self.result_height_label.setText(
            "%.3f m" % (sum(height_values) / len(height_values))
            if height_values else "-- m"
        )
        self.result_formation_label.setText(
            "%.3f m" % (sum(formation_values) / len(formation_values))
            if formation_values else "-- m"
        )
        self.result_separation_label.setText(
            "%.3f m" % minimum_separation
            if math.isfinite(minimum_separation) else "-- m"
        )
        if total_samples == 0:
            conclusion = "等待 PX4/Gazebo 实际状态；曲线虚线为参考，实线为实际。"
        elif self.trajectory_completed:
            conclusion = (
                "实验完成：%s，控制器=%s，四机总样本=%d，"
                "最小实际间距=%s。请使用相同场景分别运行三种控制器进行论文对照。"
                % (
                    scenario_text,
                    self.controller_mode_combo.currentText(),
                    total_samples,
                    self.result_separation_label.text(),
                )
            )
        else:
            conclusion = (
                "正在统计 PX4/Gazebo 实际响应；当前四机总样本=%d。"
                % total_samples
            )
        self.result_conclusion_label.setText(conclusion)

    def _effective_link_callback(self, message):
        expected = len(UAV_NAMES) ** 2
        if len(message.data) != expected:
            rospy.logwarn_throttle(
                2.0,
                "effective_link_status has %d values; expected %d",
                len(message.data),
                expected,
            )
            return
        matrix = []
        for sender in range(len(UAV_NAMES)):
            row = []
            for receiver in range(len(UAV_NAMES)):
                value = message.data[
                    sender * len(UAV_NAMES) + receiver
                ]
                row.append(
                    sender != receiver and float(value) >= 0.5
                )
            matrix.append(row)
        with self.telemetry_lock:
            self.effective_link_status = matrix
            self.effective_link_stamp = time.monotonic()

    def _effective_leader_link_callback(self, message):
        if len(message.data) != len(UAV_NAMES):
            rospy.logwarn_throttle(
                2.0,
                "effective_leader_link_status has %d values; expected %d",
                len(message.data),
                len(UAV_NAMES),
            )
            return
        status = [
            index in LEADER_GATED_RECEIVERS and float(value) >= 0.5
            for index, value in enumerate(message.data)
        ]
        with self.telemetry_lock:
            self.effective_leader_link_status = status
            self.effective_leader_link_stamp = time.monotonic()

    @staticmethod
    def _leader_links_at(sim_time):
        result = [False for _ in UAV_NAMES]
        for receiver in LEADER_GATED_RECEIVERS:
            start, end = LEADER_DOS_WINDOWS[receiver]
            result[receiver] = not (start <= float(sim_time) < end)
        return result

    @staticmethod
    def _topology_matrix(follower_matrix, leader_links):
        size = len(TOPOLOGY_NODE_LABELS)
        result = [[False for _ in range(size)] for _ in range(size)]
        for receiver, active in enumerate(leader_links):
            result[0][receiver + 1] = active
        for sender in range(len(UAV_NAMES)):
            for receiver in range(len(UAV_NAMES)):
                result[sender + 1][receiver + 1] = bool(
                    follower_matrix[sender][receiver]
                )
        return result

    def _controller_mode_changed(self, _index):
        self._publish_controller_mode()
        if hasattr(self, "status_label"):
            self.set_status(
                "控制器已选择：%s；请在相同故障时序下复位重跑进行对照。"
                % self.controller_mode_combo.currentText()
            )

    def _hil_execution_mode_changed(self, _index):
        mode = str(self.hil_execution_mode_combo.currentData())
        self.hil_execution_mode = mode
        self.hil_mode = mode != "sil"
        if self.hil_mode:
            # All physical boards must use the same currently selected
            # longitudinal adapter as the validated host configuration.
            self.longitudinal_actuation_config = os.path.join(
                PACKAGE_ROOT, "config", "longitudinal_actuation_phase313_all.yaml"
            )
            self.speed_actuation_mode = "refined_identified"
        if hasattr(self, "status_label"):
            self.set_status(
                "控制计算位置已选择：%s；生成场景后不可热切换。"
                % self.hil_execution_mode_combo.currentText()
            )

    def _publish_controller_mode(self):
        if not hasattr(self, "controller_mode_combo"):
            return
        mode = self.controller_mode_combo.currentData()
        if mode is None:
            mode = 2
        self.controller_mode_publisher.publish(UInt8(data=int(mode)))

    def _log_control_summary(self):
        with self.telemetry_lock:
            histories = {
                name: list(history) for name, history in self.actual_history.items()
            }
        self.log_text.append(
            "[CONTROL] %s" % self.controller_mode_combo.currentText()
        )
        for name in UAV_NAMES:
            history = histories[name]
            if not history:
                self.log_text.append("[CONTROL] %s: 无实际状态样本" % name)
                continue
            tracking = [row["tracking_error"] for row in history]
            formation = [row["formation_error"] for row in history]
            tracking_rmse = math.sqrt(
                sum(value * value for value in tracking) / len(tracking)
            )
            formation_rmse = math.sqrt(
                sum(value * value for value in formation) / len(formation)
            )
            self.log_text.append(
                "[CONTROL] %s: tracking RMSE=%.3f m, max=%.3f m; "
                "formation RMSE=%.3f m"
                % (
                    name,
                    tracking_rmse,
                    max(tracking),
                    formation_rmse,
                )
            )
        self.log_text.ensureCursorVisible()

    def set_status(self, text):
        self.status_label.setText(text)
        self._refresh_dashboard_state()
        if text != self._last_status:
            timestamp = time.strftime("%H:%M:%S")
            self.log_text.append("[%s] %s" % (timestamp, text))
            self.log_text.ensureCursorVisible()
            self._last_status = text

    def choose_file(self):
        selected, _ = QFileDialog.getOpenFileName(
            self,
            "选择固定翼 VTOL Excel 飞行数据",
            self.path_edit.text(),
            "Excel 工作簿 (*.xlsx);;所有文件 (*)",
        )
        if selected:
            self.path_edit.setText(selected)
            self.load_file(selected)

    def load_file(self, path):
        if self.loading:
            return
        self.pause()
        self.loading = True
        self.set_status("正在读取并校验 Excel 工作簿……")
        threading.Thread(target=self._load_worker, args=(path,), daemon=True).start()

    def _load_worker(self, path):
        try:
            data = load_workbook(path)
            communication_data = load_communication_links(path)
            if communication_data:
                reference_rows = data[UAV_NAMES[0]]
                if len(communication_data) != len(reference_rows) or any(
                    abs(link_row["Time"] - state_row["Time"]) > 1e-9
                    for link_row, state_row in zip(communication_data, reference_rows)
                ):
                    raise ValueError(
                        "Communication_Links must use the same Time samples as UAV1-UAV4"
                    )
            self.load_finished.emit(path, (data, communication_data), None)
        except Exception as error:
            self.load_finished.emit(path, None, str(error))

    def _finish_load(self, path, data, error):
        self.loading = False
        if error:
            self.set_status("Excel 导入失败：%s" % error)
            QMessageBox.critical(self, "Excel 导入失败", error)
            return
        self.data, self.communication_data = data
        data = self.data
        self.communication_times = [
            row["Time"] for row in self.communication_data
        ]
        self.reference_times = [float(row["Time"]) for row in data[UAV_NAMES[0]]]
        if self.paper_mode:
            self.base_link_matrix = [
                [False, True,  True,  False],
                [False, False, False, True ],
                [True,  False, False, True ],
                [True,  True,  False, False],
            ]
        else:
            self.base_link_matrix = [
                [
                    (
                        sender != receiver
                        and any(
                            float(row["a%d%d" % (sender + 1, receiver + 1)])
                            >= 0.5
                            for row in self.communication_data
                        )
                    )
                    for receiver in range(len(UAV_NAMES))
                ]
                for sender in range(len(UAV_NAMES))
            ]
        with self.telemetry_lock:
            self.effective_link_status = None
            self.effective_link_stamp = 0.0
            self.effective_leader_link_status = None
            self.effective_leader_link_stamp = 0.0
        self.communication_index = None
        self.last_paper_schedule = None
        self.path_edit.setText(path)
        self.start_time = min(rows[0]["Time"] for rows in data.values())
        self.end_time = max(rows[-1]["Time"] for rows in data.values())
        self._initialize_data_plots()
        self._update_result_page(force=True)
        self.stage = "imported"
        self.reset()
        counts = ", ".join("%s=%d rows" % (name, len(data[name])) for name in UAV_NAMES)
        self.set_status(
            "导入完成：%s；时间 %.3f–%.3f s；通信矩阵%s。"
            % (
                counts, self.start_time, self.end_time,
                "已加载" if self.communication_data else "无数据",
            )
        )

    def start_scene(self):
        if not self.data:
            QMessageBox.warning(self, "缺少数据", "请先导入 Excel 工作簿。")
            return
        world_name = self.world_combo.currentText()
        world_path = WORLD_OPTIONS[world_name]
        if not os.path.isfile(world_path):
            QMessageBox.critical(self, "场景文件不存在", world_path)
            return
        if self.backend_process and self.backend_process.poll() is None:
            QMessageBox.information(self, "场景已运行", "如需切换场景，请重启本窗口。")
            return

        self.set_status("正在清理上一次 PX4/Gazebo 多实例运行状态……")
        cleanup_stale_uav_sim_processes()

        try:
            ground_z = float(self.ground_z_edit.text())
        except ValueError:
            QMessageBox.critical(self, "参数错误", "地面 z 必须为数值。")
            return
        excel_path = os.path.abspath(self.path_edit.text())
        model_profile = str(self.model_profile_combo.currentData())
        try:
            generated_world, generated_model_path = prepare_preloaded_vtol_world(
                source_world=world_path,
                excel_path=excel_path,
                models_root=rospkg.RosPack().get_path("models"),
                output_root=os.path.expanduser("~/.ros/uav_sim_px4"),
                ground_z=ground_z,
                model_profile=model_profile,
                profile_config_path=os.path.join(
                    PACKAGE_ROOT, "config", "vtol_dynamics_profiles.yaml"
                ),
            )
        except Exception as error:
            QMessageBox.critical(
                self,
                "四机场景准备失败",
                "无法生成 lockstep 四机组合场景：%s" % error,
            )
            return
        command = [
            "roslaunch",
            "uav_sim",
            "fixed_wing_backend.launch",
            "world_name:=%s" % generated_world,
            "excel_path:=%s" % excel_path,
            "ground_z:=%.9f" % ground_z,
            "gui:=%s" % str(self.gazebo_gui).lower(),
            "model_profile:=%s" % model_profile,
            "hil_mode:=%s" % str(self.hil_mode).lower(),
            "hil_execution_mode:=%s" % self.hil_execution_mode,
            "controller_common_config:=%s" % self.controller_common_config,
            "longitudinal_actuation_config:=%s" % self.longitudinal_actuation_config,
            "speed_actuation_mode:=%s" % self.speed_actuation_mode,
            "r11c_state_source_mode:=%s" % self.r11c_state_source_mode,
            "r11c_source_feedback_rate:=%.9g" % self.r11c_source_feedback_rate,
            "preloaded_models:=true",
            "preloaded_model_path:=%s" % generated_model_path,
        ]
        try:
            self.backend_process = subprocess.Popen(command, start_new_session=True)
        except OSError as error:
            QMessageBox.critical(self, "Gazebo 启动失败", str(error))
            return
        self.stage = "launching"
        self.backend_ready = False
        self.physical_takeoff_progress = 0.0
        self.physical_takeoff_complete = False
        self.fixed_wing_ready = False
        self.transition_pending = False
        self.return_pending = False
        self.replay_active_publisher.publish(Bool(data=False))
        self.scene_button.setEnabled(False)
        self.model_profile_combo.setEnabled(False)
        self.hil_execution_mode_combo.setEnabled(False)
        self.takeoff_button.setEnabled(False)
        self.start_button.setEnabled(False)
        self.set_status(
            "正在加载 %s，并生成 %d 架 PX4 固定翼 VTOL（%s）……"
            % (world_name, len(UAV_NAMES), self.model_profile_combo.currentText())
        )
        QTimer.singleShot(500, self._poll_backend)

    def _poll_backend(self):
        if not self.backend_process:
            return
        if self.backend_process.poll() is not None:
            self.stage = "imported"
            self.backend_ready = False
            self.set_status("Gazebo 后端意外退出，请检查启动终端日志。")
            self.scene_button.setEnabled(True)
            self.hil_execution_mode_combo.setEnabled(True)
            return
        try:
            rospy.wait_for_service("/gazebo/get_world_properties", timeout=0.05)
            world = rospy.ServiceProxy(
                "/gazebo/get_world_properties", GetWorldProperties
            )()
            if all(name in world.model_names for name in PHYSICAL_MODEL_NAMES) and rospy.get_param(
                "/uav_sim/physical_backend_ready", False
            ):
                self.backend_ready = True
                self.stage = "models_ready"
                self.takeoff_button.setEnabled(True)
                self.set_status(
                    "%d 套 PX4 SITL、MAVROS 与真实动力学 VTOL 已就绪，请执行步骤 2。"
                    % len(UAV_NAMES)
                )
                return
            spawned_count = int(rospy.get_param("/uav_sim/spawned_count", 0))
            if spawned_count != self.last_spawned_count:
                self.last_spawned_count = spawned_count
                self.set_status(
                    "正在生成 PX4 固定翼 VTOL：%d/%d；全部生成后统一等待 MAVROS。"
                    % (spawned_count, len(UAV_NAMES))
                )
        except (rospy.ROSException, rospy.ServiceException):
            pass
        QTimer.singleShot(500, self._poll_backend)

    def takeoff(self):
        if not self.data or not self.backend_ready:
            QMessageBox.warning(self, "尚未就绪", "请先导入 Excel 并生成 Gazebo 固定翼 VTOL 场景。")
            return
        try:
            target_h = float(self.takeoff_height_edit.text())
        except ValueError:
            QMessageBox.critical(self, "参数错误", "目标高度必须为数值。")
            return
        if target_h != 50.0:
            QMessageBox.critical(
                self,
                "参数错误",
                "固定翼 VTOL 目标高度必须为 50 m。",
            )
            return

        self.physical_takeoff_progress = 0.0
        self.physical_takeoff_complete = False
        self.taking_off = True
        self.stage = "taking_off"
        self.takeoff_button.setEnabled(False)
        self.start_button.setEnabled(False)
        self.scene_button.setEnabled(False)
        self.takeoff_command_publisher.publish(Float64(data=target_h))
        self.set_status("正在预发送 OFFBOARD 位置指令；PX4 即将解锁升力电机并真实爬升。")

    def _update_takeoff(self):
        now_wall = time.monotonic()
        if now_wall - self.last_takeoff_update < 0.1:
            return
        self.last_takeoff_update = now_wall
        if self.physical_takeoff_complete:
            self.taking_off = False
            self.stage = "airborne"
            self.start_button.setEnabled(True)
            self.pause_button.setEnabled(False)
            self._update_plot_limits()
            self.set_status("全部 PX4 VTOL 已依靠升力旋翼到达世界坐标 z=50 m，可执行步骤 3。")
        else:
            self.set_status(
                "PX4 OFFBOARD 真实垂直爬升进度：%.0f%%"
                % (100.0 * self.physical_takeoff_progress)
            )

    def _takeoff_progress_callback(self, message):
        self.physical_takeoff_progress = max(0.0, min(1.0, float(message.data)))

    def _takeoff_complete_callback(self, message):
        self.physical_takeoff_complete = bool(message.data)

    def _fixed_wing_ready_callback(self, message):
        self.fixed_wing_ready = bool(message.data)

    def _flight_phase_callback(self, message):
        self.flight_phase = str(message.data)

    def start_simulation(self):
        if self.stage != "airborne":
            QMessageBox.warning(self, "起飞未完成", "必须先完成固定翼 VTOL 垂直起飞至 50 m。")
            return
        with self.reference_clock_lock:
            replay_finished = self.sim_time >= self.end_time
            current_sim_time = self.sim_time
        if replay_finished:
            QMessageBox.information(self, "轨迹已完成", "请先复位并重新执行起飞。")
            return
        self._playback_speed_changed(self.speed_combo.currentText())
        with self.reference_clock_lock:
            self.playing = False
        self.trajectory_completed = False
        self.transition_pending = True
        self.return_pending = False
        self.fixed_wing_ready = False
        self.stage = "transitioning"
        self._publish_controller_mode()
        self.replay_active_publisher.publish(Bool(data=True))
        self.sim_time_publisher.publish(Float64(data=current_sim_time))
        for name, rows in self.data.items():
            current_row = min(
                rows,
                key=lambda row: abs(float(row["Time"]) - current_sim_time),
            )
            self._publish_row(name, current_row)
        self.start_button.setEnabled(False)
        self.pause_button.setEnabled(True)
        self.controller_mode_combo.setEnabled(False)
        self.paper_scenario_combo.setEnabled(False)
        self.set_status(
            "正在保持 50 m 高度并进行固定翼转换；"
            "确认全部进入固定翼状态前，Excel 时间轴不会前进。"
        )

    def pause(self):
        with self.reference_clock_lock:
            was_playing = self.playing
            if was_playing:
                self._update_sim_time()
            self.playing = False
        if was_playing or self.transition_pending:
            self.transition_pending = False
            self.return_pending = True
            self.stage = "returning"
            self.replay_active_publisher.publish(Bool(data=False))
            self.start_button.setEnabled(False)
            self.pause_button.setEnabled(False)
            self.controller_mode_combo.setEnabled(True)
            self.paper_scenario_combo.setEnabled(self.paper_mode)
            self.hil_execution_mode_combo.setEnabled(not self.backend_ready)
            self.set_status("Excel 轨迹执行已暂停，正在转换回多旋翼并恢复 50 m 悬停。")

    def reset(self):
        with self.reference_clock_lock:
            self.playing = False
            self.indices = {name: 0 for name in UAV_NAMES}
            self.sim_time = self.start_time
            self.last_gui_sim_time = self.sim_time
            self.sim_anchor = self.sim_time
            self.ros_anchor = rospy.Time.now().to_sec()
            reset_sim_time = self.sim_time
        self.taking_off = False
        self.transition_pending = False
        self.return_pending = False
        self.trajectory_completed = False
        self.replay_active_publisher.publish(Bool(data=False))
        self.sim_time_publisher.publish(Float64(data=reset_sim_time))
        with self.telemetry_lock:
            for history in self.actual_history.values():
                history.clear()
            self.minimum_separation = float("inf")
            for values in self.result_accumulators.values():
                values.update(
                    {
                        "samples": 0,
                        "tracking_sum_sq": 0.0,
                        "tracking_max": 0.0,
                        "height_sum_sq": 0.0,
                        "height_max_abs": 0.0,
                        "height_signed_sum": 0.0,
                        "formation_sum_sq": 0.0,
                        "formation_max": 0.0,
                    }
                )
        self._update_clock_labels(force=True)
        self._update_progressive_plots(force=True)
        self.communication_index = None
        self.last_paper_schedule = None
        self._update_communication_matrix(force=True)
        self._update_result_page(force=True)
        for name in UAV_NAMES:
            if self.data:
                initial_row = min(self.data[name], key=lambda row: abs(row["Time"]))
                for coordinate in ("x", "y", "h"):
                    self.initial_position_vars[name][coordinate].setText(
                        "%.3f" % initial_row[coordinate]
                    )
                self._set_indicator(name, "fault", bool(initial_row["Fault_Flag"]))
                self._set_indicator(name, "dos", bool(initial_row["DoS_Flag"]))
            else:
                for coordinate in ("x", "y", "h"):
                    self.initial_position_vars[name][coordinate].setText("--")
                self._set_indicator(name, "fault", None)
                self._set_indicator(name, "dos", None)
        if self.data:
            self.scene_button.setEnabled(not self.backend_ready)
            self.takeoff_button.setEnabled(
                self.backend_ready and not self.physical_takeoff_complete
            )
            self.start_button.setEnabled(
                self.backend_ready and self.physical_takeoff_complete
            )
            self.pause_button.setEnabled(False)
            self.controller_mode_combo.setEnabled(True)
            self.paper_scenario_combo.setEnabled(self.paper_mode)
            if self.backend_ready and self.physical_takeoff_complete:
                if self.flight_phase == "hovering_at_50m":
                    self.stage = "airborne"
                    self.set_status("Excel 时间轴已复位；飞行器保持当前悬停位置，可再次执行轨迹。")
                else:
                    self.stage = "returning"
                    self.return_pending = True
                    self.start_button.setEnabled(False)
                    self.set_status("Excel 时间轴已复位；正在等待飞行器恢复多旋翼悬停。")
            else:
                self.stage = "models_ready" if self.backend_ready else "imported"
                self.set_status("数据已复位；请生成 PX4 VTOL 场景并完成真实垂直起飞。")

    def _playback_speed_changed(self, text):
        try:
            speed = float(text)
        except (TypeError, ValueError):
            speed = 1.0
        with self.reference_clock_lock:
            self.playback_speed = max(0.0, speed)

    def _update_sim_time(self):
        with self.reference_clock_lock:
            ros_now = rospy.Time.now().to_sec()
            ros_elapsed = ros_now - self.ros_anchor
            if ros_elapsed < 0.0:
                self.sim_anchor = self.sim_time
                self.ros_anchor = ros_now
                ros_elapsed = 0.0
            self.sim_time = min(
                self.sim_anchor + ros_elapsed * self.playback_speed,
                self.end_time,
            )

    def _reference_publish_tick(self, _event):
        if rospy.is_shutdown():
            return

        with self.reference_clock_lock:
            if not self.playing or not self.data:
                return
            if self.sim_time >= self.end_time:
                return

            ros_now = rospy.Time.now().to_sec()
            ros_elapsed = ros_now - self.ros_anchor
            if ros_elapsed < 0.0:
                self.sim_anchor = self.sim_time
                self.ros_anchor = ros_now
                ros_elapsed = 0.0

            new_sim_time = min(
                self.sim_anchor
                + ros_elapsed * self.playback_speed,
                self.end_time,
            )
            self.sim_time = new_sim_time

            self.sim_time_publisher.publish(
                Float64(data=new_sim_time)
            )

            for name, rows in self.data.items():
                index = bisect_right(
                    self.reference_times,
                    new_sim_time + 1e-9,
                ) - 1
                index = max(
                    0,
                    min(index, len(rows) - 1),
                )
                self._publish_row(
                    name,
                    rows[index],
                    event_time=new_sim_time,
                    update_gui=False,
                )
                self.indices[name] = index + 1

    def _update_clock_labels(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_clock_label_update < 0.05:
            return
        self.last_clock_label_update = now
        with self.reference_clock_lock:
            current_sim_time = self.sim_time
        self.ros_time_label.setText("%.3f s" % rospy.Time.now().to_sec())
        self.excel_time_label.setText("Excel  %.3f s" % current_sim_time)
        self.timeline_metric_label.setText("%.3f s" % current_sim_time)

    def _playback_tick(self):
        self._update_clock_labels()
        with self.reference_clock_lock:
            playing = self.playing
        if self.taking_off and not rospy.is_shutdown():
            self._update_takeoff()
        elif self.transition_pending and not rospy.is_shutdown():
            if self.fixed_wing_ready:
                self.transition_pending = False
                self._playback_speed_changed(self.speed_combo.currentText())
                with self.reference_clock_lock:
                    self.sim_anchor = self.sim_time
                    self.ros_anchor = rospy.Time.now().to_sec()
                    self.last_gui_sim_time = self.sim_time
                    self.playing = True
                    transition_sim_time = self.sim_time
                self.stage = "replaying"
                self.sim_time_publisher.publish(
                    Float64(data=transition_sim_time)
                )
                self.set_status(
                    "全部 PX4 已确认进入固定翼状态；"
                    "现在开始闭环收敛，曲线与论文指标将在 Excel %.1f s 后开始。"
                    % self.evaluation_start_time
                )
            elif self.flight_phase == "transition_failed":
                self.transition_pending = False
                self.return_pending = True
                self.stage = "returning"
                self.replay_active_publisher.publish(Bool(data=False))
                self.pause_button.setEnabled(False)
                self.controller_mode_combo.setEnabled(True)
                self.paper_scenario_combo.setEnabled(self.paper_mode)
                self.set_status(
                    "固定翼转换未满足安全条件，已取消轨迹并恢复多旋翼保高；"
                    "本次 Excel 时间轴没有开始。"
                )
            elif self.flight_phase == "preaccelerating":
                self.set_status("正在 50 m 高度安全加速，达到转换速度后 PX4 将切换固定翼。")
            elif self.flight_phase == "transitioning":
                self.set_status("PX4 正在进行前转换，等待全部飞行器报告固定翼状态。")
            elif self.flight_phase == "stabilizing_fixed_wing":
                self.set_status(
                    "全部 PX4 已进入固定翼；正在沿 Excel 初始航向稳定 5 秒，"
                    "此时 Excel 时间轴保持不动。"
                )
        elif self.return_pending and not rospy.is_shutdown():
            if self.flight_phase == "hovering_at_50m":
                self.return_pending = False
                self.stage = "airborne"
                self.start_button.setEnabled(True)
                self.set_status("全部飞行器已恢复多旋翼模式并保持当前安全高度。")
            else:
                self.set_status("正在转换回多旋翼并恢复安全悬停。")
        elif playing and self.data and not rospy.is_shutdown():
            with self.reference_clock_lock:
                previous_sim_time = self.last_gui_sim_time
                current_sim_time = self.sim_time
                self.last_gui_sim_time = current_sim_time

            self._update_clock_labels()
            self._update_progressive_plots()
            self._update_communication_matrix()
            self._update_event_indicators(current_sim_time)
            self._update_result_page()
            if (
                previous_sim_time < self.evaluation_start_time
                <= current_sim_time
            ):
                self.set_status(
                    "初始化收敛段结束；现在开始绘制实际/参考曲线并统计误差。"
                )
            if current_sim_time >= self.end_time:
                with self.reference_clock_lock:
                    self.playing = False
                self.trajectory_completed = True
                self.return_pending = True
                self.stage = "returning"
                self.replay_active_publisher.publish(Bool(data=False))
                self.pause_button.setEnabled(False)
                self.controller_mode_combo.setEnabled(True)
                self.paper_scenario_combo.setEnabled(self.paper_mode)
                self._log_control_summary()
                self._update_result_page(force=True)
                self.set_status("PX4 物理飞行轨迹执行完成，正在恢复多旋翼悬停。")

    def _event_flags(self, name, row, schedule_time):
        uav_index = UAV_NAMES.index(name)
        paper_schedule = self._paper_schedule_at(schedule_time)
        if paper_schedule is not None:
            fault = bool(paper_schedule["fault_flags"][uav_index])
            dos = bool(paper_schedule["dos_flags"][uav_index])
            leader_link_dos = (
                uav_index in LEADER_GATED_RECEIVERS
                and not paper_schedule["leader_links"][uav_index]
            )
        else:
            leader_link_dos = (
                uav_index in LEADER_GATED_RECEIVERS
                and not self._leader_links_at(schedule_time)[uav_index]
            )
            fault = bool(row["Fault_Flag"])
            dos = bool(row["DoS_Flag"]) or leader_link_dos
        return fault, dos

    def _update_event_indicators(self, current_sim_time):
        for name, rows in self.data.items():
            index = bisect_right(
                self.reference_times,
                current_sim_time + 1e-9,
            ) - 1
            index = max(0, min(index, len(rows) - 1))
            fault, dos = self._event_flags(
                name, rows[index], current_sim_time
            )
            self._set_indicator(name, "fault", fault)
            self._set_indicator(name, "dos", dos)

    def _publish_row(
        self,
        name,
        row,
        event_time=None,
        update_gui=True,
    ):
        stamp = rospy.Time.now()
        roll, pitch, yaw = row_to_rpy(row)
        quaternion = quaternion_from_euler(roll, pitch, yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "world"
        odom.child_frame_id = "%s/base_link" % name.lower()
        odom.pose.pose.position.x = self._plot_value(name, row, "x")
        odom.pose.pose.position.y = self._plot_value(name, row, "y")
        odom.pose.pose.position.z = self._plot_value(name, row, "h")
        odom.pose.pose.orientation = Quaternion(*quaternion)
        linear_x, linear_y, linear_z = row_to_body_velocity(row)
        angular_x, angular_y, angular_z = row_to_body_rates(row)
        odom.twist.twist.linear.x = linear_x
        odom.twist.twist.linear.y = linear_y
        odom.twist.twist.linear.z = linear_z
        odom.twist.twist.angular.x = angular_x
        odom.twist.twist.angular.y = angular_y
        odom.twist.twist.angular.z = angular_z
        self.odom_publishers[name].publish(odom)
        self.reference_publishers[name].publish(odom)

        # Reference values come from the selected Excel row, while attack and
        # fault scheduling follows the same continuous experiment clock used
        # by /uav_sim/sim_time and the communication matrix.
        schedule_time = float(
            row["Time"] if event_time is None else event_time
        )
        fault, dos = self._event_flags(name, row, schedule_time)
        state_values = [row[column] for column in COLUMNS]
        state_values[COLUMNS.index("Fault_Flag")] = 1.0 if fault else 0.0
        state_values[COLUMNS.index("DoS_Flag")] = 1.0 if dos else 0.0
        self.state_publishers[name].publish(
            Float64MultiArray(data=state_values)
        )
        self.fault_publishers[name].publish(Bool(data=fault))
        self.dos_publishers[name].publish(Bool(data=dos))
        if update_gui:
            self._set_indicator(name, "fault", fault)
            self._set_indicator(name, "dos", dos)

    def _paint_communication_cell(
        self, sender, receiver, status, structural=None
    ):
        item = self.communication_cells[(sender, receiver)]
        if sender == receiver:
            text, background, foreground = "—", "#1A1C26", "#7F8C8D"
        elif structural is False:
            text, background, foreground = "∅", "#1A1C26", "#64748B"
        elif status is None:
            text, background, foreground = "N/A", "#1A1C26", "#94A3B8"
        elif float(status) >= 0.5:
            text, background, foreground = "ON", "#14532D", "#4ADE80"
        else:
            text, background, foreground = "DoS", "#7F1D1D", "#FCA5A5"
        item.setText(text)
        item.setBackground(QColor(background))
        item.setForeground(QColor(foreground))

    def _update_communication_matrix(self, force=False):
        with self.reference_clock_lock:
            current_sim_time = self.sim_time
            playing = self.playing
        leader_base = [
            receiver in LEADER_GATED_RECEIVERS
            for receiver in range(len(UAV_NAMES))
        ]
        paper_schedule = self._paper_schedule_at(current_sim_time)
        leader_scheduled = (
            list(paper_schedule["leader_links"])
            if paper_schedule is not None
            else self._leader_links_at(current_sim_time)
        )
        if force or leader_scheduled != self.last_leader_link_schedule:
            self.leader_link_status_publisher.publish(
                Float64MultiArray(
                    data=[1.0 if value else 0.0 for value in leader_scheduled]
                )
            )
            self.last_leader_link_schedule = list(leader_scheduled)

        if not self.communication_data and paper_schedule is None:
            if force:
                matrix = []
                for sender in range(len(UAV_NAMES)):
                    for receiver in range(len(UAV_NAMES)):
                        self._paint_communication_cell(sender, receiver, None)
                        matrix.append(0.0)
                self.link_status_publisher.publish(
                    Float64MultiArray(data=matrix)
                )
            follower_status = [
                [False for _ in UAV_NAMES] for _ in UAV_NAMES
            ]
            self.communication_topology.set_link_states(
                self._topology_matrix(self.base_link_matrix, leader_base),
                self._topology_matrix(follower_status, leader_scheduled),
                live=False,
            )
            return

        if paper_schedule is not None:
            index = tuple(
                list(paper_schedule["active_dos"])
                + list(paper_schedule["active_faults"])
            )
            scheduled_matrix = [
                list(row) for row in paper_schedule["links"]
            ]
        else:
            index = bisect_right(
                self.communication_times, current_sim_time + 1e-9
            ) - 1
            index = max(0, min(index, len(self.communication_data) - 1))
            row = self.communication_data[index]
            scheduled_matrix = [
                [False for _ in UAV_NAMES] for _ in UAV_NAMES
            ]
            for sender in range(len(UAV_NAMES)):
                for receiver in range(len(UAV_NAMES)):
                    link_name = "a%d%d" % (sender + 1, receiver + 1)
                    scheduled_matrix[sender][receiver] = (
                        False if sender == receiver
                        else float(row[link_name]) >= 0.5
                    )
        flat_matrix = []
        for sender in range(len(UAV_NAMES)):
            for receiver in range(len(UAV_NAMES)):
                status = bool(scheduled_matrix[sender][receiver])
                flat_matrix.append(float(status))
                self._paint_communication_cell(
                    sender,
                    receiver,
                    status,
                    structural=self.base_link_matrix[sender][receiver],
                )

        index_changed = index != self.communication_index
        if force or index_changed:
            self.communication_index = index
            self.link_status_publisher.publish(
                Float64MultiArray(data=flat_matrix)
            )

        with self.telemetry_lock:
            effective = (
                [list(row) for row in self.effective_link_status]
                if self.effective_link_status is not None
                else None
            )
            effective_age = (
                time.monotonic() - self.effective_link_stamp
                if self.effective_link_stamp
                else float("inf")
            )
            effective_leader = (
                list(self.effective_leader_link_status)
                if self.effective_leader_link_status is not None
                else None
            )
            effective_leader_age = (
                time.monotonic() - self.effective_leader_link_stamp
                if self.effective_leader_link_stamp
                else float("inf")
            )
        use_live = (
            playing
            and effective is not None
            and effective_leader is not None
            and effective_age <= 0.5
            and effective_leader_age <= 0.5
        )
        display_matrix = effective if use_live else scheduled_matrix
        display_leader = (
            effective_leader if use_live else leader_scheduled
        )
        self.communication_topology.set_link_states(
            self._topology_matrix(self.base_link_matrix, leader_base),
            self._topology_matrix(display_matrix, display_leader),
            live=use_live,
        )

    def _set_indicator(self, name, kind, active):
        if self.indicator_states[name][kind] == active:
            return
        self.indicator_states[name][kind] = active
        indicator = self.indicators[name][kind]
        if active is None:
            text, color, background = "等待数据", "#94A3B8", "#0F111A"
        elif active and kind == "dos":
            text, color, background = "DoS 中断", "#FCA5A5", "#7F1D1D"
        elif active:
            text, color, background = "执行器故障", "#FCA5A5", "#7F1D1D"
        else:
            text, color, background = "正常", "#4ADE80", "#14532D"
        indicator.setText(text)
        indicator.setStyleSheet(
            "QLabel { background-color: %s; color: %s; border: 1px solid %s; "
            "border-radius: 4px; padding: 4px 8px; font-weight: 600; font-size: 22px; }"
            % (background, color, color)
        )

    def _shutdown_backend(self):
        if self._closing:
            return
        self._closing = True
        with self.reference_clock_lock:
            self.playing = False
        self.taking_off = False
        self.replay_active_publisher.publish(Bool(data=False))
        self.playback_timer.stop()
        self.reference_timer.shutdown()
        if self.backend_process and self.backend_process.poll() is None:
            try:
                os.killpg(self.backend_process.pid, signal.SIGINT)
                self.backend_process.wait(timeout=5.0)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(self.backend_process.pid, signal.SIGTERM)
                except OSError:
                    pass
        cleanup_stale_uav_sim_processes()
        if not rospy.is_shutdown():
            rospy.signal_shutdown("GUI closed")

    def closeEvent(self, event):
        self._shutdown_backend()
        event.accept()


def main():
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    app.setFont(QFont("Microsoft YaHei", 18))
    rospy.init_node("uav_excel_sim_gui", disable_signals=True)
    cleanup_stale_uav_sim_processes()
    window = UavExcelSimGui()
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window.showMaximized()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
