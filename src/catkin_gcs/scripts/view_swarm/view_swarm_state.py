# view_swarm/view_swarm_state.py
# -*- coding: utf-8 -*-

import os
import sys
import math
import json
import random # 用于无ROS信号时的仿真降级演示
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QColor

# 尝试安全拦截 ROS 核心总线，如脱离机载环境则自动转为内建虚拟遥测引擎
try:
    import rospy
    from sensor_msgs.msg import NavSatFix
    from geometry_msgs.msg import TwistStamped
    from mavros_msgs.msg import State
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

# =========================================================
# 无组建集群时的占位选项
# =========================================================
NO_CLUSTER_NAME = "无集群"

class SwarmStateView(QWidget):
    def __init__(self, main_window=None):
        super().__init__()
        self.main_window = main_window
        
        # 🌟 全局集群数据核心总线字典
        # 格式: { uav_id: {"lon": 0.0, "lat": 0.0, "alt": 0.0, "speed": 0.0, "mode": "OFFBOARD"} }
        self.uav_telemetry_database = {}
        
        self.init_ui()
        self.init_ros_or_sim()

        # 🌟 启动 100ms 高频刷新定时器，数据与 UI 渲染解耦隔离
        self.ui_refresh_timer = QTimer(self)
        self.ui_refresh_timer.timeout.connect(self.refresh_table_ui)
        self.ui_refresh_timer.start(100)

        # 🌟 定时热刷新：任务分配写入集群名单文件后，无需手动切页即可自动识别
        self.cluster_refresh_timer = QTimer(self)
        self.cluster_refresh_timer.timeout.connect(self._poll_cluster_file)
        self.cluster_refresh_timer.start(2000)

    def log(self, msg):
        if self.main_window and hasattr(self.main_window, 'log'):
            self.main_window.log(msg)
        else:
            print(msg)

    def showEvent(self, event):
        """切入本页时热重载集群名单，紧跟任务分配写入的最新数据。"""
        super().showEvent(event)
        self.load_initial_allocations()

    def _poll_cluster_file(self):
        """检测集群名单文件是否变化，有变化才重载下拉框，避免打断用户当前选择。"""
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            names = []
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                    if isinstance(data, dict):
                        names = sorted(data.keys())
        except Exception:
            names = []

        current_real = [self.combo_swarm.itemText(i) for i in range(self.combo_swarm.count()) if self.combo_swarm.itemText(i) != NO_CLUSTER_NAME]
        if set(current_real) != set(names):
            self.load_initial_allocations()

    def init_ui(self):
        self.setStyleSheet("QWidget { background-color: #0F111A; color: #E0E0E0; }")
        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(15, 15, 15, 15)
        main_layout.setSpacing(15)

        # =========================================================
        # 顶部栏：集群切换总线
        # =========================================================
        top_bar = QFrame()
        top_bar.setStyleSheet("QFrame { background-color: #1A1C26; border-radius: 6px; border: 1px solid #2C3E50; }")
        top_layout = QHBoxLayout(top_bar)
        top_layout.setContentsMargins(15, 10, 15, 10)
        top_layout.setSpacing(15)

        lbl_select = QLabel("目标监控集群:")
        lbl_select.setStyleSheet("font-size:  20px; font-weight: bold; color: #3498DB; border: none;")
        top_layout.addWidget(lbl_select)

        # 🌟 动态装载的集群选择框
        self.combo_swarm = QComboBox()
        self.combo_swarm.setStyleSheet("""
            QComboBox { background-color: #121212; border: 1px solid #34495E; color: #2ECC71; padding: 6px 15px; font-size:  20px; font-weight: bold; min-width: 150px; }
            QComboBox QAbstractItemView { background-color: #1A1C26; color: white; selection-background-color: #2980B9; }
        """)
        self.combo_swarm.currentIndexChanged.connect(self.on_swarm_changed)
        top_layout.addWidget(self.combo_swarm)
        
        top_layout.addStretch()
        
        self.lbl_status_tip = QLabel("遥测接收状态: 正常")
        self.lbl_status_tip.setStyleSheet("color: #2ECC71; font-size: 14px; font-weight: bold; border: none;")
        top_layout.addWidget(self.lbl_status_tip)
        
        main_layout.addWidget(top_bar)

        # =========================================================
        # 主体栏：无人机状态遥测大表
        # =========================================================
        table_group = QGroupBox("实时状态监测面板 (Real-time Telemetry Dashboard)")
        table_group.setStyleSheet("""
            QGroupBox { border: 2px solid #34495E; border-radius: 8px; font-size: 16px; font-weight: bold; color: #5DADE2; padding-top: 25px; }
            QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; left: 15px; padding: 0 5px; }
        """)
        table_layout = QVBoxLayout(table_group)
        table_layout.setContentsMargins(10, 15, 10, 10)

        self.status_table = QTableWidget(0, 6)
        self.status_table.setEditTriggers(QAbstractItemView.NoEditTriggers) # 纯只读数据表
        self.status_table.setSelectionBehavior(QAbstractItemView.SelectRows) 
        self.status_table.setStyleSheet("""
            QTableWidget { background-color: #151722; color: #E0E0E0; gridline-color: #2C3E50; font-size:  20px; border: 1px solid #2C3E50; }
            QHeaderView::section { background-color: #242736; color: #5DADE2; font-size:  20px; font-weight: bold; height: 38px; border: 1px solid #2C3E50; }
            QTableWidget::item { padding: 5px; }
        """)
        
        headers = ['无人机 ID', '经度 (Longitude)', '纬度 (Latitude)', '绝对高度 (m)', '当前速度 (m/s)', '飞行模式']
        self.status_table.setHorizontalHeaderLabels(headers)
        self.status_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.status_table.verticalHeader().setVisible(False) 
        
        table_layout.addWidget(self.status_table)
        main_layout.addWidget(table_group)
        
        # 🌟 UI 初始化最后，调用动态装载，填入真实的下拉框数据
        self.load_initial_allocations()

    # =========================================================
    # 🌟 全自动数据总线读取 (分配名单 + 长机身份)
    # =========================================================
    def load_initial_allocations(self):
        self.combo_swarm.blockSignals(True)
        self.combo_swarm.clear()
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    alloc_data = json.load(f)
                    for swarm_name in sorted(alloc_data.keys()):
                        self.combo_swarm.addItem(swarm_name)
        except Exception:
            pass
            
        # 兜底选项：无组建集群时直接显示"无集群"
        if self.combo_swarm.count() == 0:
            self.combo_swarm.addItem(NO_CLUSTER_NAME)
            
        self.combo_swarm.blockSignals(False)
        if self.combo_swarm.count() > 0:
            self.combo_swarm.setCurrentIndex(0)

    def get_swarm_info(self, swarm_name):
        """动态读取该集群的成员名单和真正的长机ID"""
        active_ids = []
        leader_id = -1
        
        # 1. 读分配名单
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    active_ids = json.load(f).get(swarm_name, [])
        except Exception: 
            pass

        # 2. 读阵型拓扑 (找出长机)
        try:
            topo_file = os.path.expanduser(f"~/.swarm_topology_{swarm_name}.json")
            if os.path.exists(topo_file):
                with open(topo_file, 'r', encoding='utf-8') as f:
                    leader_id = int(json.load(f).get("leader_id", -1))
        except Exception: 
            pass
        
        # 🌟 无组建集群时直接显示"无集群"，不列任何无人机
        if not active_ids:
            return [], -1

        # 🌟 缺拓扑时回落到首个成员作为长机
        if leader_id == -1:
            leader_id = active_ids[0] if active_ids else -1

        return active_ids, leader_id

    # =========================================================
    # 通信底层：ROS 异步接收或虚拟遥测脉搏
    # =========================================================
    def init_ros_or_sim(self):
        # 🌟 只监听已组建集群的成员节点；无集群则不监听任何节点
        all_possible_ids = []
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    all_ids = []
                    for ids in json.load(f).values():
                        all_ids.extend(ids)
                    if all_ids:
                        all_possible_ids = list(set(all_ids))
        except Exception:
            pass

        # 提前初始化字典结构，防止越界报错
        for i in all_possible_ids:
            self.uav_telemetry_database[i] = {
                "lon": -120.7679, "lat": 35.7210, "alt": 0.0, "speed": 0.0, "mode": "CONNECTED"
            }

        if HAS_ROS:
            if all_possible_ids:
                self.log(f"[遥测总线] 成功接入 ROS 总线，监听节点: {list(all_possible_ids)}")
            else:
                self.log("[遥测总线] 已接入 ROS 总线，当前无已组建集群，暂不监听任何节点。")
            for uav_id in all_possible_ids:
                # 注意：这里默认使用了 /plane_X，请根据底层C++实际的话题前缀进行确认
                ns = f"/plane_{uav_id}" 
                rospy.Subscriber(f"{ns}/mavros/global_position/global", NavSatFix, self.ros_gps_cb, callback_args=uav_id)
                rospy.Subscriber(f"{ns}/mavros/local_position/velocity_local", TwistStamped, self.ros_vel_cb, callback_args=uav_id)
                rospy.Subscriber(f"{ns}/mavros/state", State, self.ros_state_cb, callback_args=uav_id)
        else:
            self.log("[遥测总线] 未检测到 ROS 节点，倒换至内建仿真遥测驱动。")
            self.sim_timer = QTimer(self)
            self.sim_timer.timeout.connect(lambda: self.run_sim_telemetry_pulse(all_possible_ids))
            self.sim_timer.start(500)

    # --- ROS 异步多路复用监听回调 ---
    def ros_gps_cb(self, msg, uav_id):
        if uav_id in self.uav_telemetry_database:
            self.uav_telemetry_database[uav_id]["lon"] = msg.longitude
            self.uav_telemetry_database[uav_id]["lat"] = msg.latitude
            self.uav_telemetry_database[uav_id]["alt"] = msg.altitude

    def ros_vel_cb(self, msg, uav_id):
        if uav_id in self.uav_telemetry_database:
            vx = msg.twist.linear.x
            vy = msg.twist.linear.y
            vz = msg.twist.linear.z
            self.uav_telemetry_database[uav_id]["speed"] = math.sqrt(vx*vx + vy*vy + vz*vz)

    def ros_state_cb(self, msg, uav_id):
        if uav_id in self.uav_telemetry_database:
            self.uav_telemetry_database[uav_id]["mode"] = msg.mode

    # --- 离线降级仿真遥测脉搏 (适配动态ID) ---
    def run_sim_telemetry_pulse(self, active_ids):
        for i in active_ids:
            if i in self.uav_telemetry_database:
                self.uav_telemetry_database[i]["lon"] += random.uniform(-0.00005, 0.00005)
                self.uav_telemetry_database[i]["lat"] += random.uniform(-0.00005, 0.00005)
                self.uav_telemetry_database[i]["alt"] = round(random.uniform(49.0, 51.0), 2)
                self.uav_telemetry_database[i]["speed"] = round(random.uniform(9.8, 10.5), 2)
                self.uav_telemetry_database[i]["mode"] = "OFFBOARD"

    # =========================================================
    # 界面更新与数据渲染
    # =========================================================
    def on_swarm_changed(self):
        swarm = self.combo_swarm.currentText()
        if swarm:
            self.log(f"[状态控制] 切换监控视图：正在拉取 [{swarm}] 数据流...")
        self.refresh_table_ui()

    def refresh_table_ui(self):
        swarm_text = self.combo_swarm.currentText()
        if not swarm_text: return
        
        # 🌟 直接从数据总线要名单和长机 ID！完全告别硬编码！
        active_uav_ids, leader_id = self.get_swarm_info(swarm_text)

        self.status_table.setRowCount(len(active_uav_ids))

        for row_idx, uav_id in enumerate(active_uav_ids):
            data = self.uav_telemetry_database.get(uav_id, {"lon":0, "lat":0, "alt":0, "speed":0, "mode":"OFFLINE"})
            
            # 🌟 精准标红真正的领机
            is_leader = (uav_id == leader_id)
            id_str = f"UAV-{uav_id} [领航长机]" if is_leader else f"UAV-{uav_id} (僚机)"
            item_id = QTableWidgetItem(id_str)

            if is_leader:
                item_id.setForeground(QColor("#E74C3C"))
                item_id.setFont(QFont("Microsoft YaHei", 10, QFont.Bold))
            else:
                item_id.setForeground(QColor("#3498DB"))

            item_lon = QTableWidgetItem(f"{data['lon']:.7f}")
            item_lat = QTableWidgetItem(f"{data['lat']:.7f}")
            item_alt = QTableWidgetItem(f"{data['alt']:.2f}")
            item_speed = QTableWidgetItem(f"{data['speed']:.2f}")
            
            item_mode = QTableWidgetItem(str(data['mode']))
            if "OFFBOARD" in str(data['mode']) or "CONNECTED" in str(data['mode']):
                item_mode.setForeground(QColor("#2ECC71"))
            else:
                item_mode.setForeground(QColor("#F1C40F"))

            # 样式美化与对齐
            for col_idx, item in enumerate([item_id, item_lon, item_lat, item_alt, item_speed, item_mode]):
                item.setTextAlignment(Qt.AlignCenter)
                item.setBackground(QColor("#151722"))
                self.status_table.setItem(row_idx, col_idx, item)

