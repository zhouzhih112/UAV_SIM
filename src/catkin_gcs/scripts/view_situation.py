#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import subprocess
import cv2
import os
import math
from cv_bridge import CvBridge
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QPainter, QColor, QPen, QBrush, QImage, QPixmap, QFont

# 🌟 核心：ROS 消息类型导入
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, NavSatFix

from qgc_map.qgc_map_widget import QGCMapWidget

# =========================================================
# 姿态解算工具
# =========================================================
def get_yaw_from_q(q):
    """将 ROS 位姿的四元数(Quaternion)解算为偏航角 Yaw(弧度)"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

# =========================================================
# 🌟 实际部署无人机清单读取（任务管理「确认配置并部署仿真」时写出）
# =========================================================
def read_configured_uav_ids():
    """读取 ~/.swarm_coords.txt 中实际部署的无人机 ID。"""
    ids = []
    full = os.path.expanduser("~/.swarm_coords.txt")
    try:
        if os.path.exists(full):
            with open(full, 'r', encoding='utf-8') as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith('#'):
                        continue
                    parts = line.split()
                    if parts:
                        ids.append(int(parts[0]))
    except Exception:
        pass
    return sorted(set(ids))

def read_configured_uav_positions():
    """读取 ~/.swarm_coords.txt 中每架无人机的部署位置 {uav_id: (x, y, z)}。"""
    pos = {}
    full = os.path.expanduser("~/.swarm_coords.txt")
    try:
        if os.path.exists(full):
            with open(full, 'r', encoding='utf-8') as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith('#'):
                        continue
                    parts = line.split()
                    if len(parts) >= 4:
                        try:
                            pos[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
                        except ValueError:
                            pass
    except Exception:
        pass
    return pos

# =========================================================
# 支持鼠标点击呼出放大视图的自定义视频标签
# =========================================================
class ClickableVideoLabel(QLabel):
    clicked = pyqtSignal(int)

    def __init__(self, uav_id, parent=None):
        super().__init__(parent)
        self.uav_id = uav_id
        # 鼠标悬浮时变成小手指，提示用户可点击
        self.setCursor(Qt.PointingHandCursor)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clicked.emit(self.uav_id)
        super().mousePressEvent(event)

# =========================================================
# 🌟 修正：独立悬浮的高分辨率载荷监控窗口
# =========================================================
class EnlargedVideoWindow(QDialog):
    def __init__(self, uav_id, parent=None):
        super().__init__(parent)
        self.uav_id = uav_id
        self.setWindowTitle(f"【UAV-{uav_id}】高分辨率载荷监控独立视图")
        self.resize(800, 600)
        self.setStyleSheet("background-color: #050505; color: white;")
        
        # 🌟 修复点 1：将拼写错误的 WindowStaysHint 修正为标准的 WindowStaysOnTopHint
        self.setWindowFlags(Qt.Window | Qt.WindowStaysOnTopHint)
        
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        
        self.video_lbl = QLabel("等待高分辨率视频流接入...")
        self.video_lbl.setAlignment(Qt.AlignCenter)
        self.video_lbl.setStyleSheet("font-size: 20px; color: #7F8C8D;")
        layout.addWidget(self.video_lbl)
        
    def update_image(self, qimg):
        # 🌟 防呆保护：如果窗口刚创建，尺寸还未完全初始化完毕，给一个保底的缩放宽高
        w = max(self.video_lbl.width(), 100)
        h = max(self.video_lbl.height(), 100)
        
        # 按大窗口的比例高清缩放
        pixmap = QPixmap.fromImage(qimg).scaled(w, h, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        
        # 在大屏上绘制更大的绿色 OSD 状态字
        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing)
        
        # 半透明黑色底板
        painter.setBrush(QBrush(QColor(0, 0, 0, 180)))
        painter.setPen(Qt.NoPen)
        painter.drawRect(15, 15, 150, 40)
        
        # 绿色醒目文字
        painter.setPen(QPen(QColor("#2ECC71")))
        painter.setFont(QFont("Microsoft YaHei", 14, QFont.Bold))
        painter.drawText(25, 42, f"● UAV-{self.uav_id} 在线")
        painter.end()
        
        self.video_lbl.setPixmap(pixmap)


# =========================================================
# 态势感知与载荷监控主组件
# =========================================================
class SituationView(QWidget):
    image_signal = pyqtSignal(int, QImage)
    global_position_signal = pyqtSignal(int, float, float, float)

    def __init__(self, main_window):
        super().__init__()
        self.main_window = main_window
        # 载荷和 ENU 表继续按实际部署清单动态构建。
        # QGC helper 会独立监听系统支持的 UAV-0..UAV-8。
        self.uav_ids = read_configured_uav_ids()
        self._uav_row = {uid: i for i, uid in enumerate(self.uav_ids)}
        # 🌟 用部署坐标初始化位置，即使无 ROS 位姿也能在态势图上画出无人机
        self.uav_positions = read_configured_uav_positions()
        self.uav_global_positions = {}
        self._gps_announced = set()
        self.bridge = CvBridge()
        self.video_labels = []

        self.enlarged_windows = {}

        self.init_ui()
        self.image_signal.connect(self.update_video_screen)
        self.global_position_signal.connect(self._apply_global_position)
        self.init_ros_subs()

        self.update_timer = QTimer(self)
        self.update_timer.timeout.connect(self.update_situation)
        self.update_timer.start(100)

    def log(self, msg):
        self.main_window.log(msg)

    def init_ui(self):
        self.setStyleSheet("QWidget { background-color: #0F111A; color: #E0E0E0; }")
        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(15, 15, 15, 15)

        self.tabs = QTabWidget()
        self.tabs.setStyleSheet("""
            QTabWidget::pane { border: 1px solid #2C3E50; background-color: #1A1C26; border-radius: 4px; }
            QTabBar::tab {
                background: #0F111A;
                color: #7F8C8D;

                /* 1. 保持大字体 */
                font-size: 25px;

                /* 2. 增加高度以容纳大字体 */
                height: 50px;

                /* 3. 宽度适当加宽，防止文字左右被挤压 */
                width: 140px;

                /* 4. 减小上下内边距，给文字腾出空间 */
                padding: 5px 10px;

                font-weight: bold;
                border: 1px solid #2C3E50;
            }
            QTabBar::tab:selected { background: #2980B9; color: white; }
            QTabBar::tab:hover:!selected { background: #1E222D; }
        """)
        self.tab_payload = QWidget()
        self.tab_tracking = QWidget()
        
        self.init_payload_tab()
        self.init_tracking_tab()

        self.tabs.addTab(self.tab_payload, "载荷显示")
        self.tabs.addTab(self.tab_tracking, "态势跟踪")

        main_layout.addWidget(self.tabs)

    # =========================================================
    # 🌟 动态无人机数量同步与渲染（新增）
    # =========================================================
    def showEvent(self, event):
        super().showEvent(event)
        # 进入态势页面时重新读取实际部署清单，数量变化则热刷新渲染区与订阅
        new_ids = read_configured_uav_ids()
        if new_ids and set(new_ids) != set(self.uav_ids):
            self.uav_ids = new_ids
            self._uav_row = {uid: i for i, uid in enumerate(self.uav_ids)}
            self._fill_video_grid()
            self._fill_payload_table()
            self._fill_pos_table()
            self.uav_positions = read_configured_uav_positions()
            self._subscribe_uavs()

    def _fill_video_grid(self):
        # 清空旧标签后按实际无人机数量重建
        while self.video_grid.count():
            item = self.video_grid.takeAt(0)
            w = item.widget()
            if w is not None:
                w.deleteLater()
        self.video_labels = []
        for idx, uid in enumerate(self.uav_ids):
            lbl = ClickableVideoLabel(uid)
            lbl.setText(f"节点 UAV-{uid} 链路断开\n[等待视频流接入...]")
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setMinimumSize(480, 320)
            lbl.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            lbl.setStyleSheet("background-color: #121212; border: 1px solid #2C3E50; border-radius: 4px; color: #7F8C8D; font-size: 14px;")
            lbl.clicked.connect(self.show_enlarged_video)
            self.video_grid.addWidget(lbl, idx // 3, idx % 3)
            self.video_labels.append(lbl)

    def _fill_payload_table(self):
        self.payload_table.setRowCount(len(self.uav_ids))
        for row, uid in enumerate(self.uav_ids):
            item_id = QTableWidgetItem(f"UAV-{uid}")
            item_id.setTextAlignment(Qt.AlignCenter)
            item_status = QTableWidgetItem("静默 (Offline)")
            item_status.setTextAlignment(Qt.AlignCenter)
            item_yolo = QTableWidgetItem("0")
            item_yolo.setTextAlignment(Qt.AlignCenter)
            self.payload_table.setItem(row, 0, item_id)
            self.payload_table.setItem(row, 1, item_status)
            self.payload_table.setItem(row, 2, item_yolo)

    def _fill_pos_table(self):
        self.pos_table.setRowCount(len(self.uav_ids))
        for row in range(len(self.uav_ids)):
            for j in range(4):
                item = QTableWidgetItem()
                item.setTextAlignment(Qt.AlignCenter)
                self.pos_table.setItem(row, j, item)

    # =========================================================
    # 模块 1：光学载荷监控
    # =========================================================
    def init_payload_tab(self):
        layout = QHBoxLayout(self.tab_payload)
        layout.setContentsMargins(15, 15, 15, 15)
        layout.setSpacing(20)

        self.scroll_video = QScrollArea()
        self.scroll_video.setWidgetResizable(True)
        self.scroll_video.setStyleSheet("QScrollArea { border: 2px solid #34495E; border-radius: 8px; background-color: #050505; }")
        
        self.video_container = QWidget()
        self.video_container.setStyleSheet("background-color: #050505;")
        self.video_grid = QGridLayout(self.video_container)
        self.video_grid.setSpacing(10)

        self._fill_video_grid()
        
        self.scroll_video.setWidget(self.video_container)
        
        data_panel = QGroupBox("载荷状态显示")
        data_panel.setStyleSheet("""
            QGroupBox { border: 2px solid #8E44AD; border-radius: 6px; font-weight: bold; color: #9B59B6; font-size: 15px; padding-top: 25px; }
            QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; left: 15px; padding: 0 5px; }
        """)
        data_layout = QVBoxLayout(data_panel)
        data_layout.setContentsMargins(15, 15, 15, 15)
        data_layout.setSpacing(12)
        
        self.payload_table = QTableWidget(len(self.uav_ids), 3)
        self.payload_table.setHorizontalHeaderLabels(['节点 ID', '链路状态', '目标识别数'])
        self.payload_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.payload_table.setStyleSheet("""
            QTableWidget { background-color: #1E1E1E; color: #E0E0E0; border: none; font-size: 18px; }
            QHeaderView::section { background-color: #2C3E50; color: #5DADE2; font-size: 12px; font-weight: bold; height: 35px; }
        """)

        self._fill_payload_table()
        
        data_layout.addWidget(self.payload_table)

        layout.addWidget(self.scroll_video, stretch=3)
        layout.addWidget(data_panel, stretch=1)

    # =========================================================
    # 🌟 修正：独立放大窗口调度器
    # =========================================================
    def show_enlarged_video(self, uav_id):
        if uav_id not in self.enlarged_windows:
            # 🌟 修复点 2：将 parent 变更为 self.window()（即大系统的顶级 QMainWindow）
            # 从而防止嵌套在多级组件和选项卡内部时弹窗被遮挡
            win = EnlargedVideoWindow(uav_id, self.window())
            win.finished.connect(lambda: self.enlarged_windows.pop(uav_id, None))
            self.enlarged_windows[uav_id] = win
            win.show()
        else:
            self.enlarged_windows[uav_id].raise_()
            self.enlarged_windows[uav_id].activateWindow()

    # =========================================================
    # 模块 2：QGroundControl 地图态势与控制台输出
    # =========================================================
    def init_tracking_tab(self):
        layout = QHBoxLayout(self.tab_tracking)
        layout.setContentsMargins(15, 15, 15, 15)
        layout.setSpacing(20)

        map_group = QGroupBox("集群战术态势图 (QGroundControl / WGS84)")
        map_group.setStyleSheet("""
            QGroupBox { border: 2px solid #2ECC71; border-radius: 6px; font-weight: bold; color: #2ECC71; font-size: 15px; padding-top: 25px; }
            QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; left: 15px; padding: 0 5px; }
        """)
        map_layout = QVBoxLayout(map_group)
        map_layout.setContentsMargins(15, 15, 15, 15)
        
        self.map_view = QGCMapWidget(log_callback=self.log, parent=map_group)
        map_layout.addWidget(self.map_view)

        ctrl_panel = QFrame()
        ctrl_panel.setFixedWidth(380)
        ctrl_layout = QVBoxLayout(ctrl_panel)
        ctrl_layout.setContentsMargins(0, 0, 0, 0)
        ctrl_layout.setSpacing(12)

        lbl_title = QLabel("空间三维坐标遥测 (米)")
        lbl_title.setStyleSheet("font-size: 16px; font-weight: bold; color: #5DADE2; padding-left: 2px;")
        ctrl_layout.addWidget(lbl_title)

        self.pos_table = QTableWidget(len(self.uav_ids), 4)
        self.pos_table.setHorizontalHeaderLabels(['节点 ID', 'X (m)', 'Y (m)', '海拔 (m)'])
        self.pos_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.pos_table.setStyleSheet("""
            QTableWidget { background-color: #1E1E1E; color: #E0E0E0; font-size: 18px; border: 1px solid #34495E; }
            QHeaderView::section { background-color: #2C3E50; color: #5DADE2; font-size: 12px; font-weight: bold; height: 35px; }
        """)

        self._fill_pos_table()

        ctrl_layout.addWidget(self.pos_table)

        btn_qgc = QPushButton("启动地面控制站 (QGC)")
        btn_qgc.setStyleSheet("""
            QPushButton { background-color: #E67E22; color: white; font-weight: bold; font-size: 16px; height: 50px; border-radius: 6px; }
            QPushButton:hover { background-color: #D35400; }
        """)
        btn_qgc.clicked.connect(self.launch_qgc)
        ctrl_layout.addWidget(btn_qgc)

        btn_center = QPushButton("定位集群")
        btn_center.setStyleSheet("""
            QPushButton { background-color: #2980B9; color: white; font-weight: bold; font-size: 16px; height: 50px; border-radius: 6px; }
            QPushButton:hover { background-color: #3498DB; }
        """)
        btn_center.clicked.connect(self.center_on_swarm)
        ctrl_layout.addWidget(btn_center)

        layout.addWidget(map_group, stretch=1)
        layout.addWidget(ctrl_panel)

    # =========================================================
    # ROS 节点通信链路
    # =========================================================
    def init_ros_subs(self):
        self._subscribers = []
        self._subscribe_uavs()

    def _subscribe_uavs(self):
        # 取消旧订阅后，只监听实际部署的无人机话题
        for sub in getattr(self, '_subscribers', []):
            try:
                sub.unregister()
            except Exception:
                pass
        self._subscribers = []
        for uid in self.uav_ids:
            self._subscribers.append(rospy.Subscriber(
                f"/plane_{uid}/mavros/local_position/pose", PoseStamped,
                self.pose_cb, callback_args=uid))
            self._subscribers.append(rospy.Subscriber(
                f"/plane_{uid}/mavros/global_position/global", NavSatFix,
                self.global_position_cb, callback_args=uid, queue_size=1))
            potential_topics = [
                f"/plane_{uid}/plane_{uid}/gimbal/camera/image_raw",
                f"/plane_{uid}/camera/rgb/image_raw",
                f"/iris_{uid}/usb_cam/image_raw",
                f"/plane_{uid}/usb_cam/image_raw",
                f"/cgo3_camera_{uid}/image_raw"
            ]
            for t in potential_topics:
                self._subscribers.append(rospy.Subscriber(t, Image, self.image_cb, callback_args=uid))

    def pose_cb(self, msg, uav_id):
        yaw = get_yaw_from_q(msg.pose.orientation)
        self.uav_positions[uav_id] = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, yaw)

    def global_position_cb(self, msg, uav_id):
        """ROS callback: validate and queue GPS data without touching Qt widgets."""
        values = (msg.latitude, msg.longitude, msg.altitude)
        if not all(math.isfinite(value) for value in values):
            return
        if abs(msg.latitude) > 90.0 or abs(msg.longitude) > 180.0:
            return
        if abs(msg.latitude) < 1e-8 and abs(msg.longitude) < 1e-8:
            return
        if msg.status.status < 0:
            return
        self.global_position_signal.emit(uav_id, *values)

    def _apply_global_position(self, uav_id, latitude, longitude, altitude):
        """Qt GUI thread slot; retain WGS84 state for diagnostics and UI use."""
        self.uav_global_positions[uav_id] = (latitude, longitude, altitude)
        if uav_id not in self._gps_announced:
            self._gps_announced.add(uav_id)
            self.log(f"[QGC Map] UAV-{uav_id} GPS available")

    def image_cb(self, msg, uav_id):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "rgb8")
            h, w, c = cv_img.shape
            qimg = QImage(cv_img.data, w, h, w * c, QImage.Format_RGB888).copy()
            self.image_signal.emit(uav_id, qimg)
        except Exception as e:
            pass 

    # =========================================================
    # 图形系统渲染引擎 (UI 线程安全)
    # =========================================================
    def update_video_screen(self, uav_id, qimg):
        row = self._uav_row.get(uav_id)
        if row is None:
            return
        lbl = self.video_labels[row]
        pixmap = QPixmap.fromImage(qimg).scaled(lbl.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)

        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setBrush(QBrush(QColor(0, 0, 0, 150)))
        painter.setPen(Qt.NoPen)
        painter.drawRect(10, 10, 90, 30)
        painter.setPen(QPen(QColor("#F1C40F")))
        painter.setFont(QFont("Microsoft YaHei", 12, QFont.Bold))
        painter.drawText(18, 31, f"UAV-{uav_id}")
        painter.end()

        lbl.setPixmap(pixmap)

        self.payload_table.item(row, 1).setText("在线 (Active)")
        self.payload_table.item(row, 1).setForeground(QBrush(QColor("#2ECC71")))

        if uav_id in self.enlarged_windows:
            self.enlarged_windows[uav_id].update_image(qimg)

    def update_situation(self):
        for uid in self.uav_ids:
            row = self._uav_row[uid]
            position = self.uav_positions.get(uid, (0.0, 0.0, 0.0, 0.0))
            if len(position) == 3:
                x, y, z = position
            else:
                x, y, z, _yaw = position
            self.pos_table.item(row, 0).setText(f"UAV-{uid}")
            self.pos_table.item(row, 1).setText(f"{x:.1f}")
            self.pos_table.item(row, 2).setText(f"{y:.1f}")
            self.pos_table.item(row, 3).setText(f"{z:.1f}")

    def center_on_swarm(self):
        if not self.uav_global_positions:
            self.log("[QGC Map] 尚无有效 GPS，暂时无法定位集群")
        self.map_view.center_on_swarm()

    # =========================================================
    # 外部工具进程 management
    # =========================================================
    def launch_qgc(self):
        self.log("[系统] 正在请求启动 QGroundControl 地面站进程...")
        qgc_path = os.path.expanduser("~/桌面/QGroundControl.AppImage")
        
        if not os.path.exists(qgc_path):
            self.log(f"[异常] 未找到 QGC 核心程序，请检查路径: {qgc_path}")
            return

        try:
            clean_env = os.environ.copy()
            toxic_keys = [
                'QT_PLUGIN_PATH', 
                'QT_QPA_PLATFORM_PLUGIN_PATH', 
                'LD_LIBRARY_PATH'
            ]
            for key in toxic_keys:
                if key in clean_env:
                    del clean_env[key]
                    self.log(f"[系统] 已清理冲突的环境变量: {key}")
            
            subprocess.Popen(
                [qgc_path], 
                env=clean_env, 
                stdout=subprocess.DEVNULL, 
                stderr=subprocess.DEVNULL
            )
            self.log("[系统] QGroundControl 进程启动成功！")
            
        except PermissionError:
            self.log("[权限异常] QGroundControl.AppImage 缺少可执行权限。请在终端运行: chmod +x ~/桌面/QGroundControl.AppImage")
        except Exception as e:
            self.log(f"[异常] QGroundControl 进程拉起失败。详情: {e}")

    def closeEvent(self, event):
        self.map_view.shutdown()
        super().closeEvent(event)
