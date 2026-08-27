# view_swarm_control.py
# -*- coding: utf-8 -*-

import os
import json
import math
import time
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, QTimer, QPointF
from PyQt5.QtGui import QPainter, QColor, QPen, QBrush, QPolygonF

try:
    import rospy
    from std_msgs.msg import Int32, String
    from geometry_msgs.msg import PoseStamped
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

# =========================================================
# 姿态解算工具
# =========================================================
def get_yaw_from_q(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

# =========================================================
# 二维集群拓扑预览画板组件
# =========================================================
class FormationGraphicsView(QGraphicsView):
    def __init__(self):
        super().__init__()
        self.scene = QGraphicsScene(self)
        self.setScene(self.scene)
        self.scene.setSceneRect(-300, -300, 600, 600)
        self.scale(1, -1) 
        self.setRenderHint(QPainter.Antialiasing) 
        self.setBackgroundBrush(QBrush(QColor("#050505"))) 
        self.setDragMode(QGraphicsView.ScrollHandDrag) 
        self.plane_items = {}

    def wheelEvent(self, event):
        zoom_factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        self.scale(zoom_factor, zoom_factor)

    def draw_formation(self, positions):
        self.scene.clear()
        self.plane_items.clear()

        pen_axis = QPen(QColor("#34495E"), 1, Qt.DashLine)
        self.scene.addLine(-500, 0, 500, 0, pen_axis)
        self.scene.addLine(0, -500, 0, 500, pen_axis)

        pen_link = QPen(QColor("#7F8C8D"), 1.5, Qt.DotLine)
        primary_pos = positions[0] if positions else (0, 0)
        for x, y, is_leader, uav_id in positions:
            if uav_id != positions[0][3]: 
                self.scene.addLine(primary_pos[0], primary_pos[1], x, y, pen_link)

        for x, y, is_leader, uav_id in positions:
            if is_leader:
                brush = QBrush(QColor("#E74C3C")) 
                pen = QPen(QColor("#C0392B"), 2)
                label = f"L-{uav_id}"
            else:
                brush = QBrush(QColor("#3498DB")) 
                pen = QPen(QColor("#2980B9"), 2)
                label = f"F-{uav_id}"

            plane_polygon = QPolygonF([
                QPointF(0.0,  14.0),  
                QPointF(10.0, -4.0),  
                QPointF(3.2,  -4.0),  
                QPointF(4.8, -10.0),  
                QPointF(0.0,  -8.0),  
                QPointF(-4.8,-10.0),  
                QPointF(-3.2, -4.0),  
                QPointF(-10.0,-4.0)   
            ])

            poly_item = self.scene.addPolygon(plane_polygon, pen, brush)
            poly_item.setPos(x, y)
            self.plane_items[uav_id] = poly_item

            text = self.scene.addText(label)
            text.setDefaultTextColor(QColor("#FFFFFF"))
            text.setTransform(text.transform().scale(1, -1)) 
            text.setPos(x - 15, y + 25)

    def update_plane_headings(self, yaws_dict):
        for uav_id, poly in self.plane_items.items():
            if uav_id in yaws_dict:
                yaw_rad = yaws_dict[uav_id]
                heading_deg = math.degrees(yaw_rad) - 90.0 
                poly.setRotation(heading_deg)

# =========================================================
# 自定义编队坐标系导入弹窗
# =========================================================
class CustomFormationDialog(QDialog):
    def __init__(self, parent, uav_ids):
        super().__init__(parent)
        self.setWindowTitle("自定义编队坐标导入 (XYZ/米)")
        self.resize(500, 400)
        self.setStyleSheet("background-color: #1A1C26; color: white;")
        self.uav_ids = uav_ids  
        
        layout = QVBoxLayout(self)
        
        lbl = QLabel(f"请设置相对于长机(Leader)的局部偏移量 (X, Y, Z)\n当前长机: {uav_ids[0]}\n支持直接输入或导入txt/json:")
        lbl.setStyleSheet("color: #E67E22; font-size: 16px; font-weight: bold;")
        layout.addWidget(lbl)
        
        self.txt_data = QTextEdit()
        self.txt_data.setStyleSheet("background-color: #121212; color: #2ECC71; font-size: 16px; border: 1px solid #34495E;")
        
        default_text = ""
        for i, uid in enumerate(uav_ids):
            if i == 0:
                default_text += f"{uid}: 0.0, 0.0, 0.0  # 长机默认在原点\n"
            else:
                default_text += f"{uid}: {i*10.0}, {i*10.0}, 0.0\n"
        self.txt_data.setPlainText(default_text)
        layout.addWidget(self.txt_data)

        btn_import = QPushButton("从文件导入 (.txt/.json)")
        btn_import.setStyleSheet("background-color: #8E44AD; padding: 8px; font-weight: bold;")
        btn_import.clicked.connect(self.import_file)
        layout.addWidget(btn_import)
        
        btn_layout = QHBoxLayout()
        btn_ok = QPushButton("确认生效")
        btn_ok.setStyleSheet("background-color: #27AE60; padding: 10px; font-weight: bold;")
        btn_ok.clicked.connect(self.accept)
        
        btn_cancel = QPushButton("取消")
        btn_cancel.setStyleSheet("background-color: #C0392B; padding: 10px; font-weight: bold;")
        btn_cancel.clicked.connect(self.reject)
        
        btn_layout.addWidget(btn_ok)
        btn_layout.addWidget(btn_cancel)
        layout.addLayout(btn_layout)

    def import_file(self):
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getOpenFileName(self, "导入自定义坐标", "", "所有文件 (*)", options=options)
        if file_path:
            with open(file_path, 'r', encoding='utf-8') as f:
                self.txt_data.setPlainText(f.read())

    def get_custom_offsets(self):
        offsets = {}
        for line in self.txt_data.toPlainText().split('\n'):
            line = line.split('#')[0].strip() 
            if not line or ':' not in line: continue
            try:
                uid_str, coords_str = line.split(':')
                uid = int(uid_str.strip())
                coords = [float(c.strip()) for c in coords_str.split(',')]
                x = coords[0] if len(coords) > 0 else 0.0
                y = coords[1] if len(coords) > 1 else 0.0
                z = coords[2] if len(coords) > 2 else 0.0
                offsets[uid] = (x, y, z)
            except Exception as e:
                pass
        return offsets

# =========================================================
# 集群随动控制主视图
# =========================================================
class SwarmControlView(QWidget):
    
    def __init__(self, main_window=None):
        super().__init__()
        self.main_window = main_window
        self.current_topology = []
        self.saved_topologies = {}
        self.saved_formation_configs = {}
        self.role_pubs = {}
        self.formation_pubs = {}
        self.uav_yaws = {i: 0.0 for i in range(15)}
        self.uav_altitudes = {}
        self.takeoff_commanded = False
        self.takeoff_ready_altitude = 45.0
        self.takeoff_altitude_ready_since = None
        self.formation_settle_seconds = 6.0
        self.custom_formation_data = {}
        self.direct_takeoff_uav_ids = []  # 🌟 通用状态机直飞时记录的已配置无人机清单
        
        if HAS_ROS:
            self.form_pub = rospy.Publisher('/gcs/formation_cmd', Int32, queue_size=10, latch=True)
            self.cmd_pub = rospy.Publisher('/gcs/system_cmd', String, queue_size=10, latch=True)
            for i in range(9):
                rospy.Subscriber(f'/plane_{i}/mavros/local_position/pose', PoseStamped, self.pose_cb, callback_args=i)
            
        self.init_ui()

        self.heading_timer = QTimer(self)
        self.heading_timer.timeout.connect(self.refresh_headings)
        self.heading_timer.start(100)

    def open_custom_dialog(self):
        uav_ids = self.get_allocated_uavs()
        if not uav_ids: 
            QMessageBox.warning(self, "提示", "当前没有关联的无人机节点，无法配置位置。")
            return
        dialog = CustomFormationDialog(self.window(), uav_ids)
        if dialog.exec_():
            self.custom_formation_data = dialog.get_custom_offsets()
            self.update_formation_preview()

    def log(self, msg):
        if hasattr(self.main_window, 'log'): self.main_window.log(msg)
        else: print(msg)

    def pose_cb(self, msg, uav_id):
        self.uav_yaws[uav_id] = get_yaw_from_q(msg.pose.orientation)
        self.uav_altitudes[uav_id] = msg.pose.position.z

    def refresh_headings(self):
        self.graphics_view.update_plane_headings(self.uav_yaws)
        self.update_takeoff_readiness()

    def update_takeoff_readiness(self):
        """全部已编组飞机到达安全高度后，才允许下发任务航线。"""
        if not self.takeoff_commanded:
            return

        member_ids = [
            int(node[3])
            for topology in self.saved_topologies.values()
            for node in topology
        ]
        # 🌟 通用状态机兜底：无编队直飞时，改用"已配置无人机清单"判断起飞完成
        if not member_ids:
            member_ids = list(getattr(self, 'direct_takeoff_uav_ids', []))
        if not member_ids:
            return

        all_at_safe_altitude = all(
            self.uav_altitudes.get(uav_id, float("-inf"))
            >= self.takeoff_ready_altitude
            for uav_id in member_ids
        )
        if not all_at_safe_altitude:
            self.takeoff_altitude_ready_since = None
            return

        now = time.monotonic()
        if self.takeoff_altitude_ready_since is None:
            self.takeoff_altitude_ready_since = now
            self.btn_takeoff.setText("安全高度已到，队形收敛中...")
            return
        if now - self.takeoff_altitude_ready_since < self.formation_settle_seconds:
            return

        main_win = self.window()
        main_win.global_is_taken_off = True
        self.takeoff_commanded = False
        self.btn_takeoff.setText("已起飞并完成编队")
        self.btn_takeoff.setStyleSheet(
            "QPushButton { background-color: #7F8C8D; color: white; "
            "font-size: 16px; font-weight: bold; border-radius: 6px; }"
        )
        self.log(
            f"[起飞完成] 全部 {len(member_ids)} 架飞机已超过 "
            f"{self.takeoff_ready_altitude:.0f}m 并完成编队稳定等待，"
            "任务航线联锁已解除。"
        )

    def init_ui(self):
        self.setStyleSheet("QWidget { background-color: #0F111A; color: #E0E0E0; }")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(25)

        left_panel = QFrame()
        left_panel.setFixedWidth(600)
        left_panel.setStyleSheet("QFrame { background-color: #1A1C26; border-radius: 8px; border: 1px solid #2C3E50; }")
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(20, 20, 20, 20)
        left_layout.setSpacing(20)

        # ====== 大外框：集群编队配置 ======
        group_config_bus = QGroupBox("集群编队配置")
        group_config_bus.setStyleSheet("""
            QGroupBox { 
                border: 2px solid #8E44AD; 
                border-radius: 8px; 
                font-weight: bold; 
                color: #9B59B6; 
                font-size: 25px; 
                padding-top: 35px; 
                margin-top: 10px; 
            } 
            QGroupBox::title { 
                subcontrol-origin: margin; 
                subcontrol-position: top left; 
                top: 5px; 
                left: 15px; 
                background-color: #1A1C26; 
                padding: 0 8px; 
            }
        """)
        bus_layout = QVBoxLayout(group_config_bus)
        bus_layout.setContentsMargins(15, 15, 15, 15)
        bus_layout.setSpacing(15)
        
        # ====== 内框 1：目标战术集群 ======
        group_target = QGroupBox("目标战术集群")
        group_target.setStyleSheet("""
            QGroupBox { 
                border: 1px solid #34495E; 
                border-radius: 6px; 
                font-weight: bold; 
                color: #3498DB; 
                padding-top: 25px; 
                margin-top: 15px; 
            } 
            QGroupBox::title { 
                subcontrol-origin: margin; 
                subcontrol-position: top left; 
                top: 5px; 
                left: 10px; 
                font-size: 25px; 
                background-color: #1A1C26; 
                padding: 0 5px; 
            }
        """)
        gt_layout = QVBoxLayout(group_target)
        self.combo_swarm = QComboBox()
        self.combo_swarm.setStyleSheet("QComboBox { background-color: #121212; border: 1px solid #34495E; color: white; padding: 8px; font-size: 20px; font-weight: bold; }")
        self.combo_swarm.currentIndexChanged.connect(self.on_swarm_changed)
        gt_layout.addWidget(self.combo_swarm)
        bus_layout.addWidget(group_target)

        # ====== 内框 2：领航机编号 ======
        group_leader = QGroupBox("领航机编号")
        group_leader.setStyleSheet("""
            QGroupBox { 
                border: 1px solid #34495E; 
                border-radius: 6px; 
                font-weight: bold; 
                color: #E67E22; 
                padding-top: 25px; 
                margin-top: 15px; 
            } 
            QGroupBox::title { 
                subcontrol-origin: margin; 
                subcontrol-position: top left; 
                top: 5px; 
                left: 10px; 
                font-size: 25px; 
                background-color: #1A1C26; 
                padding: 0 5px; 
            }
        """)
        gl_layout = QVBoxLayout(group_leader)
        self.txt_leader_id = QLineEdit("0") 
        self.txt_leader_id.setStyleSheet("QLineEdit { background-color: #121212; border: 1px solid #34495E; color: #E74C3C; font-weight: bold; padding: 8px; font-size: 20px; border-radius: 4px; }")
        self.txt_leader_id.textChanged.connect(self.update_formation_preview)
        gl_layout.addWidget(self.txt_leader_id)
        bus_layout.addWidget(group_leader)

        # ====== 内框 3：编队构型 ======
        group_form = QGroupBox("编队构型")
        group_form.setStyleSheet("""
            QGroupBox { 
                border: 1px solid #34495E; 
                border-radius: 6px; 
                font-weight: bold; 
                color: #F1C40F; 
                padding-top: 30px; 
                margin-top: 15px; 
            } 
            QGroupBox::title { 
                subcontrol-origin: margin; 
                subcontrol-position: top left; 
                top: 5px; 
                left: 15px; 
                font-size: 25px; 
                background-color: #1A1C26; 
                padding: 0 5px; 
            }
        """)
        gf_layout = QGridLayout(group_form)
        gf_layout.setSpacing(12)

        lbl_shape = QLabel("战术阵型:")
        lbl_shape.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        gf_layout.addWidget(lbl_shape, 0, 0)
        
        self.combo_shape = QComboBox()
        self.combo_shape.setStyleSheet("QComboBox { background-color: #121212; border: 1px solid #34495E; color: #F1C40F; padding: 5px; font-size: 25px; }")
        self.combo_shape.currentIndexChanged.connect(self.update_formation_preview)
        gf_layout.addWidget(self.combo_shape, 0, 1)

        lbl_count = QLabel("系统总机数:")
        lbl_count.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        gf_layout.addWidget(lbl_count, 1, 0)
        
        self.spin_uav_count = QSpinBox()
        self.spin_uav_count.setRange(2, 20)
        self.spin_uav_count.setStyleSheet("QSpinBox { background-color: #121212; color: white; border: 1px solid #34495E; padding: 5px; font-size: 25px; }")
        self.spin_uav_count.valueChanged.connect(self.update_formation_preview)
        gf_layout.addWidget(self.spin_uav_count, 1, 1)

        lbl_spacing = QLabel("僚机间距(m):")
        lbl_spacing.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        gf_layout.addWidget(lbl_spacing, 2, 0)
        
        self.spin_spacing = QDoubleSpinBox()
        self.spin_spacing.setRange(5.0, 100.0)
        # 四机柔性编队默认采用较紧凑的 10m 间距，最外侧 UAV 不必在
        # 起飞阶段横移四十多米；仍可由操作者按任务需要手动放大。
        self.spin_spacing.setValue(10.0)
        self.spin_spacing.setStyleSheet("QDoubleSpinBox { background-color: #121212; color: white; border: 1px solid #34495E; padding: 5px; font-size: 25px; }")
        self.spin_spacing.valueChanged.connect(self.update_formation_preview)
        gf_layout.addWidget(self.spin_spacing, 2, 1)
        
        self.btn_custom_config = QPushButton("设置自定义三维位置")
        self.btn_custom_config.setFixedHeight(40)
        self.btn_custom_config.setStyleSheet("QPushButton { background-color: #8E44AD; color: white; font-size: 25px; font-weight: bold; border-radius: 4px; } QPushButton:hover { background-color: #9B59B6; }")
        self.btn_custom_config.clicked.connect(self.open_custom_dialog)
        self.btn_custom_config.setVisible(True)
        gf_layout.addWidget(self.btn_custom_config, 3, 0, 1, 2)
        
        btn_save = QPushButton("确认阵型")
        btn_save.setFixedHeight(40)
        btn_save.setStyleSheet("QPushButton { background-color: #27AE60; color: white; font-size: 25px; font-weight: bold; border-radius: 6px; margin-top: 5px; } QPushButton:hover { background-color: #2ECC71; }")
        btn_save.clicked.connect(self.save_formation_topology)
        gf_layout.addWidget(btn_save, 4, 0, 1, 2)

        bus_layout.addWidget(group_form)
        left_layout.addWidget(group_config_bus)
        
        # ====== 下方框：起飞中枢 ======
        group_cmd = QGroupBox("起飞中枢")
        group_cmd.setStyleSheet("""
            QGroupBox { 
                border: 2px solid #C0392B; 
                border-radius: 6px; 
                font-weight: bold; 
                color: #E74C3C; 
                font-size: 25px; 
                padding-top: 25px; 
                margin-top: 15px; 
            } 
            QGroupBox::title { 
                subcontrol-origin: margin; 
                subcontrol-position: top left; 
                top: 5px; 
                left: 15px; 
                font-size: 25px; 
                background-color: #1A1C26; 
                padding: 0 8px; 
            }
        """)
        gc_layout = QVBoxLayout(group_cmd)
        gc_layout.setSpacing(10)

        self.btn_takeoff = QPushButton("一键起飞所有集群")
        self.btn_takeoff.setFixedHeight(55)
        self.btn_takeoff.setStyleSheet("QPushButton { background-color: #C0392B; color: white; font-size: 25px; font-weight: bold; border-radius: 6px; } QPushButton:hover { background-color: #E74C3C; }")
        self.btn_takeoff.clicked.connect(self.send_takeoff_cmd)
        gc_layout.addWidget(self.btn_takeoff)

        left_layout.addWidget(group_cmd)
        left_layout.addStretch()

        # ====== 右侧画板 ======
        right_panel = QGroupBox("战术阵型预览")
        right_panel.setStyleSheet("""
            QGroupBox { 
                border: 2px solid #E67E22; 
                border-radius: 8px; 
                font-size: 25px; 
                font-weight: bold; 
                color: #E67E22; 
                padding-top: 35px; 
            } 
            QGroupBox::title { 
                subcontrol-origin: margin; 
                subcontrol-position: top left; 
                top: 5px; 
                left: 15px; 
                background-color: #0F111A; 
                padding: 0 8px; 
            }
        """)
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(15, 15, 15, 15)
        
        self.graphics_view = FormationGraphicsView()
        right_layout.addWidget(self.graphics_view)

        layout.addWidget(left_panel)
        layout.addWidget(right_panel, stretch=1)

    def showEvent(self, event):
        super().showEvent(event)
        self.refresh_swarms()

    def refresh_swarms(self):
        self.combo_swarm.blockSignals(True)
        self.combo_swarm.clear()
        
        has_data = False
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    swarms = json.load(f)
                    if swarms:
                        for s_name in sorted(swarms.keys()):
                            self.combo_swarm.addItem(s_name)
                        has_data = True
        except Exception:
            pass
            
        if not has_data:
            self.combo_swarm.addItem("-- 无可用集群 --") 
            
        self.combo_swarm.blockSignals(False)
        self.on_swarm_changed()

    def get_allocated_uavs(self):
        swarm_key = self.combo_swarm.currentText()
        if "--" in swarm_key: 
            return []
            
        main_win = self.window()
        if hasattr(main_win, 'global_swarm_mapping') and swarm_key in main_win.global_swarm_mapping:
            return main_win.global_swarm_mapping[swarm_key]
            
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    mapping = json.load(f)
                    if swarm_key in mapping:
                        return mapping[swarm_key]
        except Exception:
            pass
        return []

    def on_swarm_changed(self):
        swarm_key = self.combo_swarm.currentText()
        if "--" in swarm_key:
            self.combo_shape.clear()
            self.txt_leader_id.clear()
            self.spin_uav_count.setValue(0)
            self.graphics_view.scene.clear()
            return

        idx = self.combo_swarm.currentIndex()
        self.combo_shape.blockSignals(True)
        self.txt_leader_id.blockSignals(True)
        self.spin_uav_count.blockSignals(True)
        self.combo_shape.clear()
        
        allocated_uavs = self.get_allocated_uavs()
        leader_val = str(allocated_uavs[0]) if allocated_uavs else "0"
        total_count = len(allocated_uavs)
        
        if idx == 0:
            self.combo_shape.addItems(["Formation 0: 倒V字形", "Formation 1: 一字形", "Formation 2: 菱形结构", "Formation 3: 斜梯队形", "自定义编队 (Custom)"])
            self.spin_spacing.setEnabled(False)
        else:
            self.combo_shape.addItems(["跟随 0: 柔性V字", "跟随 1: 柔性一字", "自定义编队 (Custom)"])
            self.spin_spacing.setEnabled(True)
            
        self.txt_leader_id.setText(leader_val) 
        self.txt_leader_id.setReadOnly(True) 
        self.spin_uav_count.setValue(total_count)
        self.spin_uav_count.setEnabled(False) 
            
        self.txt_leader_id.blockSignals(False)
        self.spin_uav_count.blockSignals(False)
        self.combo_shape.blockSignals(False)
        self.update_formation_preview()

    def update_formation_preview(self):
        swarm_idx = self.combo_swarm.currentIndex()
        shape_idx = self.combo_shape.currentIndex()
        shape_name = self.combo_shape.currentText()

        allocated_uavs = self.get_allocated_uavs()
        if not allocated_uavs: return
        
        l_id = allocated_uavs[0]     
        f_ids = allocated_uavs[1:]   
        positions = []
        
        if "自定义" in shape_name:
            for uid in allocated_uavs:
                if uid in self.custom_formation_data:
                    x, y, z = self.custom_formation_data[uid]
                    positions.append((x, y, uid == l_id, uid))
                else:
                    positions.append((0.0, 0.0, uid == l_id, uid))
        else:
            if swarm_idx == 0:
                positions.append((0.0, 0.0, True, l_id)) 
                if shape_idx == 0:   coords = [(-15, 15), (-15, -15), (-30, 30), (-30, 0), (-30, -30)]
                elif shape_idx == 1: coords = [(0, 20), (0, -20), (0, 40), (0, -40), (0, 60)]
                elif shape_idx == 2: coords = [(-15, 15), (-15, -15), (-30, 0), (-30, 30), (-45, 0)]
                else:                coords = [(-15, 15), (-30, 30), (-45, 45), (-60, 60), (-75, 75)]
                
                for i, fid in enumerate(f_ids):
                    if i >= len(coords): break 
                    is_sub_leader = False  # 只有长机为红色，僚机全部蓝色
                    positions.append((coords[i][0], coords[i][1], is_sub_leader, fid))
            else:
                positions.append((0.0, 0.0, True, l_id))
                spacing = self.spin_spacing.value()
                if "V字" in shape_name:
                    for i, fid in enumerate(f_ids):
                        row = (i + 2) // 2
                        x_dir = -1 if (i + 1) % 2 != 0 else 1
                        positions.append((x_dir * row * spacing, -row * spacing, False, fid))
                elif "一字" in shape_name:
                    for i, fid in enumerate(f_ids):
                        side = (i + 2) // 2
                        x_dir = -1 if (i + 1) % 2 != 0 else 1
                        positions.append((x_dir * side * spacing, 0.0, False, fid))

        self.current_topology = positions
        self.graphics_view.draw_formation(positions)

    def save_formation_topology(self):
        swarm_name = self.combo_swarm.currentText()
        if "--" in swarm_name: return
        
        swarm_idx = self.combo_swarm.currentIndex()
        shape_idx = self.combo_shape.currentIndex()
        shape_name = self.combo_shape.currentText()
        
        cpp_form_cmd = 99 if "自定义" in shape_name else (shape_idx if swarm_idx == 0 else (shape_idx + 4))
        primary_leader = self.txt_leader_id.text().strip()

        if not primary_leader:
            QMessageBox.warning(self, "错误", "长机 ID 不能为空！")
            return

        self.saved_topologies[swarm_name] = self.current_topology.copy()
        self.saved_formation_configs[swarm_name] = (
            cpp_form_cmd,
            float(self.spin_spacing.value())
        )

        try:
            topo_file = os.path.expanduser(f"~/.swarm_topology_{swarm_name}.json")
            data = {
                "swarm_id": swarm_name,
                "leader_id": primary_leader,
                "formation_shape": cpp_form_cmd,
                "formation_spacing": round(self.spin_spacing.value(), 2),
                "uav_count": len(self.current_topology),
                "nodes": []
            }
            
            for x, y, is_leader, uav_id in self.current_topology:
                net_role = "LEADER" if str(uav_id) == primary_leader else "FOLLOWER"
                z_val = 0.0
                if "自定义" in shape_name and uav_id in self.custom_formation_data:
                    z_val = self.custom_formation_data[uav_id][2]

                node_data = {
                    "role": net_role,
                    "local_offset_x": round(x, 2),
                    "local_offset_y": round(y, 2),
                    "local_offset_z": round(z_val, 2),
                    "uav_id": uav_id
                }
                data["nodes"].append(node_data)
                
            with open(topo_file, 'w', encoding='utf-8') as f:
                json.dump(data, f, indent=4)
                
            if HAS_ROS and swarm_idx == 0:
                self.form_pub.publish(Int32(data=cpp_form_cmd))
                
            locked_count = len(self.saved_topologies)
            self.log(f"[安全锁] {swarm_name} 阵型已固化。")
            QMessageBox.information(self, "固化成功", f"[{swarm_name}] 的阵型数据已存入缓存！")
            
        except Exception as e:
            QMessageBox.critical(self, "异常", f"保存失败:\n{e}")

    # =========================================================
    # 🌟 通用状态机直飞：无编队时的一键起飞（新增）
    # =========================================================
    def _get_configured_uav_ids(self):
        """读取任务管理里已配置并部署的无人机清单（~/.swarm_coords.txt）。"""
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

    def _send_direct_takeoff(self, uav_ids):
        """给每架已配置无人机下发 SEARCH 角色（脱离 STANDBY），再广播 TAKEOFF 密令。"""
        for uid in uav_ids:
            uav_str = str(uid)
            if uav_str not in self.role_pubs:
                self.role_pubs[uav_str] = rospy.Publisher(
                    f'/plane_{uav_str}/set_role', String, queue_size=10, latch=True)
            self.role_pubs[uav_str].publish(String(data="SEARCH"))
            self.log(f"[起飞中枢] 已向 /plane_{uav_str}/set_role 下发 SEARCH")

        def execute_direct_takeoff():
            self.cmd_pub.publish(String(data="TAKEOFF"))
            self.log(f"[起飞中枢] 通用状态机一键起飞：{len(uav_ids)} 架无人机开始爬升。")
            self.takeoff_commanded = True
            self.direct_takeoff_uav_ids = list(uav_ids)
            main_win = self.window()
            main_win.global_is_taken_off = False
            self.btn_takeoff.setText("起飞中...")
            self.btn_takeoff.setStyleSheet(
                "QPushButton { background-color: #7F8C8D; color: white; "
                "font-size: 16px; font-weight: bold; border-radius: 6px; }")
            self.btn_takeoff.setEnabled(False)

        QTimer.singleShot(500, execute_direct_takeoff)

    def send_takeoff_cmd(self):
        main_win = self.window()
        if self.takeoff_commanded or getattr(main_win, 'global_is_taken_off', False):
            QMessageBox.warning(self, "操作被拒", "系统已判定机群处于升空状态，禁止重复发送起飞指令！")
            return

        if not HAS_ROS:
            QMessageBox.warning(self, "脱机警告", "未连接至 ROS Master。")
            return

        # 🌟 通用状态机兜底：没有任何已固化阵型时，视为独立/单机直飞模式。
        # 直接一键起飞所有"已配置"无人机，而不是空放一个全局 TAKEOFF（STANDBY 节点不会响应）。
        if not self.saved_topologies:
            uav_ids = self._get_configured_uav_ids()
            if not uav_ids:
                QMessageBox.warning(self, "无可用无人机",
                    "未检测到任何已配置的无人机。\n请先在【任务规划 → 任务管理】中一键导入并部署无人机。")
                return
            self._send_direct_takeoff(uav_ids)
            return

        all_swarms = [self.combo_swarm.itemText(i) for i in range(self.combo_swarm.count())]
        unsaved = [s for s in all_swarms if s not in self.saved_topologies and "--" not in s]
        
        if unsaved:
            QMessageBox.critical(self, "起飞请求被拒绝", f"【全域安全锁拦截】\n以下集群的阵型尚未固化：{', '.join(unsaved)}\n请先确认并固化所有集群的阵型！")
            return
            
        reply = QMessageBox.question(
            self, '全域起飞指令授权', 
            "您即将进行全域联合起飞！\n\n系统将自动下发所有编队群的身份，并让锁定节点同步解锁拉升。\n是否确认？", 
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self.log("[战术执行] 全域安全锁解开，正在向各局域网节点注入角色身份...")

            for swarm_name, topology in self.saved_topologies.items():
                primary_leader = str(topology[0][3]) 
                member_ids = ",".join(str(node[3]) for node in topology)
                formation_type, formation_spacing = self.saved_formation_configs[swarm_name]
                formation_config = f"{formation_type}:{formation_spacing:.3f}"
                
                for x, y, is_leader, uav_id in topology:
                    u_id_str = str(uav_id)
                    role_str = (
                        f"LEADER:{member_ids}"
                        if u_id_str == primary_leader
                        else f"FOLLOWER:{primary_leader}:{member_ids}"
                    )
                    
                    if u_id_str not in self.role_pubs:
                        self.role_pubs[u_id_str] = rospy.Publisher(f'/plane_{u_id_str}/set_role', String, queue_size=10, latch=True)
                    if u_id_str not in self.formation_pubs:
                        self.formation_pubs[u_id_str] = rospy.Publisher(
                            f'/plane_{u_id_str}/formation_config',
                            String,
                            queue_size=10,
                            latch=True
                        )
                    self.formation_pubs[u_id_str].publish(String(data=formation_config))
                    self.role_pubs[u_id_str].publish(String(data=role_str))

            def execute_global_takeoff():
                # swarm_agent_node 已持续发布位置目标并负责解锁/切换 OFFBOARD。
                # 不要在这里再并行发送 AUTO.TAKEOFF，否则两个控制源会反复抢占
                # PX4 模式，尤其会让后起飞的四机编队出现横移、掉高和掉队。
                self.cmd_pub.publish(String(data="TAKEOFF"))
                self.log(
                    "[系统] 全局起飞密令已生效：所有合法节点由 OFFBOARD "
                    "单一控制链同步拉升并在爬升中平滑编队。"
                )

                self.takeoff_commanded = True
                main_win.global_is_taken_off = False
                self.btn_takeoff.setText("起飞编队中...")
                self.btn_takeoff.setStyleSheet("QPushButton { background-color: #7F8C8D; color: white; font-size: 16px; font-weight: bold; border-radius: 6px; }")
                self.btn_takeoff.setEnabled(False)

            QTimer.singleShot(200, execute_global_takeoff)
