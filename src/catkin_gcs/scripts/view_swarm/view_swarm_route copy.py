# view_swarm_route.py
# -*- coding: utf-8 -*-

import os
import math
import json
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, pyqtSignal, QTimer
from PyQt5.QtGui import QFont, QPainter, QColor, QPen, QBrush

# =========================================================
# 🌟 核心打通：全安全总线拦截，正确导入标准 ROS 消息包
# =========================================================
try:
    import rospy
    from std_msgs.msg import String              
    from geometry_msgs.msg import PoseArray, Pose 
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

# =========================================================
# 二维态势与从机轨迹全景画板组件
# =========================================================
class MapGraphicsView(QGraphicsView):
    def __init__(self):
        super().__init__()
        self.scene = QGraphicsScene(self)
        self.setScene(self.scene)
        self.scene.setSceneRect(-2500, -2500, 5000, 5000)
        self.scale(1, -1) # Y轴反转，适配北向平面坐标系
        self.setRenderHint(QPainter.Antialiasing) 
        self.setBackgroundBrush(QBrush(QColor("#050505"))) 
        self.setDragMode(QGraphicsView.ScrollHandDrag) 
        self.scale(3.0, 3.0)

    def wheelEvent(self, event):
        zoom_factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        self.scale(zoom_factor, zoom_factor)

# =========================================================
# 专门用于从机轨迹解算与检视的视图 (Swarm Route Generator)
# =========================================================
class SwarmRouteView(QWidget): 
    def __init__(self, main_window=None):
        super().__init__()
        self.main_window = main_window
        
        # 🌟 全局战术沙盘缓存：用于在地图上永久保留所有集群的航迹，不被切换清空
        self.global_leader_wps = {}       # { "集群01": [wps], "集群02": [wps] }
        self.global_follower_routes = {}  # { "集群01": {uid: [routes]}, ... }
        
        # 当前选中集群的临时变量
        self.leader_wps = []         
        self.follower_nodes = []     
        self.calculated_routes = {}  

        if HAS_ROS:
            # 🌟 建立持久化的系统指令广播器，保证 C++ 底层必定收到
            self.cmd_pub = rospy.Publisher('/gcs/system_cmd', String, queue_size=10, latch=True)

        self.init_ui()

    def log(self, msg):
        if self.main_window and hasattr(self.main_window, 'log'):
            self.main_window.log(msg)
        else:
            print(msg)

    def init_ui(self):
        self.setStyleSheet("QWidget { background-color: #0F111A; color: #E0E0E0; }")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(15, 15, 15, 15)
        layout.setSpacing(20)

        # ------------------------------------------
        # 左侧：参数配置与从机航点表
        # ------------------------------------------
        control_panel = QFrame()
        control_panel.setMinimumWidth(480) 
        control_panel.setMaximumWidth(600)
        control_panel.setStyleSheet("QFrame { background-color: #1A1C26; border-radius: 8px; border: 1px solid #2C3E50; }")
        cp_layout = QVBoxLayout(control_panel)
        cp_layout.setContentsMargins(15, 15, 15, 15)
        cp_layout.setSpacing(15)

        # 模块 1：数据源选择区
        source_group = QGroupBox("1. 目标战术集群数据源")
        source_group.setStyleSheet("QGroupBox { border: 2px solid #2980B9; border-radius: 6px; font-weight: bold; color: #3498DB; font-size: 15px; padding-top: 25px; } QGroupBox::title { left: 15px; }")
        sg_layout = QVBoxLayout(source_group)
        
        self.combo_swarm = QComboBox()
        self.combo_swarm.setStyleSheet("background-color: #121212; border: 1px solid #34495E; color: #2ECC71; padding: 8px; font-size: 15px; font-weight: bold;")
        self.combo_swarm.currentIndexChanged.connect(self.check_data_source)
        sg_layout.addWidget(self.combo_swarm)
        
        self.lbl_status = QLabel("状态: 正在等待装载...")
        self.lbl_status.setStyleSheet("color: #F1C40F; font-size: 14px; font-weight: bold;")
        sg_layout.addWidget(self.lbl_status)
        cp_layout.addWidget(source_group)

        # 模块 2：生成与表格展示区
        table_group = QGroupBox("2. 从机全景轨迹序列表")
        table_group.setStyleSheet("QGroupBox { border: 2px solid #8E44AD; border-radius: 6px; font-weight: bold; color: #9B59B6; font-size: 15px; padding-top: 25px; } QGroupBox::title { left: 15px; }")
        tg_layout = QVBoxLayout(table_group)
        
        btn_generate = QPushButton("⚙️ 一键生成当前集群从机路线")
        btn_generate.setStyleSheet("background-color: #8E44AD; color: white; font-weight: bold; height: 45px; border-radius: 4px; font-size: 15px;")
        btn_generate.clicked.connect(self.generate_follower_routes)
        tg_layout.addWidget(btn_generate)

        self.wp_table = QTableWidget(0, 5)
        self.wp_table.setEditTriggers(QAbstractItemView.NoEditTriggers) 
        self.wp_table.setStyleSheet("QTableWidget { background-color: #1E1E1E; color: #E0E0E0; gridline-color: #34495E; font-size: 14px; border: 1px solid #34495E; } QHeaderView::section { background-color: #2C3E50; color: #5DADE2; font-size: 13px; font-weight: bold; height: 35px; }")
        self.wp_table.setHorizontalHeaderLabels(['僚机 ID', '对应航段', '解算 X', '解算 Y', '基准高度'])
        self.wp_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        tg_layout.addWidget(self.wp_table)
        cp_layout.addWidget(table_group)

        # 🌟 模块 3：解编清除与下发联动双控制总线布局
        btn_layout = QHBoxLayout()
        btn_layout.setSpacing(10)

        btn_clear = QPushButton("清空本地伴飞航线")
        btn_clear.setStyleSheet("QPushButton { background-color: #C0392B; color: white; font-size: 15px; font-weight: bold; height: 50px; border-radius: 4px; } QPushButton:hover { background-color: #A93226; }")
        btn_clear.clicked.connect(self.clear_current_swarm_route)

        btn_upload = QPushButton("🚀 上传固化并通知全军起航")
        btn_upload.setStyleSheet("QPushButton { background-color: #27AE60; color: white; font-size: 16px; font-weight: bold; height: 50px; border-radius: 4px; } QPushButton:hover { background-color: #229954; }")
        btn_upload.clicked.connect(self.upload_follower_mission)
        
        btn_layout.addWidget(btn_clear, stretch=1)
        btn_layout.addWidget(btn_upload, stretch=2)
        cp_layout.addLayout(btn_layout)

        # ------------------------------------------
        # 右侧：可视化态势地图
        # ------------------------------------------
        map_panel = QGroupBox("全域战术图推演 (Global Battlefield Review)")
        map_panel.setStyleSheet("QGroupBox { border: 2px solid #34495E; border-radius: 8px; font-size: 16px; font-weight: bold; color: #5DADE2; padding-top: 20px; margin-top: 10px; } QGroupBox::title { left: 15px; }")
        map_layout = QVBoxLayout(map_panel)
        map_layout.setContentsMargins(15, 15, 15, 15)
        
        self.map_view = MapGraphicsView()
        map_layout.addWidget(self.map_view)

        layout.addWidget(control_panel)
        layout.addWidget(map_panel, stretch=1)
        
        # 初始数据刷新
        self.load_initial_swarms()

    # =========================================================
    # 🌟 核心引擎 1：切入该选项卡页面时，自动热重载
    # =========================================================
    def showEvent(self, event):
        """保证鼠标每次点击切入该页面，都会去抓取最新的缓存文件"""
        super().showEvent(event)
        self.load_initial_swarms()

    # =========================================================
    # 🌟 核心引擎 2：动态装载、清洗与解耦
    # =========================================================
    def load_initial_swarms(self):
        self.combo_swarm.blockSignals(True)
        self.combo_swarm.clear()
        
        has_data = False
        try:
            # 读取物理集群组建的核心文件
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    alloc_data = json.load(f)
                    if alloc_data: # 确保文件里包含有效键值对
                        for swarm_name in sorted(alloc_data.keys()):
                            self.combo_swarm.addItem(swarm_name)
                        has_data = True
        except Exception:
            pass
            
        # 🌟 彻底抹掉写死的 ["集群01", "集群02"] 幽灵默认值，改为防呆提示
        if not has_data:
            self.combo_swarm.addItem("-- 无可用集群 --") 
            
        self.combo_swarm.blockSignals(False)
        
        # 联动刷新下方数据表和画板状态
        if has_data:
            self.check_data_source()
        else:
            self.lbl_status.setText("状态: 暂无集群数据")
            self.lbl_status.setStyleSheet("color: #E74C3C; font-size: 14px; font-weight: bold;")
            
            self.wp_table.blockSignals(True)
            self.wp_table.setRowCount(0)
            self.wp_table.blockSignals(False)
            
            if hasattr(self, 'map_view') and hasattr(self.map_view, 'scene'):
                self.map_view.scene.clear()

    def check_data_source(self):
        """🌟 UI切换集群时，仅清空当前表格，但不清空地图上的全局航线"""
        swarm = self.combo_swarm.currentText()
        if "--" in swarm: return
        
        mission_file = os.path.expanduser(f"~/.swarm_mission_config_{swarm}.json")
        topo_file = os.path.expanduser(f"~/.swarm_topology_{swarm}.json")
        
        self.leader_wps = []
        self.follower_nodes = []
        self.calculated_routes = {}
        
        # 仅清空左侧表格，给当前新集群留出位置
        self.wp_table.blockSignals(True)
        self.wp_table.setRowCount(0)
        self.wp_table.blockSignals(False)

        msg_parts = []
        if os.path.exists(mission_file):
            try:
                with open(mission_file, 'r') as f:
                    self.leader_wps = json.load(f).get("waypoints", [])
                msg_parts.append(f"长机航路(OK: {len(self.leader_wps)}点)")
            except: msg_parts.append("长机航路(读取失败)")
        else:
            msg_parts.append("长机航路(缺失)")

        if os.path.exists(topo_file):
            try:
                with open(topo_file, 'r') as f:
                    nodes = json.load(f).get("nodes", [])
                    self.follower_nodes = [n for n in nodes if n.get("role") == "FOLLOWER"]
                msg_parts.append(f"僚机拓扑(OK: {len(self.follower_nodes)}架)")
            except: msg_parts.append("僚机拓扑(读取失败)")
        else:
            msg_parts.append("僚机拓扑(缺失)")

        self.lbl_status.setText("状态: " + " | ".join(msg_parts))
        self.lbl_status.setStyleSheet("color: #2ECC71; font-size: 13px; font-weight: bold;" if self.leader_wps else "color: #E74C3C; font-size: 13px; font-weight: bold;")
        
        # 若已有缓存，直接将缓存展示到表格
        if swarm in self.global_follower_routes:
            self.calculated_routes = self.global_follower_routes[swarm]
            self.populate_table_from_cache()

        # 触发全域重绘
        self.redraw_map()

    def populate_table_from_cache(self):
        """将缓存中的航线回填到表格"""
        self.wp_table.blockSignals(True)
        for uid, routes in self.calculated_routes.items():
            for i, r in enumerate(routes):
                row = self.wp_table.rowCount()
                self.wp_table.insertRow(row)
                item_id = QTableWidgetItem(f"UAV-{uid}")
                item_id.setForeground(QColor("#3498DB"))
                item_id.setFont(QFont("Microsoft YaHei", 10, QFont.Bold))
                self.wp_table.setItem(row, 0, item_id)
                self.wp_table.setItem(row, 1, QTableWidgetItem(f"航段 {i+1}"))
                self.wp_table.setItem(row, 2, QTableWidgetItem(str(r['x'])))
                self.wp_table.setItem(row, 3, QTableWidgetItem(str(r['y'])))
                self.wp_table.setItem(row, 4, QTableWidgetItem(str(r['z'])))
                for col in range(5):
                    self.wp_table.item(row, col).setTextAlignment(Qt.AlignCenter)
        self.wp_table.blockSignals(False)

    # =========================================================
    # 🌟 核心解算：生成从机路线
    # =========================================================
    def generate_follower_routes(self):
        swarm = self.combo_swarm.currentText()
        if "--" in swarm: return
        
        if not self.leader_wps:
            QMessageBox.warning(self, "数据缺失", "未读取到长机航线！请先前往【航路规划】页面生成。")
            return
        if not self.follower_nodes:
            QMessageBox.warning(self, "数据缺失", "未读取到僚机编队数据！请先前往【阵型控制】页面固化。")
            return

        self.calculated_routes = {}
        self.wp_table.blockSignals(True)
        self.wp_table.setRowCount(0)
        
        for node in self.follower_nodes:
            uid = node['uav_id']
            ox = float(node['local_offset_x']) 
            oy = float(node['local_offset_y'])
            routes = []

            for i, wp in enumerate(self.leader_wps):
                if i < len(self.leader_wps) - 1:
                    dx = float(self.leader_wps[i+1]['x']) - float(wp['x'])
                    dy = float(self.leader_wps[i+1]['y']) - float(wp['y'])
                else:
                    if len(self.leader_wps) > 1:
                        dx = float(wp['x']) - float(self.leader_wps[i-1]['x'])
                        dy = float(wp['y']) - float(self.leader_wps[i-1]['y'])
                    else:
                        dx, dy = 1.0, 0.0
                
                if abs(dx) < 1e-4 and abs(dy) < 1e-4:
                    yaw = 0.0
                else:
                    yaw = math.atan2(dy, dx)
                
                fx = float(wp['x']) + ox * math.cos(yaw) - oy * math.sin(yaw)
                fy = float(wp['y']) + ox * math.sin(yaw) + oy * math.cos(yaw)
                border_z = float(wp['z']) 
                
                routes.append({"x": round(fx, 2), "y": round(fy, 2), "z": border_z})
            
            self.calculated_routes[uid] = routes

        # 🌟 核心：存入全局沙盘，永不丢失
        self.global_leader_wps[swarm] = self.leader_wps
        self.global_follower_routes[swarm] = self.calculated_routes

        self.populate_table_from_cache()
        self.redraw_map()
        self.log(f"[自动解算] 成功解算 {swarm} {len(self.follower_nodes)} 架僚机伴飞航线！")

    # =========================================================
    # 🌟 修复：双航线全局沙盘完美共存渲染引擎
    # =========================================================
    def redraw_map(self):
        scene = self.map_view.scene
        scene.clear() 

        # 绘制战术网格轴
        pen_axis = QPen(QColor("#7F8C8D"), 0.5)
        scene.addLine(-2000, 0, 2000, 0, pen_axis) 
        scene.addLine(0, -2000, 0, 2000, pen_axis) 

        # 遍历全域绘制所有已生成的长机和僚机
        pen_leader = QPen(QColor("#F1C40F"), 1.5, Qt.SolidLine) 
        brush_leader = QBrush(QColor("#E74C3C")) 
        pen_follower = QPen(QColor("#2ECC71"), 1.8, Qt.SolidLine) 
        brush_follower = QBrush(QColor("#3498DB"))

        # 1. 遍历绘制全部保存的长机基准线
        for swarm_name, wps in self.global_leader_wps.items():
            last_x, last_y = None, None
            for idx, wp in enumerate(wps):
                x, y = float(wp['x']), float(wp['y'])
                scene.addEllipse(x - 2.5, y - 2.5, 5.0, 5.0, QPen(Qt.NoPen), brush_leader)
                if last_x is not None: scene.addLine(last_x, last_y, x, y, pen_leader)
                last_x, last_y = x, y

        # 2. 遍历绘制全部保存的僚机随动线
        for swarm_name, follower_routes in self.global_follower_routes.items():
            for uid, routes in follower_routes.items():
                last_fx, last_fy = None, None
                for idx, r in enumerate(routes):
                    fx, fy = r['x'], r['y']
                    scene.addEllipse(fx - 2.0, fy - 2.0, 4.0, 4.0, QPen(Qt.NoPen), brush_follower)
                    
                    if idx == 0: 
                        text = scene.addText(f"F{uid}")
                        text.setDefaultTextColor(QColor("#3498DB"))
                        text.setTransform(text.transform().scale(1, -1)) 
                        text.setPos(fx + 6, fy + 6)

                    if last_fx is not None: 
                        scene.addLine(last_fx, last_fy, fx, fy, pen_follower)
                    last_fx, last_fy = fx, fy

    def upload_follower_mission(self):
        swarm = self.combo_swarm.currentText()
        if "--" in swarm: return
        
        if not self.calculated_routes:
            QMessageBox.warning(self, "指令空载", "表格中尚未生成从机轨迹数据！请先点击【一键生成】。")
            return
            
        try:
            # 1. 固化本地战术剧本 JSON
            save_path = os.path.expanduser(f"~/.swarm_follower_routes_{swarm}.json")
            with open(save_path, 'w', encoding='utf-8') as f:
                json.dump(self.calculated_routes, f, indent=4)
            self.log(f"[数据固化] 从机伴飞路线已写出至: {save_path}")

            if HAS_ROS:
                leader_id = 0
                try:
                    topo_file = os.path.expanduser(f"~/.swarm_topology_{swarm}.json")
                    if os.path.exists(topo_file):
                        with open(topo_file, 'r') as f:
                            leader_id = int(json.load(f).get("leader_id", 0))
                except: pass

                if self.leader_wps:
                    pose_array = PoseArray()
                    pose_array.header.frame_id = "map"
                    pose_array.header.stamp = rospy.Time.now()

                    for wp in self.leader_wps:
                        p = Pose()
                        p.position.x = float(wp['x'])
                        p.position.y = float(wp['y'])
                        p.position.z = float(wp['z'])
                        pose_array.poses.append(p)

                    route_topic = f"/plane_{leader_id}/route_path"
                    
                    self.route_pub = rospy.Publisher(route_topic, PoseArray, queue_size=10, latch=True)
                    self.route_pub.publish(pose_array)
                    self.log(f"[导航注入] 已向长机 UAV-{leader_id} 补发 {len(self.leader_wps)} 个绝对基准航点。")

                def send_ros_trigger():
                    self.cmd_pub.publish(String(data="TRAJ_WAYPOINT"))
                    self.log(f"[战术广播] 已下达 TRAJ_WAYPOINT 指令，机群将拔高并切入运动！")

                QTimer.singleShot(500, send_ros_trigger)
                QMessageBox.information(self, "联合控制系统", f"【{swarm}】从机路线数据固化完毕！\n机群已收到起航密令并开始切入运动姿态！")
            else:
                QMessageBox.information(self, "离线固化", f"【{swarm}】从机伴飞剧本固化成功！(当前处于 ROS 脱机环境)")
            
        except Exception as e:
            self.log(f"[指控异常] 固化下发执行链断裂: {str(e)}")
            QMessageBox.critical(self, "执行失败", f"错误原因:\n{str(e)}")

    def clear_current_swarm_route(self):
        swarm = self.combo_swarm.currentText()
        if "--" in swarm: return
        
        reply = QMessageBox.question(
            self, '战术数据清理确认', 
            f"您确定要全面清空【{swarm}】的从机伴飞解算航线并粉碎本地离线剧本文件吗？\n清除后右侧可视化航线将同步抹除。", 
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self.calculated_routes = {}
            if swarm in self.global_follower_routes:
                del self.global_follower_routes[swarm]
            if swarm in self.global_leader_wps:
                del self.global_leader_wps[swarm]
                
            save_path = os.path.expanduser(f"~/.swarm_follower_routes_{swarm}.json")
            if os.path.exists(save_path):
                try:
                    os.remove(save_path)
                except Exception as e:
                    print(f"[警告] 伴飞路线剧本物理文件删除失败: {e}")
                    
            self.wp_table.blockSignals(True)
            self.wp_table.setRowCount(0)
            self.wp_table.blockSignals(False)
            
            self.redraw_map()
            
            self.log(f"[航线清除] 已成功全面清空【{swarm}】的所有僚机运动解算配置。")
            QMessageBox.information(self, "解编成功", f"【{swarm}】的从机伴飞运动基线已成功卸载并清理！")