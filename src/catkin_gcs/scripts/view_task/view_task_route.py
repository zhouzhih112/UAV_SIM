# view_task_route.py
# -*- coding: utf-8 -*-

import os
import math
import json
import subprocess
import shlex
import glob
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, pyqtSignal, QPointF, QProcess
from PyQt5.QtGui import QPainter, QColor, QPen, QBrush, QPolygonF

# 尝试安全拦截 ROS 核心总线，引入长机急需的 PoseArray 航线数据包
try:
    import rospy
    from std_msgs.msg import Int32, String
    from geometry_msgs.msg import PoseArray, Pose
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

# =========================================================
# 坐标系转换引擎：WGS84 (经纬度) <-> ENU (局部平面坐标/米)
# =========================================================
REF_LAT = 35.7210
REF_LON = -120.7679
R_EARTH = 6378137.0

def enu_to_wgs84(x, y):
    lat = REF_LAT + (y / R_EARTH) * (180.0 / math.pi)
    lon = REF_LON + (x / (R_EARTH * math.cos(REF_LAT * math.pi / 180.0))) * (180.0 / math.pi)
    return f"{lon:.7f}", f"{lat:.7f}"

def wgs84_to_enu(lon, lat):
    x = (lon - REF_LON) * (math.pi / 180.0) * (R_EARTH * math.cos(REF_LAT * math.pi / 180.0))
    y = (lat - REF_LAT) * (math.pi / 180.0) * R_EARTH
    return round(x, 2), round(y, 2)

# =========================================================
# 二维态势与主机航线显示画板组件
# =========================================================
class SwarmMapCanvas(QGraphicsView):
    map_clicked_signal = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.scene = QGraphicsScene(self)
        self.setScene(self.scene)
        self.scene.setSceneRect(-500, -500, 6000, 6000)
        self.scale(1, -1) 
        self.setRenderHint(QPainter.Antialiasing) 
        self.setBackgroundBrush(QBrush(QColor("#050505")))
        self.setDragMode(QGraphicsView.ScrollHandDrag) 
        self.scale(3.0, 3.0)

    def wheelEvent(self, event):
        zoom_factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        self.scale(zoom_factor, zoom_factor)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            scene_pos = self.mapToScene(event.pos())
            self.map_clicked_signal.emit(scene_pos.x(), scene_pos.y())
        super().mousePressEvent(event)

# =========================================================
# 主机航路规划核心视图 (RouteView)
# =========================================================
class RouteView(QWidget):
    def __init__(self, main_window=None):
        super().__init__()
        self.main_window = main_window
        
        # 核心修复：引入全局航点记忆沙盘，防止切换集群时航线消失
        self.global_leader_wps = {}
        
        self.current_area_bounds = None
        self.current_area_vertices = None

        self.leader_id = "0"

        # =========================================================
        # MATLAB ysACO 多无人机独立搜索状态（新增，不影响原有编队逻辑）
        # =========================================================
        self.custom_algorithm_path = None       # MATLAB .m 入口文件完整路径
        self.algorithm_type = None              # "matlab_ysaco" / None
        self.ysaco_grid_routes = {}             # {uav_id: [(gx, gy), ...]} 原始栅格坐标
        self.ysaco_routes = {}                  # {uav_id: [{"x":..,"y":..,"z":..}, ...]} ENU 米
        self.ysaco_meta = {}                    # runtime/coverage/target_count 等
        self.ysaco_coordinate_type = None
        self.grid_resolution_m = 10.0           # 搜索栅格分辨率 (m/grid)
        self.independent_route_pubs = {}        # {uav_id: rospy.Publisher}
        self.role_pubs = {}                     # {uav_id: rospy.Publisher}
        self.ysaco_process = None               # QProcess 后台进程
        self.ysaco_running = False
        self.ysaco_stdout = ""
        self.ysaco_stderr = ""
        self.matlab_exe = "/home/lu/matlab/bin/matlab"
        self.ysaco_output_file = "/tmp/ysaco_output.json"

        self.init_ui()

    def log(self, msg):
        if hasattr(self.main_window, 'log'):
            self.main_window.log(msg)
        else:
            print(msg)

    def init_ui(self):
        self.setStyleSheet("QWidget { background-color: #0F111A; color: #E0E0E0; }")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(15, 15, 15, 15)
        layout.setSpacing(20)

        # ------------------------------------------
        # 左侧：参数配置与指令控制台
        # ------------------------------------------
        control_panel = QFrame()
        control_panel.setMinimumWidth(480) 
        control_panel.setMaximumWidth(600)
        control_panel.setStyleSheet("QFrame { background-color: #1A1C26; border-radius: 8px; border: 1px solid #2C3E50; }")
        cp_layout = QVBoxLayout(control_panel)
        cp_layout.setContentsMargins(15, 15, 15, 15)
        cp_layout.setSpacing(15)

        # ====== 模块 1：目标编队与任务锁定 ======
        area_group = QGroupBox("1. 目标编队与任务锁定")
        area_group.setStyleSheet("""
            QGroupBox { border: 2px solid #2980B9; border-radius: 6px; font-weight: bold; color: #3498DB; font-size: 25px; padding-top: 35px; margin-top: 15px; } 
            QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; top: 5px; left: 15px; background-color: #1A1C26; padding: 0 5px; }
        """)
        ag_layout = QGridLayout(area_group)
        ag_layout.setContentsMargins(15, 15, 15, 15)
        ag_layout.setSpacing(10)
        
        lbl_swarm = QLabel("当前规划集群:")
        lbl_swarm.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        ag_layout.addWidget(lbl_swarm, 0, 0)
        
        self.combo_swarm = QComboBox()
        self.combo_swarm.setStyleSheet("background-color: #121212; border: 1px solid #34495E; color: #2ECC71; padding: 6px; font-size: 25px; font-weight: bold;")
        self.combo_swarm.currentIndexChanged.connect(self.auto_sync_bound_data) 
        ag_layout.addWidget(self.combo_swarm, 0, 1)

        lbl_task = QLabel("系统分配任务:")
        lbl_task.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        ag_layout.addWidget(lbl_task, 1, 0)
        
        self.lbl_bound_area = QLabel("[等待系统自动装载...]")
        self.lbl_bound_area.setStyleSheet("color: #F1C40F; font-size: 25px; font-weight: bold;")
        ag_layout.addWidget(self.lbl_bound_area, 1, 1)
        cp_layout.addWidget(area_group)

        # ====== 模块 2：主机航线生成策略 ======
        mode_group = QGroupBox("2. 主机航线生成策略")
        mode_group.setStyleSheet("""
            QGroupBox { border: 2px solid #8E44AD; border-radius: 6px; font-weight: bold; color: #9B59B6; font-size: 25px; padding-top: 35px; margin-top: 15px; } 
            QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; top: 5px; left: 15px; background-color: #1A1C26; padding: 0 5px; }
        """)
        mg_layout = QVBoxLayout(mode_group)
        mg_layout.setContentsMargins(15, 15, 15, 15)
        mg_layout.setSpacing(12)
        
        self.radio_click = QRadioButton("手动模式")
        self.radio_algo = QRadioButton("自动模式")
        self.radio_algo.setChecked(True) 
        
        self.radio_click.setStyleSheet("font-size: 25px; font-weight: bold; color: #BDC3C7;")
        self.radio_algo.setStyleSheet("font-size: 25px; font-weight: bold; color: #BDC3C7;")
        
        mg_layout.addWidget(self.radio_click)
        mg_layout.addWidget(self.radio_algo)

        algo_params_layout = QGridLayout()
        algo_params_layout.setSpacing(10)
        
        lbl_spacing = QLabel("扫描间距 (m):")
        lbl_spacing.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        algo_params_layout.addWidget(lbl_spacing, 0, 0)
        
        self.txt_spacing = QLineEdit("100") 
        self.txt_spacing.setStyleSheet("background-color: #121212; border: 1px solid #34495E; color: #E0E0E0; padding: 5px; font-size: 25px; font-weight: bold;")
        algo_params_layout.addWidget(self.txt_spacing, 0, 1) 

        lbl_alt = QLabel("巡航高度 (m):")
        lbl_alt.setStyleSheet("font-size: 25px; font-weight: bold; color: #E0E0E0; border: none;")
        algo_params_layout.addWidget(lbl_alt, 1, 0)
        
        self.txt_alt = QLineEdit("50.0") 
        self.txt_alt.setStyleSheet("background-color: #121212; border: 1px solid #34495E; color: #E0E0E0; padding: 5px; font-size: 25px; font-weight: bold;")
        algo_params_layout.addWidget(self.txt_alt, 1, 1)
        mg_layout.addLayout(algo_params_layout)

        algo_btn_layout = QHBoxLayout()
        algo_btn_layout.setSpacing(10)

        self.btn_import_algo = QPushButton("导入外部算法")
        self.btn_import_algo.setStyleSheet("background-color: #2980B9; color: white; font-weight: bold; height: 38px; border-radius: 4px; font-size: 20px;")
        self.btn_import_algo.clicked.connect(self.select_matlab_algorithm_file)

        self.btn_generate = QPushButton("生成主机航线")
        self.btn_generate.setStyleSheet("background-color: #8E44AD; color: white; font-weight: bold; height: 38px; border-radius: 4px; font-size: 20px;")
        self.btn_generate.clicked.connect(self.generate_lawnmower_path)

        algo_btn_layout.addWidget(self.btn_import_algo)
        algo_btn_layout.addWidget(self.btn_generate)
        mg_layout.addLayout(algo_btn_layout)
        cp_layout.addWidget(mode_group)
        
        def on_radio_toggled():
            is_auto = self.radio_algo.isChecked()
            self.txt_spacing.setEnabled(is_auto)
            self.btn_import_algo.setEnabled(is_auto)
            self.btn_generate.setEnabled(is_auto)
            alpha = "1.0" if is_auto else "0.5"
            self.btn_import_algo.setStyleSheet(f"background-color: rgba(41, 128, 185, {alpha}); color: white; font-weight: bold; height: 38px; border-radius: 4px; font-size: 20px;")
            self.btn_generate.setStyleSheet(f"background-color: rgba(142, 68, 173, {alpha}); color: white; font-weight: bold; height: 38px; border-radius: 4px; font-size: 20px;")
            
        self.radio_algo.toggled.connect(on_radio_toggled)
        self.radio_click.toggled.connect(on_radio_toggled)
        on_radio_toggled() 

        # ====== 模块 3：多无人机独立搜索 (MATLAB ysACO) ======
        search_group = QGroupBox("3. 多无人机独立搜索 (MATLAB ysACO)")
        search_group.setStyleSheet("""
            QGroupBox { border: 2px solid #16A085; border-radius: 6px; font-weight: bold; color: #1ABC9C; font-size: 25px; padding-top: 35px; margin-top: 15px; }
            QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; top: 5px; left: 15px; background-color: #1A1C26; padding: 0 5px; }
        """)
        sg_layout = QVBoxLayout(search_group)
        sg_layout.setContentsMargins(12, 12, 12, 12)
        sg_layout.setSpacing(8)

        # 搜索模式（两个单选并排，减少纵向占用）
        mode_row = QHBoxLayout()
        mode_row.setSpacing(18)
        self.radio_default_route = QRadioButton("默认编队航路")
        self.radio_independent_search = QRadioButton("多无人机独立搜索")
        self.radio_independent_search.setChecked(True)
        for r in (self.radio_default_route, self.radio_independent_search):
            r.setStyleSheet("font-size: 21px; font-weight: bold; color: #BDC3C7;")
        mode_row.addWidget(self.radio_default_route)
        mode_row.addWidget(self.radio_independent_search)
        mode_row.addStretch(1)
        sg_layout.addLayout(mode_row)

        # 算法入口文件（标签 + 只读路径 + 选择按钮，同一行）
        file_row = QHBoxLayout()
        file_row.setSpacing(8)
        lbl_algo_file = QLabel("算法文件:")
        lbl_algo_file.setStyleSheet("font-size: 21px; font-weight: bold; color: #E0E0E0; border: none;")
        self.txt_algo_file = QLineEdit("/home/lu/ysACO/ysACOmain_gcs.m")
        self.txt_algo_file.setReadOnly(True)
        self.txt_algo_file.setStyleSheet("background-color: #121212; border: 1px solid #34495E; color: #2ECC71; padding: 4px; font-size: 16px; font-weight: bold;")
        self.btn_select_algo_file = QPushButton("选择")
        self.btn_select_algo_file.setStyleSheet("background-color: #2980B9; color: white; font-weight: bold; height: 32px; border-radius: 4px; font-size: 18px;")
        self.btn_select_algo_file.clicked.connect(self.select_matlab_algorithm_file)
        file_row.addWidget(lbl_algo_file)
        file_row.addWidget(self.txt_algo_file, 1)
        file_row.addWidget(self.btn_select_algo_file)
        sg_layout.addLayout(file_row)

        # 栅格分辨率（同一行）
        res_row = QHBoxLayout()
        res_row.setSpacing(8)
        lbl_resolution = QLabel("分辨率(m/grid):")
        lbl_resolution.setStyleSheet("font-size: 21px; font-weight: bold; color: #E0E0E0; border: none;")
        self.txt_grid_resolution = QLineEdit("10.0")
        self.txt_grid_resolution.setStyleSheet("background-color: #121212; border: 1px solid #34495E; color: #E0E0E0; padding: 4px; font-size: 19px; font-weight: bold;")
        self.txt_grid_resolution.editingFinished.connect(self.redraw_map)
        res_row.addWidget(lbl_resolution)
        res_row.addWidget(self.txt_grid_resolution)
        res_row.addStretch(1)
        sg_layout.addLayout(res_row)

        # 运行 + 开始搜索（并排）
        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        self.btn_run_ysaco = QPushButton("运行 ysACO")
        self.btn_run_ysaco.setStyleSheet("background-color: #16A085; color: white; font-weight: bold; height: 38px; border-radius: 4px; font-size: 20px;")
        self.btn_run_ysaco.clicked.connect(self.run_matlab_ysaco)
        self.btn_start_search = QPushButton("开始独立搜索")
        self.btn_start_search.setEnabled(False)
        self.btn_start_search.setStyleSheet("background-color: #C0392B; color: white; font-weight: bold; height: 38px; border-radius: 4px; font-size: 20px;")
        self.btn_start_search.clicked.connect(self.start_independent_search)
        btn_row.addWidget(self.btn_run_ysaco)
        btn_row.addWidget(self.btn_start_search)
        sg_layout.addLayout(btn_row)

        # 状态与摘要
        self.lbl_ysaco_status = QLabel("算法未运行")
        self.lbl_ysaco_status.setStyleSheet("color: #F1C40F; font-size: 20px; font-weight: bold;")
        sg_layout.addWidget(self.lbl_ysaco_status)

        self.lbl_ysaco_summary = QLabel("")
        self.lbl_ysaco_summary.setWordWrap(True)
        self.lbl_ysaco_summary.setStyleSheet("color: #E0E0E0; font-size: 18px;")
        sg_layout.addWidget(self.lbl_ysaco_summary)

        cp_layout.addWidget(search_group)

        # ====== 模块 4：航点数据表 ======
        lbl_tb = QLabel("航点序列:")
        lbl_tb.setStyleSheet("font-size: 25px; font-weight: bold; color: #5DADE2; border: none; margin-top: 5px;")
        cp_layout.addWidget(lbl_tb)
        
        self.wp_table = QTableWidget(0, 4)
        self.wp_table.setEditTriggers(QAbstractItemView.DoubleClicked | QAbstractItemView.EditKeyPressed)
        self.wp_table.setStyleSheet("""
            QTableWidget { background-color: #1E1E1E; color: #E0E0E0; gridline-color: #34495E; border: 1px solid #34495E; } 
            QTableWidget::item { font-size: 22px; }
            QHeaderView::section { background-color: #2C3E50; color: #5DADE2; font-size: 18px; font-weight: bold; height: 35px; }
        """)
        self.wp_table.setHorizontalHeaderLabels(['X (m)', 'Y (m)', '高度 (m)', '速度 (m/s)'])
        self.wp_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.wp_table.verticalHeader().setDefaultSectionSize(45) 
        self.wp_table.itemChanged.connect(self.sync_and_redraw) 
        cp_layout.addWidget(self.wp_table)

        # ====== 模块 4：指令与外设控制区 ======
        btn_layout = QGridLayout()
        btn_layout.setSpacing(10)

        btn_clear = QPushButton("清空航线")
        btn_clear.setStyleSheet("QPushButton { background-color: #C0392B; color: white; font-weight: bold; height: 45px; border-radius: 4px; font-size: 20px; } QPushButton:hover { background-color: #E74C3C; }")
        btn_clear.clicked.connect(self.clear_waypoints)

        btn_import = QPushButton("导入离线航线")
        btn_import.setStyleSheet("QPushButton { background-color: #2980B9; color: white; font-weight: bold; height: 45px; border-radius: 4px; font-size: 20px; } QPushButton:hover { background-color: #3498DB; }")
        btn_import.clicked.connect(self.import_qgc_plan)

        btn_upload = QPushButton("保存下发")
        btn_upload.setStyleSheet("QPushButton { background-color: #27AE60; color: white; font-size: 20px; font-weight: bold; height: 45px; border-radius: 4px; } QPushButton:hover { background-color: #2ECC71; }")
        btn_upload.clicked.connect(self.upload_mission)

        btn_qgc = QPushButton("启动 QGC 地面站")
        btn_qgc.setStyleSheet("QPushButton { background-color: #8E44AD; color: white; font-weight: bold; height: 45px; border-radius: 4px; font-size: 20px; } QPushButton:hover { background-color: #9B59B6; }")
        btn_qgc.clicked.connect(self.launch_qgc)
        
        btn_layout.addWidget(btn_clear, 0, 0)
        btn_layout.addWidget(btn_import, 0, 1)
        btn_layout.addWidget(btn_upload, 1, 0)
        btn_layout.addWidget(btn_qgc, 1, 1)
        cp_layout.addLayout(btn_layout)

        # ------------------------------------------
        # 右侧：可视化态势地图
        # ------------------------------------------
        map_panel = QGroupBox("二维态势与全阵型航线预览 (Dynamic Follow-up Preview)")
        map_panel.setStyleSheet("""
            QGroupBox { 
                border: 2px solid #34495E; 
                border-radius: 8px; 
                font-size: 20px; 
                font-weight: bold; 
                color: #5DADE2; 
                padding-top: 30px; 
                margin-top: 10px; 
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
        map_layout = QVBoxLayout(map_panel)
        map_layout.setContentsMargins(15, 15, 15, 15)
        
        self.map_view = SwarmMapCanvas()
        self.map_view.map_clicked_signal.connect(self.on_map_clicked)
        map_layout.addWidget(self.map_view)

        # 用可滚动容器包裹左侧面板：加入独立搜索模块后左侧内容变高，
        # 若超出可用高度则自动出现滚动条，保证底部表格/按钮始终可达。
        scroll_panel = QScrollArea()
        scroll_panel.setWidgetResizable(True)
        scroll_panel.setFrameShape(QFrame.NoFrame)
        scroll_panel.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll_panel.setMinimumWidth(480)
        scroll_panel.setMaximumWidth(600)
        scroll_panel.setWidget(control_panel)

        layout.addWidget(scroll_panel)
        layout.addWidget(map_panel, stretch=1)
        
    def select_matlab_algorithm_file(self):
        """选择 MATLAB ysACO 算法入口 .m 文件，并保存完整路径。"""
        options = QFileDialog.Options()
        start_dir = "/home/lu/ysACO" if os.path.isdir("/home/lu/ysACO") else ""
        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择 MATLAB ysACO 算法入口文件", start_dir,
            "MATLAB 脚本 (*.m);;所有文件 (*)", options=options)

        if not file_path:
            return

        if not os.path.exists(file_path):
            QMessageBox.warning(self, "文件不存在", f"所选文件不存在：\n{file_path}")
            return

        self.custom_algorithm_path = file_path
        self.algorithm_type = "matlab_ysaco"
        self.txt_algo_file.setText(file_path)
        self.lbl_ysaco_status.setText("算法未运行")
        self.log(f"[算法引擎] 已选择 MATLAB ysACO 入口文件: {file_path}")

    # =========================================================
    # MATLAB ysACO 后台执行（QProcess，不阻塞 PyQt 主线程）
    # =========================================================
    def run_matlab_ysaco(self):
        if self.ysaco_running:
            self.log("[算法引擎] ysACO 正在运行中，禁止重复启动。")
            return

        if self.algorithm_type != "matlab_ysaco" or not self.custom_algorithm_path:
            QMessageBox.warning(self, "未选择算法", "请先选择 MATLAB ysACO 入口 .m 文件。")
            return

        if not os.path.exists(self.matlab_exe):
            self.log(f"[算法引擎] MATLAB 可执行文件不存在: {self.matlab_exe}")
            QMessageBox.critical(self, "MATLAB 缺失", f"未找到 MATLAB 可执行文件：\n{self.matlab_exe}")
            return

        if not os.path.exists(self.custom_algorithm_path):
            self.log(f"[算法引擎] 算法 .m 文件不存在: {self.custom_algorithm_path}")
            QMessageBox.critical(self, "算法文件缺失", f"未找到算法入口文件：\n{self.custom_algorithm_path}")
            return

        algo_dir = os.path.dirname(self.custom_algorithm_path)
        algo_name = os.path.splitext(os.path.basename(self.custom_algorithm_path))[0]
        matlab_cmd = f"addpath(genpath('{algo_dir}')); {algo_name}"

        self.ysaco_running = True
        self.btn_run_ysaco.setEnabled(False)
        self.btn_start_search.setEnabled(False)
        self.lbl_ysaco_status.setText("正在运行...")
        self.ysaco_stdout = ""
        self.ysaco_stderr = ""
        self.log("[算法引擎] 正在启动 MATLAB...")
        self.log(f"[算法引擎] 命令: {self.matlab_exe} -batch \"{matlab_cmd}\"")

        self.ysaco_process = QProcess(self)
        self.ysaco_process.setProcessChannelMode(QProcess.SeparateChannels)
        self.ysaco_process.readyReadStandardOutput.connect(self._on_ysaco_stdout)
        self.ysaco_process.readyReadStandardError.connect(self._on_ysaco_stderr)
        self.ysaco_process.finished.connect(self._on_ysaco_finished)
        self.ysaco_process.errorOccurred.connect(self._on_ysaco_error)
        self.ysaco_process.start(self.matlab_exe, ["-batch", matlab_cmd])

    @staticmethod
    def _decode_matlab_bytes(raw):
        for enc in ("utf-8", "gbk", "latin-1"):
            try:
                return raw.decode(enc)
            except UnicodeDecodeError:
                continue
        return raw.decode("utf-8", errors="replace")

    def _on_ysaco_stdout(self):
        if not self.ysaco_process:
            return
        raw = bytes(self.ysaco_process.readAllStandardOutput())
        text = self._decode_matlab_bytes(raw)
        self.ysaco_stdout += text
        for line in text.splitlines():
            line = line.strip()
            if line:
                self.log(f"[MATLAB] {line}")

    def _on_ysaco_stderr(self):
        if not self.ysaco_process:
            return
        raw = bytes(self.ysaco_process.readAllStandardError())
        text = self._decode_matlab_bytes(raw)
        self.ysaco_stderr += text
        for line in text.splitlines():
            line = line.strip()
            if line:
                self.log(f"[MATLAB ERR] {line}")

    def _on_ysaco_error(self, error):
        self.ysaco_running = False
        self.btn_run_ysaco.setEnabled(True)
        self.lbl_ysaco_status.setText("启动失败")
        err_names = {
            QProcess.FailedToStart: "FailedToStart（可执行文件不存在或无执行权限）",
            QProcess.Crashed: "Crashed（进程崩溃）",
            QProcess.Timedout: "Timedout",
            QProcess.WriteError: "WriteError",
            QProcess.ReadError: "ReadError",
            QProcess.UnknownError: "UnknownError",
        }
        desc = err_names.get(error, f"错误码 {int(error)}")
        self.log(f"[算法引擎] MATLAB 进程启动失败: {desc}")
        QMessageBox.critical(self, "MATLAB 启动失败", f"MATLAB 进程未能正常启动：\n{desc}")

    def _on_ysaco_finished(self, exit_code, exit_status):
        self.ysaco_running = False
        self.btn_run_ysaco.setEnabled(True)

        if exit_status != QProcess.NormalExit:
            self.lbl_ysaco_status.setText("异常退出")
            tail = (self.ysaco_stderr.strip() or "")[-2000:]
            self.log(f"[算法引擎] MATLAB 异常退出 (exit_status={int(exit_status)}, exit_code={exit_code})")
            QMessageBox.critical(self, "MATLAB 异常退出",
                                 f"MATLAB 进程异常退出。\n\nstderr 末尾：\n{tail or '(无输出)'}")
            return

        if exit_code != 0:
            self.lbl_ysaco_status.setText(f"运行失败 (exit {exit_code})")
            tail = (self.ysaco_stderr.strip() or "")[-2000:]
            self.log(f"[算法引擎] MATLAB 退出码非零: {exit_code}")
            QMessageBox.critical(self, "MATLAB 运行失败",
                                 f"MATLAB 返回非零退出码 {exit_code}。\n\nstderr 末尾：\n{tail or '(无输出)'}")
            return

        self.log("[算法引擎] MATLAB 运行完成。")
        self._load_ysaco_output()

    def _load_ysaco_output(self):
        if not os.path.exists(self.ysaco_output_file):
            self.lbl_ysaco_status.setText("完成（无输出）")
            self.log("[算法引擎] MATLAB运行完成，但没有生成 ysaco_output.json")
            QMessageBox.warning(self, "缺少输出", "MATLAB运行完成，但没有生成 ysaco_output.json")
            return

        try:
            with open(self.ysaco_output_file, "r", encoding="utf-8") as f:
                data = json.load(f)
        except (OSError, json.JSONDecodeError) as e:
            self.lbl_ysaco_status.setText("输出解析失败")
            self.log(f"[算法引擎] 读取/解析 ysaco_output.json 失败: {e}")
            QMessageBox.critical(self, "JSON 解析失败", f"无法解析输出文件：\n{e}")
            return

        try:
            self._parse_ysaco_data(data)
        except (KeyError, TypeError, ValueError) as e:
            self.lbl_ysaco_status.setText("数据解析失败")
            self.log(f"[算法引擎] ysACO 数据结构异常: {e}")
            QMessageBox.critical(self, "数据结构异常", f"JSON 结构不符合预期：\n{e}")
            return

    # =========================================================
    # ysACO JSON 解析与栅格->ENU 坐标转换
    # =========================================================
    def _read_grid_resolution(self):
        txt = self.txt_grid_resolution.text().strip()
        try:
            val = float(txt)
        except (TypeError, ValueError):
            val = self.grid_resolution_m
        if val <= 0 or not math.isfinite(val):
            raise ValueError(f"搜索栅格分辨率必须为正数，当前值: {val}")
        return val

    def _read_cruise_altitude(self):
        txt = self.txt_alt.text().strip()
        try:
            alt = float(txt)
        except (TypeError, ValueError):
            alt = 50.0
        if alt <= 0 or not math.isfinite(alt):
            raise ValueError(f"巡航高度必须为正数，当前值: {alt}")
        return alt

    def _convert_ysaco_routes(self):
        res = self._read_grid_resolution()
        self.grid_resolution_m = res
        alt = self._read_cruise_altitude()
        self.ysaco_routes = {}
        for uid, grid_pts in self.ysaco_grid_routes.items():
            route = []
            for (gx, gy) in grid_pts:
                # MATLAB 栅格下标为 1-based；greatmap.m 将栅格坐标直接对应
                # 物理 km 值，因此 x_m = gx * resolution（不做 -1 偏移）。
                route.append({
                    "x": round(gx * res, 2),
                    "y": round(gy * res, 2),
                    "z": alt,
                })
            self.ysaco_routes[uid] = route

    def _parse_ysaco_data(self, data):
        uavs = data.get("uavs")
        if not isinstance(uavs, list) or not uavs:
            raise ValueError("JSON 中缺少有效的 'uavs' 列表")

        self.ysaco_coordinate_type = data.get("coordinate_type", "grid_xy")
        grid_size = data.get("grid_size")
        sig_grid = data.get("sig_grid")

        # 分辨率推导：栅格坐标要映射回实际任务防区的物理米数，
        # 1 栅格 = 防区边长 ÷ 栅格数。防区尺寸优先取当前锁定任务，
        # 否则直接读 ~/.swarm_task_areas.json 里第一个防区。
        res = None
        bounds = self.current_area_bounds
        if bounds is None:
            try:
                area_file = os.path.expanduser("~/.swarm_task_areas.json")
                if os.path.exists(area_file):
                    with open(area_file, 'r', encoding='utf-8') as f:
                        area_data = json.load(f)
                    if area_data:
                        first = next(iter(area_data.values()))
                        if isinstance(first, dict) and 'min_x' in first:
                            bounds = (first['min_x'], first['max_x'], first['min_y'], first['max_y'])
            except Exception:
                bounds = None

        if bounds is not None and isinstance(grid_size, (int, float)) and grid_size > 0:
            min_x, max_x, min_y, max_y = bounds
            res = (max_x - min_x) / float(grid_size)
            self.grid_resolution_m = res
            self.txt_grid_resolution.setText(f"{res:g}")
            self.log(f"[坐标转换] 防区 {max_x - min_x:g} m ÷ {grid_size} 栅格 = {res:g} m/grid")
        else:
            self.grid_resolution_m = self._read_grid_resolution()
            self.log(f"[坐标转换] 无法从防区尺寸推导比例，采用界面分辨率 {self.grid_resolution_m} m/grid")

        if self.grid_resolution_m <= 0:
            raise ValueError("搜索栅格分辨率必须为正数")

        self.ysaco_meta = {
            "grid_size": grid_size,
            "sig_grid": sig_grid,
            "uav_count": data.get("uav_count"),
            "runtime": data.get("runtime"),
            "best_value": data.get("best_value"),
            "coverage": data.get("coverage"),
            "target_count": data.get("target_count"),
        }

        self.ysaco_grid_routes = {}
        for uav in uavs:
            uav_id = uav.get("uav_id")
            if not isinstance(uav_id, int) or uav_id < 0:
                raise ValueError(f"UAV ID 非法: {uav_id}")
            waypoints_xy = uav.get("waypoints_xy", [])
            if not isinstance(waypoints_xy, list):
                raise ValueError(f"UAV-{uav_id} 的 waypoints_xy 不是列表")
            pts = []
            for pt in waypoints_xy:
                if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                    raise ValueError(f"UAV-{uav_id} 存在非法航点: {pt}")
                try:
                    gx = float(pt[0])
                    gy = float(pt[1])
                except (TypeError, ValueError):
                    raise ValueError(f"UAV-{uav_id} 航点坐标不是数字: {pt}")
                pts.append((gx, gy))
            self.ysaco_grid_routes[uav_id] = pts

        self._convert_ysaco_routes()
        self._refresh_ysaco_summary()
        self.redraw_map()
        self._fit_to_ysaco_routes()
        self.btn_start_search.setEnabled(True)
        self.lbl_ysaco_status.setText("完成")
        self.log(f"[算法引擎] 成功读取 {len(self.ysaco_grid_routes)} 架 UAV 航迹")

    def _refresh_ysaco_summary(self):
        parts = []
        runtime = self.ysaco_meta.get("runtime")
        coverage = self.ysaco_meta.get("coverage")
        target_count = self.ysaco_meta.get("target_count")
        if isinstance(runtime, (int, float)):
            parts.append(f"运行时间: {runtime:.2f} s")
        if isinstance(coverage, (int, float)):
            parts.append(f"覆盖率: {coverage * 100:.2f} %")
        if isinstance(target_count, int):
            parts.append(f"发现目标: {target_count}")
        route_parts = []
        for uid in sorted(self.ysaco_grid_routes.keys()):
            route_parts.append(f"UAV-{uid}: {len(self.ysaco_grid_routes[uid])} 个路径点")
        if route_parts:
            parts.append(" | ".join(route_parts))
        self.lbl_ysaco_summary.setText("\n".join(parts))

    def _draw_ysaco_routes(self, scene):
        if not self.ysaco_grid_routes:
            return
        try:
            self._convert_ysaco_routes()
        except ValueError as e:
            self.log(f"[坐标转换] {e}")
            return
        palette = [
            QColor("#E74C3C"), QColor("#3498DB"), QColor("#2ECC71"),
            QColor("#F1C40F"), QColor("#9B59B6"), QColor("#1ABC9C"),
            QColor("#E67E22"), QColor("#5DADE2"), QColor("#D35400"),
            QColor("#C0392B"), QColor("#7F8C8D"), QColor("#F39C12"),
        ]
        for idx, uid in enumerate(sorted(self.ysaco_routes.keys())):
            route = self.ysaco_routes[uid]
            if not route:
                continue
            color = palette[idx % len(palette)]
            pen = QPen(color, 6.0, Qt.SolidLine)
            brush = QBrush(color)
            last = None
            for i, wp in enumerate(route):
                x, y = wp["x"], wp["y"]
                scene.addEllipse(x - 15.0, y - 15.0, 30.0, 30.0, QPen(Qt.NoPen), brush)
                if i == 0:
                    text = scene.addText(f"UAV-{uid}")
                    text.setDefaultTextColor(color)
                    text.setTransform(text.transform().scale(1, -1))
                    text.setPos(x + 6, y + 6)
                if last is not None:
                    scene.addLine(last[0], last[1], x, y, pen)
                last = (x, y)

    def _fit_to_ysaco_routes(self):
        """首次生成独立航线后，自动缩放地图让航线进入视野（保持北向朝上）。"""
        vw = self.map_view.viewport().width()
        vh = self.map_view.viewport().height()
        if vw <= 50 or vh <= 50:
            return
        rect = self.map_view.scene.itemsBoundingRect()
        if rect.isEmpty():
            return
        rect.adjust(-200, -200, 200, 200)
        s = min(vw / max(rect.width(), 1.0), vh / max(rect.height(), 1.0)) * 0.9
        self.map_view.resetTransform()
        self.map_view.scale(s, -s)  # -s 保持 Y 轴向上
        self.map_view.centerOn(rect.center())

    # =========================================================
    # 独立搜索下发：先设 SEARCH 角色，再发布各自 route_path
    # =========================================================
    def start_independent_search(self):
        if not self.ysaco_grid_routes:
            QMessageBox.warning(self, "无独立航线", "尚未生成 MATLAB ysACO 独立航线，请先运行算法。")
            return

        if not HAS_ROS:
            self.log("[独立搜索] 未连接 ROS Master，无法下发航线。")
            QMessageBox.warning(self, "ROS 未连接", "当前处于 ROS 脱机环境，无法下发独立搜索航线。")
            return

        try:
            self._convert_ysaco_routes()
        except ValueError as e:
            self.log(f"[独立搜索] 坐标转换失败: {e}")
            QMessageBox.critical(self, "坐标转换异常", str(e))
            return

        for uid, route in sorted(self.ysaco_routes.items()):
            if not route:
                self.log(f"[独立搜索] UAV-{uid} 航路为空，终止下发。")
                QMessageBox.warning(self, "航路为空", f"UAV-{uid} 的独立航路为空，无法下发。")
                return

        # 1. 先对每架 UAV 下发 SEARCH 角色
        for uid in sorted(self.ysaco_routes.keys()):
            uav_str = str(uid)
            if uav_str not in self.role_pubs:
                self.role_pubs[uav_str] = rospy.Publisher(
                    f"/plane_{uav_str}/set_role", String, queue_size=10, latch=True)
            self.role_pubs[uav_str].publish(String(data="SEARCH"))
            self.log(f"[独立搜索] 已向 /plane_{uav_str}/set_role 下发 SEARCH")

        # 2. 短暂等待 ROS 消息处理后，发布各自 route_path
        def publish_routes():
            for uid in sorted(self.ysaco_routes.keys()):
                uav_str = str(uid)
                if uav_str not in self.independent_route_pubs:
                    self.independent_route_pubs[uav_str] = rospy.Publisher(
                        f"/plane_{uav_str}/route_path", PoseArray, queue_size=10, latch=True)
                pose_array = PoseArray()
                pose_array.header.frame_id = "map"
                pose_array.header.stamp = rospy.Time.now()
                for wp in self.ysaco_routes[uid]:
                    p = Pose()
                    p.position.x = wp["x"]
                    p.position.y = wp["y"]
                    p.position.z = wp["z"]
                    pose_array.poses.append(p)
                self.independent_route_pubs[uav_str].publish(pose_array)
                self.log(f"[独立搜索] 已向 /plane_{uav_str}/route_path 下发 {len(self.ysaco_routes[uid])} 个航点")

            self.lbl_ysaco_status.setText("已下发")
            QMessageBox.information(self, "独立搜索", "独立搜索任务已下发，各 UAV 将独立执行自己的航路。")

        from PyQt5.QtCore import QTimer
        QTimer.singleShot(500, publish_routes)

    # ==========================================
    # 核心引擎 1：页面激活时自动刷新
    # ==========================================
    def showEvent(self, event):
        super().showEvent(event)
        self.load_all_missions()
        self.load_initial_allocations()

    def load_all_missions(self):
        self.global_leader_wps.clear()
        home_dir = os.path.expanduser("~")
        for path in glob.glob(os.path.join(home_dir, ".swarm_mission_config_*.json")):
            try:
                with open(path, 'r') as f:
                    data = json.load(f)
                    s_id = data.get("assigned_swarm")
                    wps = data.get("waypoints", [])
                    if s_id and wps:
                        self.global_leader_wps[s_id] = [(wp['x'], wp['y']) for wp in wps]
            except: pass

    # ==========================================
    # 核心引擎 2：动态数据装载与防呆清洗
    # ==========================================
    def load_initial_allocations(self):
        self.combo_swarm.blockSignals(True)
        self.combo_swarm.clear()
        
        has_data = False
        try:
            alloc_file = os.path.expanduser("~/.swarm_task_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    alloc_data = json.load(f)
                    if alloc_data: 
                        for swarm_name in sorted(alloc_data.keys()):
                            self.combo_swarm.addItem(swarm_name)
                        has_data = True
        except Exception:
            pass
            
        if not has_data:
            self.combo_swarm.addItem("-- 无可用关联集群 --") 
            
        self.combo_swarm.blockSignals(False)
        
        if has_data:
            self.auto_sync_bound_data()
        else:
            self.lbl_bound_area.setText("[等待系统自动装载...]")
            self.wp_table.blockSignals(True)
            self.wp_table.setRowCount(0)
            self.wp_table.blockSignals(False)
            if hasattr(self, 'map_view') and hasattr(self.map_view, 'scene'):
                self.map_view.scene.clear()

    def auto_sync_bound_data(self):
        swarm_name = self.combo_swarm.currentText()
        if not swarm_name or "--" in swarm_name: return
        
        self.wp_table.blockSignals(True)
        self.wp_table.setRowCount(0)
        
        bound_area = "未知任务"
        try:
            alloc_file = os.path.expanduser("~/.swarm_task_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    alloc_data = json.load(f)
                    bound_area = alloc_data.get(swarm_name, "未知任务")
        except Exception:
            pass
            
        self.lbl_bound_area.setText(f"已锁定: {bound_area}")
        
        self.current_area_bounds = None
        self.current_area_vertices = None
        try:
            area_file = os.path.expanduser("~/.swarm_task_areas.json")
            if os.path.exists(area_file):
                with open(area_file, 'r', encoding='utf-8') as f:
                    area_data = json.load(f)
                    bounds = area_data.get(bound_area)
                    if bounds:
                        self.current_area_bounds = (bounds['min_x'], bounds['max_x'], bounds['min_y'], bounds['max_y'])
                        self.current_area_vertices = bounds.get('vertices', [])
        except Exception:
            pass

        # 若全局缓存里有该集群的航线，直接填充到表格
        if swarm_name in self.global_leader_wps:
            alt = self.txt_alt.text()
            for x, y in self.global_leader_wps[swarm_name]:
                self._insert_table_row_quietly(x, y, alt, "10.0")

        self.wp_table.blockSignals(False)
        self.redraw_map()

    # =========================================================
    # 同步表格数据并重绘全域地图
    # =========================================================
    def sync_and_redraw(self, item=None):
        swarm_name = self.combo_swarm.currentText()
        if "--" in swarm_name: return
        
        wps = []
        for r in range(self.wp_table.rowCount()):
            try:
                x = float(self.wp_table.item(r, 0).text())
                y = float(self.wp_table.item(r, 1).text())
                wps.append((x, y))
            except Exception:
                pass
        
        self.global_leader_wps[swarm_name] = wps
        self.redraw_map()

    def redraw_map(self):
        scene = self.map_view.scene
        scene.clear() 

        pen_axis = QPen(QColor("#7F8C8D"), 0.5)
        scene.addLine(-2000, 0, 2000, 0, pen_axis) 
        scene.addLine(0, -2000, 0, 2000, pen_axis) 

        # 🌟 修复：绘制真实的五边形任务防区
        if self.current_area_vertices:
            poly = QPolygonF()
            for x, y in self.current_area_vertices:
                poly.append(QPointF(x, y))
            pen_poly = QPen(QColor("#2ECC71"), 2.0, Qt.SolidLine)
            brush_poly = QBrush(QColor(46, 204, 113, 40)) 
            scene.addPolygon(poly, pen_poly, brush_poly)

            v0 = self.current_area_vertices[0]
            area_name = self.lbl_bound_area.text().replace("已锁定: ", "")
            swarm_name = self.combo_swarm.currentText()
            text_area = scene.addText(f"{area_name} ({swarm_name})")
            text_area.setDefaultTextColor(QColor("#2ECC71"))
            text_area.setTransform(text_area.transform().scale(1, -1)) 
            text_area.setPos(v0[0], v0[1] + 10)

        # 🌟 修复：遍历绘制所有集群的历史航线
        for s_name, wps in self.global_leader_wps.items():
            if not wps: continue
            
            is_current = (s_name == self.combo_swarm.currentText())
            
            # 当前集群亮黄红色，非当前集群灰暗色
            line_color = QColor("#F1C40F") if is_current else QColor(127, 140, 141, 150)
            wp_color = QColor("#E74C3C") if is_current else QColor(149, 165, 166, 150)
            
            pen_line = QPen(line_color, 2.0 if is_current else 1.0)
            brush_wp = QBrush(wp_color)
            
            last_x, last_y = None, None
            for idx, (x, y) in enumerate(wps):
                scene.addEllipse(x - 3.0, y - 3.0, 6.0, 6.0, QPen(Qt.NoPen), brush_wp)
                if is_current:
                    text = scene.addText(f"L{idx+1}")
                    text.setDefaultTextColor(line_color)
                    text.setTransform(text.transform().scale(1, -1)) 
                    text.setPos(x + 5, y + 5)
                
                if last_x is not None:
                    scene.addLine(last_x, last_y, x, y, pen_line)
                last_x, last_y = x, y

        # 绘制 MATLAB ysACO 独立搜索的各 UAV 独立路径
        self._draw_ysaco_routes(scene)

    def on_map_clicked(self, x, y):
        if not self.radio_click.isChecked():
            return

        x = round(x, 1)
        y = round(y, 1)
        alt = self.txt_alt.text()
        
        self.wp_table.blockSignals(True)
        row = self.wp_table.rowCount()
        self.wp_table.insertRow(row)
        for col, val in enumerate([str(x), str(y), str(alt), "10.0"]):
            item = QTableWidgetItem(val)
            item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled | Qt.ItemIsEditable)
            item.setBackground(Qt.black)
            self.wp_table.setItem(row, col, item)
        self.wp_table.blockSignals(False)
        self.sync_and_redraw() 

    def generate_lawnmower_path(self):
        if not self.radio_algo.isChecked():
            return

        if not self.current_area_bounds:
            self.log("[参数异常] 任务区域未定义，无法执行解算逻辑。")
            return

        try:
            min_x, max_x, min_y, max_y = self.current_area_bounds
            spacing = float(self.txt_spacing.text())
            alt = self.txt_alt.text()
            speed = "10.0" 

            if spacing <= 0: return

            self.wp_table.blockSignals(True)
            self.wp_table.setRowCount(0)

            current_y = min_y
            direction = 1 

            while current_y <= max_y:
                if direction == 1:
                    self._insert_table_row_quietly(min_x, current_y, alt, speed)
                    self._insert_table_row_quietly(max_x, current_y, alt, speed)
                else:
                    self._insert_table_row_quietly(max_x, current_y, alt, speed)
                    self._insert_table_row_quietly(min_x, current_y, alt, speed)
                current_y += spacing
                direction *= -1

            self.wp_table.blockSignals(False)
            self.sync_and_redraw() 
            self.log(f"[自动规划] 航线解算完成，共生成 {self.wp_table.rowCount()} 个长机导航拐点。")

        except ValueError:
            self.log("[输入异常] 巡航高度或扫描间距存在非法字符。")
            self.wp_table.blockSignals(False)

    def _insert_table_row_quietly(self, x, y, z, spd):
        row = self.wp_table.rowCount()
        self.wp_table.insertRow(row)
        for col, val in enumerate([str(x), str(y), str(z), str(spd)]):
            item = QTableWidgetItem(val)
            item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled | Qt.ItemIsEditable)
            item.setBackground(Qt.black)
            self.wp_table.setItem(row, col, item)

    def clear_waypoints(self):
        self.wp_table.setRowCount(0)
        swarm_name = self.combo_swarm.currentText()
        if swarm_name in self.global_leader_wps:
            self.global_leader_wps[swarm_name] = []
        self.sync_and_redraw()

    # =========================================================
    # 外部通信与数据固化 
    # =========================================================
    def upload_mission(self):
        swarm_id = self.combo_swarm.currentText()
        if not swarm_id or "--" in swarm_id: return
        
        wp_count = self.wp_table.rowCount()
        if wp_count == 0:
            self.log("[执行异常] 导航序列为空，终止保存流程。")
            return
            
        # 🌟 修复 1：先去组网缓存里查真实名单，把集群名单里的【第一架飞机】设为默认长机
        leader_id = None
        try:
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            if os.path.exists(alloc_file):
                with open(alloc_file, 'r', encoding='utf-8') as f:
                    alloc_data = json.load(f)
                    if swarm_id in alloc_data and len(alloc_data[swarm_id]) > 0:
                        # 取出列表里第一个数字作为长机 (例如簇-02的6)
                        leader_id = str(alloc_data[swarm_id][0]) 
        except Exception: 
            pass

        if leader_id is None:
            leader_id = "0" # 极端异常情况下的最终保底

        # 🌟 修复 2：再去查具体的阵型文件。如果你在“集群控制”里专门指定过别的机号当长机，就用它覆盖默认值
        try:
            topo_file = os.path.expanduser(f"~/.swarm_topology_{swarm_id}.json")
            if os.path.exists(topo_file):
                with open(topo_file, 'r', encoding='utf-8') as f:
                    topo_data = json.load(f)
                    if "leader_id" in topo_data:
                        leader_id = str(topo_data["leader_id"])
        except Exception: 
            pass

        self.log(f"[任务控制] 正在将 {swarm_id} 主机(UAV-{leader_id})的控制基线写出并下发...")
        
        try:
            mission_file_path = os.path.expanduser(f"~/.swarm_mission_config_{swarm_id}.json")
            mission_data = {
                "assigned_swarm": swarm_id,
                "leader_id": leader_id,
                "waypoints": []
            }
            
            pose_array = None
            if HAS_ROS:
                pose_array = PoseArray()
                pose_array.header.frame_id = "map"
                pose_array.header.stamp = rospy.Time.now()
            
            for r in range(wp_count):
                x_val = float(self.wp_table.item(r, 0).text())
                y_val = float(self.wp_table.item(r, 1).text())
                z_val = float(self.wp_table.item(r, 2).text())
                spd_val = float(self.wp_table.item(r, 3).text())
                
                mission_data["waypoints"].append({"x": x_val, "y": y_val, "z": z_val, "speed": spd_val})
                
                if HAS_ROS:
                    p = Pose()
                    p.position.x = x_val
                    p.position.y = y_val
                    p.position.z = z_val
                    pose_array.poses.append(p)
                
            with open(mission_file_path, 'w', encoding='utf-8') as f:
                json.dump(mission_data, f, indent=4)
                
            if HAS_ROS:
                route_topic = f"/plane_{leader_id}/route_path"
                route_pub = rospy.Publisher(route_topic, PoseArray, queue_size=10, latch=True)
                
                from PyQt5.QtCore import QTimer
                QTimer.singleShot(200, lambda: route_pub.publish(pose_array))
                self.log(f"[数据总线] 已成功向实时总线话题 {route_topic} 注入 {wp_count} 个航路点！")
                
            self.log(f"[状态变更] 任务基线成功导出至: {mission_file_path}")
            QMessageBox.information(self, "指控系统", f"[{swarm_id}] 长机 UAV-{leader_id} 的航线保存成功！")
            
        except Exception as e:
            self.log(f"[执行异常] 任务导出失败。详情: {e}")

    def launch_qgc(self):
        self.log("[系统] 正在请求启动 QGroundControl 地面站进程...")
        qgc_path = os.path.expanduser("~/桌面/QGroundControl.AppImage")
        
        if not os.path.exists(qgc_path):
            self.log(f"[异常] 未找到 QGC 核心程序，请检查路径: {qgc_path}")
            return

        try:
            clean_env = os.environ.copy()
            toxic_keys = ['QT_PLUGIN_PATH', 'QT_QPA_PLATFORM_PLUGIN_PATH', 'LD_LIBRARY_PATH']
            for key in toxic_keys:
                if key in clean_env:
                    del clean_env[key]
                    self.log(f"[系统] 已清理冲突的环境变量: {key}")
            
            subprocess.Popen([qgc_path], env=clean_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.log("[系统] QGroundControl 进程启动成功！")
            
        except PermissionError:
            self.log("[权限异常] QGroundControl.AppImage 缺少可执行权限。请在终端运行: chmod +x ~/桌面/QGroundControl.AppImage")
        except Exception as e:
            self.log(f"[异常] QGroundControl 进程拉起失败。详情: {e}")

    def import_qgc_plan(self):
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择 QGC 任务文件", "", "QGC Plan Files (*.plan);;All Files (*)", options=options)
        
        if not file_path: return

        try:
            with open(file_path, 'r', encoding='utf-8') as f:
                plan_data = json.load(f)

            if "mission" not in plan_data or "items" not in plan_data["mission"]:
                self.log("[异常] 任务解析失败：未检测到有效的标准 QGC .plan 结构。")
                return

            if "plannedHomePosition" in plan_data["mission"]:
                home_pos = plan_data["mission"]["plannedHomePosition"]
                global REF_LAT, REF_LON
                REF_LAT = home_pos[0]
                REF_LON = home_pos[1]
                self.log(f"[坐标同步] 成功！系统局部 ENU 原点已自动对齐至 QGC 航线 Home 点: {REF_LAT}, {REF_LON}")
            else:
                self.log("[警告] 航线文件中未找到 PlannedHomePosition，可能产生坐标系偏差。")

            items = plan_data["mission"]["items"]
            waypoints_added = 0

            self.wp_table.blockSignals(True)
            self.wp_table.setRowCount(0)

            for item in items:
                cmd = item.get("command", 0)
                if cmd in [16, 21, 22, 84]: 
                    params = item.get("params", [])
                    if len(params) >= 7:
                        lat = params[4]
                        lon = params[5]
                        
                        if lat == 0 and lon == 0:
                            continue

                        safe_alt = self.txt_alt.text() if hasattr(self, 'txt_alt') else "30.0"
                        x, y = wgs84_to_enu(lon, lat)
                        self._insert_table_row_quietly(x, y, safe_alt, "10.0")
                        waypoints_added += 1

            self.wp_table.blockSignals(False)
            self.sync_and_redraw()
            self.log(f"[任务解析] 成功导入 {waypoints_added} 个航点。已忽略原始高度，采用安全高度: {safe_alt}m。")

        except Exception as e:
            self.log(f"[异常] 任务文件读取中断: {str(e)}")