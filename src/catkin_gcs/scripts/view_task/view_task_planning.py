# view_task_planning.py
# -*- coding: utf-8 -*-

import os
import sys
import math
import shlex
import subprocess
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, pyqtSignal, QTimer, QThread, QPointF
from PyQt5.QtGui import QFont, QColor, QBrush, QPen, QPolygonF, QPainter

# =========================================================
# 坐标系转换引擎：WGS84 (经纬度) <-> ENU (局部平面坐标/米)
# =========================================================
REF_LAT = 35.7210
REF_LON = -120.7679
R_EARTH = 6378137.0
DEFAULT_UAV_COUNT = 9

def enu_to_wgs84(x, y):
    lat = REF_LAT + (y / R_EARTH) * (180.0 / math.pi)
    lon = REF_LON + (x / (R_EARTH * math.cos(REF_LAT * math.pi / 180.0))) * (180.0 / math.pi)
    return f"{lon:.7f}", f"{lat:.7f}"

def wgs84_to_enu(lon, lat):
    x = (lon - REF_LON) * (math.pi / 180.0) * (R_EARTH * math.cos(REF_LAT * math.pi / 180.0))
    y = (lat - REF_LAT) * (math.pi / 180.0) * R_EARTH
    return round(x, 2), round(y, 2)

# =========================================================
# 网格裁剪核心算法 (MATLAB 风格自动子区划分)
# =========================================================
def grid_clip_polygon(enu_vertices, n_rows, n_cols):
    """
    将原始多边形按 n_rows 行 × n_cols 列的轴对齐网格进行裁剪，
    返回所有非空子多边形（每个子多边形为 [[x,y], ...] 格式）。
    """
    if len(enu_vertices) < 3:
        return []

    # 构建原始 QPolygonF
    orig_poly = QPolygonF()
    for x, y in enu_vertices:
        orig_poly.append(QPointF(x, y))

    # 计算包围盒并等分网格
    rect = orig_poly.boundingRect()
    x_min, y_min = rect.left(), rect.top()
    cell_w = rect.width() / n_cols
    cell_h = rect.height() / n_rows

    sub_polys = []

    for r in range(n_rows):
        for c in range(n_cols):
            # 构建当前网格单元格矩形
            cx = x_min + c * cell_w
            cy = y_min + r * cell_h
            cell_poly = QPolygonF([
                QPointF(cx,           cy),
                QPointF(cx + cell_w,  cy),
                QPointF(cx + cell_w,  cy + cell_h),
                QPointF(cx,           cy + cell_h)
            ])

            # 裁剪：取单元格与原始多边形的交集
            clipped = orig_poly.intersected(cell_poly)

            if not clipped.isEmpty():
                # 转换为 [[x,y], ...] 列表，去除闭合冗余点
                pts = []
                for i in range(clipped.count()):
                    pts.append([clipped.at(i).x(), clipped.at(i).y()])
                if len(pts) > 1:
                    dx = pts[0][0] - pts[-1][0]
                    dy = pts[0][1] - pts[-1][1]
                    if math.hypot(dx, dy) < 1e-3:
                        pts.pop()
                sub_polys.append(pts)

    return sub_polys

# =========================================================
# 区域设置专用弹窗 (支持多边形与圆形动态切换)
# =========================================================
# =========================================================
# 网格分割预览画板 (纯显示，无交互)
# =========================================================
class GridSplitCanvas(QGraphicsView):
    """
    网格分割预览画板 (纯显示，无鼠标交互)
    绘制：原始多边形(黄色)、网格虚线(蓝色)、裁剪子多边形(彩色填充)
    """

    PALETTE = [
        QColor("#2ECC71"),  # 绿色
        QColor("#9B59B6"),  # 紫色
        QColor("#E74C3C"),  # 红色
        QColor("#3498DB"),  # 蓝色
        QColor("#F39C12"),  # 橙色
        QColor("#1ABC9C"),  # 青色
        QColor("#E91E63"),  # 粉红
        QColor("#00BCD4"),  # 湖蓝
        QColor("#FF9800"),  # 琥珀
        QColor("#8BC34A"),  # 亮绿
    ]

    def __init__(self):
        super().__init__()
        self.scene = QGraphicsScene()
        self.setScene(self.scene)
        self.scale(1, -1)  # Y 轴朝上 (数学坐标系)
        self.setRenderHint(QPainter.Antialiasing)
        self.setBackgroundBrush(QBrush(QColor("#050505")))
        self.setDragMode(QGraphicsView.ScrollHandDrag)

        self._orig_item = None
        self._grid_lines = []
        self._sub_poly_items = []

    def set_preview(self, orig_vertices, n_rows, n_cols):
        """更新画板预览"""
        # 清理旧图元
        if self._orig_item:
            self.scene.removeItem(self._orig_item)
            self._orig_item = None
        for line in self._grid_lines:
            self.scene.removeItem(line)
        for item in self._sub_poly_items:
            self.scene.removeItem(item)
        self._grid_lines.clear()
        self._sub_poly_items.clear()

        if len(orig_vertices) < 3:
            return

        # 构建原始 QPolygonF
        orig_poly = QPolygonF()
        for x, y in orig_vertices:
            orig_poly.append(QPointF(x, y))

        # 1. 绘制原始多边形 (黄色半透明填充 + 黄色边框)
        self._orig_item = self.scene.addPolygon(
            orig_poly,
            QPen(QColor("#F1C40F"), 2),
            QBrush(QColor(241, 196, 15, 40))
        )

        # 2. 计算包围盒并绘制网格虚线
        rect = orig_poly.boundingRect()
        x_min, y_min = rect.left(), rect.top()
        x_max, y_max = rect.right(), rect.bottom()
        cell_w = rect.width() / n_cols
        cell_h = rect.height() / n_rows

        grid_pen = QPen(QColor("#3498DB"), 1, Qt.DashLine)

        # 水平网格线
        for r in range(n_rows + 1):
            y = y_min + r * cell_h
            line = self.scene.addLine(x_min, y, x_max, y, grid_pen)
            self._grid_lines.append(line)

        # 垂直网格线
        for c in range(n_cols + 1):
            x = x_min + c * cell_w
            line = self.scene.addLine(x, y_min, x, y_max, grid_pen)
            self._grid_lines.append(line)

        # 3. 执行网格裁剪并绘制子多边形 (彩色填充)
        sub_polys = grid_clip_polygon(orig_vertices, n_rows, n_cols)

        for i, pts in enumerate(sub_polys):
            color = self.PALETTE[i % len(self.PALETTE)]
            qpoly = QPolygonF()
            for x, y in pts:
                qpoly.append(QPointF(x, y))
            item = self.scene.addPolygon(
                qpoly,
                QPen(color, 2),
                QBrush(QColor(color.red(), color.green(), color.blue(), 70))
            )
            self._sub_poly_items.append(item)

        # 4. 自动调整视图范围
        margin = max(cell_w, cell_h) * 0.2
        view_rect = rect.adjusted(-margin, -margin, margin, margin)
        self.scene.setSceneRect(view_rect)
        self.fitInView(view_rect, Qt.KeepAspectRatio)

# =========================================================
# 网格自动分割弹窗
# =========================================================
class GridSplitDialog(QDialog):
    """
    网格自动分割弹窗
    提供行/列数控制、实时预览、确认/取消
    """

    def __init__(self, parent, card_data):
        super().__init__(parent)
        self.card_data = card_data
        self.orig_vertices = card_data.get('enu_vertices', [])
        self.sub_polys = []

        self.setWindowTitle(f"网格分割 - {card_data['name']}")
        self.resize(900, 750)
        self.setStyleSheet("background-color: #1A1C26; color: white;")
        self.setMinimumSize(600, 500)

        layout = QVBoxLayout(self)

        # ---- 顶栏：操作提示 ----
        lbl_hint = QLabel("自动网格分割：将原始防区按 N 行 × M 列的网格均匀裁剪")
        lbl_hint.setStyleSheet("font-size: 18px; font-weight:bold; color: #E67E22; padding: 10px;")
        layout.addWidget(lbl_hint)

        # ---- 参数控制栏 ----
        ctrl_layout = QHBoxLayout()
        ctrl_layout.setSpacing(30)

        # 行数 (n_rows)
        row_layout = QHBoxLayout()
        lbl_row = QLabel("行数 (N):")
        lbl_row.setStyleSheet("font-size: 20px; font-weight: bold; color: #BDC3C7;")
        self.spin_rows = QSpinBox()
        self.spin_rows.setRange(1, 20)
        self.spin_rows.setValue(2)
        self.spin_rows.setStyleSheet(
            "QSpinBox { background-color: #121212; color: #2ECC71; "
            "border: 1px solid #34495E; font-size: 22px; padding: 6px; min-width: 80px; }"
        )
        self.spin_rows.valueChanged.connect(self._on_params_changed)
        row_layout.addWidget(lbl_row)
        row_layout.addWidget(self.spin_rows)
        ctrl_layout.addLayout(row_layout)

        # 列数 (n_cols)
        col_layout = QHBoxLayout()
        lbl_col = QLabel("列数 (M):")
        lbl_col.setStyleSheet("font-size: 20px; font-weight: bold; color: #BDC3C7;")
        self.spin_cols = QSpinBox()
        self.spin_cols.setRange(1, 20)
        self.spin_cols.setValue(2)
        self.spin_cols.setStyleSheet(
            "QSpinBox { background-color: #121212; color: #2ECC71; "
            "border: 1px solid #34495E; font-size: 22px; padding: 6px; min-width: 80px; }"
        )
        self.spin_cols.valueChanged.connect(self._on_params_changed)
        col_layout.addWidget(lbl_col)
        col_layout.addWidget(self.spin_cols)
        ctrl_layout.addLayout(col_layout)

        # 子区域数量标签
        self.lbl_count = QLabel("产生 4 个子区域")
        self.lbl_count.setStyleSheet("font-size: 22px; font-weight: bold; color: #2ECC71; padding: 6px;")
        ctrl_layout.addWidget(self.lbl_count)
        ctrl_layout.addStretch()

        layout.addLayout(ctrl_layout)

        # ---- 预览画布 ----
        self.canvas = GridSplitCanvas()
        layout.addWidget(self.canvas)

        # ---- 底栏按钮 ----
        btn_layout = QHBoxLayout()
        self.btn_confirm = QPushButton("确认分割")
        self.btn_confirm.setStyleSheet(
            "QPushButton { background-color: #27AE60; color: white; "
            "font-weight:bold; height: 45px; font-size: 18px; border-radius: 6px; } "
            "QPushButton:disabled { background-color: #7F8C8D; }"
        )
        self.btn_confirm.clicked.connect(self.accept)

        btn_cancel = QPushButton("取消")
        btn_cancel.setStyleSheet(
            "background-color: #C0392B; font-weight:bold; "
            "height: 45px; font-size: 18px; border-radius: 6px;"
        )
        btn_cancel.clicked.connect(self.reject)

        btn_layout.addWidget(self.btn_confirm)
        btn_layout.addWidget(btn_cancel)
        layout.addLayout(btn_layout)

        # 初始化首次预览
        self._on_params_changed()

    def _on_params_changed(self):
        """spinbox 值变化时实时更新预览"""
        n_rows = self.spin_rows.value()
        n_cols = self.spin_cols.value()
        self.sub_polys = grid_clip_polygon(self.orig_vertices, n_rows, n_cols)

        count = len(self.sub_polys)
        if count == 0:
            self.lbl_count.setText("无有效子区域")
            self.lbl_count.setStyleSheet("font-size: 22px; font-weight: bold; color: #E74C3C; padding: 6px;")
            self.btn_confirm.setEnabled(False)
        elif count == 1:
            self.lbl_count.setText("仅 1 个子区域 (等同未切割)")
            self.lbl_count.setStyleSheet("font-size: 22px; font-weight: bold; color: #F39C12; padding: 6px;")
            self.btn_confirm.setEnabled(True)
        else:
            self.lbl_count.setText(f"产生 {count} 个子区域")
            self.lbl_count.setStyleSheet("font-size: 22px; font-weight: bold; color: #2ECC71; padding: 6px;")
            self.btn_confirm.setEnabled(True)

        self.canvas.set_preview(self.orig_vertices, n_rows, n_cols)

    def get_split_data(self):
        """
        Returns:
            dict: {'sub_polys': list of [x,y] pairs, 'n_rows': int, 'n_cols': int}
        """
        return {
            'sub_polys': self.sub_polys,
            'n_rows': self.spin_rows.value(),
            'n_cols': self.spin_cols.value()
        }
class AreaSettingDialog(QDialog):
    def __init__(self, parent=None, card_data=None):
        super().__init__(parent)
        self.card_data = card_data
        self.setWindowTitle(f"设置搜索区域 {card_data['name']}")
        self.resize(550, 350)
        self.setStyleSheet("""
            QDialog { background-color: #1A1C26; color: white; }
            QLabel { color: #BDC3C7; font-size: 18px; font-weight: bold; }
            QLineEdit, QTextEdit, QComboBox { background-color: #121212; color: #2ECC71; border: 1px solid #34495E; font-size: 18px; padding: 5px; }
            QPushButton { color: white; font-weight: bold; border-radius: 4px; padding: 8px; font-size: 18px; }
        """)
        layout = QVBoxLayout(self)

        type_layout = QHBoxLayout()
        type_layout.addWidget(QLabel("区域形状:"))
        self.combo_type = QComboBox()
        self.combo_type.addItems(["多边形 (Polygon)", "圆形 (Circle)"])
        type_layout.addWidget(self.combo_type)
        layout.addLayout(type_layout)

        self.stack = QStackedWidget()

        # ---------- 第1页: 多边形输入 ----------
        self.page_poly = QWidget()
        poly_layout = QVBoxLayout(self.page_poly)
        poly_layout.setContentsMargins(0, 10, 0, 0)
        
        coord_mode_layout = QHBoxLayout()
        coord_mode_layout.addWidget(QLabel("坐标模式:"))
        self.combo_coord_mode = QComboBox()
        self.combo_coord_mode.addItems(["经纬度 (Lon, Lat 序列)", "局部平面坐标 (X,Y 米 序列)"])
        coord_mode_layout.addWidget(self.combo_coord_mode)
        poly_layout.addLayout(coord_mode_layout)

        self.txt_poly = QTextEdit()
        self.txt_poly.setPlaceholderText("请输入顶点坐标序列，以分号隔开...\n如: 116.3,39.9; 116.4,39.9; 116.4,40.0")
        poly_layout.addWidget(self.txt_poly)

        btn_import = QPushButton("从文件导入 (.txt/.json)")
        btn_import.setStyleSheet("background-color: #8E44AD;")
        btn_import.clicked.connect(self.import_file)
        poly_layout.addWidget(btn_import)
        self.stack.addWidget(self.page_poly)

        # ---------- 第2页: 圆形输入 ----------
        self.page_circle = QWidget()
        circle_layout = QGridLayout(self.page_circle)
        circle_layout.setContentsMargins(0, 10, 0, 0)
        circle_layout.setSpacing(15)
        
        circle_layout.addWidget(QLabel("中心经度 (Lon):"), 0, 0)
        self.txt_lon = QLineEdit("0.0")
        circle_layout.addWidget(self.txt_lon, 0, 1)
        
        circle_layout.addWidget(QLabel("中心纬度 (Lat):"), 1, 0)
        self.txt_lat = QLineEdit("0.0")
        circle_layout.addWidget(self.txt_lat, 1, 1)
        
        circle_layout.addWidget(QLabel("搜索半径 (米):"), 2, 0)
        self.txt_radius = QLineEdit("500")
        circle_layout.addWidget(self.txt_radius, 2, 1)
        circle_layout.setRowStretch(3, 1)
        self.stack.addWidget(self.page_circle)

        layout.addWidget(self.stack)
        self.combo_type.currentIndexChanged.connect(self.stack.setCurrentIndex)

        btn_layout = QHBoxLayout()
        btn_ok = QPushButton("确认设置")
        btn_ok.setStyleSheet("background-color: #27AE60;")
        btn_cancel = QPushButton("取消")
        btn_cancel.setStyleSheet("background-color: #C0392B;")
        btn_ok.clicked.connect(self.accept)
        btn_cancel.clicked.connect(self.reject)
        btn_layout.addWidget(btn_ok)
        btn_layout.addWidget(btn_cancel)
        layout.addLayout(btn_layout)
        
        # 恢复上次的数据
        if card_data.get('shape_type') == 1:
            self.combo_type.setCurrentIndex(1)
            self.txt_lon.setText(str(card_data.get('circle_lon', '0.0')))
            self.txt_lat.setText(str(card_data.get('circle_lat', '0.0')))
            self.txt_radius.setText(str(card_data.get('circle_radius', '500')))
        else:
            self.combo_type.setCurrentIndex(0)
            self.combo_coord_mode.setCurrentIndex(card_data.get('poly_mode', 0))
            self.txt_poly.setText(card_data.get('poly_text', ''))

    def import_file(self):
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getOpenFileName(
            self, "导入离线多边形", os.path.expanduser("~/catkin_ws/src/catkin_gcs/scripts"), "文本/JSON文件 (*.txt *.json);;所有文件 (*)", options=options)
        if not file_path: return
        try:
            with open(file_path, 'r', encoding='utf-8') as f:
                content = f.read().strip()
            if content.startswith("[") and content.endswith("]"):
                import json
                pts = json.loads(content)
                formatted_str = "; ".join([f"{pt[0]},{pt[1]}" for pt in pts])
            else:
                formatted_str = content.replace('\n', ' ').replace('，', ',').replace('；', ';')
            self.txt_poly.setText(formatted_str)
            self.combo_coord_mode.setCurrentIndex(1)  # 导入文件默认切换为 ENU 局部平面坐标模式
            QMessageBox.information(self, "导入成功", "多边形数据已载入！\n坐标模式已自动切换为「局部平面坐标」。")
        except Exception as e:
            QMessageBox.critical(self, "导入失败", f"文件解析异常:\n{e}")

    def get_data(self):
        return {
            "shape_type": self.combo_type.currentIndex(),
            "poly_mode": self.combo_coord_mode.currentIndex(),
            "poly_text": self.txt_poly.toPlainText().strip(),
            "circle_lon": self.txt_lon.text(),
            "circle_lat": self.txt_lat.text(),
            "circle_radius": self.txt_radius.text()
        }
    
# =========================================================
# 高频并发监控线程 (支持同时就绪多台)
# =========================================================
class SubprocessMonitorThread(QThread):
    single_ready_signal = pyqtSignal() 

    def __init__(self, cmd):
        super().__init__()
        self.cmd = cmd

    def run(self):
        try:
            process = subprocess.Popen(
                self.cmd,
                shell=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, 
                text=True,
                bufsize=1,
                universal_newlines=True
            )
            
            for line in iter(process.stdout.readline, ''):
                if not line:
                    break
                sys.stdout.write(line)
                sys.stdout.flush()
                
                if "Ready for takeoff" in line:
                    self.single_ready_signal.emit()
                    
            process.stdout.close()
            process.wait()
        except Exception as e:
            print(f"[终端监控线程异常] {e}")

# =========================================================
# 任务规划核心视图
# =========================================================
class TaskPlanningView(QWidget):
    uav_setup_confirmed = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__()
        self.area_cards = []       
        self.area_counter = 0      
        
        self.uav_buttons = []
        self.swarm_counter = 1
        
        self.ready_token_count = 0  
        self.token_consumer_timer = QTimer(self)
        self.token_consumer_timer.timeout.connect(self._consume_token_and_light_up)
        
        self.init_ui()

    def log(self, msg):
        if hasattr(self.window(), 'log'):
            self.window().log(msg)
        else:
            print(msg)

    def init_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(15, 15, 15, 15)

        self.tabs = QTabWidget()
        self.tabs.setStyleSheet("""
            QTabWidget::pane { border: 1px solid #2C3E50; background-color: #1A1C26; border-radius: 4px; }
            QTabBar::tab { background: #0F111A; color: #7F8C8D; padding: 12px 10px; width: 100px; font-size:  20px; font-weight: bold; border: 1px solid #2C3E50; }
            QTabBar::tab:selected { background: #2980B9; color: white; }
            QTabBar::tab:hover:!selected { background: #1E222D; }
        """)

        self.tab_task_manage = QWidget()
        self.tab_swarm_formation = QWidget()

        self.tabs.addTab(self.tab_task_manage, "任务管理")
        self.tabs.addTab(self.tab_swarm_formation, "集群组建")

        self.init_task_manage_tab()
        self.init_swarm_formation_tab()

        layout.addWidget(self.tabs)
        
        # 当前控制逻辑默认显示 9 架 UAV；每架 UAV 的算力板由下拉框独立选择。
        for _ in range(DEFAULT_UAV_COUNT):
            self.add_uav_row()
        self.add_task_area()  
        self.add_task_area()  

    def init_task_manage_tab(self):
        layout = QVBoxLayout(self.tab_task_manage)
        layout.setContentsMargins(15, 15, 15, 15)
        layout.setSpacing(15)
        
        group_uav = QGroupBox("无人机配置")
        group_uav.setStyleSheet("QGroupBox { border: 2px solid #34495E; border-radius: 8px; margin-top: 15px; padding-top: 25px; font-size: 22px; font-weight: bold; color: #5DADE2; } QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 8px; }")
        gu_layout = QVBoxLayout(group_uav)
        
        tool_layout = QHBoxLayout()
        lbl_hint = QLabel("请在表格中编辑每个节点的经纬度、高度及算力分配：")
        lbl_hint.setStyleSheet("color: #F1C40F; font-size: 28px;")
        
        btn_add = QPushButton("添加无人机")
        btn_add.setStyleSheet("background-color: #2980B9; color: white; font-weight: bold; height: 40px; border-radius: 4px; padding: 0 15px;font-size: 28px;")
        btn_add.clicked.connect(self.add_uav_row)
        
        btn_remove = QPushButton("移除无人机")
        btn_remove.setStyleSheet("background-color: #C0392B; color: white; font-weight: bold; height: 40px; border-radius: 4px; padding: 0 15px;font-size: 28px;")
        btn_remove.clicked.connect(self.remove_uav_row)

        btn_import = QPushButton("一键导入")
        btn_import.setStyleSheet("background-color: #16A085; color: white; font-weight: bold; height: 40px; border-radius: 4px; padding: 0 15px;font-size: 28px;")
        btn_import.clicked.connect(self.import_uav_config)
        
        tool_layout.addWidget(lbl_hint, stretch=3)
        tool_layout.addWidget(btn_add)
        tool_layout.addWidget(btn_remove)
        tool_layout.addWidget(btn_import)
        gu_layout.addLayout(tool_layout)

        self.uav_table = QTableWidget(0, 6)
        self.uav_table.setStyleSheet("""
            QTableWidget { background-color: #1E1E1E; color: #E0E0E0; gridline-color: #34495E; font-size: 28px; border: 1px solid #34495E; }
            QHeaderView::section { background-color: #2C3E50; color: #5DADE2; font-size: 28px; font-weight: bold; height: 65px; }
        """)
        self.uav_table.setHorizontalHeaderLabels(['节点 ID', '经度 (Lon)', '纬度 (Lat)', '初始高度 (m)', '算力分配', '运行状态'])
        self.uav_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.uav_table.verticalHeader().setDefaultSectionSize(55)
        self.uav_table.verticalHeader().setVisible(False)
        gu_layout.addWidget(self.uav_table)
        
        group_area = QGroupBox("任务设置")
        group_area.setStyleSheet("QGroupBox { border: 2px solid #34495E; border-radius: 8px; margin-top: 15px; padding-top: 25px; font-size: 18px; font-weight: bold; color: #5DADE2; } QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 8px; }")
        area_layout = QVBoxLayout(group_area)
        
        btn_add_area = QPushButton("新增区域")
        btn_add_area.setStyleSheet("background-color: #8E44AD; color: white; font-weight: bold; height: 40px; border-radius: 6px; padding: 0 25px; max-width: 200px;font-size: 25px;")
        btn_add_area.clicked.connect(self.add_task_area)
        area_layout.addWidget(btn_add_area, alignment=Qt.AlignLeft)
        
        self.scroll_area_def = QScrollArea()
        self.scroll_area_def.setWidgetResizable(True)
        self.scroll_area_def.setStyleSheet("QScrollArea { border: none; background-color: #0F111A; }")
        self.scroll_widget_def = QWidget()
        self.scroll_widget_def.setStyleSheet("background-color: #0F111A;") 
        self.scroll_layout_def = QVBoxLayout(self.scroll_widget_def)
        self.scroll_layout_def.setSpacing(15) 
        self.scroll_layout_def.setAlignment(Qt.AlignTop)
        self.scroll_area_def.setWidget(self.scroll_widget_def)
        area_layout.addWidget(self.scroll_area_def)

        btn_confirm = QPushButton("确认配置并部署仿真")
        btn_confirm.setFixedHeight(50)
        # 修正：字号保持 25px，不变小
        btn_confirm.setStyleSheet("QPushButton { background-color: #27AE60; color: white; font-size: 25px; font-weight: bold; border-radius: 6px; } QPushButton:hover { background-color: #2ECC71; }")
        btn_confirm.clicked.connect(self.launch_and_deploy_all)

        layout.addWidget(group_uav, stretch=2)
        layout.addWidget(group_area, stretch=2)
        layout.addWidget(btn_confirm)

    def add_uav_row(self):
        row_idx = self.uav_table.rowCount()
        self.uav_table.insertRow(row_idx)
        
        x_arr = [0, 0, 0, -10, -10, -10, -20, -20, -20]
        y_arr = [0, 10, -10, 10, 0, -10, 0, 10, -10]
        local_x = x_arr[row_idx] if row_idx < 9 else 0.0
        local_y = y_arr[row_idx] if row_idx < 9 else 0.0
        default_lon, default_lat = enu_to_wgs84(local_x, local_y)
        
        item_id = QTableWidgetItem(str(row_idx))
        item_id.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
        item_id.setTextAlignment(Qt.AlignCenter)
        item_id.setForeground(QBrush(QColor("#E0E0E0"))) 
        self.uav_table.setItem(row_idx, 0, item_id)
        
        for col, val in enumerate([default_lon, default_lat, "0.8"], start=1):
            item = QTableWidgetItem(val)
            item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled | Qt.ItemIsEditable)
            item.setTextAlignment(Qt.AlignCenter)
            item.setForeground(QBrush(QColor("#E0E0E0"))) 
            self.uav_table.setItem(row_idx, col, item)
            
        combo_compute = QComboBox()
        combo_compute.addItem("本地部署", "LOCAL")
        combo_compute.addItem("NVIDIA 机载板", "NVIDIA")
        combo_compute.addItem("RK3568 机载板", "RK3568")
        combo_compute.setStyleSheet("background-color: #1E1E1E; color: #2ECC71; border: 1px solid #34495E; font-weight: bold;font-size: 28px;")
        self.uav_table.setCellWidget(row_idx, 4, combo_compute)
            
        lbl_status = QLabel("静态配置 (Static)")
        lbl_status.setAlignment(Qt.AlignCenter)
        lbl_status.setStyleSheet("color: #BDC3C7; font-weight: bold; background-color: transparent;font-size: 28px;")
        self.uav_table.setCellWidget(row_idx, 5, lbl_status)

    def remove_uav_row(self):
        row_idx = self.uav_table.rowCount()
        if row_idx > 0: 
            self.uav_table.removeRow(row_idx - 1)

    # =========================================================
    # 一键导入无人机配置（CSV/TXT/JSON）
    # =========================================================
    def import_uav_config(self):
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getOpenFileName(
            self, "一键导入无人机配置", os.path.expanduser("~"),
            "配置/坐标文件 (*.csv *.txt *.json);;所有文件 (*)", options=options)
        if not file_path:
            return

        try:
            with open(file_path, "r", encoding="utf-8") as f:
                raw = f.read()
        except OSError as e:
            QMessageBox.critical(self, "读取失败", f"无法读取文件：\n{file_path}\n\n{e}")
            return

        entries = self._parse_uav_import(raw)
        if not entries:
            QMessageBox.warning(
                self, "解析失败",
                "未能从文件中解析出任何有效的无人机配置。\n\n"
                "支持两种格式：\n"
                "1) 文本/CSV：每行 `ID, 经度, 纬度, 高度[, 算力]`，用逗号/空格/Tab 分隔，`#` 开头为注释\n"
                "2) JSON：[{\"id\":0,\"lon\":-120.76,\"lat\":35.72,\"alt\":50,\"compute\":\"LOCAL\"}, ...]\n\n"
                "算力可省略，默认 LOCAL（可选 LOCAL / NVIDIA / RK3568）。")
            return

        self.uav_table.setRowCount(0)
        for uav_id, lon, lat, alt, compute in entries:
            self._insert_imported_uav_row(uav_id, lon, lat, alt, compute)

        self.log(f"[无人机配置] 一键导入完成：共 {len(entries)} 架无人机。")
        QMessageBox.information(self, "导入完成", f"成功导入 {len(entries)} 架无人机配置。")

    def _parse_uav_import(self, raw):
        import json
        raw = raw.strip()
        if not raw:
            return []

        entries = []
        stripped = raw.lstrip()
        if stripped.startswith("{") or stripped.startswith("["):
            try:
                data = json.loads(stripped)
            except ValueError:
                data = None
            if isinstance(data, dict):
                data = data.get("uavs", data.get("nodes", data.get("uav_list", [])))
            if isinstance(data, list):
                for obj in data:
                    entry = self._normalize_uav_entry(obj)
                    if entry is not None:
                        entries.append(entry)
                return entries

        valid_compute = {"LOCAL", "NVIDIA", "RK3568"}
        for line in raw.splitlines():
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = [p.strip() for p in line.split(",")] if "," in line else line.split()
            if len(parts) < 4:
                continue
            try:
                uav_id = int(float(parts[0]))
                lon = float(parts[1])
                lat = float(parts[2])
                alt = float(parts[3])
                compute = parts[4].upper() if len(parts) >= 5 else "LOCAL"
                if compute not in valid_compute:
                    compute = "LOCAL"
                entries.append((uav_id, lon, lat, alt, compute))
            except (TypeError, ValueError):
                continue

        return entries

    @staticmethod
    def _normalize_uav_entry(obj):
        valid_compute = {"LOCAL", "NVIDIA", "RK3568"}

        def norm_compute(c):
            c = str(c).upper()
            return c if c in valid_compute else "LOCAL"

        if isinstance(obj, (list, tuple)):
            if len(obj) < 4:
                return None
            try:
                uav_id = int(float(obj[0]))
                lon, lat, alt = float(obj[1]), float(obj[2]), float(obj[3])
                compute = norm_compute(obj[4]) if len(obj) > 4 else "LOCAL"
                return (uav_id, lon, lat, alt, compute)
            except (TypeError, ValueError):
                return None
        if isinstance(obj, dict):
            try:
                uav_id = int(obj.get("id", obj.get("uav_id", 0)))
                lon = float(obj.get("lon", obj.get("longitude", 0)))
                lat = float(obj.get("lat", obj.get("latitude", 0)))
                alt = float(obj.get("alt", obj.get("altitude", obj.get("height", obj.get("z", 50)))))
                compute = norm_compute(obj.get("compute", obj.get("type", "LOCAL")))
                return (uav_id, lon, lat, alt, compute)
            except (TypeError, ValueError):
                return None
        return None

    def _insert_imported_uav_row(self, uav_id, lon, lat, alt, compute):
        row_idx = self.uav_table.rowCount()
        self.uav_table.insertRow(row_idx)

        item_id = QTableWidgetItem(str(int(uav_id)))
        item_id.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
        item_id.setTextAlignment(Qt.AlignCenter)
        item_id.setForeground(QBrush(QColor("#E0E0E0")))
        self.uav_table.setItem(row_idx, 0, item_id)

        for col, val in enumerate([f"{lon:.7f}", f"{lat:.7f}", f"{alt:g}"], start=1):
            item = QTableWidgetItem(val)
            item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled | Qt.ItemIsEditable)
            item.setTextAlignment(Qt.AlignCenter)
            item.setForeground(QBrush(QColor("#E0E0E0")))
            self.uav_table.setItem(row_idx, col, item)

        combo_compute = QComboBox()
        combo_compute.addItem("本地部署", "LOCAL")
        combo_compute.addItem("NVIDIA 机载板", "NVIDIA")
        combo_compute.addItem("RK3568 机载板", "RK3568")
        combo_compute.setStyleSheet("background-color: #1E1E1E; color: #2ECC71; border: 1px solid #34495E; font-weight: bold;font-size: 28px;")
        idx = combo_compute.findData(compute if compute in ("LOCAL", "NVIDIA", "RK3568") else "LOCAL")
        if idx >= 0:
            combo_compute.setCurrentIndex(idx)
        self.uav_table.setCellWidget(row_idx, 4, combo_compute)

        lbl_status = QLabel("静态配置 (Static)")
        lbl_status.setAlignment(Qt.AlignCenter)
        lbl_status.setStyleSheet("color: #BDC3C7; font-weight: bold; background-color: transparent;font-size: 28px;")
        self.uav_table.setCellWidget(row_idx, 5, lbl_status)

    def add_task_area(self):
        # =========================================================
        # 🌟 核心升级：智能字母回收算法 (替代无脑累加)
        # =========================================================
        existing_names = [card['name'] for card in self.area_cards]
        area_name = 'A'
        for i in range(26):  # 从 A 扫描到 Z
            candidate = chr(65 + i)
            if candidate not in existing_names:
                area_name = candidate
                break
        # =========================================================

        card_area = QGroupBox(f"搜索区域 {area_name}")
        card_area.setStyleSheet("QGroupBox { border: 1px solid #7F8C8D; border-radius: 6px; padding-top: 25px; color: #F1C40F; background-color: #000000; font-size: 20px; font-weight: bold;} QGroupBox::title { left: 10px; }")
        
        ca_layout = QVBoxLayout(card_area)
        ca_layout.setContentsMargins(15, 20, 15, 15)
        
        lbl_info = QLabel("尚未配置区域参数\n请点击下方【设置区域】按钮进行配置")
        lbl_info.setStyleSheet("color: #E0E0E0; font-size: 18px; background-color: transparent;")
        lbl_info.setWordWrap(True)
        ca_layout.addWidget(lbl_info)
        
        btn_layout = QHBoxLayout()
        btn_layout.setSpacing(15)
        
        btn_split = QPushButton("分割区域")
        btn_set = QPushButton("设置区域")
        btn_del = QPushButton("移除区域")
        
        btn_split.setStyleSheet("background-color: #2980B9; color: white; padding: 10px; border-radius: 4px; font-weight: bold; font-size: 18px;")
        btn_set.setStyleSheet("background-color: #27AE60; color: white; padding: 10px; border-radius: 4px; font-weight: bold; font-size: 18px;")
        btn_del.setStyleSheet("background-color: #C0392B; color: white; padding: 10px; border-radius: 4px; font-weight: bold; font-size: 18px;")
        
        btn_layout.addWidget(btn_split)
        btn_layout.addWidget(btn_set)
        btn_layout.addWidget(btn_del)
        ca_layout.addLayout(btn_layout)

        card_data = {
            'name': area_name,
            'widget': card_area,
            'lbl_info': lbl_info,
            'shape_type': 0, 
            'poly_mode': 0, 
            'poly_text': '',
            'circle_lon': '0.0',
            'circle_lat': '0.0',
            'circle_radius': '500',
            'enu_vertices': [] 
        }
        
        btn_set.clicked.connect(lambda _, cd=card_data: self.open_area_setting_dialog(cd))
        btn_del.clicked.connect(lambda _, cd=card_data: self.delete_task_area(cd))
        btn_split.clicked.connect(lambda _, cd=card_data: self.split_task_area(cd))
        
        self.area_cards.append(card_data)
        self.scroll_layout_def.addWidget(card_area)

    def open_area_setting_dialog(self, card_data):
        dialog = AreaSettingDialog(self.window(), card_data)
        if dialog.exec_():
            data = dialog.get_data()
            card_data.update(data)
            
            enu_vertices = []
            try:
                if data['shape_type'] == 0: 
                    raw_text = data['poly_text'].replace('，', ',').replace('；', ';')
                    pairs = [p.strip() for p in raw_text.split(';') if p.strip()]
                    for pair in pairs:
                        v1, v2 = map(float, pair.split(','))
                        if data['poly_mode'] == 0:
                            ex, ey = wgs84_to_enu(v1, v2)
                        else:
                            ex, ey = v1, v2
                        enu_vertices.append([ex, ey])
                    card_data['lbl_info'].setText(f"当前状态: 多边形已配置\n有效物理节点数: {len(enu_vertices)} 个")
                else: 
                    lon = float(data['circle_lon'])
                    lat = float(data['circle_lat'])
                    radius = float(data['circle_radius'])
                    cx, cy = wgs84_to_enu(lon, lat)
                    
                    # 巧思：底层生成 36边形完美模拟圆形，无缝兼容后续绘图和航线生成
                    for i in range(36):
                        angle = math.radians(i * 10)
                        ex = cx + radius * math.cos(angle)
                        ey = cy + radius * math.sin(angle)
                        enu_vertices.append([ex, ey])
                        
                    card_data['lbl_info'].setText(f"当前状态: 圆形已配置\n防区中心: Lon {lon:.4f}, Lat {lat:.4f}\n覆盖半径: {radius} 米")
                
                card_data['enu_vertices'] = enu_vertices
            except Exception as e:
                QMessageBox.critical(self, "参数错误", f"解析失败，请检查输入格式或文件内容:\n{e}")

    def split_task_area(self, card_data):
        if not card_data.get('enu_vertices'):
            QMessageBox.warning(self, "操作被拒", "该区域尚未配置多边形数据！请先点击【设置区域】导入或生成几何形状。")
            return

        dialog = GridSplitDialog(self.window(), card_data)
        if dialog.exec_():
            result = dialog.get_split_data()
            sub_polys = result['sub_polys']
            n_rows = result['n_rows']
            n_cols = result['n_cols']
            old_name = card_data['name']

            # ---- 边界情况处理 ----
            if len(sub_polys) == 0:
                QMessageBox.warning(self, "网格分割失败",
                    "当前网格参数未能产生任何有效子区域，请调整行/列数后重试。")
                return

            if len(sub_polys) == 1:
                reply = QMessageBox.question(self, "分割结果提示",
                    "当前网格参数仅产生 1 个子区域（等同于未切割）。\n"
                    "是否仍要创建一个新的衍生区域？",
                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
                if reply == QMessageBox.No:
                    return

            # 1. 移除旧的母体防区卡片 (释放字母命名槽位)
            self.delete_task_area(card_data)

            # 2. 为每个子多边形创建新卡片并注入数据
            new_cards = []
            for poly in sub_polys:
                self.add_task_area()
                new_cards.append(self.area_cards[-1])
                self._inject_split_data(self.area_cards[-1], poly)

            # 3. 日志
            new_names = ", ".join(c['name'] for c in new_cards)
            self.log(f"[战术控制] 区域 {old_name} 已执行网格裂变 ({n_rows}×{n_cols})，演化为 {len(sub_polys)} 个衍生子区域: {new_names}。")

    def _inject_split_data(self, card_data, enu_pts):
        """隐式注入分割后的坐标数据，实现无缝裂变"""
        card_data['shape_type'] = 0
        card_data['poly_mode'] = 1  # 强制设置为局部平面坐标模式(ENU)
        card_data['enu_vertices'] = enu_pts

        # 重新格式化坐标字符串用于缓存和回显
        enu_str = "; ".join([f"{x:.2f},{y:.2f}" for x, y in enu_pts])
        wgs_list = [f"{enu_to_wgs84(x,y)[0]},{enu_to_wgs84(x,y)[1]}" for x, y in enu_pts]
        wgs_str = "; ".join(wgs_list)

        card_data['enu_cache'] = enu_str
        card_data['wgs_cache'] = wgs_str
        card_data['poly_text'] = enu_str

        # 更新 UI 卡片的显示文本
        card_data['lbl_info'].setText(f"当前状态: 多边形已配置 (裂变衍生)\n有效物理节点数: {len(enu_pts)} 个")

    def delete_task_area(self, card_data):
        card_data['widget'].deleteLater() 
        if card_data in self.area_cards:
            self.area_cards.remove(card_data)

    def launch_and_deploy_all(self):
        uav_count = self.uav_table.rowCount()
        if uav_count == 0:
            QMessageBox.warning(self, "错误", "无节点！请至少在表格中添加一架无人机。")
            return

        btn = self.sender()
        if btn:
            btn.setEnabled(False)
            btn.setText("初始化节点中，请查看终端输出...")
            # 修正：字号保持 25px，不变小
            btn.setStyleSheet("background-color: #7F8C8D; color: #FFFFFF; font-weight: bold; font-size: 28px; border-radius: 6px;")

        import json
        task_areas_data = {}
        for card in self.area_cards:
            name = card['name']
            enu_vertices = card.get('enu_vertices', [])
            
            if not enu_vertices:
                print(f"[警告] 搜索区域 {name} 未配置，已跳过。")
                continue

            x_coords = [p[0] for p in enu_vertices]
            y_coords = [p[1] for p in enu_vertices]
            
            task_areas_data[f"任务{name}"] = {
                "vertices": enu_vertices,
                "min_x": min(x_coords),
                "max_x": max(x_coords),
                "min_y": min(y_coords),
                "max_y": max(y_coords)
            }
                
        if hasattr(self, 'window') and self.window():
            self.window().global_task_areas = task_areas_data
            
        try:
            areas_file_path = os.path.expanduser("~/.swarm_task_areas.json")
            with open(areas_file_path, 'w', encoding='utf-8') as f:
                json.dump(task_areas_data, f, indent=4, ensure_ascii=False)
        except: pass

        coord_file_path = os.path.expanduser("~/.swarm_coords.txt")
        alloc_file_path = os.path.expanduser("~/.swarm_alloc.txt")
        try:
            with open(coord_file_path, "w") as fc, open(alloc_file_path, "w") as fa:
                for r in range(uav_count):
                    uav_id = self.uav_table.item(r, 0).text()
                    lon = float(self.uav_table.item(r, 1).text())
                    lat = float(self.uav_table.item(r, 2).text())
                    alt = float(self.uav_table.item(r, 3).text())
                    x, y = wgs84_to_enu(lon, lat)
                    fc.write(f"{uav_id} {x} {y} {alt}\n")
                    combo = self.uav_table.cellWidget(r, 4)
                    node_type = combo.currentData()
                    fa.write(f"{uav_id} {node_type}\n")
        except Exception as e:
            QMessageBox.critical(self, "异常", f"部署缓存文件写入失败: {e}")
            if btn: 
                btn.setEnabled(True)
                btn.setText("确认配置并部署仿真")
            return

        script_path = os.path.expanduser("~/start_swarm.sh")
        cmd = f"bash {script_path} {uav_count}"
        try:
            for r in range(uav_count):
                status_lbl = self.uav_table.cellWidget(r, 5)
                if status_lbl:
                    status_lbl.setText("启动中 (Booting)")
                    status_lbl.setStyleSheet("color: #E67E22; font-weight: bold; background-color: transparent;font-size: 28px;")
            
            self.generate_uav_circles(uav_count)
            self.tabs.setCurrentIndex(1)
            
            self.ready_token_count = 0
            self.token_consumer_timer.start(100) 
            
            self.boot_thread = SubprocessMonitorThread(cmd)
            self.boot_thread.single_ready_signal.connect(self._add_ready_token)
            self.boot_thread.start()

            QTimer.singleShot(45000, self.force_all_ready)
            QMessageBox.information(self, "系统提示", f"底层无人机群拉起指令已送达！\n正在实时侦听飞控日志，当收到自检就绪信号后，节点阵列将实时变绿（支持多机并发点亮）。")
        except Exception as e:
            QMessageBox.critical(self, "异常", f"底层仿真脚本调用失败: {str(e)}")

    def _add_ready_token(self):
        self.ready_token_count += 1
        
    def _consume_token_and_light_up(self):
        if self.ready_token_count <= 0:
            return 

        for r in range(self.uav_table.rowCount()):
            status_lbl = self.uav_table.cellWidget(r, 5)
            if status_lbl and "启动中" in status_lbl.text():
                self.ready_token_count -= 1
                status_lbl.setText("就绪 (Ready)")
                status_lbl.setStyleSheet("color: #2ECC71; font-weight: bold; background-color: transparent;font-size: 28px;")
                
                if r < len(self.uav_buttons):
                    btn = self.uav_buttons[r]
                    btn.setProperty("is_ready", True)
                    btn.setEnabled(True) 
                    btn.setStyleSheet(self.get_circle_style(btn))
                    
                self.log(f"[底层通信] 截获并发信号！节点 UAV-{r} 已瞬间完成自检放行。")
                return 
                
        self.token_consumer_timer.stop()

    def force_all_ready(self):
        for r in range(self.uav_table.rowCount()):
            status_lbl = self.uav_table.cellWidget(r, 5)
            if status_lbl and "启动中" in status_lbl.text():
                self.ready_token_count += 1 
        # 修正：防止 Timer 假死导致界面不更新
        if not self.token_consumer_timer.isActive():
            self.token_consumer_timer.start(100)

    def init_swarm_formation_tab(self):
        tab_layout = QVBoxLayout(self.tab_swarm_formation)
        tab_layout.setContentsMargins(15, 15, 15, 15)
        tab_layout.setSpacing(15)


        content_layout = QHBoxLayout()
        content_layout.setSpacing(20)

        mid_panel = QGroupBox("待命无人机")
        mid_panel.setStyleSheet("QGroupBox { border: 2px solid #2C3E50; border-radius: 8px; font-size:  25px; font-weight: bold; color: white; } QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 5px; }")
        
        mid_layout = QVBoxLayout(mid_panel)
        mid_layout.setContentsMargins(20, 30, 20, 20)
        
        self.grid_layout = QGridLayout()
        self.grid_layout.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        mid_layout.addLayout(self.grid_layout)
        
        mid_layout.addStretch()
        
        self.btn_create_swarm = QPushButton("选定合并为战术集群")
        self.btn_create_swarm.setFixedHeight(55)
        
        # 🌟 新增这一行：设置鼠标悬停时的提示文字
        self.btn_create_swarm.setToolTip("提示：请等待矩阵中的节点变绿（就绪），点击勾选后合并集群。")
        
        self.btn_create_swarm.setStyleSheet("QPushButton { background-color: #E67E22; color: white; font-size: 18px; font-weight: bold; border-radius: 6px; } QPushButton:hover { background-color: #D35400; }")
        self.btn_create_swarm.clicked.connect(self.confirm_swarm)
        mid_layout.addWidget(self.btn_create_swarm)

        right_panel = QGroupBox("当前编队状态总览")
        right_panel.setStyleSheet("QGroupBox { border: 2px solid #2C3E50; border-radius: 8px; font-size:  25px; font-weight: bold; color: white; } QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 5px; }")
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(15, 60, 15, 15)
        
        self.table = QTableWidget(0, 3)  
        self.table.setHorizontalHeaderLabels(["簇编号", "下辖成员机编号", "操作"])
        self.table.verticalHeader().setDefaultSectionSize(45)
        self.table.setStyleSheet(self.table.styleSheet() + " QTableWidget::item { font-size: 25px; }")
#       1. 任务代号（第 1 列）：设置固定宽度（比如 250 像素，视你屏幕大小微调）
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Interactive)
        self.table.setColumnWidth(0, 250)
        
        # 2. 指派执行无人机簇（第 2 列）：无限拉伸，霸占中间所有的剩余空间！
        self.table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        
        # 3. 指派状态（第 3 列）：同样设置固定宽度（保持和第 1 列对称对称）
        self.table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Interactive)
        self.table.setColumnWidth(2, 250)

        self.table.horizontalHeader().setStretchLastSection(False)

        self.table.horizontalHeader().setStyleSheet("QHeaderView::section { background-color: #24313C; color: white; font-weight: bold; padding: 5px; border: 1px solid #2C3E50; font-size:  25px; height: 40px; }")
        self.table.verticalHeader().setVisible(False)
        self.table.setStyleSheet("QTableWidget { background-color: #0F111A; color: white; gridline-color: #2C3E50; border: none; font-size:  25px; }")
        right_layout.addWidget(self.table)

        content_layout.addWidget(mid_panel, stretch=1)
        content_layout.addWidget(right_panel, stretch=1)
        
        tab_layout.addLayout(content_layout, stretch=1)

    def generate_uav_circles(self, count):
        for btn in self.uav_buttons:
            self.grid_layout.removeWidget(btn)
            btn.deleteLater()
        self.uav_buttons.clear()
        self.table.setRowCount(0)
        self.swarm_counter = 1

        # 🌟 优化1：取消强制左上角对齐，允许网格整体居中并自动拉伸
        self.grid_layout.setAlignment(Qt.AlignCenter)

        # 🌟 优化2：动态计算列数 (开根号向上取整)，让矩阵长宽尽量接近完美的正方形
        col_max = max(3, math.ceil(math.sqrt(count))) 
        row_max = math.ceil(count / col_max)

        # 🌟 优化3：清理旧网格的权重，并为新的行列分配均等的“弹力系数(Stretch)”撑满面板
        for i in range(self.grid_layout.columnCount()):
            self.grid_layout.setColumnStretch(i, 0)
        for i in range(self.grid_layout.rowCount()):
            self.grid_layout.setRowStretch(i, 0)
            
        for i in range(col_max):
            self.grid_layout.setColumnStretch(i, 1)
        for i in range(row_max):
            self.grid_layout.setRowStretch(i, 1)

        for i in range(count):
            btn = QPushButton(f"UAV\n{i}")
            # 🌟 锁死 70x70 正方形尺寸
            btn.setFixedSize(120, 120) 
            btn.setCheckable(True)
            
            btn.setProperty("assigned", False) 
            btn.setProperty("is_ready", False)
            btn.setEnabled(False) 
            
            btn.setStyleSheet(self.get_circle_style(btn))
            btn.toggled.connect(lambda checked, b=btn: self.on_circle_toggled(checked, b))
            
            row = i // col_max
            col = i % col_max
            
            # 🌟 优化4：在添加到网格时，强制使用 Qt.AlignCenter 让圆圈在自己的格子里居中
            self.grid_layout.addWidget(btn, row, col, Qt.AlignCenter)
            self.uav_buttons.append(btn)

    def get_circle_style(self, btn):
        # 🌟 核心修复：border-radius 改为精确的 35px（70的一半），去掉 font-size 里的空格
        base_style = "QPushButton { border-radius: 35px; font-weight: bold; font-size: 25px; }"
        
        is_assigned = btn.property("assigned")
        is_ready = btn.property("is_ready")
        is_checked = btn.isChecked()

        if is_assigned:
            return base_style + " QPushButton { background-color: #F1C40F; color: #1A1C26; border: 2px solid #D4AC0D; }"
        elif not is_ready:
            return base_style + " QPushButton { background-color: #7F8C8D; color: #ECF0F1; border: 2px solid #95A5A6; }"
        elif is_checked:
            return base_style + " QPushButton { background-color: #3498DB; color: white; border: 3px solid #E67E22; }"
        else:
            return base_style + " QPushButton { background-color: #2ECC71; color: white; border: 2px solid #27AE60; }"

    def on_circle_toggled(self, checked, btn):
        if btn.property("assigned"):
            # 🌟 阻断信号：防止在阻断时无限递归触发 stylesheet 刷新
            btn.blockSignals(True)
            btn.setChecked(False)
            btn.blockSignals(False)
            return
        btn.setStyleSheet(self.get_circle_style(btn))
    def confirm_swarm(self):
        selected_ids = []
        for btn in self.uav_buttons:
            if btn.isChecked() and not btn.property("assigned"):
                uav_id = btn.text().replace("UAV\n", "")
                selected_ids.append(int(uav_id)) 

        if not selected_ids:
            QMessageBox.warning(self, "指控系统警告", "指令空载！\n请先在矩阵中选中亮绿色的就绪节点。")
            return

        if len(selected_ids) < 3 or len(selected_ids) > 6:
            QMessageBox.warning(
                self,
                "仿射编队规模错误",
                "每个二维仿射编队必须选择 3～6 架无人机。"
            )
            return

        not_ready_list = []
        for uid in selected_ids:
            if uid < self.uav_table.rowCount():
                status_lbl = self.uav_table.cellWidget(uid, 5)
                if status_lbl and "就绪" not in status_lbl.text():
                    not_ready_list.append(str(uid))

        if not_ready_list:
            QMessageBox.warning(self, "安全系统拦截", f"存在未就绪节点！")
            return

        existing_swarms = []
        for r in range(self.table.rowCount()):
            item = self.table.item(r, 0)
            if item:
                existing_swarms.append(item.text())

        new_idx = 1
        while f"簇-{new_idx:02d}" in existing_swarms:
            new_idx += 1
            
        swarm_name = f"簇-{new_idx:02d}"
        
        for btn in self.uav_buttons:
            if btn.isChecked() and not btn.property("assigned"):
                btn.setProperty("assigned", True)
                btn.setChecked(False)
                btn.setEnabled(False)  
                btn.setStyleSheet(self.get_circle_style(btn))

        main_win = self.window()
        if not hasattr(main_win, 'global_swarm_mapping'):
            main_win.global_swarm_mapping = {}
        
        main_win.global_swarm_mapping[swarm_name] = selected_ids
        
        try:
            import json
            import os
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            with open(alloc_file, 'w', encoding='utf-8') as f:
                json.dump(main_win.global_swarm_mapping, f, indent=4)
        except Exception as e:
            print(f"[警告] 集群分配 JSON 缓存写入失败: {e}")

        row_idx = self.table.rowCount()
        self.table.insertRow(row_idx)
        
        item_name = QTableWidgetItem(swarm_name)
        item_name.setTextAlignment(Qt.AlignCenter)
        self.table.setItem(row_idx, 0, item_name)
        
        item_members = QTableWidgetItem(", ".join([str(i) for i in selected_ids]))
        item_members.setTextAlignment(Qt.AlignCenter)
        self.table.setItem(row_idx, 1, item_members)

        btn_disband = QPushButton("解散")
        # 🌟 修复：将解散按钮的字号同步放大到 20px
        btn_disband.setStyleSheet("background-color: #C0392B; color: white; font-weight: bold; border-radius: 4px; padding: 5px; font-size: 22px;")
        btn_disband.clicked.connect(lambda _, s_name=swarm_name: self.delete_swarm_by_name(s_name))
        self.table.setCellWidget(row_idx, 2, btn_disband)

    def delete_swarm_by_name(self, swarm_name):
        row_to_delete = -1
        for r in range(self.table.rowCount()):
            item = self.table.item(r, 0)
            if item and item.text() == swarm_name:
                row_to_delete = r
                break
                
        if row_to_delete == -1: return

        main_win = self.window()
        released_uav_ids = []
        if hasattr(main_win, 'global_swarm_mapping') and swarm_name in main_win.global_swarm_mapping:
            released_uav_ids = main_win.global_swarm_mapping[swarm_name]
            del main_win.global_swarm_mapping[swarm_name]

        for btn in self.uav_buttons:
            uav_id_str = btn.text().replace("UAV\n", "")
            try:
                uav_id = int(uav_id_str)
                if uav_id in released_uav_ids:
                    btn.setProperty("assigned", False) 
                    btn.setEnabled(True)               
                    btn.setChecked(False)              
                    btn.setStyleSheet(self.get_circle_style(btn)) 
            except ValueError:
                pass

        try:
            import json
            import os
            alloc_file = os.path.expanduser("~/.swarm_allocation.json")
            with open(alloc_file, 'w', encoding='utf-8') as f:
                json.dump(getattr(main_win, 'global_swarm_mapping', {}), f, indent=4)
            self.log(f"[数据总线] 集群 {swarm_name} 已执行战略解编，所有所属节点已就地释放。")
        except Exception as e:
            print(f"[警告] 更新分配缓存文件失败: {e}")

        self.table.removeRow(row_to_delete)
