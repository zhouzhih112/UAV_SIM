# view_task_allocation.py
# -*- coding: utf-8 -*-

import os
import json
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QFont, QColor

class TaskAllocationView(QWidget):
    allocation_confirmed = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        
        # 核心逻辑：软件启动时自动粉碎历史分配缓存，确保每次打开都是干净的白板
        alloc_file = os.path.expanduser("~/.swarm_task_allocation.json")
        if os.path.exists(alloc_file):
            try:
                os.remove(alloc_file)
            except: pass
            
        main_win = self.window()
        if hasattr(main_win, 'global_task_allocation'):
            main_win.global_task_allocation = {}
            
        self.init_ui()

    def init_ui(self):
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(15, 15, 15, 15)
        main_layout.setSpacing(20)

        # ==========================================
        # 左侧面板：战术分配操作与全局概览
        # ==========================================
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(20)

        group_bind = QGroupBox("任务分配")
        group_bind.setStyleSheet("""
            QGroupBox { border: 2px solid #34495E; border-radius: 8px; margin-top: 15px; padding-top: 25px; font-size: 25px; font-weight: bold; color: #E67E22; } 
            QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 8px; }
            QLabel { color: #BDC3C7; font-size:  25px; }
            QComboBox { background-color: #1A1C26; color: white; border: 1px solid #34495E; padding: 8px; font-size:  25px; font-weight: bold; }
            QComboBox QAbstractItemView { background-color: #1A1C26; color: white; border: 1px solid #34495E; selection-background-color: #2980B9; selection-color: white; }
            QRadioButton { font-size:  20px; color: #BDC3C7; font-weight: bold; }
        """)
        bind_layout = QVBoxLayout(group_bind)
        bind_layout.setContentsMargins(20, 20, 20, 20)
        bind_layout.setSpacing(15)

        # 模式切换单选按钮
        mode_layout = QHBoxLayout()
        self.radio_manual = QRadioButton("手动模式")
        self.radio_auto = QRadioButton("自动模式")
        self.radio_manual.setChecked(True)
        mode_layout.addWidget(self.radio_manual)
        mode_layout.addWidget(self.radio_auto)
        bind_layout.addLayout(mode_layout)

        # ---------------- 手动操作区 ----------------
        self.widget_manual = QWidget()
        manual_grid = QGridLayout(self.widget_manual)
        manual_grid.setContentsMargins(0, 5, 0, 0)
        manual_grid.setSpacing(15)
        
        manual_grid.addWidget(QLabel("待指派搜索任务:"), 0, 0)
        self.combo_area = QComboBox()
        manual_grid.addWidget(self.combo_area, 0, 1)

        manual_grid.addWidget(QLabel("待指派就绪集群:"), 0, 2)
        self.combo_swarm = QComboBox()
        manual_grid.addWidget(self.combo_swarm, 0, 3)

        self.btn_bind = QPushButton("确认分配")
        self.btn_bind.setFixedHeight(45)
        self.btn_bind.clicked.connect(self.execute_allocation)
        manual_grid.addWidget(self.btn_bind, 1, 0, 1, 4)
        bind_layout.addWidget(self.widget_manual)

        # ---------------- 自动操作区 ----------------
        self.widget_auto = QWidget()
        # 改为水平布局，让两个按钮并排显示
        auto_layout = QHBoxLayout(self.widget_auto)
        auto_layout.setContentsMargins(0, 5, 0, 0)
        auto_layout.setSpacing(15)
        
        self.btn_import_algo = QPushButton("导入协同分配算法")
        self.btn_import_algo.setFixedHeight(45)
        self.btn_import_algo.clicked.connect(self.import_allocation_algorithm)
        auto_layout.addWidget(self.btn_import_algo)

        self.btn_auto_allocate = QPushButton("自动分配")
        self.btn_auto_allocate.setFixedHeight(45)
        self.btn_auto_allocate.clicked.connect(self.execute_auto_allocation)
        auto_layout.addWidget(self.btn_auto_allocate)
        
        bind_layout.addWidget(self.widget_auto)

        left_layout.addWidget(group_bind)

        # 🌟 交互联动：点击时自动变灰/禁用对应组件
        def on_mode_toggled():
            is_manual = self.radio_manual.isChecked()
            self.combo_area.setEnabled(is_manual)
            self.combo_swarm.setEnabled(is_manual)
            self.btn_bind.setEnabled(is_manual)
            
            self.btn_import_algo.setEnabled(not is_manual)
            self.btn_auto_allocate.setEnabled(not is_manual)
            
            alpha_m = "1.0" if is_manual else "0.3"
            alpha_a = "1.0" if not is_manual else "0.3"
            
            self.btn_bind.setStyleSheet(f"QPushButton {{ background-color: rgba(41, 128, 185, {alpha_m}); color: rgba(255, 255, 255, {alpha_m}); font-size:  20px; font-weight: bold; border-radius: 6px; }}")
            self.btn_import_algo.setStyleSheet(f"QPushButton {{ background-color: rgba(142, 68, 173, {alpha_a}); color: rgba(255, 255, 255, {alpha_a}); font-size:  20px; font-weight: bold; border-radius: 6px; }}")
            self.btn_auto_allocate.setStyleSheet(f"QPushButton {{ background-color: rgba(39, 174, 96, {alpha_a}); color: rgba(255, 255, 255, {alpha_a}); font-size:  20px; font-weight: bold; border-radius: 6px; }}")

        self.radio_manual.toggled.connect(on_mode_toggled)
        self.radio_auto.toggled.connect(on_mode_toggled)
        on_mode_toggled() 

        # ==========================================
        # 概览区与解绑操作
        # ==========================================
        group_overview = QGroupBox("分配结果")
        group_overview.setStyleSheet("""
            QGroupBox { border: 2px solid #34495E; border-radius: 8px; margin-top: 15px; padding-top: 25px; font-size: 25px; font-weight: bold; color: #2ECC71; } 
            QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 8px; }
        """)
        overview_layout = QVBoxLayout(group_overview)
        overview_layout.setContentsMargins(15, 20, 15, 15)

        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["任务代号", "指派执行无人机簇", "指派状态"])
        
        # 让第 1、2、3 列全部采用拉伸模式，三等分表格宽度
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        
        # 注意：这里把原来的 setStretchLastSection(True) 删掉了
        
        self.table.horizontalHeader().setStyleSheet("QHeaderView::section { background-color: #2C3E50; color: #2ECC71; font-size: 25px; font-weight: bold; height: 35px; }")
        self.table.setStyleSheet("QTableWidget { background-color: #1E1E1E; color: white; gridline-color: #34495E; font-size: 25px; border: 1px solid #34495E; }")
        overview_layout.addWidget(self.table)

        self.btn_delete_bind = QPushButton("解除关联")
        self.btn_delete_bind.setFixedHeight(45)
        self.btn_delete_bind.setStyleSheet("""
            QPushButton { background-color: #C0392B; color: white; font-size:  20px; font-weight: bold; border-radius: 4px; margin-top: 5px; } 
            QPushButton:hover { background-color: #A93226; }
        """)
        self.btn_delete_bind.clicked.connect(self.delete_selected_allocation)
        overview_layout.addWidget(self.btn_delete_bind)

        left_layout.addWidget(group_overview, stretch=1)

        # ==========================================
        # 右侧面板：资源库监控表 (集群资源 + 任务资源)
        # ==========================================
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(20)

        group_swarms = QGroupBox("无人机簇列表")
        group_swarms.setStyleSheet("""
            QGroupBox { border: 2px solid #34495E; border-radius: 8px; margin-top: 15px; padding-top: 25px; font-size:25px; font-weight: bold; color: #5DADE2; } 
            QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 8px; }
        """)
        gs_layout = QVBoxLayout(group_swarms)
        gs_layout.setContentsMargins(10, 20, 10, 10)
        
        self.table_swarms = QTableWidget(0, 3)
        self.table_swarms.setHorizontalHeaderLabels(["集群编号", "规模(节点数)", "调度状态"])
        self.table_swarms.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table_swarms.horizontalHeader().setStyleSheet("QHeaderView::section { background-color: #24313C; color: #5DADE2; font-size: 25px; font-weight: bold; height: 30px; }")
        self.table_swarms.setStyleSheet("QTableWidget { background-color: #121212; color: #E0E0E0; gridline-color: #2C3E50; font-size: 25px; border: none; }")
        gs_layout.addWidget(self.table_swarms)
        right_layout.addWidget(group_swarms, stretch=1)

        group_tasks = QGroupBox("任务列表")
        group_tasks.setStyleSheet("""
            QGroupBox { border: 2px solid #34495E; border-radius: 8px; margin-top: 15px; padding-top: 25px; font-size:25px; font-weight: bold; color: #9B59B6; } 
            QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 8px; }
        """)
        gt_layout = QVBoxLayout(group_tasks)
        gt_layout.setContentsMargins(10, 20, 10, 10)
        
        self.table_tasks = QTableWidget(0, 2)
        self.table_tasks.setHorizontalHeaderLabels(["任务代号", "调度状态"])
        self.table_tasks.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table_tasks.horizontalHeader().setStyleSheet("QHeaderView::section { background-color: #24313C; color: #9B59B6; font-size: 25px; font-weight: bold; height: 30px; }")
        self.table_tasks.setStyleSheet("QTableWidget { background-color: #121212; color: #E0E0E0; gridline-color: #2C3E50; font-size: 25px; border: none; }")
        gt_layout.addWidget(self.table_tasks)
        right_layout.addWidget(group_tasks, stretch=1)

        main_layout.addWidget(left_panel, stretch=6)
        main_layout.addWidget(right_panel, stretch=4)
        
        self.refresh_data()

    # ==========================================
    # 外部算法挂载接口与自动执行
    # ==========================================
    def import_allocation_algorithm(self):
        options = QFileDialog.Options()
        file_path, _ = QFileDialog.getOpenFileName(
            self, "导入外部多智能体协同分配算法", "", "Python 脚本;;所有文件 (*)", options=options)
        
        if file_path:
            algo_name = os.path.basename(file_path)
            main_win = getattr(self, 'main_window', self.window())
            if hasattr(main_win, 'log'):
                main_win.log(f"[算法引擎] 成功挂载高级分配策略脚本: {algo_name}")
            
            QMessageBox.information(
                self, 
                "算法引擎接入成功", 
                f"已选中外部协同分配算法文件：\n[{algo_name}]\n\n算法已挂载，请点击【自动分配】按钮执行计算！"
            )
            self.btn_import_algo.setText(f"已加载: {algo_name}")

    def execute_auto_allocation(self):
        # 预留的自动执行槽函数
        main_win = getattr(self, 'main_window', self.window())
        if hasattr(main_win, 'log'):
            main_win.log("[算法引擎] 正在拉起分配计算模型...")
            
        QMessageBox.information(
            self, 
            "自动分配请求", 
            "一键自动分配功能已预留！\n\n后续将调用已导入的外部算法脚本，基于集群剩余资源和任务队列计算最优分配矩阵并执行下发。"
        )

    # ==========================================
    # 核心引擎 1：页面激活时自动刷新
    # ==========================================
    def showEvent(self, event):
        super().showEvent(event)
        self.refresh_data()

    # ==========================================
    # 核心引擎 2：跨文件 JSON 深度解析与全盘UI清洗
    # ==========================================
    def refresh_data(self):
        # 1. 抓取任务防区字典
        area_dict = {}
        try:
            with open(os.path.expanduser("~/.swarm_task_areas.json"), 'r', encoding='utf-8') as f:
                area_dict = json.load(f)
        except: pass
        all_areas = list(area_dict.keys())

        # 2. 抓取物理集群字典 (同时抓取节点数用于右侧展示)
        swarm_dict = {}
        try:
            with open(os.path.expanduser("~/.swarm_allocation.json"), 'r', encoding='utf-8') as f:
                swarm_dict = json.load(f)
        except: pass
        all_swarms = list(swarm_dict.keys())

        # 3. 抓取现有的绑定关系
        allocated_data = {}
        alloc_file = os.path.expanduser("~/.swarm_task_allocation.json")
        try:
            with open(alloc_file, 'r', encoding='utf-8') as f:
                allocated_data = json.load(f)
        except: pass

        # 4. 幽灵数据清洗
        stale_keys = []
        for s_key, a_val in allocated_data.items():
            if s_key not in all_swarms or a_val not in all_areas:
                stale_keys.append(s_key)
                
        if stale_keys:
            for k in stale_keys:
                del allocated_data[k]
            try:
                with open(alloc_file, 'w', encoding='utf-8') as f:
                    json.dump(allocated_data, f, indent=4)
                main_win = getattr(self, 'main_window', self.window())
                if hasattr(main_win, 'global_task_allocation'):
                    main_win.global_task_allocation = allocated_data
            except: pass

        # ----------------------------------------------------
        # 渲染：左下方概览表格
        # ----------------------------------------------------
        self.table.blockSignals(True)
        self.table.setRowCount(0)
        bound_areas = set()
        bound_swarms = set()

        for swarm, area in allocated_data.items():
            bound_swarms.add(swarm)
            bound_areas.add(area)

            row_idx = self.table.rowCount()
            self.table.insertRow(row_idx)
            
            item_area = QTableWidgetItem(area)
            item_area.setTextAlignment(Qt.AlignCenter)
            self.table.setItem(row_idx, 0, item_area)

            item_swarm = QTableWidgetItem(swarm)
            item_swarm.setTextAlignment(Qt.AlignCenter)
            self.table.setItem(row_idx, 1, item_swarm)

            item_status = QTableWidgetItem("战术关联确立")
            item_status.setTextAlignment(Qt.AlignCenter)
            item_status.setForeground(QColor("#2ECC71"))
            self.table.setItem(row_idx, 2, item_status)
        self.table.blockSignals(False)

        # ----------------------------------------------------
        # 渲染：右侧集群资源监控表
        # ----------------------------------------------------
        self.table_swarms.blockSignals(True)
        self.table_swarms.setRowCount(0)
        for swarm_name, nodes in swarm_dict.items():
            row = self.table_swarms.rowCount()
            self.table_swarms.insertRow(row)
            
            item_n = QTableWidgetItem(swarm_name)
            item_n.setTextAlignment(Qt.AlignCenter)
            self.table_swarms.setItem(row, 0, item_n)
            
            item_c = QTableWidgetItem(f"{len(nodes)} 架")
            item_c.setTextAlignment(Qt.AlignCenter)
            self.table_swarms.setItem(row, 1, item_c)
            
            status_str = "已分配至前线" if swarm_name in bound_swarms else "空闲待命"
            color = QColor("#E74C3C") if swarm_name in bound_swarms else QColor("#2ECC71")
            item_s = QTableWidgetItem(status_str)
            item_s.setTextAlignment(Qt.AlignCenter)
            item_s.setForeground(color)
            self.table_swarms.setItem(row, 2, item_s)
        self.table_swarms.blockSignals(False)

        # ----------------------------------------------------
        # 渲染：右侧任务防区监控表
        # ----------------------------------------------------
        self.table_tasks.blockSignals(True)
        self.table_tasks.setRowCount(0)
        for area_name in all_areas:
            row = self.table_tasks.rowCount()
            self.table_tasks.insertRow(row)
            
            item_n = QTableWidgetItem(area_name)
            item_n.setTextAlignment(Qt.AlignCenter)
            self.table_tasks.setItem(row, 0, item_n)
            
            status_str = "已有集群接管" if area_name in bound_areas else "挂起未指派"
            color = QColor("#E74C3C") if area_name in bound_areas else QColor("#F1C40F")
            item_s = QTableWidgetItem(status_str)
            item_s.setTextAlignment(Qt.AlignCenter)
            item_s.setForeground(color)
            self.table_tasks.setItem(row, 1, item_s)
        self.table_tasks.blockSignals(False)

        # ----------------------------------------------------
        # 下拉框资源余量注入
        # ----------------------------------------------------
        avail_areas = [a for a in all_areas if a not in bound_areas]
        avail_swarms = [s for s in all_swarms if s not in bound_swarms]

        self.combo_area.clear()
        if avail_areas:
            self.combo_area.addItems(avail_areas)
        else:
            self.combo_area.addItem("-- 无可用任务 --")

        self.combo_swarm.clear()
        if avail_swarms:
            self.combo_swarm.addItems(avail_swarms)
        else:
            self.combo_swarm.addItem("-- 无可用集群 --")

    # ==========================================
    # 关联绑定执行
    # ==========================================
    def execute_allocation(self):
        area = self.combo_area.currentText()
        swarm = self.combo_swarm.currentText()

        if "--" in area or "--" in swarm:
            QMessageBox.warning(self, "警告", "任务或集群池已空，拒绝绑定！")
            return

        main_win = getattr(self, 'main_window', self.window())
        if not hasattr(main_win, 'global_task_allocation'):
            main_win.global_task_allocation = {}
        
        main_win.global_task_allocation[swarm] = area
        
        try:
            alloc_file = os.path.expanduser("~/.swarm_task_allocation.json")
            with open(alloc_file, 'w', encoding='utf-8') as f:
                json.dump(main_win.global_task_allocation, f, indent=4)
        except Exception as e:
            print(f"[警告] 任务分配 JSON 缓存写入失败: {e}")

        self.refresh_data()
        alloc_data = {"area": area, "swarm": swarm}
        self.allocation_confirmed.emit(alloc_data)

    def delete_selected_allocation(self):
        current_row = self.table.currentRow()
        if current_row < 0:
            QMessageBox.warning(self, "指控系统警告", "请先在下方的表格中点击选中想要解除的战略关联！")
            return

        swarm_item = self.table.item(current_row, 1)
        if not swarm_item: return
        swarm = swarm_item.text()

        main_win = getattr(self, 'main_window', self.window())
        if hasattr(main_win, 'global_task_allocation') and swarm in main_win.global_task_allocation:
            del main_win.global_task_allocation[swarm]

        try:
            alloc_file = os.path.expanduser("~/.swarm_task_allocation.json")
            with open(alloc_file, 'w', encoding='utf-8') as f:
                json.dump(getattr(main_win, 'global_task_allocation', {}), f, indent=4)
        except Exception as e:
            print(f"[警告] 更新分配缓存文件失败: {e}")

        self.refresh_data()