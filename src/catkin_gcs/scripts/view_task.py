# view_task.py
# -*- coding: utf-8 -*-

from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt
import os
import sys

current_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(current_dir, 'view_task'))

from view_task_planning import TaskPlanningView
from view_task_allocation import TaskAllocationView
from view_task_route import RouteView

class TaskView(QWidget):
    def __init__(self, main_window=None):
        super().__init__(main_window)
        self.main_window = main_window # 留存主窗口引用，方便底层模块调用日志
        self.init_ui()

    def init_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(15, 15, 15, 15)

        # 顶级标签页容器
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
        # 🌟 实例化 3 个平级的独立模块
        self.page_planning = TaskPlanningView()
        self.page_allocation = TaskAllocationView()
        self.page_route = RouteView(self.main_window) # 航路模块需要主窗口来打印日志

        # 挂载为 3 个平级的子目录
        self.tabs.addTab(self.page_planning, "任务管理")
        self.tabs.addTab(self.page_allocation, "任务分配")
        self.tabs.addTab(self.page_route, "航路规划")

        # 为了兼容老代码，把防区数据做个镜像映射
        self.area_cards = self.page_planning.area_cards

        # 监听切换动作，执行数据热更新
        self.tabs.currentChanged.connect(self.on_tab_changed)
        layout.addWidget(self.tabs)

    # ==========================================
    # 跨模块数据热更新引擎
    # ==========================================
    def on_tab_changed(self, index):
        # 随时同步防区数据的镜像
        self.area_cards = self.page_planning.area_cards

        # 切到第 2 页 (任务分配) 时，从 JSON 缓存热刷新资源池（防区/集群/绑定关系）
        if index == 1:
            self.page_allocation.refresh_data()
            
        # 切到第 3 页 (航路规划) 时，触发航路模块的下拉框刷新
        elif index == 2:
            if hasattr(self.page_route, 'refresh_areas_from_task_page'):
                self.page_route.refresh_areas_from_task_page()