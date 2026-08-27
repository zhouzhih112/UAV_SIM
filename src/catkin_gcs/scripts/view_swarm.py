# view_swarm.py
# -*- coding: utf-8 -*-

from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt

from view_swarm_control import SwarmControlView 
from view_swarm_route import SwarmRouteView   
from view_swarm_state import SwarmStateView

class SwarmView(QWidget):
    def __init__(self, main_window=None):
        super().__init__(main_window)
        self.main_window = main_window # 留存主窗口引用，用于日志和数据跨页同步
        self.init_ui()

    def init_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(15, 15, 15, 15)

        # 集群控制顶级标签页容器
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

        # 🌟 实例化子文件夹里的 3 个独立模块
        self.page_control = SwarmControlView(self.main_window) 
        self.page_route = SwarmRouteView(self.main_window) 
        self.page_state = SwarmStateView(self.main_window) # 🌟 新增：实例化状态页对象

        # 挂载为平级的子标签页（此时顺序为：0-集群控制，1-随动构型，2-集群状态）
        self.tabs.addTab(self.page_control, "集群控制")
        self.tabs.addTab(self.page_route, "航路规划")
        self.tabs.addTab(self.page_state, "集群状态") # 🌟 新增：挂载第三个子页面

        # 监听切换动作，实现跨页数据热更新
        self.tabs.currentChanged.connect(self.on_tab_changed)
        layout.addWidget(self.tabs)

    # ==========================================
    # 跨模块数据热更新引擎
    # ==========================================
    def on_tab_changed(self, index):
        # 切换到第 2 页（从机随动构型，索引1）时，自动触发拓扑 JSON 加载和地图重绘
        if index == 1:
            if hasattr(self.page_route, 'load_swarm_topology'):
                self.page_route.load_swarm_topology()
                
        # 🌟 新增：切换到第 3 页（集群状态，索引2）时，立刻让表格热刷新一次，无需等待下一个计时器周期
        elif index == 2:
            if hasattr(self.page_state, 'refresh_table_ui'):
                self.page_state.refresh_table_ui()