# main_gcs.py
# -*- coding: utf-8 -*-

import sys
import os
import subprocess
import time
import glob

# Keep the GCS on one Qt ABI. Ubuntu 20.04 provides PyQt/Qt 5.12 while the
# embedded QGC map uses Qt 5.15.2. Re-exec through the isolated runtime before
# importing any Qt or OpenCV module, regardless of whether this file was
# started with python3, rosrun, or the dedicated launcher.
qt515_venv = "/home/lu/.venvs/catkin_gcs_qt515"
qt515_python = os.path.join(qt515_venv, "bin", "python")
if os.path.abspath(sys.prefix) != qt515_venv:
    if not os.path.isfile(qt515_python) or not os.access(qt515_python, os.X_OK):
        raise SystemExit(
            "Qt 5.15 GCS 环境不存在。请运行：\n"
            "python3 -m venv --system-site-packages /home/lu/.venvs/catkin_gcs_qt515"
        )
    qt515_env = os.environ.copy()
    qt515_env["PYTHONNOUSERSITE"] = "1"
    qt515_env["QT_QPA_PLATFORM"] = "xcb"
    qt515_env.pop("QT_PLUGIN_PATH", None)
    qt515_env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    os.execve(
        qt515_python,
        [qt515_python, os.path.abspath(__file__)] + sys.argv[1:],
        qt515_env,
    )

from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont

if "--qt-runtime-check" in sys.argv:
    from PyQt5 import QtCore
    import cv2
    print("PyQt5=%s Qt=%s OpenCV=%s" % (
        QtCore.PYQT_VERSION_STR, QtCore.qVersion(), cv2.__version__))
    raise SystemExit(0)

# 核心保护：强行把当前脚本目录以及两个子文件夹都加入全局搜索路径，彻底根除 ImportError
current_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.append(current_dir)
sys.path.append(os.path.join(current_dir, 'view_task'))
sys.path.append(os.path.join(current_dir, 'view_swarm'))

# ==========================================
# 初始化 ROS 节点 (底层通信守护)
# ==========================================
try:
    import rosgraph
    import rospy
    if not rosgraph.is_master_online():
        print("[系统初始化] 未检测到 roscore 核心服务，正在执行后台拉起程序...")
        subprocess.Popen(["roscore"])
        
        # 引入自适应循环探测机制，最长等待 15 秒
        print("[系统初始化] 正在等待本地 roscore 核心服务注册与端口响应...")
        for attempt in range(15):
            time.sleep(1)
            if rosgraph.is_master_online():
                print(f"[系统初始化] roscore 响应成功！耗时约 {attempt + 1} 秒。")
                break
        else:
            print("[警告] roscore 启动超时，尝试强行进行节点初始化...")

    # 额外加入 1 秒的安全网络拓扑稳定缓冲
    time.sleep(1)
    rospy.init_node('gcs_main_node', anonymous=True, disable_signals=True)
    print("[系统初始化] ROS 节点注册成功，通信总线已打通。")
except Exception as e:
    print(f"[致命异常] ROS 节点注册失败，通信总线异常: {e}")

# ==========================================
# 导入三大顶级核心外壳模块 
# ==========================================
from view_task import TaskView                  
from view_swarm import SwarmView 
from view_situation import SituationView        

class MainGCS(QMainWindow):
    def __init__(self):
        super().__init__()
        
        # 全局启动级安全机制：粉碎所有上一次运行残留的本地战术缓存文件
        self.clear_global_cache()

        self.setWindowTitle("集群指控软件")
        
        # 1. 窗口初始宽高（确保高度给到 1000 以上）
        self.resize(1600, 1000)
        self.init_ui()
        self.log("[系统] GCS 主框架加载完毕，历史残留缓存已清空。")

    def clear_global_cache(self):
        """利用通配符扫描并删除所有相关的本地缓存文件，确保每次启动都是纯净状态"""
        home_dir = os.path.expanduser("~")
        patterns = [
            ".swarm_*.json",
            ".swarm_*.txt"
        ]
        for pattern in patterns:
            search_path = os.path.join(home_dir, pattern)
            for file_path in glob.glob(search_path):
                try:
                    os.remove(file_path)
                except Exception as e:
                    print(f"[警告] 缓存文件清理失败: {file_path}, 详情: {e}")

    def init_ui(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #0F111A; }
            QFrame#TopNav { background-color: #1A1C26; border-bottom: 2px solid #2980B9; }
            QPushButton#NavBtn { 
                background-color: transparent; 
                color: #7F8C8D; 
                font-size: 18px; 
                font-weight: bold;
                padding: 15px 35px; 
                border: none; 
                border-bottom: 3px solid transparent; 
            }
            QPushButton#NavBtn:checked { 
                color: #FFFFFF; 
                background-color: #24313C; 
                border-bottom: 3px solid #3498DB; 
            }
            QPushButton#NavBtn:hover:!checked { 
                color: #BDC3C7; 
                background-color: #1E222D; 
            }
        """)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # ================== 顶部主导航菜单栏 ==================
        nav_frame = QFrame()
        nav_frame.setObjectName("TopNav")
        nav_frame.setFixedHeight(65)
        nav_layout = QHBoxLayout(nav_frame)
        nav_layout.setContentsMargins(20, 0, 20, 0)
        nav_layout.setSpacing(10)

        title_lbl = QLabel("SWARM GCS")
        # 优化：去掉了不兼容的 letter-spacing 属性，根除控制台 Unknown property 警告
        title_lbl.setStyleSheet("color: #3498DB; font-size: 22px; font-weight: 900; margin-right: 30px;")
        nav_layout.addWidget(title_lbl)

        self.btn_group = QButtonGroup(self)
        self.btn_group.setExclusive(True)

        nav_items = ["任务规划", "集群控制", "态势显示"]
        
        for i, text in enumerate(nav_items):
            btn = QPushButton(text)
            btn.setObjectName("NavBtn")
            btn.setCheckable(True)
            if i == 0: btn.setChecked(True)
            self.btn_group.addButton(btn, i)
            nav_layout.addWidget(btn)
        
        nav_layout.addStretch()
        
        btn_exit = QPushButton("终止任务并退出")
        btn_exit.setStyleSheet("""
            QPushButton { background-color: transparent; color: #E74C3C; font-weight: bold; font-size: 15px; border: 1px solid #E74C3C; border-radius: 4px; padding: 8px 20px; }
            QPushButton:hover { background-color: #E74C3C; color: #FFFFFF; }
        """)
        btn_exit.clicked.connect(self.close)
        nav_layout.addWidget(btn_exit)
        
        main_layout.addWidget(nav_frame)

        # ================== 底部系统日志总控台 (核心修复：提升至最高初始化优先级) ==================
        # 必须先让 log_text 落地，这样接下来子页面在引导加载（__init__）期间吐日志时才不会发生断连
        log_frame = QFrame()
        log_frame.setFixedHeight(160) 
        log_frame.setStyleSheet("background-color: #050505; border-top: 1px solid #2C3E50;")
        log_layout = QVBoxLayout(log_frame)
        log_layout.setContentsMargins(15, 10, 15, 10)
        
        log_header = QLabel("系统实时遥测与调度日志 (System Terminal)")
        log_header.setStyleSheet("color: #7F8C8D; font-size: 13px; font-weight: bold;")
        log_layout.addWidget(log_header)

        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setStyleSheet("QTextEdit { background-color: #050505; color: #2ECC71; font-family: 'Consolas', 'Monospace'; font-size: 14px; border: none; }")
        log_layout.addWidget(self.log_text)

        # ================== 核心功能堆叠展示区 ==================
        self.stack = QStackedWidget()
        
        # 此时日志组件已完全就位，子页面内部不管怎么打日志都能完美捕获
        self.page_task = TaskView(self) 
        self.page_swarm = SwarmView(self) 
        self.page_situation = SituationView(self)
        
        self.stack.addWidget(self.page_task)       
        self.stack.addWidget(self.page_swarm)      
        self.stack.addWidget(self.page_situation)  
        
        # 依照大屏从上到下的物理视觉顺序，依次把渲染好的模块填装进主布局中
        main_layout.addWidget(self.stack, stretch=1)
        main_layout.addWidget(log_frame, stretch=0)

        self.btn_group.buttonClicked[int].connect(self.stack.setCurrentIndex)

    def log(self, msg):
        from datetime import datetime
        time_str = datetime.now().strftime("%H:%M:%S")
        self.log_text.append(f"[{time_str}] {msg}")
        self.log_text.ensureCursorVisible()

    def closeEvent(self, event):
        reply = QMessageBox.question(
            self, 
            '系统下线确认', 
            "警告：退出地面站将强行阻断所有无人机通信链路并清理后台仿真环境。\n\n是否确认退出？", 
            QMessageBox.Yes | QMessageBox.No, 
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self.log("[系统] 正在触发安全关机协议，阻断 ROS 通信总线...")
            os.system("killall -9 gzserver gzclient px4 leader_control affine_follower yolo_node rosmaster roscore > /dev/null 2>&1")
            event.accept()
        else:
            event.ignore()

if __name__ == "__main__":
    import os
    # 强制启用高 DPI 缩放支持
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    # 确保图标和图片在高 DPI 屏幕下不模糊
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    
    app = QApplication(sys.argv)
    
    # 统一设置全局默认字体（避免某些系统默认字体过大撑破布局）
    app.setFont(QFont("Microsoft YaHei", 10))
    
    window = MainGCS()
    window.showMaximized() 
    sys.exit(app.exec_())
 
