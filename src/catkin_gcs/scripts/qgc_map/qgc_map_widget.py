#!/usr/bin/env python3
"""Display QGC FlightMap frames without cross-process native reparenting."""

import json
import os
import struct

from PyQt5.QtCore import QProcess, QProcessEnvironment, QTimer, Qt
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtNetwork import QLocalSocket
from PyQt5.QtWidgets import (
    QApplication, QLabel, QSizePolicy, QVBoxLayout, QWidget,
)


class QGCMapWidget(QWidget):
    """Lifecycle, image transport and pointer forwarding for the QGC helper."""

    def __init__(self, log_callback=None, parent=None, auto_start=True):
        super().__init__(parent)
        self._log_callback = log_callback or (lambda _message: None)
        self._process = None
        self._socket = None
        self._socket_buffer = bytearray()
        self._socket_name = "catkin_gcs_qgc_map_%d_%x" % (os.getpid(), id(self))
        self._last_image = QImage()
        self._pending_output = ""
        self._stopping = False
        self._connect_attempts = 0

        self.setFocusPolicy(Qt.StrongFocus)
        self.setMouseTracking(True)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._display = QLabel(
            "QGroundControl 地图组件准备中…\n"
            "地图离线时此区域仍会保留，ROS 遥测表不受影响。"
        )
        self._display.setAlignment(Qt.AlignCenter)
        self._display.setWordWrap(True)
        # A QLabel normally derives its size hint from its pixmap. Live map
        # frames must never feed their pixel size back into the parent layout,
        # otherwise KeepAspectRatio scaling creates an unbounded resize loop.
        self._display.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self._display.setMinimumSize(1, 1)
        self._display.setAttribute(Qt.WA_TransparentForMouseEvents, True)
        self._display.setStyleSheet(
            "background:#111827; color:#94A3B8; border:1px solid #334155; "
            "font-size:16px; padding:20px;"
        )
        self._layout.addWidget(self._display)
        application = QApplication.instance()
        if application is not None:
            application.aboutToQuit.connect(self.shutdown)
        if auto_start:
            QTimer.singleShot(0, self.start_helper)

    @staticmethod
    def helper_path():
        package_root = os.path.dirname(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        )
        return os.path.join(package_root, "qgc_map_bridge", "build", "qgc_map_helper")

    def start_helper(self):
        if self._process and self._process.state() != QProcess.NotRunning:
            return
        helper = self.helper_path()
        self._log("[QGC Map] 正在初始化地图组件")
        self._log("[QGC Map] QGC源码目录：/home/lu/qgroundcontrol")
        if not os.path.isfile(helper) or not os.access(helper, os.X_OK):
            self._show_error(
                "尚未编译 QGC 地图组件。\n请执行：\n"
                "bash ~/catkin_ws/src/catkin_gcs/qgc_map_bridge/build_qgc_map_bridge.sh"
            )
            return

        self._stopping = False
        self._pending_output = ""
        self._socket_buffer.clear()
        process = QProcess(self)
        process.setProgram(helper)
        process.setProcessChannelMode(QProcess.MergedChannels)
        environment = QProcessEnvironment.systemEnvironment()
        environment.remove("QT_PLUGIN_PATH")
        environment.remove("QT_QPA_PLATFORM_PLUGIN_PATH")
        environment.insert("QT_QPA_PLATFORM", "xcb")
        environment.insert("QGC_MAP_SOCKET_NAME", self._socket_name)
        process.setProcessEnvironment(environment)
        process.readyReadStandardOutput.connect(self._read_output)
        process.errorOccurred.connect(self._process_error)
        process.finished.connect(self._process_finished)
        self._process = process
        process.start()
        self._display.setText("正在启动 QGroundControl FlightMap helper…")
        self._connect_attempts = 0
        QTimer.singleShot(100, self._connect_socket)

    def _connect_socket(self):
        if not self._process or self._process.state() == QProcess.NotRunning:
            return
        if self._socket and self._socket.state() == QLocalSocket.ConnectedState:
            return
        if self._socket is not None:
            self._socket.abort()
            self._socket.deleteLater()
        socket = QLocalSocket(self)
        socket.readyRead.connect(self._read_socket)
        socket.connected.connect(
            lambda: self._log("[QGC Map] 地图画面传输已连接"))
        self._socket = socket
        socket.connectToServer(self._socket_name)
        self._connect_attempts += 1
        if self._connect_attempts < 150:
            QTimer.singleShot(100, self._connect_socket)
        else:
            self._show_error("QGC 地图画面连接超时，请查看系统日志。")

    def _read_socket(self):
        if self._socket is None:
            return
        self._socket_buffer.extend(bytes(self._socket.readAll()))
        while len(self._socket_buffer) >= 4:
            length = struct.unpack(">I", self._socket_buffer[:4])[0]
            if length == 0 or length > 16 * 1024 * 1024:
                self._socket_buffer.clear()
                self._show_error("QGC 地图数据帧格式异常。")
                return
            if len(self._socket_buffer) < length + 4:
                return
            body = bytes(self._socket_buffer[4:4 + length])
            del self._socket_buffer[:4 + length]
            if body[:1] == b"F":
                image = QImage.fromData(body[1:], "JPG")
                if not image.isNull():
                    self._last_image = image
                    self._render_frame()

    def _render_frame(self):
        if self._last_image.isNull():
            return
        target = self._display.contentsRect().size()
        if target.width() < 2 or target.height() < 2:
            return
        pixmap = QPixmap.fromImage(self._last_image).scaled(
            target, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self._display.setPixmap(pixmap)

    def _send_command(self, command):
        if not self._socket or self._socket.state() != QLocalSocket.ConnectedState:
            return False
        payload = b"C" + json.dumps(command, separators=(",", ":")).encode("utf-8")
        self._socket.write(struct.pack(">I", len(payload)) + payload)
        return True

    def center_on_swarm(self):
        if not self._send_command({"command": "fit_swarm"}):
            self._log("[QGC Map] helper 未连接，无法定位集群")
            return False
        self._log("[QGC Map] 已请求定位集群")
        return True

    def _pointer_command(self, action, event, delta=0):
        width = max(1, self.width())
        height = max(1, self.height())
        self._send_command({
            "command": "pointer",
            "action": action,
            "x": max(0.0, min(1.0, event.pos().x() / width)),
            "y": max(0.0, min(1.0, event.pos().y() / height)),
            "button": int(event.button()) if hasattr(event, "button") else 0,
            "buttons": int(event.buttons()) if hasattr(event, "buttons") else 0,
            "delta": int(delta),
        })

    def mousePressEvent(self, event):
        self._pointer_command("press", event)
        event.accept()

    def mouseReleaseEvent(self, event):
        self._pointer_command("release", event)
        event.accept()

    def mouseMoveEvent(self, event):
        self._pointer_command("move", event)
        event.accept()

    def wheelEvent(self, event):
        self._pointer_command("wheel", event, event.angleDelta().y())
        event.accept()

    def shutdown(self):
        if not self._process or self._process.state() == QProcess.NotRunning:
            return
        self._stopping = True
        self._log("[QGC Map] 正在停止 helper")
        self._send_command({"command": "quit"})
        self._process.write(b'{"command":"quit"}\n')
        self._process.waitForBytesWritten(300)
        if not self._process.waitForFinished(3000):
            self._process.terminate()
            if not self._process.waitForFinished(1500):
                self._process.kill()
                self._process.waitForFinished(1000)
        if self._socket is not None:
            self._socket.abort()

    def _read_output(self):
        chunk = bytes(self._process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        self._pending_output += chunk
        lines = self._pending_output.split("\n")
        self._pending_output = lines.pop()
        for raw_line in lines:
            line = raw_line.strip()
            if line.startswith("[QGC Map]"):
                self._log(line)

    def _process_error(self, error):
        self._show_error("QGC 地图 helper 启动失败（QProcess=%s）" % error)
        self._log("[QGC Map] helper 启动失败：QProcess error %s" % error)

    def _process_finished(self, exit_code, exit_status):
        if self._socket is not None:
            self._socket.abort()
        if not self._stopping:
            self._show_error("QGC 地图 helper 已意外退出。\n退出码：%d" % exit_code)
            self._log(
                "[QGC Map] helper exited unexpectedly: code=%d status=%s"
                % (exit_code, exit_status))

    def _show_error(self, text):
        self._display.setPixmap(QPixmap())
        self._display.setText(text)
        self._display.setStyleSheet(
            "background:#1F1215; color:#FCA5A5; border:1px solid #E74C3C; "
            "font-size:15px; padding:20px;"
        )

    def _log(self, message):
        self._log_callback(message)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._render_frame()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)
