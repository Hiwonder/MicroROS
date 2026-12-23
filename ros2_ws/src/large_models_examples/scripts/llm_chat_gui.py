#!/usr/bin/env python3
"""Keyboard LLM chat GUI (no microphone / no wake-up).

Prerequisite (either):
  ros2 launch factory_scene factory_scene.launch.py
  ros2 launch large_models_examples llm_chat.launch.py

Or run alone after the playmode is up:
  python3 ~/ros2_ws/src/large_models_examples/scripts/llm_chat_gui.py

Publishes typed text to vocal_detect/asr_result and shows agent_process/result.
"""

from __future__ import annotations
import os

import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from PySide2.QtCore import QObject, Qt, QTimer, Signal
from PySide2.QtGui import QKeyEvent, QTextCursor
from PySide2.QtWidgets import (
    QApplication,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSizePolicy,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

ASR_TOPIC = 'vocal_detect/asr_result'
RESULT_TOPIC = 'agent_process/result'
STATUS_SERVICE = 'status'

STYLE = """
QWidget#root { background: #eef2f6; }
QLabel#status { color: #4b5563; font-size: 12px; }
QTextEdit#history, QTextEdit#input {
    background: #fff; border: 1px solid #d1d5db; border-radius: 10px;
    padding: 10px; font-size: 14px; color: #111827;
}
QTextEdit#input { border: 2px solid #cbd5e1; font-size: 15px; }
QTextEdit#input:focus { border-color: #0d9488; }
QTextEdit QScrollBar:vertical {
    width: 12px; background: #f3f4f6; margin: 4px 2px 4px 0; border-radius: 6px;
}
QTextEdit QScrollBar::handle:vertical {
    background: #94a3b8; min-height: 28px; border-radius: 6px;
}
QTextEdit QScrollBar::handle:vertical:hover { background: #64748b; }
QTextEdit QScrollBar::add-line:vertical, QTextEdit QScrollBar::sub-line:vertical { height: 0; }
QPushButton#sendBtn {
    background: #0d9488; color: #fff; border: none; border-radius: 10px;
    font-size: 16px; font-weight: 600; min-width: 104px;
}
QPushButton#sendBtn:hover { background: #0f766e; }
QPushButton#sendBtn:disabled { background: #94a3b8; color: #e2e8f0; }
QPushButton#langBtn {
    background: #f59e0b; color: #1f2937; border: none; border-radius: 8px;
    font-size: 13px; font-weight: 600; min-width: 64px; min-height: 32px;
}
QPushButton#langBtn:hover { background: #d97706; }
"""

UI = {
    'zh': {
        'placeholder': '键盘输入对话，Enter 发送，Shift+Enter 换行…',
        'send': '发送', 'lang': 'EN',
        'you': 'MicroROS', 'bot': 'llm',
        'ready': '就绪（文字对话）', 'sent': '已发送，等待回复…',
        'recv': '已收到回复', 'empty': '内容为空', 'err': '发送失败',
        'busy': '等待大模型回复中…',
        'checking': '正在检测玩法是否启动…',
        'not_ready': '请先启动: ros2 launch factory_scene factory_scene.launch.py',
    },
    'en': {
        'placeholder': 'Type to chat (no mic / wake-up). Enter send, Shift+Enter newline…',
        'send': 'Send', 'lang': '中文',
        'you': 'MicroROS', 'bot': 'llm',
        'ready': 'Ready (text chat)', 'sent': 'Sent, waiting…',
        'recv': 'Reply received', 'empty': 'Empty input', 'err': 'Send failed',
        'busy': 'Waiting for LLM reply…',
        'checking': 'Checking playmode status…',
        'not_ready': 'Run first: ros2 launch factory_scene factory_scene.launch.py',
    },
}


class InputEdit(QTextEdit):
    submit = Signal()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.can_submit = False

    def keyPressEvent(self, event: QKeyEvent):
        if event.key() in (Qt.Key_Return, Qt.Key_Enter) and not (event.modifiers() & Qt.ShiftModifier):
            if self.can_submit:
                self.submit.emit()
            return
        super().keyPressEvent(event)


class RosBridge(QObject):
    result_received = Signal(str)
    status_checked = Signal(bool, str)

    def __init__(self):
        super().__init__()
        self._node = None
        self._pub = None
        self._status_cli = None
        self._running = False
        self._thread = None

    def start(self):
        rclpy.init(args=None)
        self._node = Node('llm_chat_gui', namespace=os.environ.get('ROS_NAMESPACE', ''))
        self._pub = self._node.create_publisher(String, ASR_TOPIC, 10)
        self._node.create_subscription(String, RESULT_TOPIC, self._on_result, 10)
        self._status_cli = self._node.create_client(Trigger, STATUS_SERVICE)
        self._running = True
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        while self._running and rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=0.05)

    def _on_result(self, msg: String):
        text = (msg.data or '').strip()
        if text:
            self.result_received.emit(text)

    def check_status(self, wait_sec: float = 0.3) -> None:
        """Non-blocking-ish status probe; emits status_checked(ok, message)."""
        def _work():
            if not self._status_cli:
                self.status_checked.emit(False, 'ROS not ready')
                return
            if not self._status_cli.wait_for_service(timeout_sec=wait_sec):
                self.status_checked.emit(False, 'service unavailable')
                return
            future = self._status_cli.call_async(Trigger.Request())
            # spin_once runs in background thread; wait for future here
            deadline = wait_sec + 1.0
            import time
            start = time.monotonic()
            while not future.done() and (time.monotonic() - start) < deadline:
                time.sleep(0.02)
            if not future.done():
                self.status_checked.emit(False, 'timeout')
                return
            try:
                res = future.result()
                self.status_checked.emit(bool(res.success), res.message or '')
            except Exception as exc:
                self.status_checked.emit(False, str(exc))

        threading.Thread(target=_work, daemon=True).start()

    def publish(self, text: str) -> bool:
        if not self._pub:
            return False
        self._pub.publish(String(data=text))
        return True

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._node:
            self._node.destroy_node()
            self._node = None
        if rclpy.ok():
            rclpy.shutdown()


def _escape(text: str) -> str:
    return (text.replace('&', '&amp;').replace('<', '&lt;')
            .replace('>', '&gt;').replace('\n', '<br/>'))


class ChatWindow(QMainWindow):
    def __init__(self, ros: RosBridge):
        super().__init__()
        self.ros = ros
        self.lang = 'zh'
        self.program_ready = False
        self.waiting = False
        self.setWindowTitle('')
        self.setMinimumSize(600, 520)
        self.resize(720, 640)
        self.setStyleSheet(STYLE)

        root = QWidget()
        root.setObjectName('root')
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(12)

        top = QHBoxLayout()
        top.addStretch(1)
        self.lang_btn = QPushButton(objectName='langBtn')
        self.lang_btn.setCursor(Qt.PointingHandCursor)
        self.lang_btn.clicked.connect(self.toggle_lang)
        top.addWidget(self.lang_btn)
        layout.addLayout(top)

        self.history = QTextEdit(objectName='history')
        self.history.setReadOnly(True)
        self.history.setLineWrapMode(QTextEdit.WidgetWidth)
        self.history.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOn)
        self.history.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        layout.addWidget(self.history, 3)

        row = QHBoxLayout()
        row.setSpacing(10)
        self.input = InputEdit(objectName='input')
        self.input.setAcceptRichText(False)
        self.input.setLineWrapMode(QTextEdit.WidgetWidth)
        self.input.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOn)
        self.input.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.input.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.input.setFixedHeight(140)
        self.input.submit.connect(self.send_message)
        row.addWidget(self.input, 1)

        self.send_btn = QPushButton(objectName='sendBtn')
        self.send_btn.setCursor(Qt.PointingHandCursor)
        self.send_btn.setFixedHeight(140)
        self.send_btn.clicked.connect(self.send_message)
        row.addWidget(self.send_btn)
        layout.addLayout(row)

        self.status = QLabel(objectName='status')
        layout.addWidget(self.status)

        self.ros.result_received.connect(self.on_result)
        self.ros.status_checked.connect(self.on_status_checked)
        self.apply_lang()
        self.set_program_ready(False)
        self.status.setText(self.t('checking'))

        self._status_timer = QTimer(self)
        self._status_timer.setInterval(1500)
        self._status_timer.timeout.connect(self.poll_status)
        self._status_timer.start()
        self.poll_status()
        self.input.setFocus()

    def t(self, key: str) -> str:
        return UI[self.lang][key]

    def apply_lang(self):
        self.input.setPlaceholderText(self.t('placeholder'))
        self.send_btn.setText(self.t('send'))
        self.lang_btn.setText(self.t('lang'))
        if not self.program_ready:
            self.status.setText(self.t('not_ready') if self.status.text() else self.t('checking'))
        elif self.waiting:
            self.status.setText(self.t('sent'))
        else:
            self.status.setText(self.t('ready'))

    def set_program_ready(self, ready: bool):
        self.program_ready = ready
        can_send = ready and not self.waiting
        self.input.can_submit = can_send
        self.send_btn.setEnabled(can_send)

    def set_waiting(self, waiting: bool):
        self.waiting = waiting
        can_send = self.program_ready and not waiting
        self.input.can_submit = can_send
        self.send_btn.setEnabled(can_send)
        self.status.setText(self.t('sent') if waiting else self.t('ready'))

    def poll_status(self):
        if self.program_ready:
            return
        self.ros.check_status(wait_sec=0.4)

    def on_status_checked(self, ok: bool, message: str):
        if ok:
            self.set_program_ready(True)
            self.status.setText(self.t('ready'))
            self._status_timer.stop()
            self.input.setFocus()
        else:
            self.set_program_ready(False)
            self.status.setText(self.t('not_ready'))

    def toggle_lang(self):
        self.lang = 'en' if self.lang == 'zh' else 'zh'
        self.apply_lang()

    def append_line(self, role: str, text: str, color: str):
        bar = self.history.verticalScrollBar()
        stick = bar.value() >= bar.maximum() - 24
        self.history.append(
            f'<p style="margin:8px 0;"><b style="color:{color};">{role}</b>: {_escape(text)}</p>'
        )
        if stick:
            self.history.moveCursor(QTextCursor.End)
            bar.setValue(bar.maximum())

    def send_message(self):
        if not self.program_ready:
            self.status.setText(self.t('not_ready'))
            return
        if self.waiting:
            self.status.setText(self.t('busy'))
            return
        text = self.input.toPlainText().strip()
        if not text:
            self.status.setText(self.t('empty'))
            return
        if not self.ros.publish(text):
            self.status.setText(self.t('err'))
            return
        self.append_line(self.t('you'), text, '#1d4ed8')
        self.input.clear()
        self.set_waiting(True)
        self.input.setFocus()

    def on_result(self, text: str):
        self.append_line(self.t('bot'), text, '#059669')
        self.set_waiting(False)
        self.status.setText(self.t('recv'))
        self.input.setFocus()

    def closeEvent(self, event):
        self._status_timer.stop()
        self.ros.stop()
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    ros = RosBridge()
    try:
        ros.start()
    except Exception as exc:
        print(f'ROS init failed: {exc}', file=sys.stderr)
        return 1
    win = ChatWindow(ros)
    win.show()
    code = app.exec_()
    ros.stop()
    return code


if __name__ == '__main__':
    sys.exit(main())
    
    
