#!/usr/bin/python3
# coding=utf8

import os
import sys
import time
import threading

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QIcon
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QRadioButton, QButtonGroup,
    QFrame, QMessageBox, QSizePolicy, QDesktopWidget, QProgressBar,
)

ORANGE = "rgb(255, 165, 0)"
ORANGE_HOVER = "rgb(255, 210, 0)"
ORANGE_CARD = "rgba(255, 176, 40, 160)"
BORDER = "rgb(210, 210, 210)"
WHITE = "rgb(255, 255, 255)"
PAGE_BG = "rgb(248, 248, 248)"

BTN_STYLE = f"""
QPushButton {{
    background-color: {ORANGE}; border: none; border-radius: 8px;
    color: #111; padding: 10px 14px; min-height: 42px;
}}
QPushButton:hover {{ background-color: {ORANGE_HOVER}; }}
QPushButton:pressed {{ background-color: #A66C00; }}
QPushButton:disabled {{ background-color: #ccc; color: #666; }}
"""
PANEL_STYLE = f"QFrame#panel {{ border: 1px solid {BORDER}; border-radius: 10px; background: {WHITE}; }}"
CARD_STYLE = f"""
QFrame#motorCard {{
    background: {ORANGE_CARD}; border-radius: 12px;
    border: 1px solid rgba(200, 140, 40, 90);
}}
"""

CALIB_SRV = "esp32/calibration"
BATTERY_TOPIC = "battery"
HERE = os.path.dirname(os.path.abspath(__file__))


def ros_namespace():
    return os.environ.get("ROS_NAMESPACE", "").strip().strip("/")
# 两路合计约 80s，留余量；轮询状态用短超时
CALIB_TIMEOUT = 120.0
QUERY_TIMEOUT = 5.0
# 差速：同时校准 M1+M2
CALIB_MASK = 0x03

# 差速：1=右轮 M1，2=左轮 M2
MOTOR_META = {
    1: {"zh": "M1 右轮", "en": "M1 Right"},
    2: {"zh": "M2 左轮", "en": "M2 Left"},
}

T = {
    "zh": dict(
        title="电机校准",
        hint="差速底盘一键校准 M1/M2，合计约 80 秒。校准中请勿推动车轮。",
        battery="电量", battery_na="电量 --",
        calib="一键校准",
        query="查询状态",
        busy="校准中…",
        state="状态",
        min_start="启动死区",
        min_run="运行死区",
        ff="前馈×10",
        idle="空闲",
        running="校准中",
        done="已完成",
        unknown="未知",
        ok="校准完成",
        fail="失败",
        srv_missing="服务不可用：{srv}\n请确认 micro-ROS 已连接。",
        timeout="等待超时（>{sec}s）",
        confirm="将对 M1/M2 执行一键校准，约 80 秒。\n请将车架架空或留出安全空间，确定开始？",
        started="已开始校准，请勿推动车轮。",
        done_msg="校准完成。",
    ),
    "en": dict(
        title="Motor Calibration",
        hint="One-click calibrate M1/M2 (~80s total). Do not push wheels.",
        battery="Batt", battery_na="Batt --",
        calib="Calibrate All",
        query="Query Status",
        busy="Calibrating…",
        state="State",
        min_start="min_start",
        min_run="min_run",
        ff="ff×10",
        idle="Idle",
        running="Running",
        done="Finished",
        unknown="Unknown",
        ok="Calibration Complete",
        fail="Failed",
        srv_missing="Service unavailable: {srv}\nCheck micro-ROS.",
        timeout="Timeout (>{sec}s)",
        confirm="Calibrate M1/M2 (~80s).\nLift chassis or keep clear. Continue?",
        started="Calibration started. Do not push wheels.",
        done_msg="Calibration complete.",
    ),
}


def detect_lang():
    for key in (os.environ.get("MOTOR_UI_LANG", ""), os.environ.get("ASR_LANGUAGE", ""),
                os.environ.get("LANG", "")):
        k = key.strip().lower()
        if k.startswith(("en", "english")):
            return "en"
        if k.startswith(("zh", "cn", "chinese")) or "zh_cn" in k:
            return "zh"
    return "zh"


def font(size=11, bold=False, cn=False):
    family = "Noto Sans CJK SC" if cn else "Arial"
    f = QFont(family, size)
    f.setBold(bold)
    return f


def state_text(lang, state):
    t = T[lang]
    return {0: t["idle"], 1: t["running"], 2: t["done"]}.get(int(state), t["unknown"])


class RosBackend:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import UInt16
        from ros_robot_controller_msgs.srv import MotorCalibrate

        self._rclpy = rclpy
        self._MotorCalibrate = MotorCalibrate
        self._battery = None
        self._lock = threading.Lock()
        self._owned = False
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owned = True
        self.node = Node("motor_calibration_ui", namespace=ros_namespace())
        self.cli = self.node.create_client(MotorCalibrate, CALIB_SRV)
        self.node.create_subscription(UInt16, BATTERY_TOPIC, self._on_batt, 10)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._spin, daemon=True)
        self._th.start()

    def _spin(self):
        while not self._stop.is_set() and self._rclpy.ok():
            try:
                self._ex.spin_once(timeout_sec=0.05)
            except Exception:
                break

    def _on_batt(self, msg):
        with self._lock:
            self._battery = int(msg.data)

    def get_battery(self):
        with self._lock:
            return self._battery

    def call_calibrate(self, mask, timeout):
        if not self.cli.wait_for_service(timeout_sec=min(3.0, timeout)):
            raise RuntimeError(f"service unavailable: {CALIB_SRV}")
        req = self._MotorCalibrate.Request()
        req.mask = int(mask) & 0xFF
        fut = self.cli.call_async(req)
        end = time.time() + timeout
        while not fut.done():
            if time.time() > end:
                raise TimeoutError(f"service timeout: {CALIB_SRV}")
            time.sleep(0.05)
        resp = fut.result()
        if resp is None:
            raise RuntimeError("empty response")
        return resp

    def close(self):
        self._stop.set()
        self._th.join(timeout=1.0)
        for fn in (
            lambda: self._ex.remove_node(self.node),
            self._ex.shutdown,
            self.node.destroy_node,
            (self._rclpy.shutdown if self._owned else None),
        ):
            if not fn:
                continue
            try:
                fn()
            except Exception:
                pass


class ResultBridge(QWidget):
    """跨线程把校准结果送回 UI。"""
    finished = pyqtSignal(object, object)  # resp_or_none, error_or_none


class MotorCard(QFrame):
    def __init__(self, mid, parent=None):
        super().__init__(parent)
        self.mid = mid
        self.setObjectName("motorCard")
        self.setStyleSheet(CARD_STYLE)
        self.setMinimumHeight(140)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        root = QVBoxLayout(self)
        root.setContentsMargins(18, 14, 18, 14)
        root.setSpacing(10)

        self.title = QLabel("")
        self.title.setFont(font(15, True, cn=True))
        self.title.setStyleSheet("background: transparent; color: #222;")
        root.addWidget(self.title)

        self.state_label = QLabel("")
        self.state_label.setFont(font(12, cn=True))
        self.state_label.setStyleSheet("background: transparent; color: #333;")
        root.addWidget(self.state_label)

        self.detail = QLabel("")
        self.detail.setFont(font(11, cn=True))
        self.detail.setWordWrap(True)
        self.detail.setStyleSheet("background: transparent; color: #444;")
        root.addWidget(self.detail, 1)

    def set_texts(self, title, state, detail):
        self.title.setText(title)
        self.state_label.setText(state)
        self.detail.setText(detail)


class MotorCalibUI(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.lang = detect_lang()
        self._busy = False
        self._op_calib = False  # True=一键校准，False=查询状态
        self._last = None  # last MotorCalibrate response
        self.cards = {}
        self._bridge = ResultBridge()
        self._bridge.finished.connect(self._on_result)

        self._build_ui()
        self.apply_language()
        self._center()
        self._refresh_cards()

        self._batt_timer = QTimer(self)
        self._batt_timer.timeout.connect(self._poll_battery)
        self._batt_timer.start(1000)
        self._poll_battery()

    def t(self, key):
        return T[self.lang].get(key, T["zh"].get(key, key))

    def _build_ui(self):
        self.setStyleSheet(f"QWidget {{ background: {PAGE_BG}; }}")
        self.setMinimumSize(560, 420)
        self.resize(700, 600)
        icon = os.path.join(HERE, "motor_calibration_icon.png")
        if os.path.exists(icon):
            self.setWindowIcon(QIcon(icon))

        root = QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(10)

        top = QFrame()
        top.setObjectName("panel")
        top.setStyleSheet(PANEL_STYLE)
        top.setMinimumHeight(56)
        top_l = QHBoxLayout(top)
        top_l.setContentsMargins(16, 10, 16, 10)

        self.title_label = QLabel("")
        self.title_label.setFont(font(16, True, cn=True))
        top_l.addWidget(self.title_label, 1)

        self.rb_zh = QRadioButton("中文")
        self.rb_en = QRadioButton("English")
        self.rb_zh.setFont(font(11, cn=True))
        self.rb_en.setFont(font(11))
        grp = QButtonGroup(self)
        grp.addButton(self.rb_zh)
        grp.addButton(self.rb_en)
        (self.rb_en if self.lang == "en" else self.rb_zh).setChecked(True)
        self.rb_zh.toggled.connect(self._on_lang)
        self.rb_en.toggled.connect(self._on_lang)
        top_l.addWidget(self.rb_zh)
        top_l.addWidget(self.rb_en)

        self.battery_label = QLabel("")
        self.battery_label.setFont(font(11, True, cn=True))
        self.battery_label.setMinimumHeight(30)
        self.battery_label.setAlignment(Qt.AlignCenter)
        self.battery_label.setStyleSheet(
            f"background: {ORANGE}; border-radius: 8px; padding: 4px 14px;")
        top_l.addSpacing(12)
        top_l.addWidget(self.battery_label)
        root.addWidget(top)

        self.hint_label = QLabel("")
        self.hint_label.setFont(font(11, cn=True))
        self.hint_label.setWordWrap(True)
        self.hint_label.setStyleSheet("color: #555; padding: 2px 4px;")
        root.addWidget(self.hint_label)

        cards = QVBoxLayout()
        cards.setSpacing(10)
        for mid in (1, 2):
            card = MotorCard(mid)
            self.cards[mid] = card
            cards.addWidget(card, 1)
        root.addLayout(cards, 1)

        self.progress = QProgressBar()
        self.progress.setRange(0, 0)
        self.progress.setTextVisible(False)
        self.progress.setVisible(False)
        self.progress.setFixedHeight(8)
        root.addWidget(self.progress)

        self.status_label = QLabel("")
        self.status_label.setFont(font(11, cn=True))
        self.status_label.setStyleSheet("color: #333;")
        root.addWidget(self.status_label)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        self.btn_calib = QPushButton("")
        self.btn_query = QPushButton("")
        for btn, slot in (
            (self.btn_calib, self.start_calib),
            (self.btn_query, self.query_status),
        ):
            btn.setFont(font(12, True, cn=True))
            btn.setStyleSheet(BTN_STYLE)
            btn.setCursor(Qt.PointingHandCursor)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            btn.clicked.connect(slot)
            btn_row.addWidget(btn)
        root.addLayout(btn_row)

    def _center(self):
        geo = self.frameGeometry()
        geo.moveCenter(QDesktopWidget().availableGeometry().center())
        self.move(geo.topLeft())

    def _on_lang(self, checked):
        if not checked:
            return
        self.lang = "zh" if self.rb_zh.isChecked() else "en"
        self.apply_language()
        self._refresh_cards()

    def apply_language(self):
        self.setWindowTitle(self.t("title"))
        self.title_label.setText(self.t("title"))
        self.hint_label.setText(self.t("hint"))
        self.btn_calib.setText(self.t("busy") if self._busy else self.t("calib"))
        self.btn_query.setText(self.t("query"))
        self._poll_battery()

    def _poll_battery(self):
        mv = self.backend.get_battery()
        if mv is None:
            self.battery_label.setText(self.t("battery_na"))
        else:
            self.battery_label.setText(f"{self.t('battery')} {mv} mV")

    def _set_busy(self, busy, text=""):
        self._busy = busy
        self.progress.setVisible(busy)
        self.btn_calib.setEnabled(not busy)
        self.btn_query.setEnabled(not busy)
        self.btn_calib.setText(self.t("busy") if busy else self.t("calib"))
        if text:
            self.status_label.setText(text)

    def _fmt_motor_detail(self, mid, resp):
        if resp is None or int(resp.state) != 2:
            return "—"
        i = mid - 1
        try:
            ms = int(resp.min_start[i])
            mr = int(resp.min_run[i])
            ff = int(resp.ff_x10[i])
        except Exception:
            return "—"
        return (
            f"{self.t('min_start')}: {ms}    "
            f"{self.t('min_run')}: {mr}    "
            f"{self.t('ff')}: {ff} ({ff / 10.0:.1f})"
        )

    def _refresh_cards(self):
        resp = self._last
        global_state = int(resp.state) if resp is not None else 0
        msg = resp.message if resp is not None else ""
        for mid, card in self.cards.items():
            meta = MOTOR_META[mid]
            name = meta["zh"] if self.lang == "zh" else meta["en"]
            st = f"{self.t('state')}: {state_text(self.lang, global_state)}"
            if msg:
                st += f"  ·  {msg}"
            card.set_texts(name, st, self._fmt_motor_detail(mid, resp))

    def _run_async(self, mask, timeout, status_text, is_calib=False):
        if self._busy:
            return
        self._op_calib = is_calib
        self._set_busy(True, status_text)

        def worker():
            try:
                resp = self.backend.call_calibrate(mask, timeout)
                # 校准中 state=1 时轮询 mask=0，完成后直接带回最终状态
                if is_calib and int(getattr(resp, "state", 0)) == 1:
                    end = time.time() + timeout
                    while time.time() < end:
                        time.sleep(1.0)
                        resp = self.backend.call_calibrate(0x00, QUERY_TIMEOUT)
                        if int(resp.state) != 1:
                            break
                self._bridge.finished.emit(resp, None)
            except Exception as exc:
                self._bridge.finished.emit(None, exc)

        threading.Thread(target=worker, daemon=True).start()

    def _on_result(self, resp, err):
        is_calib = self._op_calib
        self._set_busy(False)
        if err is not None:
            msg = str(err)
            if "unavailable" in msg:
                msg = self.t("srv_missing").format(srv=CALIB_SRV)
            elif "timeout" in msg.lower():
                sec = int(CALIB_TIMEOUT if is_calib else QUERY_TIMEOUT)
                msg = self.t("timeout").format(sec=sec)
            self.status_label.setText(f"{self.t('fail')}: {msg}")
            QMessageBox.warning(self, self.t("fail"), msg)
            return
        self._last = resp
        self._refresh_cards()
        ok = bool(getattr(resp, "success", False)) and int(resp.state) == 2
        detail = f"{resp.message} (state={resp.state})"
        if is_calib and ok:
            self.status_label.setText(f"{self.t('ok')}: {detail}")
            QMessageBox.information(self, self.t("ok"), self.t("done_msg") + "\n" + detail)
        else:
            self.status_label.setText(f"{self.t('state')}: {detail}")

    def start_calib(self):
        ret = QMessageBox.question(
            self, self.t("title"),
            self.t("confirm"),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ret != QMessageBox.Yes:
            return
        self.status_label.setText(self.t("started"))
        self._run_async(CALIB_MASK, CALIB_TIMEOUT, self.t("busy"), is_calib=True)

    def query_status(self):
        self._run_async(0x00, QUERY_TIMEOUT, self.t("query") + "…", is_calib=False)

    def closeEvent(self, event):
        try:
            self.backend.close()
        except Exception:
            pass
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    try:
        backend = RosBackend()
    except Exception as exc:
        QMessageBox.critical(None, "Motor Calibration", f"ROS init failed:\n{exc}")
        return 1
    ui = MotorCalibUI(backend)
    ui.show()
    code = app.exec_()
    try:
        backend.close()
    except Exception:
        pass
    return code


if __name__ == "__main__":
    sys.exit(main())
