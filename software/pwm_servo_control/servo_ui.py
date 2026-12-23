#!/usr/bin/python3
# coding=utf8

import os
import sys
import time
import threading
import yaml

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QIntValidator, QDoubleValidator, QIcon
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QLineEdit, QSlider, QPushButton, QRadioButton, QButtonGroup,
    QFrame, QMessageBox, QSizePolicy, QDesktopWidget,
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
"""
PANEL_STYLE = f"QFrame#panel {{ border: 1px solid {BORDER}; border-radius: 10px; background: {WHITE}; }}"
CARD_STYLE = f"""
QFrame#servoCard {{
    background: {ORANGE_CARD}; border-radius: 12px;
    border: 1px solid rgba(200, 140, 40, 90);
}}
"""
SLIDER_STYLE = """
QSlider {
    background: transparent;
    border: none;
}
QSlider::groove:horizontal {
    height: 10px; background: #3a3a3a; border-radius: 5px;
}
QSlider::handle:horizontal {
    width: 22px; height: 22px; margin: -7px 0; background: #fff;
    border: 1px solid #777; border-radius: 11px;
}
QSlider::sub-page:horizontal { background: #1a1a1a; border-radius: 5px; }
QSlider::add-page:horizontal { background: #3a3a3a; border-radius: 5px; }
"""
ENTRY_STYLE = f"""
QLineEdit {{
    background: {WHITE}; border: 1px solid {BORDER}; border-radius: 6px;
    padding: 4px 6px; selection-background-color: {ORANGE};
}}
"""

PWM_SET = "ros_robot_controller/pwm_servo/set_state"
PWM_GET = "ros_robot_controller/pwm_servo/get_state"
BATTERY_TOPIC = "battery"
HERE = os.path.dirname(os.path.abspath(__file__))
BATTERY_FILE = os.path.join(HERE, "battery.txt")


def ros_namespace():
    return os.environ.get("ROS_NAMESPACE", "").strip().strip("/")

T = {
    "zh": dict(
        title="PWM 舵机调试", duration="动作时间", battery="电量", battery_na="电量 --",
        offset="偏差", reset="舵机回中", pose_reset="舵机复位", save="保存偏差", read="读取偏差",
        save_ok="偏差已保存。", read_ok="已从板端读取偏差。",
        read_fail="无法读取舵机状态：{err}",
    ),
    "en": dict(
        title="PWM Servo Control", duration="Duration", battery="Batt", battery_na="Batt --",
        offset="Offset", reset="Center Servos", pose_reset="Servo Reset", save="Save Offset", read="Read Offset",
        save_ok="Offsets saved.", read_ok="Offsets read from board.",
        read_fail="Failed to read servo state: {err}",
    ),
}


def detect_lang():
    for key in (os.environ.get("SERVO_UI_LANG", ""), os.environ.get("ASR_LANGUAGE", ""),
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


def first_int(seq):
    if seq is None or isinstance(seq, (str, bytes, bytearray, memoryview)):
        return None
    try:
        return int(seq[0]) if hasattr(seq, "__len__") and len(seq) else int(seq)
    except (TypeError, ValueError, IndexError):
        return None


class RosBackend:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import UInt16
        from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState, GetPWMServoCmd
        from ros_robot_controller_msgs.srv import GetPWMServoState

        self._rclpy = rclpy
        self._Set = SetPWMServoState
        self._State = PWMServoState
        self._Get = GetPWMServoState
        self._Cmd = GetPWMServoCmd
        self._battery = None
        self._lock = threading.Lock()
        self._owned = False
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owned = True
        self.node = Node("pwm_servo_control_ui", namespace=ros_namespace())
        self.pub = self.node.create_publisher(SetPWMServoState, PWM_SET, 10)
        self.cli = self.node.create_client(GetPWMServoState, PWM_GET)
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

    def _publish(self, duration, items):
        msg = self._Set()
        msg.duration = float(duration)
        for sid, pos, off in items:
            st = self._State()
            st.id = [int(sid)]
            if pos is not None:
                st.position = [int(pos)]
            if off is not None:
                st.offset = [int(off)]
            msg.state.append(st)
        self.pub.publish(msg)

    def set_position(self, duration, positions):
        self._publish(duration, [(s, p, None) for s, p in positions])

    def set_offset(self, sid, offset):
        self._publish(0.0, [(sid, None, offset)])

    def get_offsets(self, servo_ids, timeout=3.0):
        if not self.cli.wait_for_service(timeout_sec=min(2.0, timeout)):
            raise RuntimeError(f"service unavailable: {PWM_GET}")
        req = self._Get.Request()
        for sid in servo_ids:
            cmd = self._Cmd()
            cmd.id = int(sid)
            cmd.get_position = 0
            cmd.get_offset = 1
            req.cmd.append(cmd)
        fut = self.cli.call_async(req)
        end = time.time() + timeout
        while not fut.done():
            if time.time() > end:
                raise TimeoutError(f"service timeout: {PWM_GET}")
            time.sleep(0.02)
        resp = fut.result()
        if not resp or not resp.success:
            raise RuntimeError("get_state failed")
        out = {}
        for sid, st in zip(servo_ids, resp.state):
            off = first_int(st.offset)
            if off is not None:
                out[int(sid)] = off
        return out

    def get_battery(self):
        with self._lock:
            return self._battery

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


def make_slider(lo, hi, val, h=28):
    s = QSlider(Qt.Horizontal)
    s.setMinimum(lo)
    s.setMaximum(hi)
    s.setValue(val)
    s.setPageStep(1)
    s.setMinimumHeight(h)
    s.setStyleSheet(SLIDER_STYLE)
    return s


def make_edit(val, lo, hi, parent):
    e = QLineEdit(str(val))
    e.setFixedWidth(72)
    e.setMinimumHeight(34)
    e.setAlignment(Qt.AlignCenter)
    e.setFont(font(13, True))
    e.setValidator(QIntValidator(lo, hi, parent))
    e.setStyleSheet(ENTRY_STYLE)
    return e


class ServoCard(QFrame):
    def __init__(self, sid, cfg, offset, parent=None):
        super().__init__(parent)
        self.sid = sid
        self.cfg = cfg
        self.setObjectName("servoCard")
        self.setStyleSheet(CARD_STYLE)
        self.setMinimumHeight(96)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 10, 16, 10)
        root.setSpacing(10)
        root.addStretch(1)

        label_w = 56
        self.id_label = QLabel(f"ID:{sid}")
        self.id_label.setFont(font(13, True))
        self.id_label.setFixedWidth(label_w)
        self.id_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self.id_label.setStyleSheet("background: transparent; color: #222;")

        self.pulse_slider = make_slider(cfg["min"], cfg["max"], cfg["value"])
        self.pulse_edit = make_edit(cfg["value"], cfg["min"], cfg["max"], self)
        pulse = QHBoxLayout()
        pulse.setSpacing(12)
        pulse.addWidget(self.id_label)
        pulse.addWidget(self.pulse_slider, 1)
        pulse.addWidget(self.pulse_edit)
        root.addLayout(pulse)

        self.offset_title = QLabel("")
        self.offset_title.setFont(font(12, cn=True))
        self.offset_title.setFixedWidth(label_w)
        self.offset_title.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self.offset_title.setStyleSheet("background: transparent; color: #333;")
        self.offset_slider = make_slider(-128, 127, int(offset), 28)
        self.offset_edit = make_edit(int(offset), -128, 127, self)
        off = QHBoxLayout()
        off.setSpacing(12)
        off.addWidget(self.offset_title)
        off.addWidget(self.offset_slider, 1)
        off.addWidget(self.offset_edit)
        root.addLayout(off)
        root.addStretch(1)

    def set_pulse(self, val):
        self.pulse_slider.setValue(val)
        self.pulse_edit.setText(str(val))

    def set_offset(self, val):
        self.offset_slider.setValue(val)
        self.offset_edit.setText(str(val))


class ServoUI(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.lang = detect_lang()
        self.config = {}
        self.duration = 1.0
        self.offsets = {}
        self.cards = {}
        self._busy = False
        self._pending_pos = {}
        self._pending_off = {}
        self.offset_file = os.path.join(HERE, "servo_config.yaml")

        self._pos_timer = QTimer(self)
        self._pos_timer.setSingleShot(True)
        self._pos_timer.setInterval(30)
        self._pos_timer.timeout.connect(self._flush_pos)
        self._off_timer = QTimer(self)
        self._off_timer.setSingleShot(True)
        self._off_timer.setInterval(30)
        self._off_timer.timeout.connect(self._flush_off)

        self._load_yaml()
        self._load_offsets_file()
        self._build_ui()
        self.apply_language()
        self._center()
        self.apply_yaml()

        self._batt_timer = QTimer(self)
        self._batt_timer.timeout.connect(self._poll_battery)
        self._batt_timer.start(1000)
        self._poll_battery()
        self._last_batt_write = 0

    def t(self, key):
        return T[self.lang].get(key, T["zh"].get(key, key))

    def _build_ui(self):
        self.setStyleSheet(f"QWidget {{ background: {PAGE_BG}; }}")
        self.setMinimumSize(600, 560)
        self.resize(680, 640)
        icon = os.path.join(HERE, "pwm_servo_control_icon.png")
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

        self.duration_label = QLabel("")
        self.duration_label.setFont(font(12, cn=True))
        self.time_edit = QLineEdit(str(self.duration))
        self.time_edit.setFixedWidth(64)
        self.time_edit.setMinimumHeight(30)
        self.time_edit.setAlignment(Qt.AlignCenter)
        self.time_edit.setFont(font(12, True))
        self.time_edit.setValidator(QDoubleValidator(0.0, 30.0, 2, self))
        self.time_edit.setStyleSheet(ENTRY_STYLE)
        unit = QLabel("s")
        unit.setFont(font(12))
        for w in (self.duration_label, self.time_edit, unit):
            top_l.addWidget(w)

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
        top_l.addSpacing(16)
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

        servo_col = QVBoxLayout()
        servo_col.setSpacing(10)
        for sid in sorted(self.config):
            card = ServoCard(sid, self.config[sid], self.offsets.get(sid, 0))
            card.pulse_slider.valueChanged.connect(lambda v, s=sid: self._on_pulse(s, v))
            card.pulse_edit.editingFinished.connect(lambda s=sid: self._on_pulse_edit(s))
            card.offset_slider.valueChanged.connect(lambda v, s=sid: self._on_off(s, v))
            card.offset_edit.editingFinished.connect(lambda s=sid: self._on_off_edit(s))
            self.cards[sid] = card
            servo_col.addWidget(card, 1)
        root.addLayout(servo_col, 1)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        self.btn_reset = QPushButton("")
        self.btn_pose_reset = QPushButton("")
        self.btn_save = QPushButton("")
        self.btn_read = QPushButton("")
        for btn, slot in (
            (self.btn_reset, self.center_servos),
            (self.btn_pose_reset, self.pose_reset_servos),
            (self.btn_save, self.save_offsets),
            (self.btn_read, self.read_offsets_ui),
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

    def apply_language(self):
        self.setWindowTitle(self.t("title"))
        self.title_label.setText(self.t("title"))
        self.duration_label.setText(self.t("duration"))
        self.btn_reset.setText(self.t("reset"))
        self.btn_pose_reset.setText(self.t("pose_reset"))
        self.btn_save.setText(self.t("save"))
        self.btn_read.setText(self.t("read"))
        for sid, card in self.cards.items():
            card.id_label.setText(f"ID:{sid}")
            card.offset_title.setText(self.t("offset"))
        self._poll_battery()

    def _poll_battery(self):
        mv = self.backend.get_battery()
        if mv is None:
            self.battery_label.setText(self.t("battery_na"))
            return
        self.battery_label.setText(f"{self.t('battery')} {mv} mV")
        now = time.time()
        if now - self._last_batt_write >= 5:
            try:
                os.makedirs(os.path.dirname(BATTERY_FILE), exist_ok=True)
                with open(BATTERY_FILE, "w") as f:
                    f.write(str(mv))
                self._last_batt_write = now
            except OSError:
                pass

    def _duration(self):
        try:
            return float(self.time_edit.text())
        except ValueError:
            return 1.0

    def _on_pulse(self, sid, value):
        if self._busy:
            return
        card = self.cards[sid]
        if card.pulse_edit.text() != str(value):
            card.pulse_edit.setText(str(value))
        self._pending_pos[sid] = int(value)
        self._pos_timer.start()

    def _on_pulse_edit(self, sid):
        card = self.cards[sid]
        cfg = self.config[sid]
        try:
            val = int(card.pulse_edit.text())
        except ValueError:
            card.pulse_edit.setText(str(card.pulse_slider.value()))
            return
        val = max(cfg["min"], min(cfg["max"], val))
        self._busy = True
        card.set_pulse(val)
        self._busy = False
        self._pending_pos[sid] = val
        self._pos_timer.start()

    def _on_off(self, sid, value):
        if self._busy:
            return
        card = self.cards[sid]
        if card.offset_edit.text() != str(value):
            card.offset_edit.setText(str(value))
        self.offsets[sid] = int(value)
        self._pending_off[sid] = int(value)
        self._off_timer.start()

    def _on_off_edit(self, sid):
        card = self.cards[sid]
        try:
            val = int(card.offset_edit.text())
        except ValueError:
            card.offset_edit.setText(str(card.offset_slider.value()))
            return
        val = max(-128, min(127, val))
        self._busy = True
        card.set_offset(val)
        self._busy = False
        self.offsets[sid] = val
        self._pending_off[sid] = val
        self._off_timer.start()

    def _flush_pos(self):
        if self._busy or not self._pending_pos:
            return
        items = [[s, p] for s, p in sorted(self._pending_pos.items())]
        self._pending_pos.clear()
        self.backend.set_position(self._duration(), items)

    def _flush_off(self):
        if self._busy or not self._pending_off:
            return
        items = dict(self._pending_off)
        self._pending_off.clear()
        for sid, off in sorted(items.items()):
            self.backend.set_offset(sid, off)

    def _cancel_pending(self):
        self._pos_timer.stop()
        self._off_timer.stop()
        self._pending_pos.clear()
        self._pending_off.clear()

    def _load_yaml(self):
        path = os.path.join(HERE, "servo.yaml")
        if not os.path.exists(path):
            return
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        self.duration = float(data.get("duration", 1.0))
        self.config = {}
        for k, v in data.get("servos", {}).items():
            sid = int(k)
            self.config[sid] = {
                "value": int(v.get("value", 1500)),
                "min": int(v.get("min", 800)),
                "max": int(v.get("max", 2200)),
                "name": v.get("name", ""),
            }

    def _load_offsets_file(self):
        if not os.path.exists(self.offset_file):
            return
        with open(self.offset_file) as f:
            data = yaml.safe_load(f) or {}
        self.offsets = {int(k): int(v) for k, v in data.items()}

    def apply_yaml(self):
        positions = {sid: cfg["value"] for sid, cfg in self.config.items()}
        self._apply_positions(positions)

    def center_servos(self):
        """舵机回中：ID1/ID2 -> 1500。"""
        self._apply_positions({1: 1500, 2: 1500})

    def pose_reset_servos(self):
        """舵机复位：ID1 -> 1200，ID2 -> 1500。"""
        self._apply_positions({1: 1200, 2: 1500})

    def _apply_positions(self, positions):
        self._cancel_pending()
        self._busy = True
        items = []
        for sid, value in sorted(positions.items()):
            if sid not in self.cards:
                continue
            cfg = self.config.get(sid, {})
            lo = int(cfg.get("min", 800))
            hi = int(cfg.get("max", 2200))
            value = max(lo, min(hi, int(value)))
            self.cards[sid].set_pulse(value)
            items.append([sid, value])
        if items:
            self.backend.set_position(self._duration(), items)
        self._busy = False

    def save_offsets(self):
        with open(self.offset_file, "w") as f:
            yaml.dump(dict(self.offsets), f)
        QMessageBox.information(self, self.t("save"), self.t("save_ok"))

    def read_offsets_ui(self):
        try:
            states = self.backend.get_offsets(sorted(self.cards))
        except Exception as e:
            QMessageBox.warning(self, self.t("read"), self.t("read_fail").format(err=e))
            return
        self._cancel_pending()
        self._busy = True
        for sid, card in self.cards.items():
            if sid not in states:
                continue
            val = max(-128, min(127, int(states[sid])))
            self.offsets[sid] = val
            card.set_offset(val)
        self._busy = False
        QMessageBox.information(self, self.t("read"), self.t("read_ok"))

    def closeEvent(self, event):
        self.backend.close()
        event.accept()


if __name__ == "__main__":
    backend = RosBackend()
    print(f"[servo_ui] {PWM_SET} / {PWM_GET}")
    app = QApplication(sys.argv)
    win = ServoUI(backend)
    win.show()
    sys.exit(app.exec_())
