#!/usr/bin/env python3
# encoding: utf-8

import glob
import json
import os
import re
import select
import subprocess
import sys
import termios
import threading
import time

from PyQt5.QtCore import QEvent, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QStackedWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
    QSizePolicy,
)

TYPERC_PATH = '/home/ubuntu/ros2_ws/.typerc'
# Discover via udev symlink or kernel node; UI shows the real device path.
SERIAL_GLOBS = ('/dev/CH341USB*', '/dev/ttyUSB*')
LINK_BAUDRATES = ('9600', '57600', '115200', '230400', '460800', '921600')
BAUD_MAP = {
    9600: termios.B9600,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    921600: termios.B921600,
}

DEFAULTS = {
    'MICROROS_MODE': 'AP',
    'MICROROS_AP_SSID': '',
    'MICROROS_AP_PASSWORD': 'hiwonder',
    'MICROROS_AP_PORT': '8888',
    'MICROROS_AP_IP': '192.168.4.1',
    'MICROROS_AP_AGENT_IP': '192.168.149.2',
    'MICROROS_STA_SSID': '',
    'MICROROS_STA_PASSWORD': '',
    'MICROROS_AGENT_IP': '192.168.149.2',
    'MICROROS_AGENT_PORT': '8888',
    'MICROROS_HOSTNAME': 'esp32_microros',
    'MICROROS_UART_BAUDRATE': '115200',
    'MICROROS_LINK_BAUDRATE': '115200',
    'MICROROS_LOG_ENABLED': 'true',
    'MICROROS_CAMERA_WIDTH': '320',
    'MICROROS_CAMERA_HEIGHT': '240',
    'ROS_DOMAIN_ID': '0',
    'ROS_NAMESPACE': '',
    'ASR_LANGUAGE': 'Chinese',
}

# 写入 .typerc 的键。ASR_LANGUAGE 只读，避免界面语言覆盖语音语言。
SAVE_KEYS = (
    'MICROROS_MODE',
    'MICROROS_AP_SSID',
    'MICROROS_AP_PASSWORD',
    'MICROROS_AP_PORT',
    'MICROROS_AP_IP',
    'MICROROS_AP_AGENT_IP',
    'MICROROS_STA_SSID',
    'MICROROS_STA_PASSWORD',
    'MICROROS_AGENT_IP',
    'MICROROS_AGENT_PORT',
    'MICROROS_HOSTNAME',
    'MICROROS_UART_BAUDRATE',
    'MICROROS_LINK_BAUDRATE',
    'MICROROS_LOG_ENABLED',
    'MICROROS_CAMERA_WIDTH',
    'MICROROS_CAMERA_HEIGHT',
    'ROS_DOMAIN_ID',
    'ROS_NAMESPACE',
)

RESULT_TEXT = {
    'ok': ('成功', 'Success'),
    'rebooting': ('正在重启', 'Rebooting'),
    'reset_success': ('已恢复出厂设置', 'Factory reset done'),
    'invalid_params': ('参数缺失或格式不符', 'Missing or invalid parameters'),
    'invalid_command': ('不支持的指令', 'Unknown command'),
    'invalid_agent_ip': ('Agent IP 不是合法 IPv4', 'Agent IP is not a valid IPv4 address'),
    'invalid_domain_id': ('ROS域ID 超出 0 ~ 232', 'ROS Domain ID is outside 0 ~ 232'),
    'invalid_baudrate': ('硬件不支持该波特率', 'Baudrate is not supported'),
    'invalid_port': ('端口超出 1 ~ 65535', 'Port is outside 1 ~ 65535'),
    'invalid_camera_resolution': ('摄像头分辨率不支持', 'Camera resolution is not supported'),
    'camera_unavailable': ('摄像头无应答（未接、未上电或 I2C 失败）', 'Camera did not answer (missing, unpowered, or I2C failed)'),
    'internal_error': ('设备内部错误或 NVS 读写失败', 'Internal error or NVS read/write failed'),
    'wifi_connect_failed': ('Wi-Fi 连接失败（超时、密码错误或未找到 2.4G）', 'Wi-Fi connection failed (timeout, bad password, or no 2.4G signal)'),
    'agent_unreachable': ('Agent IP/端口不可达', 'Agent IP/port is unreachable'),
}

LOCAL_TEXT = {
    'domain': ('ROS域ID 必须是 0 ~ 232 的整数', 'ROS Domain ID must be an integer from 0 to 232'),
    'namespace': ('ROS命名空间需为 /robot_1 或 /fleet/robot_1 格式；每段以字母或下划线开头，仅含字母、数字、下划线；留空为根命名空间', 'Use /robot_1 or /fleet/robot_1; each segment must start with a letter or underscore and contain only letters, digits, or underscores; empty means root'),
    'ap_port': ('AP 端口必须是 1 ~ 65535 的整数', 'AP port must be an integer from 1 to 65535'),
    'sta_port': ('Agent 端口必须是 1 ~ 65535 的整数', 'Agent port must be an integer from 1 to 65535'),
    'ap_ip': ('直连 SoftAP IP 不是合法 IPv4', 'SoftAP IP is not a valid IPv4 address'),
    'ap_agent_ip': ('AP Agent IP 不是合法 IPv4', 'AP Agent IP is not a valid IPv4 address'),
    'agent_ip': ('Agent IP 不是合法 IPv4', 'Agent IP is not a valid IPv4 address'),
    'agent_ip_need': ('未获取到网卡 ens33 的 IP', 'Could not read the IP address of ens33'),
    'ap_agent_ip_need': ('请填写 AP Agent IP', 'AP Agent IP is required'),
    'ssid_need': ('STA 模式必须填写 Wi-Fi 名称', 'STA mode requires a Wi-Fi SSID'),
    'ssid_len': ('Wi-Fi 名称不能超过 32 字节', 'SSID must be 32 bytes or fewer'),
    'pwd_len': ('Wi-Fi 密码不能超过 64 字节', 'Password must be 64 bytes or fewer'),
    'ap_pwd': ('热点密码至少 8 位，或留空表示开放', 'AP password must be at least 8 characters, or empty for an open AP'),
    'baud': ('UART 波特率必须是正整数', 'UART baudrate must be a positive integer'),
    'host_len': ('主机名不能超过 63 个字符', 'Hostname must be 63 characters or fewer'),
    'no_port': ('未找到串口（/dev/CH341USB* 或 /dev/ttyUSB*）', 'No serial device (/dev/CH341USB* or /dev/ttyUSB*)'),
    'not_conn': ('请先打开串口', 'Open the serial port first'),
    'busy': ('上一条指令尚未返回', 'Still waiting for the previous response'),
    'timeout': ('设备应答超时', 'Device response timeout'),
    'saved': ('保存成功', 'Save Success'),
    'written': ('下发成功', 'Write success'),
    'save_fail': ('写入 .typerc 失败', 'Failed to write .typerc'),
    'opened': ('串口已打开', 'Serial port opened'),
    'closed': ('串口已关闭', 'Serial port closed'),
    'quit': ('确认退出？', 'Quit?'),
    'factory_ask': ('将擦除设备内的 Wi-Fi、模式和域 ID，恢复初始 AP 模式并重启，同时把 .typerc 中的配置恢复为默认。继续？', 'This erases Wi-Fi, mode, and domain ID on the device, restores AP mode, reboots, and resets the .typerc settings to defaults. Continue?'),
    'prompt': ('提示', 'Prompt'),
    'serial': ('串口', 'Serial'),
}


def find_ch341_ports():
    ports = []
    seen = set()
    for pattern in SERIAL_GLOBS:
        for path in sorted(glob.glob(pattern)):
            if not os.path.exists(path):
                continue
            real = os.path.realpath(path)
            if real in seen:
                continue
            seen.add(real)
            # Show kernel name (e.g. /dev/ttyUSB0), not udev alias CH341USB*.
            ports.append(real)
    return ports


def _export_value(data, name, default=''):
    matched = re.search(r'export\s+%s=(.*)' % re.escape(name), data)
    if not matched:
        return default
    raw = matched.group(1).strip()
    if len(raw) >= 2 and raw[0] == "'" and raw[-1] == "'":
        return raw[1:-1].replace("'\\''", "'")
    if len(raw) >= 2 and raw[0] == '"' and raw[-1] == '"':
        return raw[1:-1]
    return raw


def _format_export_value(value):
    text = str(value).replace('\n', '').replace('\r', '')
    if re.fullmatch(r'[A-Za-z0-9_./:-]*', text):
        return text
    return "'" + text.replace("'", "'\\''") + "'"


def normalize_ros_namespace(value):
    """Canonical wire/.typerc form: /robot_1 (nested allowed), or '' for root.

    Accept an optional leading slash and surrounding whitespace. Reject empty
    segments, trailing slashes, substitutions, and invalid ROS name tokens.
    """
    namespace = value.strip()
    if namespace in ('', '/'):
        return ''
    if not namespace.startswith('/'):
        namespace = '/' + namespace
    if not re.fullmatch(r'(?:/[A-Za-z_][A-Za-z0-9_]*)+', namespace):
        raise ValueError('Invalid ROS namespace')
    return namespace


def load_typerc(path):
    values = dict(DEFAULTS)
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            data = handle.read()
    except OSError:
        return values
    for name, default in DEFAULTS.items():
        values[name] = _export_value(data, name, default)
    return values


def save_typerc(path, updates):
    with open(path, 'r', encoding='utf-8') as handle:
        data = handle.read()
    missing = []
    for name in SAVE_KEYS:
        if name not in updates:
            continue
        repl = 'export %s=%s' % (name, _format_export_value(updates[name]))
        pattern = r'export\s+%s=.*' % re.escape(name)
        if re.search(pattern, data):
            data = re.sub(pattern, repl, data, count=1)
        else:
            missing.append(repl)
    if missing:
        block = '\n'.join(missing) + '\n'
        lines = data.splitlines(keepends=True)
        inserted = False
        for index, line in enumerate(lines):
            if line.startswith('echo'):
                lines.insert(index, block)
                inserted = True
                break
        data = ''.join(lines) if inserted else data.rstrip() + '\n' + block
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as handle:
        handle.write(data)
    os.replace(temporary, path)


def _ens33_ipv4():
    try:
        output = subprocess.check_output(
            ['ip', '-4', '-o', 'addr', 'show', 'dev', 'ens33'],
            stderr=subprocess.DEVNULL,
            text=True,
        )
    except (OSError, subprocess.CalledProcessError):
        return ''
    matched = re.search(r'\binet\s+(\d+\.\d+\.\d+\.\d+)/', output)
    if not matched or not _valid_ipv4(matched.group(1)):
        return ''
    return matched.group(1)


def _valid_ipv4(text):
    parts = text.split('.')
    if len(parts) != 4:
        return False
    for part in parts:
        if not part.isdigit() or (len(part) > 1 and part.startswith('0')):
            return False
        if int(part) > 255:
            return False
    return True


# 分辨率不在界面上改，保存时固定写入 .typerc。
CAMERA_WIDTH = 320
CAMERA_HEIGHT = 240


def _parse_int(text, low, high):
    text = text.strip()
    if not text.isdigit():
        return None
    value = int(text)
    if value < low or value > high:
        return None
    return value


def _pop_frames(buf):
    frames = []
    start = 0
    index = 0
    while index < len(buf):
        if buf[index] in (10, 0):
            piece = buf[start:index].rstrip(b'\r')
            if piece:
                frames.append(piece)
            start = index + 1
        index += 1
    leftover = buf[start:]
    # Drop runaway log noise so a later JSON response can still be framed.
    if len(leftover) > 16384:
        leftover = leftover[-4096:]
    return frames, leftover


def _loads_response(text):
    """Parse a protocol response dict from a frame, tolerating leading junk."""
    text = (text or '').strip()
    if not text:
        return None
    try:
        obj = json.loads(text)
        if isinstance(obj, dict) and 'code' in obj:
            return obj
    except ValueError:
        pass
    decoder = json.JSONDecoder()
    index = 0
    while index < len(text):
        start = text.find('{', index)
        if start < 0:
            break
        try:
            obj, end = decoder.raw_decode(text, start)
        except ValueError:
            index = start + 1
            continue
        if isinstance(obj, dict) and 'code' in obj:
            return obj
        index = end if end > start else start + 1
    return None


def configure_serial(fd, baudrate):
    attrs = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    cflag |= termios.CLOCAL | termios.CREAD
    cflag &= ~termios.CSIZE
    cflag |= termios.CS8
    cflag &= ~(termios.PARENB | termios.CSTOPB | getattr(termios, 'CRTSCTS', 0))
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
               | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    speed = BAUD_MAP.get(int(baudrate))
    if speed is None:
        raise OSError('unsupported baudrate %s' % baudrate)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, speed, speed, cc])


class SerialReader(QThread):
    text_frame = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, fd):
        super(SerialReader, self).__init__()
        self._fd = fd
        self._running = True
        self._write_lock = threading.Lock()
        self._buf_lock = threading.Lock()
        self._drop_input = False

    def write_bytes(self, data):
        view = memoryview(data)
        with self._write_lock:
            fd = self._fd
            if fd is None:
                raise OSError('serial closed')
            while view:
                count = os.write(fd, view)
                view = view[count:]

    def flush_input(self):
        fd = self._fd
        if fd is None:
            return
        with self._buf_lock:
            self._drop_input = True
        try:
            termios.tcflush(fd, termios.TCIFLUSH)
        except termios.error:
            pass
        # Let the reader thread observe the flag and drop its buffer.
        time.sleep(0.05)
        with self._buf_lock:
            self._drop_input = False

    def stop(self):
        self._running = False
        self.wait(2000)

    def _close_fd(self):
        with self._write_lock:
            fd = self._fd
            self._fd = None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass

    def run(self):
        fd = self._fd
        buf = b''
        try:
            while self._running and fd is not None:
                readable, _, _ = select.select([fd], [], [], 0.2)
                with self._buf_lock:
                    dropping = self._drop_input
                    if dropping:
                        buf = b''
                if not readable or not self._running:
                    continue
                try:
                    chunk = os.read(fd, 4096)
                except BlockingIOError:
                    continue
                except OSError as exc:
                    if self._running:
                        self.failed.emit(str(exc))
                    break
                if not chunk:
                    if self._running:
                        self.failed.emit('serial hangup')
                    break
                with self._buf_lock:
                    if self._drop_input:
                        buf = b''
                        continue
                    buf += chunk
                    frames, buf = _pop_frames(buf)
                for frame in frames:
                    text = frame.decode('utf-8', errors='replace').strip()
                    if text:
                        self.text_frame.emit(text)
        except Exception as exc:
            if self._running:
                self.failed.emit(str(exc))
        finally:
            self._close_fd()


def open_serial_fd(path, baudrate):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure_serial(fd, baudrate)
        termios.tcflush(fd, termios.TCIOFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


class MainWindow(QWidget):
    def __init__(self, typerc_path=TYPERC_PATH):
        super(MainWindow, self).__init__()
        self.typerc_path = typerc_path
        self.chinese = True
        self.connected = False
        self._opened_port = ''
        self._waiting = False
        self._wait_command = ''
        self._status_data = None
        self._camera_data = None
        self._hint_pair = ('', '')
        self._hint_error = False
        self._log_enabled = False
        self._log_rollback = None
        self._lang_hooks = []
        self._cmd_buttons = []
        self._pending_writes = []
        self.reader = None
        self._reconnecting = False
        self._opened_baud = 115200
        self._field_holder = QWidget()
        self._field_holder.hide()

        self._build_ui()
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._on_timeout)
        self._reconnect_timer = QTimer(self)
        self._reconnect_timer.setInterval(400)
        self._reconnect_timer.timeout.connect(self._try_reopen)
        self._fill_from_file(load_typerc(self.typerc_path))
        self._refresh_ports()
        self.apply_language()
        self._set_connected(False)
        self._refresh_mode_page()
        self._apply_window_size()
        self._center()

    def showEvent(self, event):
        super(MainWindow, self).showEvent(event)
        if not getattr(self, '_mode_page_shown', False):
            self._mode_page_shown = True
            QTimer.singleShot(0, self._fit_after_show)

    def _t(self, zh, en):
        return zh if self.chinese else en

    def _bind(self, widget, zh, en, setter='setText'):
        def apply(widget=widget, zh=zh, en=en, setter=setter):
            getattr(widget, setter)(self._t(zh, en))
        self._lang_hooks.append(apply)
        apply()

    def _local(self, key):
        zh, en = LOCAL_TEXT[key]
        return self._t(zh, en)

    def apply_language(self):
        for hook in self._lang_hooks:
            hook()
        self._render_link()
        self._render_log_button()
        self._render_hint()
        self._render_status()
        self._render_camera()
        self._render_lang_button()
        if hasattr(self, 'btn_clear_log'):
            self._place_clear_log()

    def _on_language_clicked(self):
        self.chinese = not self.chinese
        self.apply_language()

    def _render_lang_button(self):
        if not hasattr(self, 'btn_lang'):
            return
        if self.chinese:
            self.btn_lang.setText('English')
        else:
            self.btn_lang.setText('中文')

    def _center(self):
        screen = QApplication.primaryScreen()
        if screen is None:
            return
        frame = self.frameGeometry()
        frame.moveCenter(screen.availableGeometry().center())
        self.move(frame.topLeft())

    def _fit_after_show(self):
        self._refresh_mode_page()
        self._apply_window_size()
        self._center()

    def _sync_band_heights(self):
        for panel in (self.mode_box, self.status_box, self.bottom_left, self.camera_box):
            panel.setMinimumHeight(0)
        self.layout().activate()
        top = max(self.mode_box.sizeHint().height(), self.status_box.sizeHint().height())
        self.mode_box.setMinimumHeight(top)
        self.status_box.setMinimumHeight(top)

    def _apply_window_size(self):
        if not hasattr(self, 'mode_box'):
            return
        self._sync_band_heights()
        self.layout().activate()
        hint = self.sizeHint()
        self.setMinimumSize(hint.width(), hint.height())
        self.resize(hint.width(), hint.height())

    def _build_ui(self):
        self.setObjectName('root')
        self.setStyleSheet("""
QWidget#root { background-color: #EBEBEB; }
QGroupBox {
    font-weight: bold;
    border: 1px solid #C8C8C8;
    border-radius: 6px;
    margin-top: 10px;
    padding: 10px 8px 8px 4px;
    background-color: #F7F7F7;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
}
QLineEdit, QTextEdit, QListWidget {
    background: white;
    border: 1px solid #C0C0C0;
    border-radius: 4px;
    padding: 3px 4px;
    font-weight: normal;
}
QComboBox {
    background: white;
    border: 1px solid #C0C0C0;
    border-radius: 4px;
    padding: 3px 4px;
    font-weight: normal;
    min-height: 24px;
}
QComboBox QAbstractItemView {
    background: white;
    border: 1px solid #C0C0C0;
    selection-background-color: #DDDDDD;
    outline: 0;
    min-width: 120px;
}
QPushButton {
    background-color: #FFA500;
    color: black;
    border-radius: 6px;
    padding: 6px 10px;
    min-height: 28px;
    font-weight: normal;
}
QPushButton:pressed { border: 2px solid rgb(126, 188, 89); }
QPushButton#clearLogButton {
    background-color: #F0F0F0;
    color: #555555;
    border: 1px solid #D0D0D0;
    border-radius: 3px;
    padding: 0px 8px;
    min-height: 20px;
    min-width: 0px;
    font-size: 12px;
    font-weight: normal;
}
QPushButton#clearLogButton:hover {
    background-color: #FFFFFF;
    border: 1px solid #B8B8B8;
}
QPushButton#clearLogButton:pressed {
    background-color: #E4E4E4;
    border: 1px solid #B8B8B8;
}
QPushButton:disabled, QPushButton#dangerButton:disabled {
    background-color: #D5D5D5;
    color: #777777;
}
QPushButton#dangerButton { background-color: #E07A7A; }
QPushButton#exitButton { background-color: #A2A2A2; }
QPushButton#langButton {
    background-color: #F7F7F7;
    border: 1px solid #C8C8C8;
    border-radius: 4px;
    padding: 4px 10px;
    min-width: 72px;
}
QPushButton#langButton:hover { background-color: #FFFFFF; border: 1px solid #888888; }
QPushButton#langButton:pressed { border: 2px solid rgb(126, 188, 89); }
QPushButton#modeButton {
    background-color: #D5D5D5;
    color: black;
    border: 1px solid #9A9A9A;
    border-radius: 6px;
    padding: 4px 10px;
    min-height: 28px;
    min-width: 96px;
    font-size: 13px;
    font-weight: bold;
}
QPushButton#modeButton:checked {
    background-color: #FFA500;
    border: 2px solid #C47E00;
}
QPushButton#modeButton:hover {
    border: 2px solid #666666;
}
QLabel { font-weight: normal; background: transparent; }
QLabel#fieldTitle {
    color: #555555;
    padding-right: 4px;
}
""")
        self._bind(self, 'ESP32 micro-ROS 配置', 'ESP32 micro-ROS Config', 'setWindowTitle')

        root = QVBoxLayout(self)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(8)
        root.addLayout(self._build_header())
        root.addWidget(self._build_serial_box())

        self.mode_box = self._build_mode_box()
        self.status_box = self._build_status_box()
        self.log_box = self._build_log_box()
        self.camera_box = self._build_camera_box()
        self.bottom_right = QWidget()
        right_layout = QVBoxLayout(self.bottom_right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(10)
        right_layout.addWidget(self.camera_box)
        right_layout.addLayout(self._build_actions())
        self.bottom_left = QWidget()
        bottom_layout = QVBoxLayout(self.bottom_left)
        bottom_layout.setContentsMargins(0, 0, 0, 0)
        bottom_layout.setSpacing(10)
        bottom_layout.addWidget(self.log_box, 1)
        self.label_hint = QLabel('')
        self.label_hint.setWordWrap(True)
        self.label_hint.hide()
        bottom_layout.addWidget(self.label_hint)

        body = QGridLayout()
        body.setHorizontalSpacing(10)
        body.setVerticalSpacing(10)
        body.addWidget(self.mode_box, 0, 0)
        body.addWidget(self.status_box, 0, 1)
        body.addWidget(self.bottom_left, 1, 0)
        body.addWidget(self.bottom_right, 1, 1)
        body.setRowStretch(0, 0)
        body.setRowStretch(1, 1)
        body.setColumnStretch(0, 5)
        body.setColumnStretch(1, 4)
        self.mode_box.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred)
        self.status_box.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred)
        self.camera_box.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        self.bottom_right.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        self.bottom_left.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        self.log_box.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        root.addLayout(body, 1)

        self.btn_lang.clicked.connect(self._on_language_clicked)
        self.radio_ap.toggled.connect(self._sync_mode_page)
        self.radio_sta.toggled.connect(self._sync_mode_page)
        self.radio_uart.toggled.connect(self._sync_mode_page)
        self.btn_serial.clicked.connect(self._on_serial_clicked)
        self.btn_exit.clicked.connect(self.close)
        self.btn_write.clicked.connect(self._on_write_config)
        self.btn_camera.clicked.connect(lambda: self._send('get_camera', timeout=5.0))
        self.btn_status.clicked.connect(lambda: self._send('get_status'))
        self.btn_read.clicked.connect(lambda: self._send('get_config'))
        self.btn_set_log.clicked.connect(self._on_set_log)
        self.btn_reboot.clicked.connect(self._on_reboot)
        self.btn_factory.clicked.connect(self._on_factory_reset)
        self.btn_save.clicked.connect(self._on_save)

    def _build_header(self):
        row = QHBoxLayout()
        self.btn_lang = QPushButton()
        self.btn_lang.setObjectName('langButton')
        self.btn_lang.setCursor(Qt.PointingHandCursor)
        self.btn_lang.setFocusPolicy(Qt.NoFocus)
        self._render_lang_button()
        row.addWidget(self.btn_lang)
        row.addStretch(1)
        self.btn_exit = QPushButton()
        self.btn_exit.setObjectName('exitButton')
        self.btn_exit.setMinimumWidth(72)
        self._bind(self.btn_exit, '退出', 'Quit')
        row.addWidget(self.btn_exit)
        return row

    def _build_serial_box(self):
        box = QGroupBox()
        self._bind(box, '串口', 'Serial', 'setTitle')
        layout = QHBoxLayout(box)
        port_label = QLabel()
        self._bind(port_label, '端口', 'Port')
        self.combo_port = QComboBox()
        self.combo_port.setFixedWidth(190)
        baud_label = QLabel()
        self._bind(baud_label, '配置口波特率', 'Link baud')
        self.combo_link_baud = QComboBox()
        self.combo_link_baud.addItems(LINK_BAUDRATES)
        self.combo_link_baud.setFixedWidth(100)
        self.btn_serial = QPushButton()
        self.btn_serial.setMinimumWidth(110)
        self.label_link = QLabel()
        self.btn_set_log = QPushButton()
        self.btn_set_log.setMinimumWidth(110)
        layout.addWidget(port_label)
        layout.addWidget(self.combo_port)
        layout.addSpacing(12)
        layout.addWidget(baud_label)
        layout.addWidget(self.combo_link_baud)
        layout.addStretch(1)
        layout.addWidget(self.label_link)
        layout.addWidget(self.btn_set_log)
        layout.addWidget(self.btn_serial)
        return box

    def _field_title(self, zh, en):
        title = QLabel()
        title.setObjectName('fieldTitle')
        title.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        title.setSizePolicy(QSizePolicy.Minimum, QSizePolicy.Preferred)

        def apply(title=title, zh=zh, en=en):
            text = self._t(zh, en)
            title.setText(text)
            title.setMinimumWidth(title.fontMetrics().boundingRect(text).width() + 8)

        self._lang_hooks.append(apply)
        apply()
        return title

    def _labeled_edit(self, zh, en, placeholder_zh='', placeholder_en='', max_length=64):
        label = QLabel()
        label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        label.setFixedWidth(96)
        self._bind(label, zh, en)
        edit = QLineEdit()
        edit.setMaxLength(max_length)
        if placeholder_zh or placeholder_en:
            self._bind(edit, placeholder_zh, placeholder_en, 'setPlaceholderText')
        return label, edit

    def _grid_pair(self, grid, row, left, right):
        grid.addWidget(left[0], row, 0)
        grid.addWidget(left[1], row, 1)
        if right is not None:
            grid.addWidget(right[0], row, 2)
            grid.addWidget(right[1], row, 3)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)

    def _build_mode_box(self):
        box = QGroupBox()
        self._bind(box, '工作模式', 'Work Mode', 'setTitle')
        layout = QVBoxLayout(box)
        radios = QHBoxLayout()
        radios.setSpacing(10)
        self.radio_ap = self._mode_button('AP 直连', 'AP Direct')
        self.radio_sta = self._mode_button('STA 局域网', 'STA LAN')
        self.radio_uart = self._mode_button('UART 串口', 'UART Serial')
        radios.addWidget(self.radio_ap)
        radios.addWidget(self.radio_sta)
        radios.addWidget(self.radio_uart)
        radios.addStretch(1)
        layout.addLayout(radios)

        domain = self._labeled_edit('ROS域ID', 'ROS Domain ID', '0-232', '0-232', 3)
        self._domain_label = domain[0]
        self.edit_domain = domain[1]
        namespace = self._labeled_edit(
            'ROS命名空间', 'ROS Namespace',
            'robot_1', 'robot_1', 1024)
        self._namespace_label, self.edit_namespace = namespace
        self._bind(self.edit_namespace,
                   'robot_1 或 /robot_1 → /robot_1；支持 /fleet/robot_1；留空或 / → 根命名空间。需要设备固件支持 ros_namespace。',
                   'robot_1 or /robot_1 → /robot_1; nested /fleet/robot_1 allowed; empty or / → root. Requires device firmware support for ros_namespace.',
                   'setToolTip')

        self.stack = QStackedWidget()
        self.stack.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.stack.addWidget(self._build_ap_page())
        self.stack.addWidget(self._build_sta_page())
        self.stack.addWidget(self._build_uart_page())
        layout.addWidget(self.stack)

        write_row = QHBoxLayout()
        write_row.setSpacing(8)
        write_row.setContentsMargins(0, 6, 0, 0)
        note = QLabel()
        note.setWordWrap(True)
        note.setStyleSheet('color:#666666;')
        note.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self._bind(note,
                   '工作模式配置写入设备 NVS，随后重启生效。',
                   'Writes work-mode settings to NVS and reboots to apply.')
        write_row.addWidget(note, 1)
        self.btn_write = self._command_button('下发配置', 'Write Config')
        self.btn_write.setMinimumWidth(110)
        write_row.addWidget(self.btn_write, 0, Qt.AlignRight | Qt.AlignVCenter)
        layout.addLayout(write_row)
        return box

    def _build_camera_box(self):
        box = QGroupBox()
        self._bind(box, '摄像头状态', 'Camera Status', 'setTitle')
        layout = QVBoxLayout(box)
        layout.setSpacing(8)

        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(6)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        fields = (
            ('state', '联网状态', 'Link State'),
            ('sta_ssid', '热点名称', 'SSID'),
            ('current_ip', '当前 IP', 'Current IP'),
            ('version', '固件版本', 'Firmware'),
            ('ros_ip', 'ROS IP', 'ROS IP'),
            ('ros_id', 'ROS 域号', 'ROS Domain'),
            ('ros_port', 'ROS 端口', 'ROS Port'),
            ('ros_namespace', 'ROS命名空间', 'ROS Namespace'),
            ('ros_connect', 'ROS 连接', 'ROS Link'),
            ('cam_quality', '图像质量', 'JPEG Quality'),
        )
        self._camera_value = {}
        for index, (key, zh, en) in enumerate(fields):
            title = self._field_title(zh, en)
            value = self._make_value_label()
            row, col = divmod(index, 2)
            grid.addWidget(title, row, col * 2)
            grid.addWidget(value, row, col * 2 + 1)
            self._camera_value[key] = value
        resolution_title = self._field_title('分辨率', 'Resolution')
        self.label_camera_resolution = self._make_value_label()
        grid.addWidget(resolution_title, 5, 0)
        grid.addWidget(self.label_camera_resolution, 5, 1)
        layout.addLayout(grid)

        write_row = QHBoxLayout()
        write_row.setSpacing(8)
        write_row.setContentsMargins(4, 2, 0, 0)
        write_row.addStretch(1)
        self.btn_camera = self._command_button('查询摄像头', 'Query Camera')
        self.btn_camera.setMinimumWidth(110)
        write_row.addWidget(self.btn_camera, 0, Qt.AlignRight | Qt.AlignVCenter)
        layout.addLayout(write_row)
        return box

    def _mode_button(self, zh, en):
        button = QPushButton()
        button.setObjectName('modeButton')
        button.setCheckable(True)
        button.setAutoExclusive(True)
        button.setCursor(Qt.PointingHandCursor)
        self._bind(button, zh, en)
        return button

    def _page(self):
        page = QWidget()
        grid = QGridLayout(page)
        grid.setContentsMargins(0, 4, 0, 0)
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        return page, grid

    def _build_ap_page(self):
        page, grid = self._page()
        self.edit_ap_ssid = None
        ssid = self._labeled_edit('热点名称', 'AP SSID', '可不填', 'Optional', 32)
        self.edit_ap_ssid = ssid[1]
        password = self._labeled_edit('热点密码', 'AP Password', '至少 8 位，留空为开放', '8+ chars, empty = open', 64)
        self.edit_ap_password = password[1]
        port = self._labeled_edit('监听端口', 'Listen Port', '8888', '8888', 5)
        self.edit_ap_port = port[1]
        ip_edit = self._labeled_edit('SoftAP IP', 'SoftAP IP', '热点网关，默认 192.168.4.1', 'AP gateway, default 192.168.4.1', 15)
        self.edit_ap_ip = ip_edit[1]
        ap_agent = self._labeled_edit('AP Agent IP', 'AP Agent IP', '默认 192.168.149.2，可改', 'Default 192.168.149.2, editable', 15)
        self.edit_ap_agent_ip = ap_agent[1]
        self._grid_pair(grid, 1, ssid, password)
        self._grid_pair(grid, 2, port, ip_edit)
        grid.addWidget(ap_agent[0], 0, 2)
        grid.addWidget(ap_agent[1], 0, 3)
        return page

    def _build_sta_page(self):
        page, grid = self._page()
        ssid = self._labeled_edit('Wi-Fi 名称', 'Wi-Fi SSID', '2.4GHz，最长 32 字节', '2.4GHz, max 32 bytes', 32)
        self.edit_sta_ssid = ssid[1]
        password = self._labeled_edit('Wi-Fi 密码', 'Wi-Fi Password', '无密码请留空', 'Empty if open', 64)
        self.edit_sta_password = password[1]
        agent_ip = self._labeled_edit('Agent IP', 'Agent IP', '自动读取 ens33', 'Read from ens33', 15)
        self.edit_agent_ip = agent_ip[1]
        self.edit_agent_ip.setReadOnly(True)
        agent_port = self._labeled_edit('Agent 端口', 'Agent Port', '8888', '8888', 5)
        self.edit_agent_port = agent_port[1]
        host = self._labeled_edit('主机名', 'Hostname', '可选', 'Optional', 63)
        self.edit_hostname = host[1]
        self._grid_pair(grid, 1, ssid, password)
        self._grid_pair(grid, 2, agent_ip, agent_port)
        grid.addWidget(host[0], 0, 2)
        grid.addWidget(host[1], 0, 3)
        return page

    def _build_uart_page(self):
        page, grid = self._page()
        baud_label = QLabel()
        baud_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        baud_label.setFixedWidth(110)
        self._bind(baud_label, 'micro-ROS 波特率', 'micro-ROS Baud')
        self._uart_baud_label = baud_label
        self.edit_uart_baud = QLineEdit()
        self.edit_uart_baud.setMaxLength(8)
        self.edit_uart_baud.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self._bind(self.edit_uart_baud, '如 115200、460800、921600，也可填其他值',
                   'e.g. 115200, 460800, 921600, or any other value', 'setPlaceholderText')
        return page

    def _command_button(self, zh, en):
        button = QPushButton()
        self._bind(button, zh, en)
        self._cmd_buttons.append(button)
        return button

    def _build_actions(self):
        self.btn_read = self._command_button('读取配置', 'Read Config')
        self.btn_reboot = self._command_button('重启', 'Reboot')
        self.btn_factory = self._command_button('恢复出厂', 'Factory Reset')
        self.btn_factory.setObjectName('dangerButton')
        self.btn_save = QPushButton()
        self._bind(self.btn_save, '保存', 'Save')
        buttons = (
            self.btn_read, self.btn_reboot,
            self.btn_factory, self.btn_save,
        )
        row = QHBoxLayout()
        row.setSpacing(8)
        for button in buttons:
            row.addWidget(button, 1)
        return row

    def _build_status_box(self):
        box = QGroupBox()
        self._bind(box, '设备状态', 'Device Status', 'setTitle')
        layout = QVBoxLayout(box)
        layout.setSpacing(8)
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(6)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        fields = (
            ('mode', '工作模式', 'Mode'),
            ('wifi_connected', 'Wi-Fi', 'Wi-Fi'),
            ('agent_connected', 'Agent', 'Agent'),
            ('ip_address', '本机 IP', 'Device IP'),
            ('agent_ip', 'Agent IP', 'Agent IP'),
            ('agent_port', 'Agent 端口', 'Agent Port'),
            ('ros_domain_id', 'ROS域ID', 'Domain ID'),
            ('ros_namespace', 'ROS命名空间', 'ROS Namespace'),
            ('rssi', '信号', 'RSSI'),
            ('free_heap', '剩余堆', 'Free Heap'),
            ('log_enabled', '日志', 'Log'),
            ('firmware_version', '固件版本', 'Firmware'),
        )
        self._status_value = {}
        for index, (key, zh, en) in enumerate(fields):
            title = self._field_title(zh, en)
            value = self._make_value_label()
            row, col = divmod(index, 2)
            grid.addWidget(title, row, col * 2)
            grid.addWidget(value, row, col * 2 + 1)
            self._status_value[key] = value
        layout.addLayout(grid)
        button_row = QHBoxLayout()
        button_row.setContentsMargins(4, 2, 0, 0)
        button_row.addStretch(1)
        self.btn_status = self._command_button('查询状态', 'Status')
        self.btn_status.setMinimumWidth(110)
        button_row.addWidget(self.btn_status, 0, Qt.AlignRight | Qt.AlignVCenter)
        layout.addLayout(button_row)
        return box

    def _make_value_label(self):
        value = QLabel('--')
        value.setTextInteractionFlags(Qt.TextSelectableByMouse)
        value.setMinimumWidth(148)
        value.setMinimumHeight(26)
        value.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        return value

    def _paint_value(self, label, text, tone='normal'):
        colors = {
            'normal': '#1F1F1F',
            'ok': '#1B7A1B',
            'bad': '#A33B3B',
            'muted': '#8A8A8A',
        }
        label.setText(text)
        label.setStyleSheet(
            'QLabel { color: %s; background: #FFFFFF; border: 1px solid #E2E2E2;'
            ' border-radius: 4px; padding: 2px 8px; }' % colors.get(tone, colors['normal'])
        )

    def _build_log_box(self):
        box = QGroupBox()
        self._bind(box, '日志输出', 'Log Output', 'setTitle')
        layout = QVBoxLayout(box)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setAcceptRichText(False)
        self.log.setMinimumHeight(80)
        self.log.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.log.document().setMaximumBlockCount(400)
        log_font = QFont('Noto Sans Mono CJK SC')
        log_font.setPointSize(9)
        self.log.setFont(log_font)
        self.btn_clear_log = QPushButton(self.log)
        self.btn_clear_log.setObjectName('clearLogButton')
        self.btn_clear_log.setCursor(Qt.PointingHandCursor)
        self.btn_clear_log.setFocusPolicy(Qt.NoFocus)
        self._bind(self.btn_clear_log, '清除', 'Clear')
        self.btn_clear_log.clicked.connect(self.log.clear)
        self.log.installEventFilter(self)
        self.log.viewport().installEventFilter(self)
        self.log.verticalScrollBar().rangeChanged.connect(lambda *_: self._place_clear_log())
        layout.addWidget(self.log)
        return box

    def _sync_mode_page(self, checked):
        if not checked:
            return
        self._refresh_mode_page()

    def _shared_field_widgets(self):
        return (
            self._domain_label, self.edit_domain,
            self._namespace_label, self.edit_namespace,
            self._uart_baud_label, self.edit_uart_baud,
        )

    def _park_shared_fields(self):

        widgets = self._shared_field_widgets()
        for index in range(self.stack.count()):
            grid = self.stack.widget(index).layout()
            for widget in widgets:
                grid.removeWidget(widget)
        for widget in widgets:
            widget.hide()
            widget.setParent(self._field_holder)

    def _refresh_mode_page(self):
        if not hasattr(self, 'stack'):
            return
        if self.radio_sta.isChecked():
            index = 1
        elif self.radio_uart.isChecked():
            index = 2
        else:
            index = 0
        self.stack.setCurrentIndex(index)
        self._place_shared_fields(index)
        if index == 1:
            self._refresh_agent_ip()
        self._apply_window_size()

    def _place_shared_fields(self, index):
        self._park_shared_fields()
        page = self.stack.widget(index)
        grid = page.layout()

        def put(widget, row, col):
            widget.setParent(page)
            widget.show()
            grid.addWidget(widget, row, col)

        if index == 2:
            # UART: Domain | Baud
            put(self._domain_label, 0, 0)
            put(self.edit_domain, 0, 1)
            put(self._uart_baud_label, 0, 2)
            put(self.edit_uart_baud, 0, 3)
            floor = 44
        else:
            # AP / STA: Domain 左侧；波特率控件留在 holder 中隐藏
            put(self._domain_label, 0, 0)
            put(self.edit_domain, 0, 1)
            floor = 112

        # Keep the namespace beside the domain controls in every mode.
        put(self._namespace_label, 3 if index != 2 else 1, 0)
        put(self.edit_namespace, 3 if index != 2 else 1, 1)

        grid.activate()
        page.adjustSize()
        page.updateGeometry()
        hint = max(page.sizeHint().height(), page.minimumSizeHint().height(), floor)
        self.stack.setFixedHeight(hint + 8)
        self.stack.updateGeometry()

    def current_mode(self):
        if self.radio_sta.isChecked():
            return 'STA'
        if self.radio_uart.isChecked():
            return 'UART'
        return 'AP'

    def _set_mode(self, mode):
        mode = str(mode or 'AP').upper()
        if mode == 'STA':
            self.radio_sta.setChecked(True)
        elif mode == 'UART':
            self.radio_uart.setChecked(True)
        else:
            self.radio_ap.setChecked(True)
        self._refresh_mode_page()

    def _fill_from_file(self, values):
        lang = values.get('ASR_LANGUAGE') or os.environ.get('ASR_LANGUAGE') or 'Chinese'
        self.chinese = lang != 'English'
        self.edit_ap_ssid.setText(values['MICROROS_AP_SSID'])
        self.edit_ap_password.setText(values['MICROROS_AP_PASSWORD'])
        self.edit_ap_port.setText(values['MICROROS_AP_PORT'])
        self.edit_ap_ip.setText(values['MICROROS_AP_IP'])
        self.edit_ap_agent_ip.setText(values['MICROROS_AP_AGENT_IP'])
        self.edit_sta_ssid.setText(values['MICROROS_STA_SSID'])
        self.edit_sta_password.setText(values['MICROROS_STA_PASSWORD'])
        self.edit_agent_ip.setText(values['MICROROS_AGENT_IP'])
        self.edit_agent_port.setText(values['MICROROS_AGENT_PORT'])
        self.edit_hostname.setText(values['MICROROS_HOSTNAME'])
        self.edit_domain.setText(values['ROS_DOMAIN_ID'])
        namespace = values.get('ROS_NAMESPACE', '')
        try:
            namespace = normalize_ros_namespace(namespace)
        except ValueError:
            pass  # Keep invalid saved input visible so validation can explain it.
        self.edit_namespace.setText(namespace)
        self.edit_uart_baud.setText(values.get('MICROROS_UART_BAUDRATE') or '115200')
        link_baud = values.get('MICROROS_LINK_BAUDRATE', '115200')
        link_index = self.combo_link_baud.findText(str(link_baud))
        if link_index >= 0:
            self.combo_link_baud.setCurrentIndex(link_index)
        self._log_enabled = str(values['MICROROS_LOG_ENABLED']).lower() in ('1', 'true', 'yes', 'on')
        self._set_mode(values['MICROROS_MODE'])
        self._refresh_agent_ip()

    def _refresh_ports(self):
        ports = find_ch341_ports()
        current = self.combo_port.currentText()
        self.combo_port.blockSignals(True)
        self.combo_port.clear()
        self.combo_port.addItems(ports)
        if current in ports:
            self.combo_port.setCurrentIndex(ports.index(current))
        self.combo_port.blockSignals(False)
        return ports

    def _set_connected(self, connected, port=''):
        self.connected = connected
        if connected:
            self._opened_port = port
        else:
            self._opened_port = ''
            self._waiting = False
            self._clear_pending_writes()
            self._timer.stop()
        for button in self._cmd_buttons:
            button.setEnabled(connected)
        self.combo_port.setEnabled(not connected)
        self.combo_link_baud.setEnabled(not connected)
        self.apply_language()

    def _render_link(self):
        if self.connected:
            self.label_link.setText(self._t('已连接', 'Connected'))
            self.label_link.setStyleSheet('color:#1B7A1B; font-weight:bold;')
            self.btn_serial.setText(self._t('关闭串口', 'Close'))
            self.btn_serial.setStyleSheet(
                'QPushButton { background-color: #FFA500; color: black; border-radius: 6px; padding: 6px 10px; }'
                'QPushButton:pressed { background-color: #FFA500; color: black; border: 2px solid #C47E00; }')
        else:
            self.label_link.setText(self._t('未连接', 'Disconnected'))
            self.label_link.setStyleSheet('color:#A33; font-weight:bold;')
            self.btn_serial.setText(self._t('打开串口', 'Open'))
            self.btn_serial.setStyleSheet(
                'QPushButton { background-color: #A2A2A2; color: black; border-radius: 6px; padding: 6px 10px; }'
                'QPushButton:pressed { background-color: #FFA500; color: black; border-radius: 6px; padding: 6px 10px; }')

    def _render_log_button(self):
        if self._log_enabled:
            self.btn_set_log.setText(self._t('关闭日志', 'Close Log'))
            self.btn_set_log.setStyleSheet(
                'QPushButton { background-color: #FFA500; color: black; border-radius: 6px; padding: 6px 10px; }'
                'QPushButton:pressed { background-color: #FFA500; color: black; border: 2px solid #C47E00; }')
        else:
            self.btn_set_log.setText(self._t('打开日志', 'Open Log'))
            self.btn_set_log.setStyleSheet(
                'QPushButton { background-color: #A2A2A2; color: black; border-radius: 6px; padding: 6px 10px; }'
                'QPushButton:pressed { background-color: #FFA500; color: black; border-radius: 6px; padding: 6px 10px; }')

    def _rollback_log(self):
        if self._log_rollback is None:
            return
        self._log_enabled = self._log_rollback
        self._log_rollback = None
        self._render_log_button()

    def _hint(self, zh, en, error=False):
        self._hint_pair = (zh, en)
        self._hint_error = error
        self._render_hint()

    def _render_hint(self):
        zh, en = self._hint_pair
        text = self._t(zh, en) if zh or en else ''
        self.label_hint.setText(text)
        self.label_hint.setVisible(bool(text))
        self.label_hint.setStyleSheet('color:#A33;' if self._hint_error else 'color:#1B7A1B;')

    def eventFilter(self, obj, event):
        if hasattr(self, 'log') and event.type() == QEvent.Resize and obj in (self.log, self.log.viewport()):
            self._place_clear_log()
        return super(MainWindow, self).eventFilter(obj, event)

    def _place_clear_log(self):
        btn = self.btn_clear_log
        geo = self.log.viewport().geometry()
        btn.adjustSize()
        margin = 4
        x = geo.x() + geo.width() - btn.width() - margin
        y = geo.y() + geo.height() - btn.height() - margin
        btn.move(max(geo.x() + margin, x), max(geo.y() + margin, y))
        btn.raise_()

    def _log(self, text):
        stamp = time.strftime('%H:%M:%S')
        cursor = self.log.textCursor()
        cursor.movePosition(QTextCursor.End)
        self.log.setTextCursor(cursor)
        self.log.insertPlainText('[%s] %s\n' % (stamp, text))
        self.log.ensureCursorVisible()

    def _warn(self, key):
        QMessageBox.warning(self, self._local('prompt'), self._local(key))

    def _on_serial_clicked(self):
        if self.connected:
            self._close_serial()
            self._hint('串口已关闭', 'Serial port closed')
            return
        ports = self._refresh_ports()
        if not ports:
            self._warn('no_port')
            self._log(self._local('no_port'))
            return
        port = self.combo_port.currentText() or ports[0]
        baud_text = self.combo_link_baud.currentText().strip()
        if baud_text not in LINK_BAUDRATES:
            baud_text = '115200'
        if len(ports) > 1:
            self._log(self._t('检索到 %d 个串口，打开 %s @ %s', 'Found %d ports, opening %s @ %s') % (len(ports), port, baud_text))
        else:
            self._log(self._t('检索到 %s @ %s', 'Found %s @ %s') % (port, baud_text))
        self._open_port(port, int(baud_text))

    def _open_port(self, port, baudrate, quiet=False):
        try:
            fd = open_serial_fd(port, baudrate)
        except OSError as exc:
            if not quiet:
                QMessageBox.warning(
                    self, self._local('serial'),
                    self._t('无法打开串口：', 'Cannot open serial port: ') + str(exc))
            return False
        reader = SerialReader(fd)
        reader.text_frame.connect(self._on_frame)
        reader.failed.connect(self._on_serial_failed)
        reader.start()
        self.reader = reader
        self._opened_baud = int(baudrate)
        self._reconnecting = False
        self._reconnect_timer.stop()
        real = os.path.realpath(port)
        if not quiet and real != port:
            self._log('%s -> %s' % (port, real))
        self._set_connected(True, port)
        if not quiet:
            self._hint('串口已打开，可以发送指令', 'Serial port is open. Commands can be sent.')
        return True

    def _stop_reader(self):
        reader = self.reader
        self.reader = None
        if reader is None:
            return
        try:
            reader.text_frame.disconnect(self._on_frame)
            reader.failed.disconnect(self._on_serial_failed)
        except TypeError:
            pass
        reader.stop()

    def _close_serial(self):
        self._reconnecting = False
        self._reconnect_timer.stop()
        self._stop_reader()
        self._set_connected(False)

    def _begin_reconnect_wait(self):
        port = self._opened_port
        baud = self._opened_baud
        self._stop_reader()
        self._opened_port = port
        self._opened_baud = baud
        self.connected = True
        self._reconnecting = True
        if not self._reconnect_timer.isActive():
            self._reconnect_timer.start()

    def _try_reopen(self):
        if not self._reconnecting:
            self._reconnect_timer.stop()
            return
        ports = find_ch341_ports()
        target = self._opened_port
        if target and (target in ports or os.path.exists(target)):
            port = target
        elif ports:
            port = ports[0]
        else:
            return
        self._open_port(port, self._opened_baud, quiet=True)

    def _on_serial_failed(self, message):
        if not self.connected and not self._reconnecting:
            return
        self._begin_reconnect_wait()

    def _send(self, command, params=None, timeout=3.0, wait=True):
        if self._reconnecting or (self.connected and self.reader is None):
            return False
        if not self.connected or self.reader is None:
            self._warn('not_conn')
            return False
        if wait and self._waiting:
            self._warn('busy')
            return False
        body = {'command': command}
        if params is not None:
            body['params'] = params
        raw = json.dumps(body, ensure_ascii=False)
        try:
            # Clear stale boot/log bytes before each request.
            if wait:
                self.reader.flush_input()
            self.reader.write_bytes((raw + '\n').encode('utf-8'))
        except OSError:
            self._begin_reconnect_wait()
            return False
        self._log(self._t('发送', 'Send') + ' ' + raw)
        if not wait:
            if command not in ('reboot', 'factory_reset'):
                self._hint('已发送', 'Command sent')
            return True
        self._wait_command = command
        self._waiting = True
        self._timer.start(int(timeout * 1000))
        for button in self._cmd_buttons:
            button.setEnabled(False)
        self._hint('', '')
        return True

    def _on_timeout(self):
        if not self._waiting:
            return
        command = self._wait_command
        self._waiting = False
        self._clear_pending_writes()
        if self.connected:
            for button in self._cmd_buttons:
                button.setEnabled(True)
        self._log(self._t('超时', 'Timeout') + ' ' + command)
        if command == 'set_log':
            self._rollback_log()
        self._hint('设备应答超时', 'Device response timeout', error=True)
        self._warn('timeout')

    def _on_frame(self, text):
        text = text.strip()
        if not text:
            return
        obj = _loads_response(text)
        if obj is None:
            self._log(self._t('设备', 'Device') + ' ' + text)
            return
        dumped = json.dumps(obj, ensure_ascii=False)
        if not self._waiting:
            self._log(self._t('接收', 'Recv') + ' ' + dumped)
            return
        command = self._wait_command
        self._waiting = False
        self._timer.stop()
        if self.connected:
            for button in self._cmd_buttons:
                button.setEnabled(True)
        self._log(self._t('接收', 'Recv') + ' ' + dumped)
        self._handle_response(command, obj)

    def _handle_response(self, command, obj):
        try:
            code = int(obj.get('code'))
        except (TypeError, ValueError):
            code = -1
        msg = str(obj.get('msg', ''))
        data = obj.get('data')
        # connecting 只表示局域网配置已收下，按成功显示，不提示「正在连接」。
        if msg == 'connecting':
            msg = 'ok'
        pair = RESULT_TEXT.get(msg)
        if pair:
            text_zh, text_en = pair
        else:
            text_zh = text_en = msg
        if code == 0:
            self._hint('%s (%s)' % (text_zh, msg), '%s (%s)' % (text_en, msg))
        else:
            self._clear_pending_writes()
            self._hint('错误 %s：%s' % (code, text_zh), 'Error %s: %s' % (code, text_en), error=True)
            QMessageBox.warning(self, self._local('prompt'), '%s  %s' % (code, self._t(text_zh, text_en)))
        if command == 'set_log' and code != 0:
            self._rollback_log()
        if command == 'get_status' and code == 0 and isinstance(data, dict):
            self._show_status(data)
        elif command == 'get_camera' and code == 0 and isinstance(data, dict):
            self._show_camera(data)
        elif command == 'get_config' and code == 0 and isinstance(data, dict):
            self._apply_device_config(data)
            self._write_typerc(silent=True)
        elif command == 'set_config' and code == 0:
            self._write_typerc(silent=True)
            if self._pending_writes:
                if not self._send_next_pending():
                    self._clear_pending_writes()
                return
            QMessageBox.information(self, self._local('prompt'), self._local('written'))
        elif command == 'set_log' and code == 0:
            self._log_rollback = None
            self._render_log_button()
            self._write_typerc(silent=True)

    def _show_status(self, data, sync_log=True):
        self._status_data = data
        # Only get_status should drive the Set Log toggle; get_config must not.
        if sync_log and 'log_enabled' in data:
            self._log_enabled = bool(data.get('log_enabled'))
            self._log_rollback = None
            self._render_log_button()
        self._render_status()

    def _render_status(self):
        data = self._status_data or {}

        def text_of(key, formatter):
            if not data or key not in data or data.get(key) is None:
                return '--'
            return formatter(data.get(key))

        def plain(value):
            return str(value)

        def linked(value):
            if value is True:
                return self._t('已连接', 'Connected')
            if value is False:
                return self._t('未连接', 'Disconnected')
            return '--'

        def switched(value):
            if value is True:
                return self._t('开启', 'On')
            if value is False:
                return self._t('关闭', 'Off')
            return '--'

        def mode_text(value):
            names = {
                'AP': self._t('直连', 'Direct'),
                'STA': self._t('局域网', 'LAN'),
                'UART': self._t('串口', 'Serial'),
            }
            mode = str(value).upper()
            extra = names.get(mode)
            return '%s / %s' % (mode, extra) if extra else mode

        def heap_text(value):
            try:
                size = int(value)
            except (TypeError, ValueError):
                return str(value)
            return '%d (%.1f KB)' % (size, size / 1024.0)

        def rssi_text(value):
            return '%s dBm' % value

        def namespace_text(value):
            try:
                text = normalize_ros_namespace(value)
            except ValueError:
                text = str(value).strip()
            # "" = 默认不加命名空间，界面保持空白
            return text

        mapping = (
            ('mode', mode_text),
            ('wifi_connected', linked),
            ('agent_connected', linked),
            ('ip_address', plain),
            ('agent_ip', plain),
            ('agent_port', plain),
            ('ros_domain_id', plain),
            ('ros_namespace', namespace_text),
            ('rssi', rssi_text),
            ('free_heap', heap_text),
            ('log_enabled', switched),
            ('firmware_version', plain),
        )
        for key, formatter in mapping:
            text = text_of(key, formatter)
            raw = data.get(key) if data else None
            tone = 'muted' if text == '--' else 'normal'
            if key in ('wifi_connected', 'agent_connected'):
                if raw is True:
                    tone = 'ok'
                elif raw is False:
                    tone = 'bad'
            elif key == 'log_enabled':
                if raw is True:
                    tone = 'ok'
                elif raw is False:
                    tone = 'muted'
            self._paint_value(self._status_value[key], text, tone)

    def _show_camera(self, data):
        self._camera_data = data
        self._render_camera()

    def _render_camera(self):
        data = self._camera_data or {}

        def raw_of(key):
            if not data or key not in data or data.get(key) is None:
                return None
            return data.get(key)

        def as_int(value):
            try:
                return int(value)
            except (TypeError, ValueError):
                return None

        state = as_int(raw_of('state'))
        if raw_of('state') is None:
            state_text, state_tone = '--', 'muted'
        elif state == 255:
            state_text, state_tone = self._t('读不到', 'Unreadable'), 'muted'
        elif state is None:
            state_text, state_tone = str(raw_of('state')), 'normal'
        else:
            state_text, state_tone = str(state), 'normal'

        ssid = raw_of('sta_ssid')
        if ssid is None:
            ssid_text, ssid_tone = '--', 'muted'
        elif str(ssid) == '':
            ssid_text, ssid_tone = self._t('读不到', 'Unreadable'), 'muted'
        else:
            ssid_text, ssid_tone = str(ssid), 'normal'

        ros_id = as_int(raw_of('ros_id'))
        if raw_of('ros_id') is None:
            ros_id_text, ros_id_tone = '--', 'muted'
        elif ros_id == -1:
            ros_id_text, ros_id_tone = self._t('读不到', 'Unreadable'), 'muted'
        elif ros_id is None:
            ros_id_text, ros_id_tone = str(raw_of('ros_id')), 'normal'
        else:
            ros_id_text, ros_id_tone = str(ros_id), 'normal'

        link = as_int(raw_of('ros_connect'))
        if raw_of('ros_connect') is None:
            link_text, link_tone = '--', 'muted'
        elif link == 1:
            link_text, link_tone = self._t('已连接', 'Connected'), 'ok'
        elif link == 0:
            link_text, link_tone = self._t('未连接', 'Disconnected'), 'bad'
        elif link is None:
            link_text, link_tone = str(raw_of('ros_connect')), 'normal'
        else:
            link_text, link_tone = str(link), 'normal'

        def plain(key):
            value = raw_of(key)
            if value is None or value == '':
                return '--', 'muted'
            return str(value), 'normal'

        if raw_of('ros_namespace') is None:
            ns_text, ns_tone = '--', 'muted'
        else:
            try:
                ns_text = normalize_ros_namespace(raw_of('ros_namespace'))
            except ValueError:
                ns_text = str(raw_of('ros_namespace')).strip()
            # "" = 默认不加命名空间，界面保持空白
            ns_tone = 'muted' if ns_text == '' else 'normal'

        mapping = (
            ('state', state_text, state_tone),
            ('sta_ssid', ssid_text, ssid_tone),
            ('current_ip',) + plain('current_ip'),
            ('version',) + plain('version'),
            ('ros_ip',) + plain('ros_ip'),
            ('ros_id', ros_id_text, ros_id_tone),
            ('ros_port',) + plain('ros_port'),
            ('ros_namespace', ns_text, ns_tone),
            ('ros_connect', link_text, link_tone),
            ('cam_quality',) + plain('cam_quality'),
        )
        for key, text, tone in mapping:
            self._paint_value(self._camera_value[key], text, tone)
        self._paint_value(
            self.label_camera_resolution,
            '%d×%d' % (CAMERA_WIDTH, CAMERA_HEIGHT),
            'normal',
        )

    def _apply_device_config(self, data):
        mode = str(data.get('mode', '')).upper()
        if 'ros_domain_id' in data:
            self.edit_domain.setText(str(data.get('ros_domain_id')))
        if isinstance(data.get('ros_namespace'), str):
            namespace = data['ros_namespace']
            try:
                namespace = normalize_ros_namespace(namespace)
            except ValueError:
                pass
            self.edit_namespace.setText(namespace)
        if mode == 'AP':
            self.edit_ap_ssid.setText(str(data.get('ssid', '')))
            self.edit_ap_password.setText(str(data.get('password', '')))
            if 'port' in data:
                self.edit_ap_port.setText(str(data.get('port')))
            if data.get('ip_address'):
                self.edit_ap_ip.setText(str(data.get('ip_address')))
            if data.get('ap_agent_ip'):
                self.edit_ap_agent_ip.setText(str(data.get('ap_agent_ip')))
            elif data.get('agent_ip'):
                self.edit_ap_agent_ip.setText(str(data.get('agent_ip')))
        elif mode == 'STA':
            self.edit_sta_ssid.setText(str(data.get('ssid', '')))
            self.edit_sta_password.setText(str(data.get('password', '')))
            self._refresh_agent_ip()
            if 'agent_port' in data:
                self.edit_agent_port.setText(str(data.get('agent_port')))
            if 'hostname' in data:
                self.edit_hostname.setText(str(data.get('hostname', '')))
        elif mode == 'UART':
            self.edit_uart_baud.setText(str(data.get('baudrate', '115200')))
        if mode in ('AP', 'STA', 'UART'):
            self._set_mode(mode)
        merged = dict(self._status_data or {})
        for key in ('mode', 'ip_address', 'agent_ip', 'ros_domain_id', 'ros_namespace'):
            if data.get(key) is not None:
                merged[key] = data.get(key)
        if data.get('agent_port') is not None:
            merged['agent_port'] = data.get('agent_port')
        elif mode == 'AP' and data.get('port') is not None:
            merged['agent_port'] = data.get('port')
        self._show_status(merged, sync_log=False)

    def _refresh_agent_ip(self):
        if not hasattr(self, 'edit_agent_ip'):
            return ''
        ip = _ens33_ipv4()
        self.edit_agent_ip.setText(ip)
        return ip

    def _validate(self, strict_mode=None):
        self._refresh_agent_ip()
        if _parse_int(self.edit_domain.text(), 0, 232) is None:
            return 'domain'
        try:
            normalize_ros_namespace(self.edit_namespace.text())
        except ValueError:
            return 'namespace'
        if _parse_int(self.edit_ap_port.text(), 1, 65535) is None:
            return 'ap_port'
        if _parse_int(self.edit_agent_port.text(), 1, 65535) is None:
            return 'sta_port'
        ap_ip = self.edit_ap_ip.text().strip()
        if ap_ip and not _valid_ipv4(ap_ip):
            return 'ap_ip'
        if strict_mode == 'AP' and not ap_ip:
            return 'ap_ip'
        ap_agent_ip = self.edit_ap_agent_ip.text().strip()
        if ap_agent_ip and not _valid_ipv4(ap_agent_ip):
            return 'ap_agent_ip'
        if strict_mode == 'AP' and not ap_agent_ip:
            return 'ap_agent_ip_need'
        agent_ip = self.edit_agent_ip.text().strip()
        if agent_ip and not _valid_ipv4(agent_ip):
            return 'agent_ip'
        for edit in (self.edit_ap_ssid, self.edit_sta_ssid):
            if len(edit.text().strip().encode('utf-8')) > 32:
                return 'ssid_len'
        for edit in (self.edit_ap_password, self.edit_sta_password):
            if len(edit.text().encode('utf-8')) > 64:
                return 'pwd_len'
        ap_password = self.edit_ap_password.text()
        if ap_password and len(ap_password) < 8 and (strict_mode in (None, 'AP')):
            return 'ap_pwd'
        if len(self.edit_hostname.text().strip()) > 63:
            return 'host_len'
        if _parse_int(self.edit_uart_baud.text(), 1, 10000000) is None:
            return 'baud'
        if strict_mode == 'STA':
            if not self.edit_sta_ssid.text().strip():
                return 'ssid_need'
            if not agent_ip:
                return 'agent_ip_need'
        return None

    def build_set_config(self):
        mode = self.current_mode()
        error = self._validate(mode)
        if error:
            return None, error
        domain = _parse_int(self.edit_domain.text(), 0, 232)
        namespace = normalize_ros_namespace(self.edit_namespace.text())
        if mode == 'AP':
            params = {
                'mode': 'AP',
                'password': self.edit_ap_password.text(),
                'port': _parse_int(self.edit_ap_port.text(), 1, 65535),
                'ros_domain_id': domain,
                'ros_namespace': namespace,
                'ip_address': self.edit_ap_ip.text().strip(),
                'ap_agent_ip': self.edit_ap_agent_ip.text().strip(),
            }
            ssid = self.edit_ap_ssid.text().strip()
            if ssid:
                params['ssid'] = ssid
            return params, None
        if mode == 'STA':
            params = {
                'mode': 'STA',
                'ssid': self.edit_sta_ssid.text().strip(),
                'password': self.edit_sta_password.text(),
                'agent_ip': self.edit_agent_ip.text().strip(),
                'agent_port': _parse_int(self.edit_agent_port.text(), 1, 65535),
                'ros_domain_id': domain,
                'ros_namespace': namespace,
            }
            hostname = self.edit_hostname.text().strip()
            if hostname:
                params['hostname'] = hostname
            return params, None
        return {
            'mode': 'UART',
            'baudrate': _parse_int(self.edit_uart_baud.text(), 1, 10000000),
            'ros_domain_id': domain,
            'ros_namespace': namespace,
        }, None

    def collect_state(self):
        self._refresh_agent_ip()
        return {
            'MICROROS_MODE': self.current_mode(),
            'MICROROS_AP_SSID': self.edit_ap_ssid.text().strip(),
            'MICROROS_AP_PASSWORD': self.edit_ap_password.text(),
            'MICROROS_AP_PORT': self.edit_ap_port.text().strip(),
            'MICROROS_AP_IP': self.edit_ap_ip.text().strip(),
            'MICROROS_AP_AGENT_IP': self.edit_ap_agent_ip.text().strip(),
            'MICROROS_STA_SSID': self.edit_sta_ssid.text().strip(),
            'MICROROS_STA_PASSWORD': self.edit_sta_password.text(),
            'MICROROS_AGENT_IP': self.edit_agent_ip.text().strip(),
            'MICROROS_AGENT_PORT': self.edit_agent_port.text().strip(),
            'MICROROS_HOSTNAME': self.edit_hostname.text().strip(),
            'MICROROS_UART_BAUDRATE': self.edit_uart_baud.text().strip(),
            'MICROROS_LINK_BAUDRATE': self.combo_link_baud.currentText().strip(),
            'MICROROS_LOG_ENABLED': 'true' if self._log_enabled else 'false',
            'MICROROS_CAMERA_WIDTH': str(CAMERA_WIDTH),
            'MICROROS_CAMERA_HEIGHT': str(CAMERA_HEIGHT),
            'ROS_DOMAIN_ID': self.edit_domain.text().strip(),
            'ROS_NAMESPACE': normalize_ros_namespace(self.edit_namespace.text()),
        }

    def _write_typerc(self, silent=False):
        error = self._validate(None)
        if error:
            if not silent:
                self._warn(error)
            return False
        try:
            save_typerc(self.typerc_path, self.collect_state())
        except OSError as exc:
            if not silent:
                QMessageBox.warning(self, self._local('prompt'), self._local('save_fail') + '\n' + str(exc))
            return False
        return True

    def _on_save(self):
        if self._write_typerc():
            self._hint('保存成功', 'Save Success')
            self._log(self._t('已写入 ', 'Wrote ') + self.typerc_path)

    def _clear_pending_writes(self):
        self._pending_writes = []

    def _send_next_pending(self):
        if not self._pending_writes:
            return False
        params, timeout = self._pending_writes.pop(0)
        return self._send('set_config', params, timeout)

    def _on_write_config(self):
        mode_params, error = self.build_set_config()
        if error:
            self._warn(error)
            return
        if not self._write_typerc():
            return
        self._clear_pending_writes()
        timeout = 30.0 if mode_params['mode'] == 'STA' else 3.0
        self._send('set_config', mode_params, timeout)

    def _on_set_log(self):
        if not self.connected or self.reader is None:
            self._warn('not_conn')
            return
        error = self._validate(None)
        if error:
            self._warn(error)
            return
        self._log_rollback = self._log_enabled
        self._log_enabled = not self._log_enabled
        self._render_log_button()
        if self._waiting:
            self._rollback_log()
            self._warn('busy')
            return
        if not self._send('set_log', {'enable': self._log_enabled}, wait=False):
            self._rollback_log()
            return
        self._log_rollback = None
        self._write_typerc(silent=True)

    def _on_reboot(self):
        self._send('reboot', wait=False)

    def _restore_typerc_defaults(self):
        values = {name: DEFAULTS[name] for name in SAVE_KEYS}
        save_typerc(self.typerc_path, values)
        language = 'English' if not self.chinese else 'Chinese'
        loaded = dict(DEFAULTS)
        loaded.update(values)
        loaded['ASR_LANGUAGE'] = language
        self._fill_from_file(loaded)
        self._render_log_button()

    def _on_factory_reset(self):
        answer = QMessageBox.question(
            self, self._local('prompt'), self._local('factory_ask'),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        try:
            self._restore_typerc_defaults()
        except OSError as exc:
            QMessageBox.warning(self, self._local('prompt'), self._local('save_fail') + '\n' + str(exc))
            return
        self._log(self._t('已将 .typerc 恢复为默认', 'Restored .typerc to defaults'))
        self._send('factory_reset', wait=False)

    def closeEvent(self, event):
        if getattr(self, '_force_close', False):
            self._close_serial()
            event.accept()
            return
        answer = QMessageBox.question(
            self, self._local('prompt'), self._local('quit'),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes:
            self._close_serial()
            event.accept()
        else:
            event.ignore()


def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    font = QFont('Noto Sans CJK SC')
    font.setPointSize(10)
    app.setFont(font)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
