#!/usr/bin/env python3
# coding=utf8

import atexit
import ctypes
import ctypes.util
import os
import select
import signal
import termios
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

LIN_VEL = 0.2
ANG_VEL = 0.5
POLL_DT = 0.02

HELP = """
Control Your Robot!
---------------------------
        w
   a    s    d
Release key to stop · CTRL-C to quit
"""

_KEYSYMS = {
    'w': 0x0077,
    'a': 0x0061,
    's': 0x0073,
    'd': 0x0064,
}


class X11Keyboard:
    """Poll pressed keys via XQueryKeymap (true press/release, no delay)."""

    def __init__(self):
        lib = ctypes.util.find_library('X11')
        if not lib:
            raise RuntimeError('libX11 not found')
        self._x11 = ctypes.CDLL(lib)
        self._x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self._x11.XOpenDisplay.restype = ctypes.c_void_p
        self._x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self._x11.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self._x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self._x11.XKeysymToKeycode.restype = ctypes.c_ubyte

        display = os.environ.get('DISPLAY', ':0').encode('utf-8')
        self._dpy = self._x11.XOpenDisplay(display)
        if not self._dpy:
            raise RuntimeError(
                '无法连接 X 显示 %s，请确认在桌面终端运行，且 DISPLAY 已设置'
                % os.environ.get('DISPLAY', ':0')
            )

        self._codes = {}
        for name, keysym in _KEYSYMS.items():
            code = int(self._x11.XKeysymToKeycode(self._dpy, keysym))
            if code:
                self._codes[name] = code

    def pressed(self):
        keymap = (ctypes.c_char * 32)()
        self._x11.XQueryKeymap(self._dpy, keymap)
        raw = bytes(keymap)
        down = set()
        for name, code in self._codes.items():
            if raw[code // 8] & (1 << (code % 8)):
                down.add(name)
        return down

    def close(self):
        if self._dpy:
            self._x11.XCloseDisplay(self._dpy)
            self._dpy = None


class TtyMute:
    """Disable echo on the controlling tty and discard typed bytes."""

    def __init__(self):
        self._fd = None
        self._old = None
        try:
            self._fd = os.open('/dev/tty', os.O_RDWR | os.O_NONBLOCK)
            self._old = termios.tcgetattr(self._fd)
            new = list(self._old)
            new[3] = new[3] & ~(termios.ECHO | termios.ECHOE | termios.ECHOK | termios.ECHONL | termios.ICANON)
            termios.tcsetattr(self._fd, termios.TCSANOW, new)
            atexit.register(self.restore)
        except OSError:
            self._fd = None
            self._old = None

    def drain(self):
        if self._fd is None:
            return
        try:
            while True:
                r, _, _ = select.select([self._fd], [], [], 0)
                if not r:
                    break
                if not os.read(self._fd, 1024):
                    break
        except OSError:
            pass

    def restore(self):
        if self._fd is None:
            return
        if self._old is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSANOW, self._old)
            except OSError:
                pass
        try:
            os.close(self._fd)
        except OSError:
            pass
        self._fd = None
        self._old = None


class TeleopKeyControl(Node):
    def __init__(self):
        super().__init__('teleop_key_control')
        # Quiet node: no startup banner on the launch console.
        self.get_logger().set_level(rclpy.logging.LoggingSeverity.WARN)
        self.pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self._last = None

    def publish_cmd(self, vx, wz):
        cmd = (float(vx), float(wz))
        if cmd == self._last:
            return
        self._last = cmd
        twist = Twist()
        twist.linear.x = cmd[0]
        twist.angular.z = cmd[1]
        self.pub.publish(twist)

    def cmd_from_keys(self, keys):
        vx = wz = 0.0
        if 'w' in keys:
            vx += LIN_VEL
        if 's' in keys:
            vx -= LIN_VEL
        if 'a' in keys:
            wz += ANG_VEL
        if 'd' in keys:
            wz -= ANG_VEL
        return vx, wz


def _print_tty(text):
    """Write to the real terminal, bypassing launch's [node] stdout prefix."""
    try:
        fd = os.open('/dev/tty', os.O_WRONLY)
        try:
            os.write(fd, text.encode('utf-8'))
        finally:
            os.close(fd)
    except OSError:
        pass


def main():
    rclpy.init()
    node = TeleopKeyControl()
    kb = X11Keyboard()
    _print_tty(HELP)
    tty = TtyMute()
    running = True

    def _stop(*_args):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        while running and rclpy.ok():
            tty.drain()
            keys = kb.pressed()
            node.publish_cmd(*node.cmd_from_keys(keys))
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(POLL_DT)
    finally:
        node.publish_cmd(0.0, 0.0)
        tty.restore()
        kb.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
