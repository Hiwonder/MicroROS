#!/usr/bin/env python3
# coding=utf8

import os
import sys
import threading

import pygame as pg
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from ros_robot_controller_msgs.msg import (
    BuzzerControl,
    BuzzerState,
    PWMServoState,
    SetPWMServoState,
)

AXES_MAP = ('0', '1', '2', '3', 'hat_x', 'hat_y')

# [0]=SHANWAN Android Gamepad (old), [1]=USB WirelessGamepad (new)
BUTTONS = [
    ('cross', 'circle', '', 'square', 'triangle', '', 'l1',
     'R1', 'L2', 'R2', 'select', 'start', 'mode', 'lc', 'rc'),
    ('triangle', 'circle', 'cross', 'square', 'l1', 'r1', 'l2', 'r2',
     'select', 'start', 'lc', 'rc', 'mode', '', ''),
]

# 与 software/pwm_servo_control/servo.yaml 对齐
SERVO_CFG = {
    1: {'min': 900, 'max': 2100, 'init': 1200},  # 臂抬
    2: {'min': 900, 'max': 2500, 'init': 1500},  # 夹爪
}
SERVO_STEP = 20
SERVO_DURATION = 0.02


def val_map(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min


class JoystickController(Node):
    def __init__(self, name='joystick_control'):
        super().__init__(name)
        os.environ['SDL_VIDEODRIVER'] = 'dummy'
        pg.display.init()

        self.min_value = 0.1
        self.declare_parameter('max_linear', 0.7)
        self.declare_parameter('max_angular', 3.0)

        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.get_logger().info(
            'joystick_control PS2 max_linear=%.2f max_angular=%.2f'
            % (self.max_linear, self.max_angular)
        )

        self.buzzer_pub = self.create_publisher(BuzzerState, 'ros_robot_controller/set_buzzer', 1)
        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.servo_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 1)

        self.servo_pos = {sid: cfg['init'] for sid, cfg in SERVO_CFG.items()}
        self.servo_held = {'l1': False, 'l2': False, 'r1': False, 'r2': False}

        self.js = None
        self.BUTTONS = BUTTONS[1]
        self.last_axes = dict(zip(AXES_MAP, [0.0] * len(AXES_MAP)))
        self.last_buttons = [0] * len(self.BUTTONS)
        self.lock = threading.Lock()

        self.create_timer(0.01, self.update_buttons)
        threading.Thread(target=self.connect, daemon=True).start()

    def connect(self):
        while True:
            if os.path.exists('/dev/input/js0'):
                with self.lock:
                    if self.js is None:
                        pg.joystick.init()
                        try:
                            self.js = pg.joystick.Joystick(0)
                            self.js.init()
                            # 新手柄: /dev/input/by-id/usb-2563_USB_WirelessGamepad-event-joystick
                            if os.path.exists(
                                    '/dev/input/by-id/usb-2563_USB_WirelessGamepad-event-joystick'):
                                self.BUTTONS = BUTTONS[1]  # new: USB WirelessGamepad
                            else:
                                self.BUTTONS = BUTTONS[0]  # old: SHANWAN Android Gamepad
                            self.last_buttons = [0] * len(self.BUTTONS)
                        except Exception as e:
                            self.get_logger().error(str(e))
                            self.js = None
            else:
                with self.lock:
                    if self.js is not None:
                        self.get_logger().warn('PS2 disconnected')
                        self.js.quit()
                        self.js = None
            pg.time.delay(200)

    def axes_callback(self, axes):
        twist = Twist()
        for k in ('0', '1', '2', '3'):
            if abs(axes[k]) < self.min_value:
                axes[k] = 0.0

        # MicroROS_Differential
        twist.linear.x = val_map(axes['1'], 1, -1, -self.max_linear, self.max_linear)
        twist.angular.z = val_map(axes['2'], 1, -1, -self.max_angular, self.max_angular)

        if axes['hat_x'] == 1:
            twist.linear.x = self.max_linear
        elif axes['hat_x'] == -1:
            twist.linear.x = -self.max_linear

        if axes['hat_y'] == 1:
            twist.angular.z = -self.max_angular
        elif axes['hat_y'] == -1:
            twist.angular.z = self.max_angular

        self.mecanum_pub.publish(twist)

    def handle_button_event(self, button_state, pressed):
        if button_state < 0 or button_state >= len(self.BUTTONS):
            return
        name = self.BUTTONS[button_state]
        if not name:
            return
        callback = '%s_callback' % name.lower()
        if hasattr(self, callback):
            try:
                getattr(self, callback)(pressed)
            except Exception as e:
                self.get_logger().error(str(e))

    def _set_servo(self, sid, position):
        cfg = SERVO_CFG[sid]
        position = max(cfg['min'], min(cfg['max'], int(position)))
        if position == self.servo_pos[sid]:
            return
        self.servo_pos[sid] = position
        state = PWMServoState()
        state.id = [sid]
        state.position = [position]
        msg = SetPWMServoState()
        msg.state = [state]
        msg.duration = SERVO_DURATION
        self.servo_pub.publish(msg)

    def _nudge_servo(self, sid, delta):
        self._set_servo(sid, self.servo_pos[sid] + delta)

    def _update_claw_servos(self):
        # L1/L2 -> ID1 臂抬；R1/R2 -> ID2 夹爪
        if self.servo_held['l1']:
            self._nudge_servo(1, SERVO_STEP)
        elif self.servo_held['l2']:
            self._nudge_servo(1, -SERVO_STEP)
        if self.servo_held['r1']:
            self._nudge_servo(2, SERVO_STEP)
        elif self.servo_held['r2']:
            self._nudge_servo(2, -SERVO_STEP)

    def select_callback(self, new_state):
        pass

    def l1_callback(self, new_state):
        self.servo_held['l1'] = bool(new_state)

    def l2_callback(self, new_state):
        self.servo_held['l2'] = bool(new_state)

    def r1_callback(self, new_state):
        self.servo_held['r1'] = bool(new_state)

    def r2_callback(self, new_state):
        self.servo_held['r2'] = bool(new_state)

    def square_callback(self, new_state):
        pass

    def cross_callback(self, new_state):
        pass

    def circle_callback(self, new_state):
        pass

    def triangle_callback(self, new_state):
        pass

    def start_callback(self, new_state):
        if new_state:
            # BuzzerState: enable + BuzzerControl[] (freq/on_time/off_time/repeat)
            msg = BuzzerState()
            msg.enable = True
            bc = BuzzerControl()
            bc.freq = 2500
            bc.on_time = 0.05
            bc.off_time = 0.01
            bc.repeat = 1
            msg.data = [bc]
            self.buzzer_pub.publish(msg)

    def update_buttons(self):
        try:
            for event in pg.event.get():
                if event.type == pg.QUIT:
                    sys.exit(0)
                elif event.type == pg.JOYAXISMOTION:
                    if event.axis < len(AXES_MAP) - 2:
                        self.last_axes[AXES_MAP[event.axis]] = event.value
                elif event.type == pg.JOYHATMOTION:
                    hat_y, hat_x = event.value
                    self.last_axes['hat_x'] = hat_x
                    self.last_axes['hat_y'] = hat_y
                elif event.type == pg.JOYBUTTONDOWN:
                    self.handle_button_event(event.button, True)
                elif event.type == pg.JOYBUTTONUP:
                    self.handle_button_event(event.button, False)
                self.axes_callback(dict(self.last_axes))
            self._update_claw_servos()
        except KeyboardInterrupt:
            pg.quit()
            sys.exit(0)


def main():
    rclpy.init()
    node = JoystickController('joystick_control')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.mecanum_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
