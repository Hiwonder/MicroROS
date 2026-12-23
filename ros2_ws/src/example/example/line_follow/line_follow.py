import os
#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetString
from ros_robot_controller_msgs.msg import RGBStates, RGBState, MotorsState, MotorState
import sdk.FourInfrared as infrared

TURN_DURATION = 3.5
TURN_WHEEL = 0.12
COOLDOWN = 1.0
CROSSROADS_CONFIRM = 5
CROSSROADS_STOP_DURATION = 0.5
FORWARD_BEFORE_TURN_DURATION = 0.5
FORWARD_BEFORE_TURN_SPEED = 0.08
U_TURN_TIMEOUT = 5.0
U_TURN_CHECK_DELAY = 1.0
U_TURN_CONFIRM = 2
ROUTE_ACTIONS = ('C', 'R', 'L', 'U', 'S')

BASE_SPEED = 0.065
SLOW = 0.028
FAST = 0.090
OUTER_SLOW = 0.018
OUTER_FAST = 0.095
SENSOR_STALE_SEC = 0.3
DEBUG_LOG_PERIOD = 0.1


class LineFollow(Node):
    def __init__(self):
        super().__init__('line_follow', allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.motor_pub = self.create_publisher(MotorsState, 'motor_cmd', 1)
        self.all_black_pub = self.create_publisher(Bool, '~/all_black', 1)
        self.crossroads_stop_pub = self.create_publisher(Bool, '~/crossroads_stop', 1)
        self.rgb_pub = self.create_publisher(RGBStates, 'ros_robot_controller/set_rgb', 10)

        self._rgb_off_timer = self.create_timer(1.5, self._delayed_rgb_off)

        self.running = False
        self.mode = 'default'
        self.receive_cmd = ''
        self.route = []
        self._pending_turn = 0
        self._last_debug_log = 0.0

        self.turn_dir = 0
        self.turn_end_time = 0.0
        self.turn_start_time = 0.0
        self.cooldown_until = 0.0
        self.is_u_turn = False
        self.u_turn_start_time = 0.0
        self.u_turn_line_count = 0

        self.crossroads_phase = ''
        self.crossroads_phase_start = 0.0
        self.crossroads_confirm = 0
        self.crossroads_count = 0

        self.last_vl = 0.0
        self.last_vr = 0.0
        self._last_corr_sign = 0

        self.line = infrared.FourInfrared(node=self, on_update=self._on_sensor)

        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)
        self.create_service(SetString, '~/set_mode', self.set_mode_callback)
        self.create_service(SetString, '~/cmd', self.cmd_callback)
        self.create_service(Trigger, '~/get_crossroads_count', self.get_crossroads_count_callback)
        self.create_service(Trigger, '~/reset_crossroads_count', self.reset_crossroads_count_callback)
        self.create_service(SetString, '~/debug_turn', self.debug_turn_callback)
        self.create_service(Trigger, '~/u_turn', self.u_turn_callback)

        self.timer = self.create_timer(0.02, self._phase_timer)
        self._stop_motors()
        self.get_logger().info(
            '\033[1;32mLine follow ready (synced app IR: event-driven + wheel-diff)\033[0m')

    def init_finish_callback(self, req, resp):
        resp.success = True
        return resp

    def set_running_callback(self, req, resp):
        self.running = req.data
        if req.data:
            self._reset_motion()
        else:
            self._stop_motors()
            self.turn_dir = 0
            self.is_u_turn = False
            self.u_turn_line_count = 0
        resp.success = True
        resp.message = 'running' if req.data else 'stopped'
        self.get_logger().info(f'SetBool: {resp.message}')
        return resp

    def set_mode_callback(self, req, resp):
        m = req.data.strip().lower()
        if m in ('default', 'receive'):
            self.mode = m
            self.receive_cmd = ''
            self.route = []
            resp.success = True
            resp.message = f'mode={self.mode}'
            self.get_logger().info(f'\033[1;36mMode: {self.mode}\033[0m')
        else:
            resp.success = False
            resp.message = 'invalid mode (default|receive)'
        return resp

    def cmd_callback(self, req, resp):
        c = req.data.strip().upper()
        if c == 'STOP':
            self.running = False
            self._stop_motors()
            self.turn_dir = 0
            self.is_u_turn = False
            self.u_turn_line_count = 0
            resp.success = True
            resp.message = 'stopped'
        elif c == 'CONTINUE':
            self.running = True
            resp.success = True
            resp.message = 'continuing'
        elif c == 'STOP_NEXT_ROAD':
            self.receive_cmd = 'stop_next_road'
            self.mode = 'receive'
            resp.success = True
            resp.message = 'will stop at next crossroads'
        elif len(c) > 1:
            invalid = [ch for ch in c if ch not in ROUTE_ACTIONS]
            if not invalid:
                self.route = list(c)
                self.mode = 'receive'
                resp.success = True
                resp.message = f'route: {"".join(self.route)}'
            else:
                resp.success = False
                resp.message = 'invalid route chars (C R L U S)'
        else:
            if c in ROUTE_ACTIONS:
                self.route = [c]
                self.mode = 'receive'
                resp.success = True
                resp.message = f'route: {"".join(self.route)}'
            else:
                resp.success = False
                resp.message = 'invalid cmd (stop|continue|stop_next_road|R|L|C|U|S)'
        if resp.success:
            self.get_logger().info(f'\033[1;36mCmd: {resp.message}\033[0m')
        return resp

    def get_crossroads_count_callback(self, req, resp):
        resp.success = True
        resp.message = f'crossroads passed: {self.crossroads_count}'
        self.get_logger().info(f'\033[1;36m{resp.message}\033[0m')
        return resp

    def reset_crossroads_count_callback(self, req, resp):
        self.crossroads_count = 0
        resp.success = True
        resp.message = 'crossroads count reset'
        self.get_logger().info('\033[1;36mcount reset\033[0m')
        return resp

    def debug_turn_callback(self, req, resp):
        c = req.data.strip().upper()
        if c == 'R':
            self._start_turn(time.time(), 1)
            resp.message = 'debug right turn'
        elif c == 'L':
            self._start_turn(time.time(), -1)
            resp.message = 'debug left turn'
        elif c == 'C':
            self._start_turn(time.time(), 0)
            resp.message = 'debug straight'
        elif c == 'U':
            self._start_u_turn(time.time())
            resp.message = 'debug u-turn'
        else:
            resp.success = False
            resp.message = 'use R/L/C/U'
            return resp
        resp.success = True
        self.get_logger().info(f'\033[1;35mDebug turn: {resp.message}\033[0m')
        return resp

    def u_turn_callback(self, req, resp):
        self._start_u_turn(time.time())
        resp.success = True
        resp.message = 'u-turn'
        return resp

    def _delayed_rgb_off(self):
        self._rgb_off_timer.cancel()
        msg = RGBStates()
        for i in [0, 1]:
            s = RGBState()
            s.index = i
            s.red = 0
            s.green = 0
            s.blue = 0
            msg.states.append(s)
        self.rgb_pub.publish(msg)
        self.get_logger().info('\033[1;36mRGB off\033[0m')

    def _reset_motion(self):
        self.last_vl = 0.0
        self.last_vr = 0.0
        self._last_corr_sign = 0

    def _in_special_phase(self):
        return self.turn_dir != 0 or bool(self.crossroads_phase)

    def _stop_motors(self):
        self._publish_wheels(0.0, 0.0)

    def _publish_wheels(self, v_l, v_r):
        msg = MotorsState()
        for sid, speed in ((1, -float(v_r)), (2, float(v_l))):
            m = MotorState()
            m.id = sid
            m.speed = speed
            msg.data.append(m)
        self.last_vl = float(v_l)
        self.last_vr = float(v_r)
        self.motor_pub.publish(msg)

    def _targets_from_mask(self, mask):
        if mask in (0b0110, 0b1111, 0b0111, 0b1110):
            self._last_corr_sign = 0
            return BASE_SPEED, BASE_SPEED
        if mask in (0b0010, 0b0011):
            self._last_corr_sign = -1
            return SLOW, FAST
        if mask in (0b0100, 0b1100):
            self._last_corr_sign = 1
            return FAST, SLOW
        if mask == 0b0001:
            self._last_corr_sign = -1
            return OUTER_SLOW, OUTER_FAST
        if mask == 0b1000:
            self._last_corr_sign = 1
            return OUTER_FAST, OUTER_SLOW
        left = bool(mask & 0b0011)
        right = bool(mask & 0b1100)
        if left and not right:
            self._last_corr_sign = -1
            return SLOW, FAST
        if right and not left:
            self._last_corr_sign = 1
            return FAST, SLOW
        self._last_corr_sign = 0
        return BASE_SPEED, BASE_SPEED

    def _start_turn(self, now, direction):
        self.is_u_turn = False
        self.u_turn_line_count = 0
        self._pending_turn = direction
        self.crossroads_phase = 'forward_before_turn'
        self.crossroads_phase_start = now

    def _start_u_turn(self, now):
        self.turn_dir = 1
        self.turn_end_time = now + U_TURN_TIMEOUT
        self.turn_start_time = now
        self.is_u_turn = True
        self.u_turn_start_time = now
        self.u_turn_line_count = 0
        self.get_logger().info('\033[1;35mU-turn 180°\033[0m')

    def _on_sensor(self, mask, on_line):
        """话题回调立刻巡线（1=黑线）。"""
        if not self.running or self._in_special_phase():
            return

        now = time.time()
        if (now - self._last_debug_log) >= DEBUG_LOG_PERIOD:
            self._last_debug_log = now
            self.get_logger().info(
                f'mask={mask:04b}({mask}) '
                f'S0={int(on_line[0])} S1={int(on_line[1])} '
                f'S2={int(on_line[2])} S3={int(on_line[3])}')
        self.all_black_pub.publish(Bool(data=all(on_line)))

        if now > self.cooldown_until:
            is_crossroads = (mask in (0b0001, 0b1000, 0b0000))
            if is_crossroads:
                self.crossroads_confirm += 1
                if self.crossroads_confirm >= CROSSROADS_CONFIRM:
                    self.crossroads_confirm = 0
                    self.crossroads_count += 1
                    self.get_logger().info(
                        f'\033[1;33mCrossroads #{self.crossroads_count}\033[0m')

                    if self.mode == 'receive':
                        if self.receive_cmd == 'stop_next_road':
                            self.crossroads_phase = 'stopping'
                            self.crossroads_phase_start = now
                        elif self.route:
                            action = self.route[0]
                            if action in ('C', 'R', 'L', 'U'):
                                self.route.pop(0)
                                if not self.route:
                                    self.receive_cmd = 'stop_next_road'
                                    self.get_logger().info(
                                        '\033[1;36mRoute empty — next crossroads auto-S\033[0m')
                                if action == 'U':
                                    self._start_u_turn(now)
                                else:
                                    self._start_turn(now, {'C': 0, 'R': 1, 'L': -1}[action])
                            else:
                                self.crossroads_phase = 'stopping'
                                self.crossroads_phase_start = now
                        else:
                            self.crossroads_phase = ''
                            self.cooldown_until = now + COOLDOWN
                    else:
                        self.crossroads_phase = 'stopping'
                        self.crossroads_phase_start = now
                    return
            else:
                self.crossroads_confirm = max(0, self.crossroads_confirm - 1)

        # 0000：不停车，保持上次纠偏方向继续前进
        if mask == 0:
            if self._last_corr_sign < 0:
                self._publish_wheels(SLOW, FAST)
            elif self._last_corr_sign > 0:
                self._publish_wheels(FAST, SLOW)
            else:
                self._publish_wheels(BASE_SPEED, BASE_SPEED)
            return

        vl, vr = self._targets_from_mask(mask)
        self._publish_wheels(vl, vr)

    def _phase_timer(self):
        now = time.time()

        if self.turn_dir != 0:
            if self.is_u_turn:
                if now - self.u_turn_start_time >= U_TURN_CHECK_DELAY:
                    if self.line.has_fresh_data():
                        on_line = self.line.readData()
                        if on_line[1] and on_line[2]:
                            self.u_turn_line_count += 1
                        else:
                            self.u_turn_line_count = 0
                    if self.u_turn_line_count >= U_TURN_CONFIRM:
                        self.turn_dir = 0
                        self.is_u_turn = False
                        self.u_turn_line_count = 0
                        self.cooldown_until = now + COOLDOWN
                        self._reset_motion()
                        self._stop_motors()
                        self.get_logger().info('\033[1;35mU-turn done (line detected)\033[0m')
                        return

                if now >= self.turn_end_time:
                    self.turn_dir = 0
                    self.is_u_turn = False
                    self.u_turn_line_count = 0
                    self.cooldown_until = now + COOLDOWN
                    self._reset_motion()
                    self._stop_motors()
                    self.get_logger().info('\033[1;31mU-turn timeout\033[0m')
                    return

                w = TURN_WHEEL * self.turn_dir
                self._publish_wheels(w, -w)
                return

            if now >= self.turn_end_time:
                self.turn_dir = 0
                self.cooldown_until = now + COOLDOWN
                self._reset_motion()
                self._stop_motors()
                self.get_logger().info('\033[1;33mTurn timeout\033[0m')
            else:
                if now - self.turn_start_time >= 1.0 and self.line.has_fresh_data():
                    on_line = self.line.readData()
                    if on_line[1] and on_line[2]:
                        self.turn_dir = 0
                        self.cooldown_until = now + COOLDOWN
                        self._reset_motion()
                        self._stop_motors()
                        self.get_logger().info('\033[1;35mTurn done (line detected)\033[0m')
                        return
                w = TURN_WHEEL * self.turn_dir
                self._publish_wheels(w, -w)
            return

        if self.crossroads_phase == 'stopping':
            self._stop_motors()
            if now - self.crossroads_phase_start >= CROSSROADS_STOP_DURATION:
                if self.mode == 'default':
                    self._start_turn(now, 1)
                elif self.mode == 'receive':
                    if self.receive_cmd == 'stop_next_road':
                        self.running = False
                        self.crossroads_stop_pub.publish(Bool(data=True))
                        self.receive_cmd = ''
                        self.route = []
                        self.mode = 'default'
                        self.get_logger().info(
                            '\033[1;35mCrossroads stop — parked, mode=default\033[0m')
                        self.crossroads_phase = ''
                        self.cooldown_until = now + COOLDOWN
                    elif self.route:
                        action = self.route.pop(0)
                        if action == 'S':
                            self.running = False
                            self.crossroads_stop_pub.publish(Bool(data=True))
                            self.route = []
                            self.mode = 'default'
                            self.get_logger().info(
                                '\033[1;35mRoute S — parked, mode=default\033[0m')
                            self.crossroads_phase = ''
                            self.cooldown_until = now + COOLDOWN
                    else:
                        self.crossroads_phase = ''
                        self.cooldown_until = now + COOLDOWN
            return

        if self.crossroads_phase == 'forward_before_turn':
            if now - self.crossroads_phase_start >= FORWARD_BEFORE_TURN_DURATION:
                self.turn_dir = self._pending_turn
                if self._pending_turn != 0:
                    self.turn_end_time = now + TURN_DURATION
                    self.turn_start_time = now
                else:
                    self._reset_motion()
                self.crossroads_phase = ''
                self.cooldown_until = now + COOLDOWN
            else:
                v = FORWARD_BEFORE_TURN_SPEED
                self._publish_wheels(v, v)
            return

        if self.running and not self.line.has_fresh_data(timeout=SENSOR_STALE_SEC):
            self._stop_motors()


def main():
    rclpy.init()
    node = LineFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._stop_motors()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
