#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, SetBool
from interfaces.srv import SetInt64
import sdk.FourInfrared as infrared
from ros_robot_controller_msgs.msg import (
    SetPWMServoState, PWMServoState, MotorsState, MotorState)

TURN_DURATION = 0.65
TURN_WHEEL = 0.10
COOLDOWN = 0.4
CROSSROADS_CONFIRM = 2
CROSSROADS_STOP_DURATION = 0.5
FORWARD_BEFORE_TURN_DURATION = 0.25
FORWARD_BEFORE_TURN_SPEED = 0.08
TURN_MIN_BEFORE_LINE_LOCK = 0.30


def _is_crossroads_mask(mask: int) -> bool:
    return bin(mask & 0x0F).count('1') >= 3

BASE_SPEED = 0.065
SLOW = 0.028
FAST = 0.090
OUTER_SLOW = 0.018
OUTER_FAST = 0.095

SENSOR_STALE_SEC = 0.3
DEBUG_LOG_PERIOD = 0.1  # debug 最多 10Hz，避免刷屏拖慢回调

ENTER_POSE = [1200, 2450, 1300, 1500]
EXIT_POSE = [1200, 1500, 1500, 1500]


class LineInfraredFollowing(Node):
    def __init__(self):
        super().__init__('line_infrared_following', allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        self.motor_pub = self.create_publisher(MotorsState, 'motor_cmd', 1)
        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.all_black_pub = self.create_publisher(Bool, '~/all_black', 1)

        self.running = False
        if not self.has_parameter('detect_crossroad'):
            self.declare_parameter('detect_crossroad', False)
        if not self.has_parameter('debug'):
            self.declare_parameter('debug', False)
        self.detect_crossroad = bool(self.get_parameter('detect_crossroad').value)
        self.debug = bool(self.get_parameter('debug').value)
        self._pending_turn = 0
        self._debug_auto_timer = None
        self._last_debug_log = 0.0

        self.turn_dir = 0
        self.turn_end_time = 0.0
        self.turn_start_time = 0.0
        self.cooldown_until = 0.0

        self.crossroads_phase = ''
        self.crossroads_phase_start = 0.0
        self.crossroads_confirm = 0
        self.crossroads_count = 0
        # 离开全黑后才允许下一次路口，避免同一十字重复触发
        self._crossroads_armed = True

        self.last_vl = 0.0
        self.last_vr = 0.0
        self._last_corr_sign = 0

        self.line = infrared.FourInfrared(node=self, on_update=self._on_sensor)

        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(SetInt64, '~/set_running', self.set_running_srv_callback)

        self.timer = self.create_timer(0.02, self._phase_timer)
        self._stop_motors()
        self.get_logger().info(
            f'\033[1;32mLine infrared following ready '
            f'(debug={self.debug}, event-driven sensors)\033[0m')
        if self.debug:
            self._debug_auto_timer = self.create_timer(1.0, self._debug_auto_start)

    def _debug_auto_start(self):
        if self._debug_auto_timer is not None:
            self._debug_auto_timer.cancel()
            self.destroy_timer(self._debug_auto_timer)
            self._debug_auto_timer = None
        req = SetInt64.Request()
        req.data = 1
        self.set_running_srv_callback(req, SetInt64.Response())
        self.get_logger().info('\033[1;32mdebug auto: set_running(1)\033[0m')

    def init_finish_callback(self, req, resp):
        resp.success = True
        return resp

    def stop_line_following(self):
        stop_client = self.create_client(SetBool, 'line_following/set_running')
        if stop_client.wait_for_service(timeout_sec=1.0):
            fb = SetBool.Request()
            fb.data = False
            stop_client.call_async(fb)
            self.get_logger().info('Called visual line following stop')
        self.destroy_client(stop_client)

    def _reset_motion(self):
        self.last_vl = 0.0
        self.last_vr = 0.0
        self._last_corr_sign = 0

    def _in_special_phase(self):
        return self.turn_dir != 0 or bool(self.crossroads_phase)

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

    def set_running_srv_callback(self, req, resp):
        if req.data == 1:
            self.stop_line_following()
            if self.debug:
                self.pwm_controller(ENTER_POSE)
            self.running = True
            self._reset_motion()
            self.crossroads_confirm = 0
            self._crossroads_armed = True
            resp.message = 'Enter succeeded'
            self.get_logger().info('\033[1;32mEntered\033[0m')
        else:
            if self.debug:
                self.pwm_controller(EXIT_POSE)
            self.running = False
            self._reset_motion()
            self._stop_motors()
            self.turn_dir = 0
            resp.message = 'Exit succeeded'
            self.get_logger().info('\033[1;32mExited\033[0m')
        resp.success = True
        return resp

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

    def pwm_controller(self, position_data, duration=0.2):
        pwm_list = []
        msg = SetPWMServoState()
        msg.duration = duration
        for i in range(len(position_data)):
            pos = PWMServoState()
            pos.id = [i + 1]
            pos.position = [int(position_data[i])]
            pwm_list.append(pos)
        msg.state = pwm_list
        self.pwm_pub.publish(msg)

    def _start_turn(self, now, direction):
        self._pending_turn = direction
        self.crossroads_phase = 'forward_before_turn'
        self.crossroads_phase_start = now

    def _on_sensor(self, mask, on_line):
        if not self.running or self._in_special_phase():
            return

        now = time.time()
        if self.debug and (now - self._last_debug_log) >= DEBUG_LOG_PERIOD:
            self._last_debug_log = now
            self.get_logger().info(
                f'mask={mask:04b}({mask}) '
                f'S0={int(on_line[0])} S1={int(on_line[1])} '
                f'S2={int(on_line[2])} S3={int(on_line[3])} '
                f'vl={self.last_vl:.3f} vr={self.last_vr:.3f}')
        self.all_black_pub.publish(Bool(data=all(on_line)))

        if not _is_crossroads_mask(mask):
            self._crossroads_armed = True

        if self.detect_crossroad and now > self.cooldown_until:
            is_crossroads = _is_crossroads_mask(mask) and self._crossroads_armed
            if is_crossroads:
                self.crossroads_confirm += 1
                if self.crossroads_confirm >= CROSSROADS_CONFIRM:
                    self.crossroads_confirm = 0
                    self._crossroads_armed = False
                    self.crossroads_count += 1
                    self.get_logger().info(
                        f'\033[1;33mCrossroads #{self.crossroads_count} '
                        f'mask={mask:04b} — turn right\033[0m')
                    self.crossroads_phase = 'stopping'
                    self.crossroads_phase_start = now
                    return
            else:
                self.crossroads_confirm = max(0, self.crossroads_confirm - 1)

        if mask == 0:
            if self._last_corr_sign < 0:
                target_vl, target_vr = SLOW, FAST
            elif self._last_corr_sign > 0:
                target_vl, target_vr = FAST, SLOW
            else:
                target_vl, target_vr = BASE_SPEED, BASE_SPEED
            self._publish_wheels(target_vl, target_vr)
            return

        target_vl, target_vr = self._targets_from_mask(mask)
        self._publish_wheels(target_vl, target_vr)

    def _phase_timer(self):
        now = time.time()

        if self.turn_dir != 0:
            if now >= self.turn_end_time:
                self.turn_dir = 0
                self.cooldown_until = now + COOLDOWN
                self._reset_motion()
                self._stop_motors()
                self.get_logger().info('\033[1;33mTurn timeout\033[0m')
            else:
                if (now - self.turn_start_time >= TURN_MIN_BEFORE_LINE_LOCK
                        and self.line.has_fresh_data()):
                    on_line = self.line.readData()
                    bits = sum(1 for b in on_line if b)
                    if on_line[1] and on_line[2] and bits < 3:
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
                self._start_turn(now, 1)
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
    node = LineInfraredFollowing()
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
