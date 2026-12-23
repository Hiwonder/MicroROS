import os
import queue
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from interfaces.srv import SetString
from rclpy.node import Node
from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl, PWMServoState, SetPWMServoState
from sdk.pid import PID
import sdk.yaml_handle as yaml_handle
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

SERVO_PITCH = 4  # tilt 点头
SERVO_YAW = 3  # pan 摇头
SERVO_ARM = 1
SERVO_GRIPPER = 2

PITCH_COLOR = 1200
YAW_INIT = 1500
YAW_SCAN_START = 650
YAW_SCAN_END = 2250
ARM_DOWN = 1200
ARM_UP = 1800
GRIP_CLOSE = 1700
GRIP_OPEN = 2200

PROCESS_SIZE = (320, 120)
COLOR_CENTER_X = PROCESS_SIZE[0] // 2

COLOR_PICK_Y_RATIO = 410.0 / 480.0
COLOR_PICK_Y = round(PROCESS_SIZE[1] * COLOR_PICK_Y_RATIO)
COLOR_MIN_Y = 70
COLOR_ALIGN_X_TOLERANCE = 28
COLOR_ROI_W = int(PROCESS_SIZE[0] * 0.9)
COLOR_ROI_H = int(PROCESS_SIZE[1] * 0.8)
COLOR_MIN_CONTOUR_AREA = 80

YAW_SCAN_STEP = 20
YAW_SCAN_PERIOD = 0.05
YAW_SCAN_START_DURATION = 1.0
BASE_ALIGN_ANGULAR_Z = 0.60
BASE_ALIGN_SECONDS_PER_PULSE = 0.0025
COLOR_MAX_LINEAR_X = 0.18
COMMAND_PUBLISH_PERIOD = 0.05
COLOR_FOUND_STABLE_FRAMES = 3
COLOR_LOST_STABLE_FRAMES = 3
COLOR_REACQUIRE_WAIT_SECONDS = 2.0
COLOR_INITIAL_CHECK_SECONDS = 0.5
COLOR_MAX_APPROACH_SECONDS = 5.0

class ColorTrackPick(Node):
    
    def __init__(self):
        super().__init__('color_track_pick', namespace=os.environ.get('ROS_NAMESPACE', ''))
        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        self.lab_data = raw_data.get('lab', {}).get('Mono', {})
        self.target_color = None
        self.target_color_name = ''

        self.bridge = CvBridge()
        self.state_lock = threading.RLock()
        self.running = False
        self.state = 'IDLE'
        self.state_started_at = time.monotonic()
        self.has_picked = False
        self.command_linear_x = 0.0
        self.command_angular_z = 0.0
        self.motion_control_enabled = False
        self.color_found_frames = 0
        self.color_lost_frames = 0
        self.color_approach_started_at = None
        self.pan_yaw = YAW_INIT
        self.base_align_duration = 0.0
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN

        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.buzzer_pub = self.create_publisher(
            BuzzerState, 'ros_robot_controller/set_buzzer', 1)
        self.cmd_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.img_pub = self.create_publisher(Image, '~/image_result', 1)
        self.picked_pub = self.create_publisher(Bool, '~/picked', 1)
        self.state_pub = self.create_publisher(String, '~/state_topic', 1)

        self.image_sub = self.create_subscription(
            Image, 'usb_cam/image_raw', self.image_callback, 1)

        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(Trigger, '~/enter', self.enter_callback)
        self.create_service(Trigger, '~/exit', self.exit_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)

        self.create_service(SetBool, '~/place', self.place_callback)
        self.create_service(SetString, '~/set_target_color', self.set_target_color_callback)
        self.create_service(Trigger, '~/start_track', self.start_track_callback)

        self.create_service(SetString, '~/start_pick', self.start_pick_callback)
        self.create_service(Trigger, '~/place_down', self.place_down_callback)
        self.create_service(Trigger, '~/stop', self.stop_callback)

        self.pid_color_angular = PID(P=0.012, I=0.0, D=0.0)
        self.pid_color_angular.SetPoint = COLOR_CENTER_X
        self.pid_color_forward = PID(P=0.003, I=0.0001, D=0.0)
        self.pid_color_forward.SetPoint = COLOR_PICK_Y

        self.declare_parameter('display', False)
        self.declare_parameter('debug', False)
        self.declare_parameter('display_fps', 30.0)
        self.declare_parameter('result_fps', 30.0)
        self.display = bool(self.get_parameter('display').value)
        self.debug = bool(self.get_parameter('debug').value)
        display_fps = max(1.0, float(self.get_parameter('display_fps').value))
        result_fps = max(1.0, float(self.get_parameter('result_fps').value))
        self.display_period = 1.0 / display_fps
        self.result_period = 1.0 / result_fps
        self.next_display_at = 0.0
        self.next_result_at = 0.0
        self.image_queue = queue.Queue(maxsize=1)
        self.command_timer = self.create_timer(
            COMMAND_PUBLISH_PERIOD, self.command_timer_callback)
        self.pan_scan_timer = self.create_timer(
            YAW_SCAN_PERIOD, self.pan_scan_timer_callback)
        threading.Thread(target=self.main_loop, daemon=True).start()

        if self.debug:
            self._set_initial_pose()
        self.get_logger().info('Color track pick ready')

    def init_finish_callback(self, request, response):
        response.success = True
        response.message = 'ready'
        return response

    def enter_callback(self, request, response):
        with self.state_lock:
            self.motion_control_enabled = True
            self.running = False
            self.has_picked = False
            self._stop_body()
            self._set_initial_pose()
            self._enter_state_locked('IDLE')
        response.success = True
        response.message = 'Enter succeeded'
        return response

    def exit_callback(self, request, response):
        with self.state_lock:
            self.running = False
            self.has_picked = False
            self._stop_body()
            self.set_exit_pose()
            self._enter_state_locked('IDLE')
            self.motion_control_enabled = False
        response.success = True
        response.message = 'Exit succeeded'
        return response

    def set_running_callback(self, request, response):
        if request.data:
            with self.state_lock:
                if self.target_color is None:
                    response.success = False
                    response.message = 'set_target_color or start_pick before starting'
                    return response
                self._start_color_scan_locked()
            response.message = 'color scanning'
        else:
            self._stop_and_reset('set_running false')
            response.message = 'stopped'
        response.success = True
        return response

    def set_target_color_callback(self, request, response):
        color_name = request.data.strip().lower()
        color = self.lab_data.get(color_name)
        if color is None:
            response.success = False
            response.message = f'unknown color: {color_name}'
            return response
        with self.state_lock:
            self.target_color = color
            self.target_color_name = color_name
        response.success = True
        response.message = f'target color set to {color_name}'
        return response

    def start_pick_callback(self, request, response):
        response = self.set_target_color_callback(request, response)
        if not response.success or not self.debug:
            return response

        with self.state_lock:
            self._set_initial_pose()
            self._start_color_scan_locked()
        response.message = f'debug pick started for {self.target_color_name}'
        return response

    def start_track_callback(self, request, response):
        with self.state_lock:
            if self.target_color is None:
                response.success = False
                response.message = 'target color is not set'
                return response
            self._start_color_scan_locked()
        response.success = True
        response.message = f'scanning counterclockwise for {self.target_color_name}'
        return response

    def place_callback(self, request, response):
        if not request.data:
            self._stop_and_reset('place false')
            response.success = True
            response.message = 'stopped'
            return response
        return self.place_down_callback(Trigger.Request(), response)

    def place_down_callback(self, request, response):
        with self.state_lock:
            if not self.has_picked or self.state != 'HOLDING':
                response.success = False
                response.message = 'no color block is being held'
                return response
            self._enter_state_locked('DROP_DOWN')
        response.success = True
        response.message = 'placing down'
        return response

    def stop_callback(self, request, response):
        self._stop_and_reset('stop service')
        response.success = True
        response.message = 'stopped and reset'
        return response

    def image_callback(self, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        except Exception as exc:
            self.get_logger().warn(f'Cannot convert camera image: {exc}')
            return
        if self.image_queue.full():
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self.image_queue.put_nowait(image)
        except queue.Full:
            pass

    def main_loop(self):
        while rclpy.ok():
            try:
                image = self.image_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            result = self.process(image)
            now = time.monotonic()

            if (now >= self.next_result_at and
                    self.img_pub.get_subscription_count() > 0):
                self.img_pub.publish(self.bridge.cv2_to_imgmsg(result, 'bgr8'))
                self.next_result_at = now + self.result_period
            if self.display and now >= self.next_display_at:
                cv2.imshow('Color Track Pick', result)
                cv2.waitKey(1)
                self.next_display_at = now + self.display_period

    def _set_servos(self, *servos, duration=0.05):
        message = SetPWMServoState()
        message.duration = float(duration)
        for servo_id, position in servos:
            state = PWMServoState()
            state.id = [int(servo_id)]
            state.position = [int(position)]
            state.offset = [0]
            message.state.append(state)
        self.pwm_pub.publish(message)

    def _sync_arm_grip(self, duration=0.05):
        self._set_servos(
            [SERVO_ARM, self.arm_pos],
            [SERVO_GRIPPER, self.grip_pos],
            duration=duration)

    def _buzzer_warn(self):
        message = BuzzerState()
        message.enable = True
        _bc = BuzzerControl()
        _bc.freq = 1900
        _bc.on_time = 0.2
        _bc.off_time = 0.01
        _bc.repeat = 1
        message.data = [_bc]
        self.buzzer_pub.publish(message)

    def _publish_velocity(self, linear_x=0.0, angular_z=0.0):
        
        with self.state_lock:
            self.command_linear_x = float(linear_x)
            self.command_angular_z = float(angular_z)

    def command_timer_callback(self):
        
        message = Twist()
        with self.state_lock:
            if not self.motion_control_enabled:
                return
            message.linear.x = self.command_linear_x
            message.angular.z = self.command_angular_z
        self.cmd_pub.publish(message)

    def pan_scan_timer_callback(self):
        
        with self.state_lock:
            if self.state == 'COLOR_SCAN_TO_START':
                if time.monotonic() - self.state_started_at >= YAW_SCAN_START_DURATION:
                    self._enter_state_locked('COLOR_SCANNING')
                return
            if self.state == 'COLOR_BASE_ALIGN':
                if time.monotonic() - self.state_started_at >= self.base_align_duration:
                    self._stop_body()
                    self._prepare_color_align_locked()
                return
            if self.state != 'COLOR_SCANNING':
                return
            if self.pan_yaw >= YAW_SCAN_END:
                self._set_servos([SERVO_YAW, YAW_INIT], duration=0.4)
                self.pan_yaw = YAW_INIT
                self.running = False
                self._stop_body()
                self._enter_state_locked('IDLE')
                self.motion_control_enabled = False
                self.get_logger().info('Color scan completed without a target')
                return
            self.pan_yaw = min(YAW_SCAN_END, self.pan_yaw + YAW_SCAN_STEP)
            self._set_servos([SERVO_YAW, self.pan_yaw], duration=YAW_SCAN_PERIOD)

    def _stop_body(self):
        self._publish_velocity()
        self.command_timer_callback()

    def _set_initial_pose(self):
        self.pan_yaw = YAW_INIT
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self._set_servos(
            [SERVO_PITCH, PITCH_COLOR], [SERVO_YAW, YAW_INIT],
            [SERVO_ARM, ARM_DOWN], [SERVO_GRIPPER, GRIP_OPEN], duration=0.5)

    def set_exit_pose(self):
        self.pan_yaw = YAW_INIT
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self._set_servos(
            [SERVO_PITCH, YAW_INIT], [SERVO_YAW, YAW_INIT],
            [SERVO_ARM, ARM_DOWN], [SERVO_GRIPPER, GRIP_OPEN], duration=0.3)

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.picked_pub.publish(Bool(data=self.has_picked))

    def _enter_state_locked(self, state):
        self.state = state
        self.state_started_at = time.monotonic()
        self._publish_state()
        self.get_logger().info(f'color_track_pick state: {state}')

    def _start_color_scan_locked(self):
        self.motion_control_enabled = True
        self.running = True
        self.has_picked = False
        self.color_found_frames = 0
        self.color_lost_frames = 0
        self.color_approach_started_at = None
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self._set_servos([SERVO_PITCH, PITCH_COLOR], [SERVO_ARM, ARM_DOWN],
                         [SERVO_GRIPPER, GRIP_OPEN], duration=0.4)
        self._stop_body()
        self._enter_state_locked('COLOR_INITIAL_CHECK')

    def _begin_pan_scan_locked(self):
        
        self._stop_body()
        self.color_found_frames = 0
        self.color_lost_frames = 0
        self.pan_yaw = YAW_SCAN_START
        self._set_servos([SERVO_YAW, YAW_SCAN_START],
                         duration=YAW_SCAN_START_DURATION)
        self._enter_state_locked('COLOR_SCAN_TO_START')

    def _stop_and_reset(self, reason):
        with self.state_lock:
            self.running = False
            self.has_picked = False
            self._stop_body()
            self._set_initial_pose()
            self._enter_state_locked('IDLE')
            self.motion_control_enabled = False
        self.get_logger().info(f'color_track_pick reset: {reason}')

    def process(self, image):
        with self.state_lock:
            state = self.state
            target_color = self.target_color
        color = self._detect_color(image, target_color) if state in (
            'COLOR_INITIAL_CHECK', 'COLOR_SCANNING', 'COLOR_ALIGN',
            'COLOR_WAIT_REACQUIRE') else None
        self._advance_state(color, image.shape[1], image.shape[0])
        return self._draw_overlay(image, color)

    def _detect_color(self, image, target_color):
        if target_color is None:
            return None
        resized = cv2.resize(image, PROCESS_SIZE, interpolation=cv2.INTER_NEAREST)
        lab = cv2.cvtColor(cv2.GaussianBlur(resized, (3, 3), 3), cv2.COLOR_BGR2LAB)
        lower = tuple(target_color['min'])
        upper = tuple(target_color['max'])
        mask = cv2.inRange(lab, lower, upper)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.dilate(cv2.erode(mask, kernel), kernel)
        roi = np.zeros(PROCESS_SIZE[::-1], dtype=np.uint8)
        left = (PROCESS_SIZE[0] - COLOR_ROI_W) // 2
        top = (PROCESS_SIZE[1] - COLOR_ROI_H) // 2
        cv2.rectangle(roi, (left, top), (left + COLOR_ROI_W, top + COLOR_ROI_H), 255, -1)
        contours = cv2.findContours(
            cv2.bitwise_and(mask, roi), cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE)[-2]
        valid = [
            contour for contour in contours
            if cv2.contourArea(contour) >= COLOR_MIN_CONTOUR_AREA
        ]
        if not valid:
            return None
        contour = min(
            valid,
            key=lambda item: abs(COLOR_CENTER_X - cv2.minEnclosingCircle(item)[0][0]))
        (cx, cy), radius = cv2.minEnclosingCircle(contour)
        return int(cx), int(cy), int(radius)

    def _advance_state(self, color, width, height):
        with self.state_lock:
            now = time.monotonic()
            elapsed = now - self.state_started_at

            if self.state == 'COLOR_INITIAL_CHECK':
                if color is None:
                    self.color_found_frames = 0
                else:
                    self.color_found_frames += 1
                    if self.color_found_frames >= COLOR_FOUND_STABLE_FRAMES:
                        self._start_base_align_locked()
                        return
                if elapsed >= COLOR_INITIAL_CHECK_SECONDS:
                    self._begin_pan_scan_locked()
                else:
                    self._stop_body()
                return

            if self.state == 'COLOR_SCANNING':
                if color is None:
                    self.color_found_frames = 0
                else:
                    self.color_found_frames += 1
                    if self.color_found_frames >= COLOR_FOUND_STABLE_FRAMES:
                        self._start_base_align_locked()
                    else:
                        self._stop_body()
                return

            if self.state == 'COLOR_BASE_ALIGN':
                if elapsed >= self.base_align_duration:
                    self._stop_body()
                    self._prepare_color_align_locked()
                return

            if self.state == 'COLOR_ALIGN':
                if color is None:
                    self.color_lost_frames += 1
                    if self.color_lost_frames >= COLOR_LOST_STABLE_FRAMES:
                        self._stop_body()
                        self._enter_state_locked('COLOR_WAIT_REACQUIRE')
                    return
                self.color_lost_frames = 0
                if (self.color_approach_started_at is not None and
                        now - self.color_approach_started_at >= COLOR_MAX_APPROACH_SECONDS):
                    self._stop_body()
                    self.running = False
                    self.motion_control_enabled = False
                    self._enter_state_locked('COLOR_APPROACH_TIMEOUT')
                    self.get_logger().warn(
                        'Color approach timed out before reaching the pick line')
                    return
                cx, cy, _ = color
                error_x = COLOR_CENTER_X - cx
                self.pid_color_angular.update(cx)
                self.pid_color_forward.update(cy)
                angular_z = float(np.clip(self.pid_color_angular.output, -0.55, 0.55))
                linear_x = float(np.clip(self.pid_color_forward.output, 0.04, COLOR_MAX_LINEAR_X))

                if abs(error_x) > COLOR_ALIGN_X_TOLERANCE:
                    self._publish_velocity(angular_z=angular_z)
                elif cy >= COLOR_PICK_Y:
                    self._stop_body()
                    self._enter_state_locked('PICKING')
                else:
                    self._publish_velocity(linear_x=linear_x)
                return

            if self.state == 'COLOR_WAIT_REACQUIRE':

                if color is not None:
                    self.color_lost_frames = 0
                    self.pid_color_angular.clear()
                    self.pid_color_forward.clear()
                    self.pid_color_angular.SetPoint = COLOR_CENTER_X
                    self.pid_color_forward.SetPoint = COLOR_PICK_Y
                    self._enter_state_locked('COLOR_ALIGN')
                elif elapsed >= COLOR_REACQUIRE_WAIT_SECONDS:
                    self._begin_pan_scan_locked()
                else:
                    self._stop_body()
                return

            if self.state == 'PICKING':
                if elapsed < 0.5:
                    self.grip_pos = GRIP_CLOSE
                elif elapsed < 1.2:
                    self.arm_pos = ARM_UP
                elif elapsed < 2.0:
                    pass
                else:
                    self.has_picked = True
                    self._enter_state_locked('HOLDING')
                    return
                self._sync_arm_grip()
                return

            if self.state == 'DROP_DOWN':
                if elapsed < 0.6:
                    self.arm_pos = ARM_DOWN
                elif elapsed < 1.2:
                    self.grip_pos = GRIP_OPEN
                elif elapsed < 2.2:
                    self._stop_body()
                else:
                    self._finish_placement_locked()
                    return
                if elapsed < 1.2:
                    self._sync_arm_grip()
                return

    def _finish_placement_locked(self):
        self._stop_body()
        self.has_picked = False
        self.running = False
        self._set_initial_pose()
        self._enter_state_locked('IDLE')
        self.motion_control_enabled = False

    def _prepare_color_align_locked(self):
        self.pid_color_angular.clear()
        self.pid_color_forward.clear()
        self.color_approach_started_at = time.monotonic()

        self.pid_color_angular.SetPoint = COLOR_CENTER_X
        self.pid_color_forward.SetPoint = COLOR_PICK_Y
        self._enter_state_locked('COLOR_ALIGN')

    def _start_base_align_locked(self):
        
        self._stop_body()
        self.color_lost_frames = 0
        pan_offset = self.pan_yaw - YAW_INIT
        self.base_align_duration = max(
            0.0, abs(pan_offset) * BASE_ALIGN_SECONDS_PER_PULSE)
        if self.base_align_duration <= 0.05:
            self._prepare_color_align_locked()
            return
        base_direction = 1.0 if pan_offset > 0 else -1.0
        self._set_servos([SERVO_YAW, YAW_INIT], duration=self.base_align_duration)
        self.pan_yaw = YAW_INIT
        self._publish_velocity(angular_z=base_direction * BASE_ALIGN_ANGULAR_Z)
        self._enter_state_locked('COLOR_BASE_ALIGN')

    def _draw_overlay(self, image, color):
        with self.state_lock:
            state = self.state
        height, width = image.shape[:2]
        if state in ('COLOR_INITIAL_CHECK', 'COLOR_SCAN_TO_START', 'COLOR_SCANNING',
                     'COLOR_BASE_ALIGN', 'COLOR_ALIGN',
                     'COLOR_WAIT_REACQUIRE'):
            pick_x = int(COLOR_CENTER_X * width / PROCESS_SIZE[0])
            pick_y = int(height * COLOR_PICK_Y_RATIO)
            cv2.drawMarker(image, (pick_x, pick_y), (0, 255, 255),
                           markerType=cv2.MARKER_CROSS, markerSize=24,
                           thickness=2)
            cv2.circle(image, (pick_x, pick_y), 14, (0, 255, 255), 1)
            cv2.putText(image, 'PICK', (pick_x + 18, pick_y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        if color is not None:
            cx, cy, radius = color
            x = int(cx * width / PROCESS_SIZE[0])
            y = int(cy * height / PROCESS_SIZE[1])
            r = int(radius * width / PROCESS_SIZE[0])
            cv2.circle(image, (x, y), r, (0, 255, 0), 2)
            cv2.circle(image, (x, y), 3, (0, 0, 255), -1)
        return image

def main():
    rclpy.init()
    node = ColorTrackPick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
