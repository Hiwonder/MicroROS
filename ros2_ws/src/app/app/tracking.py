import os
import cv2
import math
import queue
import rclpy
import threading
import numpy as np
import sdk.pid as pid
import sdk.common as common
import sdk.yaml_handle as yaml_handle
from rclpy.node import Node
from sdk.common import Heart
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from sdk.common import ColorPicker
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetPoint, SetFloat64
from large_models_msgs.srv import SetString
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState, RGBState, RGBStates
import time
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup

ENTER_POSE = [1200, 2450, 1300, 1500]  # id 1-4
EXIT_POSE = [1200, 1500, 1500, 1500]

# Tuned against 320x240; scaled by MICROROS_CAMERA_WIDTH/HEIGHT from .typerc.
_BASE_W = 320.0
_BASE_H = 240.0

_RANGE_RGB = {
    'red': (255, 0, 0),
    'blue': (0, 0, 255),
    'green': (0, 255, 0),
    'black': (0, 0, 0),
    'white': (255, 255, 255),
}
_LAB_CACHE = None


def _get_lab_data():
    global _LAB_CACHE
    if _LAB_CACHE is None:
        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        if isinstance(raw_data, dict):
            _LAB_CACHE = raw_data.get('lab', {}).get('Mono', {})
        else:
            _LAB_CACHE = {}
    return _LAB_CACHE


def _camera_size_from_env():
    try:
        w = int(os.environ.get('MICROROS_CAMERA_WIDTH', '320'))
        h = int(os.environ.get('MICROROS_CAMERA_HEIGHT', '240'))
    except ValueError:
        w, h = 320, 240
    if w <= 0 or h <= 0:
        w, h = 320, 240
    return float(w), float(h)


IMG_W, IMG_H = _camera_size_from_env()
_SX = IMG_W / _BASE_W
_SY = IMG_H / _BASE_H


class ObjectTracker:
    def __init__(self, color, set_color, set_status=False):
        self.pro_size = (320, 240)
        self.last_color_circle = None
        self.lost_target_count = 0
        self._erode_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        self._dilate_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))

        self.set_status = set_status
        self.set_color = set_color
        self.lab_data = _get_lab_data()
        self.range_rgb = _RANGE_RGB

        if color is not None:
            self.target_lab, self.target_rgb = color
        elif set_status and set_color:
            if set_color not in self.lab_data:
                raise KeyError("LAB config missing for color '{}'".format(set_color))
            self.target_rgb = self.range_rgb.get(set_color, (0, 0, 0))
        else:
            self.target_rgb = (0, 0, 0)

    def __call__(self, image, result_image, threshold):
        h, w = image.shape[:2]
        image = cv2.resize(image, self.pro_size)
        image = cv2.cvtColor(image, cv2.COLOR_RGB2LAB)
        image = cv2.GaussianBlur(image, (5, 5), 5)

        if self.set_status == False:
            min_color = [int(self.target_lab[0] - 50 * threshold * 2),
                         int(self.target_lab[1] - 50 * threshold),
                         int(self.target_lab[2] - 50 * threshold)]
            max_color = [int(self.target_lab[0] + 50 * threshold * 2),
                         int(self.target_lab[1] + 50 * threshold),
                         int(self.target_lab[2] + 50 * threshold)]
            target_color = self.target_lab, min_color, max_color
        else:
            min_color = [self.lab_data[self.set_color]['min'][0],
                         self.lab_data[self.set_color]['min'][1],
                         self.lab_data[self.set_color]['min'][2]]
            max_color = [self.lab_data[self.set_color]['max'][0],
                         self.lab_data[self.set_color]['max'][1],
                         self.lab_data[self.set_color]['max'][2]]
            target_color = 0, min_color, max_color

        mask = cv2.inRange(image, tuple(target_color[1]), tuple(target_color[2]))
        eroded = cv2.erode(mask, self._erode_kernel)
        dilated = cv2.dilate(eroded, self._dilate_kernel)
        contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        contour_area = list(map(lambda c: (c, math.fabs(cv2.contourArea(c))), contours))
        contour_area = list(filter(lambda c: c[1] > 40, contour_area))
        circle = None
        target_pos = None
        target_radius = 0

        if len(contour_area) > 0:
            if self.last_color_circle is None:
                contour, area = max(contour_area, key=lambda c_a: c_a[1])
                circle = cv2.minEnclosingCircle(contour)
            else:
                (last_x, last_y), last_r = self.last_color_circle
                circles = list(map(lambda c: cv2.minEnclosingCircle(c[0]), contour_area))
                circle_dist = list(map(
                    lambda c: (c, math.sqrt(((c[0][0] - last_x) ** 2) + ((c[0][1] - last_y) ** 2))),
                    circles))
                circle, dist = min(circle_dist, key=lambda c: c[1])
                # Association gate must reject far same-color blobs.
                if dist >= 100:
                    circle = None

        if circle is not None:
            self.lost_target_count = 0
            (x, y), r = circle
            x = x / self.pro_size[0] * w
            y = y / self.pro_size[1] * h
            r = r / self.pro_size[0] * w
            target_pos = (x, y)
            target_radius = r
            self.last_color_circle = circle

            if self.set_status == False:
                result_image = cv2.circle(
                    result_image, (int(x), int(y)), int(r),
                    (self.target_rgb[0], self.target_rgb[1], self.target_rgb[2]), 2)
            else:
                result_image = cv2.circle(
                    result_image, (int(x), int(y)), int(r),
                    self.range_rgb[self.set_color], 2)
        else:
            self.lost_target_count += 1
            if self.lost_target_count > 10:
                self.last_color_circle = None

        return result_image, target_pos, target_radius


class OjbectTrackingNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        self.name = name
        self.set_callback = False
        self.color_picker = None
        self.is_running = False
        self.set_model = False
        self.__target_color = None
        self.heart = None

        self.chassis_following_enabled = False
        self.threshold = 0.1
        self.lock = threading.RLock()
        self.image_sub = None
        self.result_image = None
        self.image_height = None
        self.image_width = None
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(2)
        self._frame_queue = queue.Queue(maxsize=1)
        self._worker_stop = threading.Event()
        self.exit_funcation = False

        self.last_target_time = time.time()

        self.servo_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)

        _p_scale = _BASE_W / IMG_W
        self.pid_yaw = pid.PID(0.012 * _p_scale, 0.0, 0.00004 * _p_scale)
        # Dist I=0 initially to avoid windup while aligning.
        self.pid_dist = pid.PID(0.006 * _p_scale, 0.0, 0.000005 * _p_scale)
        self.max_linear_x = 0.22
        self.max_linear_x_rev = 0.12
        self.max_angular_z = 0.42
        # Yaw: proportional + hysteresis + accel; thresholds in 320-wide px.
        self.yaw_kp_base = 0.005
        self.yaw_max_rate = 0.34
        self.yaw_far_max_rate = 0.26
        self.yaw_accel = 1.2
        # Keep start/stop hysteresis to limit hunting near center.
        self.yaw_stop_px = 10.0
        self.yaw_start_px = 15.0
        self._yaw_turning = False
        self._yaw_control_time = None
        self.angular_deadzone = 0.02
        self.angular_smooth = 0.42
        self.yaw_err_smooth = 0.55
        self.brake_zone_px = 55 * _SX
        self.linear_smooth = 0.55
        self.linear_deadzone = 0.02
        self._yaw_err_filt = 0.0
        self._yaw_err_prev = 0.0
        self._lost_hold_until = 0.0

        self.x_stop_deadband = 10 * _SX
        self.y_stop_deadband = 30 * _SY
        self.x_release_deadband = 18 * _SX
        self.y_release_deadband = 48 * _SY
        self.x_align_deadband = 10 * _SX
        self.align_max_angular_z = 0.35
        self.align_angular_deadzone = 0.06
        self.align_yaw_scale = 0.6
        self.align_angular_smooth = 0.35
        self.yaw_scale = 0.70
        self.x_center_first = 20 * _SX
        self.fine_dist_zone = 40 * _SY
        self.fine_max_linear_x = 0.10
        self.fine_max_linear_x_rev = 0.06
        self.fine_max_angular_z = 0.40
        # Far: prefer approach over hunting yaw.
        self.far_approach_dist_base = 50.0
        self.far_x_gate_base = 90.0
        self._parked = False

        self.rgb_pub = self.create_publisher(RGBStates, 'ros_robot_controller/set_rgb', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)

        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)

        self._srv_group = ReentrantCallbackGroup()
        self._img_group = MutuallyExclusiveCallbackGroup()

        self.enter_srv = self.create_service(
            Trigger, '~/enter', self.enter_srv_callback, callback_group=self._srv_group)
        self.exit_srv = self.create_service(
            Trigger, '~/exit', self.exit_srv_callback, callback_group=self._srv_group)
        self.set_running_srv = self.create_service(
            SetBool, '~/set_running', self.set_running_srv_callback, callback_group=self._srv_group)
        self.set_target_color_srv = self.create_service(
            SetPoint, '~/set_target_color', self.set_target_color_srv_callback,
            callback_group=self._srv_group)
        self.get_target_color_srv = self.create_service(
            Trigger, '~/get_target_color', self.get_target_color_srv_callback,
            callback_group=self._srv_group)
        self.set_threshold_srv = self.create_service(
            SetFloat64, '~/set_threshold', self.set_threshold_srv_callback,
            callback_group=self._srv_group)
        self.set_chassis_following_srv = self.create_service(
            SetBool, '~/set_chassis_following', self.set_chassis_following_callback,
            callback_group=self._srv_group)
        self.create_service(
            SetString, '~/set_large_model_target_color',
            self.set_large_model_target_color_srv_callback, callback_group=self._srv_group)
        self.tracker = None

        self.heart = Heart(self, self.name + '/heartbeat', 5, self._on_heartbeat_timeout)
        if not self.has_parameter('debug'):
            self.declare_parameter('debug', False)
        self.debug = bool(self.get_parameter('debug').value)
        if not self.has_parameter('display'):
            self.declare_parameter('display', False)
        self.display = bool(self.get_parameter('display').value)

        self.img_w = IMG_W
        self.img_h = IMG_H
        if not self.has_parameter('x_stop'):
            self.declare_parameter('x_stop', float(self.img_w / 2.0))
        if not self.has_parameter('y_stop'):
            self.declare_parameter('y_stop', float(135.0 * _SY))
        self.x_stop = float(self.get_parameter('x_stop').value)
        self.y_stop = float(self.get_parameter('y_stop').value)
        self._debug_auto_timer = None

        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'node started')

        self.last_linear_x = 0.0
        self.last_angular_z = 0.0
        self._yaw_turning = False
        self._yaw_control_time = None
        self._parked = False
        self.exit_allowed = True

        self._worker = threading.Thread(target=self._process_loop, daemon=True)
        self._worker.start()

        self.get_logger().info(
            f'camera={int(self.img_w)}x{int(self.img_h)} '
            f'(MICROROS_CAMERA_*), x_stop={self.x_stop:.0f}, y_stop={self.y_stop:.0f}')
        self.get_logger().info(
            f'debug mode: {self.debug}, display={self.display}')
        if self.display:
            threading.Thread(target=self.opencv_loop, daemon=True).start()
        if self.debug:
            self._debug_auto_timer = self.create_timer(1.0, self._debug_auto_start)

    def _reset_motion_state(self):
        self.pid_yaw.clear()
        self.pid_dist.clear()
        self.last_linear_x = 0.0
        self.last_angular_z = 0.0
        self._yaw_turning = False
        self._yaw_control_time = None
        self._yaw_err_filt = 0.0
        self._yaw_err_prev = 0.0
        self._lost_hold_until = 0.0
        self._parked = False

    def _on_heartbeat_timeout(self, heart):
        if self.debug:
            return
        if self.exit_allowed:
            self.exit_srv_callback(request=Trigger.Request(), response=Trigger.Response())

    def _debug_auto_start(self):
        if self._debug_auto_timer is not None:
            self._debug_auto_timer.cancel()
            self.destroy_timer(self._debug_auto_timer)
            self._debug_auto_timer = None
        self.enter_srv_callback(Trigger.Request(), Trigger.Response())
        req = SetBool.Request()
        req.data = True
        self.set_running_srv_callback(req, SetBool.Response())

    def set_chassis_following_callback(self, request, response):
        with self.lock:
            self.chassis_following_enabled = request.data
            if not self.chassis_following_enabled:
                self.send_twist(0, 0, 0)
                self._reset_motion_state()
            response.success = True
            response.message = "Chassis tracking {}".format(
                "enabled" if request.data else "disabled")
        self.get_logger().info(response.message)
        return response

    def get_node_state(self, request, response):
        response.success = True
        return response

    def opencv_loop(self):
        cv2.namedWindow("result")
        cv2.setMouseCallback("result", self.mouse_callback)
        while rclpy.ok() and not self._worker_stop.is_set():
            try:
                image = self.image_queue.get(block=True, timeout=0.1)
                result = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                cv2.imshow("result", result)
                k = cv2.waitKey(1)
                if k == ord('q'):
                    break
            except queue.Empty:
                pass
            except Exception as e:
                self.get_logger().error(f"OpenCV thread error: {e}")
        cv2.destroyAllWindows()

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.get_logger().info("click x:{} y:{}".format(x, y))
            msg = SetPoint.Request()
            if self.image_height is not None and self.image_width is not None:
                msg.data.x = x / self.image_width
                msg.data.y = y / self.image_height
                self.set_target_color_srv_callback(msg, SetPoint.Response())

    def send_twist(self, linear_x, linear_y, angular_z):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.linear.y = float(linear_y)
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(twist)

    def publish_rgb(self, r, g, b):
        msg = RGBStates()
        state1 = RGBState(index=1, red=int(r), green=int(g), blue=int(b))
        state2 = RGBState(index=2, red=int(r), green=int(g), blue=int(b))
        msg.states = [state1, state2]
        self.rgb_pub.publish(msg)

    def smooth_value(self, current_value, previous_value, alpha):
        return alpha * current_value + (1 - alpha) * previous_value

    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        except Exception:
            return
        if self._frame_queue.full():
            try:
                self._frame_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self._frame_queue.put_nowait(cv_image)
        except queue.Full:
            pass

    def _process_loop(self):
        while not self._worker_stop.is_set():
            try:
                rgb_image = self._frame_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self._process_frame(rgb_image)
            except Exception as e:
                self.get_logger().warn(f'tracking process error: {e}')
                try:
                    self.send_twist(0.0, 0.0, 0.0)
                except Exception:
                    pass

    def _process_frame(self, rgb_image):
        h, w = rgb_image.shape[:2]
        result_image = rgb_image.copy()
        target_pos = None

        with self.lock:
            self.image_height = h
            self.image_width = w
            color_picker = self.color_picker
            set_model = self.set_model
            tracker = self.tracker
            threshold = self.threshold
            target_name = self.__target_color

        if color_picker is not None:
            with self.lock:
                if self.color_picker is not None:
                    target_color, result_image = self.color_picker(rgb_image, result_image)
                    if target_color is not None:
                        self.color_picker = None
                        self.tracker = ObjectTracker(target_color, None, False)
                        self._reset_motion_state()
                        self.publish_rgb(
                            target_color[1][0], target_color[1][1], target_color[1][2])
                        self.is_running = True
                        self.set_model = False
                        tracker = self.tracker
        elif set_model:
            with self.lock:
                if self.set_model and target_name is not None:
                    try:
                        self.tracker = ObjectTracker(None, target_name, True)
                        self._reset_motion_state()
                    except Exception as e:
                        self.get_logger().error(str(e))
                        self.tracker = None
                    self.set_model = False
                    tracker = self.tracker
                    self.get_logger().info("tracker initialized: {}".format(tracker))
        elif tracker is not None:
            try:
                result_image, target_pos, _ = tracker(rgb_image, result_image, threshold)
            except Exception as e:
                self.get_logger().error(str(e))

        with self.lock:
            if self.is_running and self.chassis_following_enabled:
                if target_pos:
                    x, y = target_pos
                    self.control_chassis(x, y)
                    self.last_target_time = time.time()
                else:
                    self.handle_target_lost_chassis()
                    if time.time() - self.last_target_time > 5 and self.exit_funcation:
                        self.get_logger().info("no target for 5 seconds, exiting")
                        self.exit_funcation = False
                        self.exit_srv_callback(Trigger.Request(), Trigger.Response())
            elif self.chassis_following_enabled:
                self.send_twist(0, 0, 0)
            else:
                self.send_twist(0, 0, 0)

        if self.display:
            if self.image_queue.full():
                try:
                    self.image_queue.get_nowait()
                except queue.Empty:
                    pass
            try:
                self.image_queue.put_nowait(result_image)
            except queue.Full:
                pass
        try:
            self.result_publisher.publish(
                self.bridge.cv2_to_imgmsg(result_image, "rgb8"))
        except Exception:
            pass

    def handle_target_lost_chassis(self):
        self.send_twist(0.0, 0.0, 0.0)
        self._reset_motion_state()

    def control_chassis(self, x, y):
        self._lost_hold_until = 0.0
        w = float(self.image_width or self.img_w)
        h = float(self.image_height or self.img_h)
        sx = w / self.img_w if self.img_w else 1.0
        sy = h / self.img_h if self.img_h else 1.0
        x_stop = self.x_stop * (w / self.img_w) if self.img_w else w * 0.5
        y_stop = self.y_stop * (h / self.img_h) if self.img_h else h * (135.0 / 240.0)
        x_db = self.x_stop_deadband * sx
        y_db = self.y_stop_deadband * sy
        x_rel = self.x_release_deadband * sx
        y_rel = self.y_release_deadband * sy
        x_gate = self.x_center_first * sx

        yaw_error = x - x_stop
        dist_error = y_stop - y  # >0 目标偏远 → 前进

        # x/y 都到位：刹停
        if abs(yaw_error) <= x_db and abs(dist_error) <= y_db:
            self._parked = True
            self.pid_yaw.clear()
            self.pid_dist.clear()
            self.last_angular_z = 0.0
            self._yaw_turning = False
            self._yaw_control_time = None
            self.last_linear_x = 0.0
            self._yaw_err_prev = yaw_error
            self.send_twist(0.0, 0.0, 0.0)
            return

        if self._parked:
            if abs(yaw_error) <= x_rel and abs(dist_error) <= y_rel:
                self.pid_yaw.clear()
                self.pid_dist.clear()
                self.last_angular_z = 0.0
                self._yaw_turning = False
                self._yaw_control_time = None
                self.last_linear_x = 0.0
                self.send_twist(0.0, 0.0, 0.0)
                return
            self._parked = False

        self._yaw_err_prev = yaw_error

        # --- yaw: current measurement, hysteresis, time-based acceleration ---
        # Do not cascade error/output low-pass: lag keeps turning past center.
        error_base = yaw_error * _BASE_W / w
        dist_base = dist_error * _BASE_H / h
        now = time.monotonic()
        if self._yaw_control_time is None:
            dt = 0.03
        else:
            dt = max(0.001, min(now - self._yaw_control_time, 0.10))
        self._yaw_control_time = now

        if abs(error_base) <= self.yaw_stop_px:
            self._yaw_turning = False
        elif abs(error_base) >= self.yaw_start_px:
            self._yaw_turning = True

        angular_z = 0.0
        if self._yaw_turning:
            # RGB x increases right; ROS +yaw turns left.
            desired = -self.yaw_kp_base * error_base
            cap = self.yaw_max_rate
            if dist_base > 40.0:
                cap = min(cap, self.yaw_far_max_rate)
            desired = common.set_range(desired, -cap, cap)
            previous = self.last_angular_z
            if previous * desired < 0.0:
                angular_z = 0.0
            elif abs(desired) <= abs(previous):
                angular_z = desired
            else:
                step = self.yaw_accel * dt
                angular_z = previous + common.set_range(
                    desired - previous, -step, step)
            angular_z = common.set_range(angular_z, -cap, cap)
        self.pid_yaw.clear()
        self.last_angular_z = angular_z

        # --- linear: independent distance deadband; far → wider gate ---
        far = dist_base > self.far_approach_dist_base
        x_gate_eff = (self.far_x_gate_base * (w / _BASE_W)) if far else x_gate

        linear_x = 0.0
        if abs(dist_error) <= y_db:
            self.pid_dist.clear()
            self.last_linear_x = 0.0
            linear_x = 0.0
        elif abs(yaw_error) <= x_gate_eff:
            self.pid_dist.SetPoint = y_stop
            self.pid_dist.update(y)
            lin = self.pid_dist.output
            if abs(dist_error) <= self.fine_dist_zone * sy:
                max_fwd = self.fine_max_linear_x
                max_rev = self.fine_max_linear_x_rev
            else:
                max_fwd = self.max_linear_x
                max_rev = self.max_linear_x_rev
            if lin >= 0.0:
                linear_x = common.set_range(lin, 0.0, max_fwd)
            else:
                linear_x = common.set_range(lin, -max_rev, 0.0)
            if far:
                align = 1.0 - min(1.0, abs(yaw_error) / max(x_gate_eff, 1.0))
                linear_x *= (0.75 + 0.25 * align)
            else:
                align = 1.0 - min(1.0, abs(yaw_error) / max(x_gate_eff, 1.0))
                linear_x *= (0.35 + 0.65 * align)
            ld = self.linear_deadzone
            if abs(linear_x) < ld:
                linear_x *= abs(linear_x) / max(ld, 1e-6)
            linear_x = self.smooth_value(
                linear_x, self.last_linear_x, self.linear_smooth)
            self.last_linear_x = linear_x
        else:
            self.pid_dist.clear()
            linear_x = self.smooth_value(0.0, self.last_linear_x, self.linear_smooth)
            self.last_linear_x = linear_x

        self.send_twist(linear_x, 0.0, angular_z)

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mobject tracking enter\033[0m')
        with self.lock:
            self.is_running = False
            self.threshold = 0.5
            self.tracker = None
            self.color_picker = None
            self.chassis_following_enabled = False
            self._reset_motion_state()
            self.pwm_controller(ENTER_POSE)
            self.publish_rgb(0, 0, 0)
            self.exit_allowed = True
            self.exit_funcation = False

            if self.image_sub is None:
                self.image_sub = self.create_subscription(
                    Image, 'usb_cam/image_raw', self.image_callback, 1,
                    callback_group=self._img_group)

            self.heart.heartbeat_stamp = 0

        response.success = True
        response.message = "Enter succeeded"
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mobject tracking exit\033[0m')
        with self.lock:
            if not self.exit_allowed:
                self.get_logger().info("exit blocked")
                response.success = True
                response.message = "Exit blocked"
                return response

            self.exit_allowed = False
            try:
                if self.image_sub is not None:
                    self.destroy_subscription(self.image_sub)
                    self.image_sub = None
            except Exception as e:
                self.get_logger().error(str(e))

            self.is_running = False
            self.color_picker = None
            self.tracker = None
            self.chassis_following_enabled = False
            self.send_twist(0, 0, 0)
            self._reset_motion_state()
            self.threshold = 0.5
            self.publish_rgb(0, 0, 0)
            self.pwm_controller(EXIT_POSE)

            self.heart.heartbeat_stamp = 0

        response.success = True
        response.message = "Exit succeeded"
        return response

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
        self.servo_pub.publish(msg)

    def set_target_color_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mset target color\033[0m')
        with self.lock:
            self.set_model = False
            x, y = request.data.x, request.data.y
            if x == -1 and y == -1:
                self.color_picker = None
                self.tracker = None
                self.is_running = False
                self.send_twist(0, 0, 0)
                self._reset_motion_state()
                self.publish_rgb(0, 0, 0)
            else:
                self.tracker = None
                self.color_picker = ColorPicker(request.data, 10)
                self._reset_motion_state()
        response.success = True
        response.message = "Target color set successfully"
        return response

    def set_large_model_target_color_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mset target color from large model\033[0m')
        with self.lock:
            target_color_name = request.data.lower()
            lab_data = _get_lab_data()
            if target_color_name not in _RANGE_RGB:
                response.success = False
                response.message = "Invalid color: '{}'. Valid colors: {}".format(
                    target_color_name, ", ".join(_RANGE_RGB.keys()))
                return response
            if target_color_name not in lab_data:
                response.success = False
                response.message = "LAB config missing for '{}'".format(target_color_name)
                return response

            try:
                self.tracker = ObjectTracker(None, target_color_name, True)
            except Exception as e:
                response.success = False
                response.message = str(e)
                return response

            self.__target_color = target_color_name
            self.set_model = False
            self.is_running = True
            self._reset_motion_state()
            self.chassis_following_enabled = True
            self.exit_funcation = True
            self.last_target_time = time.time()

            self.get_logger().info("chassis tracking enabled")
            self.publish_rgb(*_RANGE_RGB[target_color_name])

            response.success = True
            response.message = "Target color set to '{}', chassis tracking enabled".format(
                target_color_name)
        return response

    def get_target_color_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mget target color\033[0m')
        response.success = False
        response.message = "Get target color"
        with self.lock:
            if self.tracker is not None and hasattr(self.tracker, 'target_rgb'):
                response.success = True
                rgb = self.tracker.target_rgb
                response.message = "{},{},{}".format(int(rgb[0]), int(rgb[1]), int(rgb[2]))
        return response

    def set_running_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mset running state\033[0m')
        with self.lock:
            self.is_running = request.data
            if self.is_running:
                self.chassis_following_enabled = True
                if self.tracker is None and self.__target_color is not None:
                    try:
                        self.tracker = ObjectTracker(None, self.__target_color, True)
                        self.publish_rgb(*_RANGE_RGB[self.__target_color])
                    except Exception as e:
                        self.get_logger().error(str(e))
                self._reset_motion_state()
                self.last_target_time = time.time()
            else:
                self.chassis_following_enabled = False
                self.send_twist(0, 0, 0)
                self._reset_motion_state()
        response.success = True
        response.message = "Running state set successfully"
        return response

    def set_threshold_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mset threshold\033[0m')
        with self.lock:
            self.threshold = request.data
        response.success = True
        response.message = "Threshold set successfully"
        return response

    def destroy_node(self):
        self._worker_stop.set()
        try:
            self.send_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        self.heart.destroy()
        super().destroy_node()


def main():
    node = OjbectTrackingNode('object_tracking')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        try:
            executor.shutdown()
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


if __name__ == "__main__":
    main()
