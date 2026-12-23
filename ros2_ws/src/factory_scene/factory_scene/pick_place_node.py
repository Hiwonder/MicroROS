import json
import os
import queue
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from interfaces.srv import SetBox, SetString
from rclpy.node import Node
from ros_robot_controller_msgs.msg import PWMServoState, SetPWMServoState
from sdk.pid import PID
import sdk.yaml_handle as yaml_handle
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

SERVO_ARM = 1
SERVO_GRIPPER = 2

ARM_DOWN = 1200
ARM_UP = 1800
GRIP_CLOSE = 1700
GRIP_OPEN = 2200

IMG_SIZE = (320, 240)
ROI_W = int(IMG_SIZE[0] * 0.9)
ROI_H = int(IMG_SIZE[1] * 0.8)

DEFAULT_IMG_CENTER_X = IMG_SIZE[0] // 2
DEFAULT_PICK_Y_THRESHOLD = 160
DEFAULT_APPROACH_Y_MIN = 70
CALIB_STABLE_FRAMES = 15
CALIB_SETTLE_SEC = 0.5
APPROACH_START_MARGIN = 35
APPROACH_SPEED = 0.05
RETREAT_SPEED = 0.05
PICK_RETREAT_SPEED = 0.08
PLACE_RETREAT_SPEED = 0.08
PLACE_FORWARD_SPEED = 0.06
PLACE_FORWARD_DURATION = 2.0
PLACE_APPROACH_TIMEOUT = 45.0
BOX_EXPAND_PX = 24
SRC_CONFIG_PATH = '/home/ubuntu/ros2_ws/src/factory_scene/config/pick_config.yaml'
KNOWN_COLORS = ('red', 'green', 'blue')
PLACE_COLORS = ('red', 'green', 'blue', 'yellow')
PLACE_FORWARD_KEY = 'forward'
PLACE_DROP_KEY = 'drop'
DEFAULT_PLACE_FORWARD_SPEED = PLACE_FORWARD_SPEED
DEFAULT_PLACE_FORWARD_DURATION = PLACE_FORWARD_DURATION
BUSY_STATES = (
    'TRACKING', 'APPROACHING', 'PICKING', 'PLACING',
    'PLACE_APPROACHING', 'PLACE_FORWARD', 'PLACE_TRACKING',
    'CALIBRATING', 'PLACE_CALIBRATING',
)


def resolve_config_path(preferred=''):
    if preferred and os.path.isfile(preferred):
        return preferred
    if os.path.isfile(SRC_CONFIG_PATH):
        return SRC_CONFIG_PATH
    try:
        share = get_package_share_directory('factory_scene')
        share_path = os.path.join(share, 'config', 'pick_config.yaml')
        if os.path.isfile(share_path):
            return share_path
    except Exception:
        pass
    return SRC_CONFIG_PATH


class FactoryPickPlace(Node):
    def __init__(self):
        super().__init__('factory_pick_place', namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.declare_parameter('debug', False)
        self.declare_parameter('place_debug', False)
        self.declare_parameter('display', False)
        self.declare_parameter('display_fps', 30.0)
        self.declare_parameter('config_path', SRC_CONFIG_PATH)
        self.declare_parameter('verify_pick', True)
        self.debug = bool(self.get_parameter('debug').value)
        self.place_debug = bool(self.get_parameter('place_debug').value)
        self.display = bool(self.get_parameter('display').value)
        self.verify_pick = bool(self.get_parameter('verify_pick').value)
        display_fps = max(1.0, float(self.get_parameter('display_fps').value))
        self.display_period = 1.0 / display_fps
        self.next_display_at = 0.0
        self.config_path = resolve_config_path(str(self.get_parameter('config_path').value))

        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        self.lab_data = raw_data.get('lab', {}).get('Mono', {})
        self.target_color = None
        self.target_color_name = None
        self.target_mode = None
        self.target_box = None
        self.calibrated = False

        self.img_center_x = DEFAULT_IMG_CENTER_X
        self.pick_y_threshold = DEFAULT_PICK_Y_THRESHOLD
        self.approach_y_min = DEFAULT_APPROACH_Y_MIN
        self.place_img_center_x = DEFAULT_IMG_CENTER_X
        self.place_y_threshold = DEFAULT_PICK_Y_THRESHOLD
        self.place_forward_speed = DEFAULT_PLACE_FORWARD_SPEED
        self.place_forward_duration = DEFAULT_PLACE_FORWARD_DURATION
        self.place_calibrated = False
        self.place_pid = PID(P=0.012, I=0.0, D=0.0)
        self.place_pid.SetPoint = self.place_img_center_x
        self._load_pick_config()
        if os.path.isfile(self.config_path):
            self.calibrated = True

        self.bridge = CvBridge()

        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.cmd_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.img_pub = self.create_publisher(Image, '~/image_result', 1)
        self.picked_pub = self.create_publisher(Bool, '~/picked', 1)
        self.state_pub = self.create_publisher(String, '~/state_topic', 1)
        self.gripper_status_pub = self.create_publisher(String, '~/gripper_status', 1)

        self.image_sub = self.create_subscription(
            Image, 'usb_cam/image_raw', self.image_callback, 1)

        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)
        self.create_service(SetString, '~/place', self.place_callback)
        self.create_service(SetString, '~/set_target_color', self.set_target_color_callback)
        self.create_service(SetBox, '~/set_target_box', self.set_target_box_callback)
        self.create_service(Trigger, '~/get_status', self.get_status_callback)
        self.create_service(SetString, '~/calibrate_place', self.calibrate_place_callback)

        self.running = False
        self.state = 'IDLE'
        self.state_timer = 0.0
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self.has_picked = False
        self.held_color = None
        self.place_mode = None
        self.place_color_name = None
        self.place_color = None
        self.last_error = ''
        self._calib_samples = []
        self._pick_grip_sent = False
        self._pick_arm_sent = False
        self._pick_hold_sent = False
        self._place_arm_sent = False
        self._place_grip_sent = False
        self._last_found = False
        self._status_dirty = True

        self.pid_angular = PID(P=0.012, I=0.0, D=0.0)
        self.pid_angular.SetPoint = self.img_center_x

        self._init_timer = self.create_timer(1.0, self._init_servos)
        self._status_timer = self.create_timer(1.0, self._status_heartbeat)

        self.img_queue = queue.Queue(maxsize=2)
        self.thread = threading.Thread(target=self.main_loop, daemon=True)
        self.thread.start()

        mode = 'normal'
        if self.debug or self.place_debug:
            mode = f'debug pick={self.debug} place={self.place_debug}'
        self.get_logger().info(
            f'\033[1;32mFactory pick/place ready ({mode}) '
            f'pick=({self.img_center_x},{self.pick_y_threshold}) '
            f'place=({self.place_img_center_x},{self.place_y_threshold}) '
            f'fwd={self.place_forward_duration}s\033[0m')
        self._publish_gripper_status(force=True)

    def _load_pick_config(self):
        if not os.path.isfile(self.config_path):
            self.get_logger().warn(
                f'\033[1;33mPick config missing, using defaults: {self.config_path}\033[0m')
            return
        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                data = yaml.load(f, Loader=yaml.FullLoader) or {}
            self.img_center_x = int(data.get('img_center_x', DEFAULT_IMG_CENTER_X))
            self.pick_y_threshold = int(data.get('pick_y_threshold', DEFAULT_PICK_Y_THRESHOLD))
            self.approach_y_min = int(data.get('approach_y_min', DEFAULT_APPROACH_Y_MIN))
            self.place_img_center_x = int(data.get('place_img_center_x', self.img_center_x))
            self.place_y_threshold = int(data.get('place_y_threshold', self.pick_y_threshold))
            self.place_forward_speed = float(data.get('place_forward_speed', DEFAULT_PLACE_FORWARD_SPEED))
            self.place_forward_duration = float(data.get('place_forward_duration', DEFAULT_PLACE_FORWARD_DURATION))
            self.place_calibrated = bool(data.get('place_calibrated', False))
            if 'place_img_center_x' in data and 'place_y_threshold' in data:
                self.place_calibrated = True
            self.place_pid.SetPoint = self.place_img_center_x
            self.get_logger().info(
                f'\033[1;36mLoaded pick/place config: {self.config_path}\033[0m')
        except Exception as e:
            self.get_logger().error(f'Load pick config failed: {e}')

    def _save_pick_config(self):
        data = {
            'img_center_x': int(self.img_center_x),
            'pick_y_threshold': int(self.pick_y_threshold),
            'approach_y_min': int(self.approach_y_min),
            'place_img_center_x': int(self.place_img_center_x),
            'place_y_threshold': int(self.place_y_threshold),
            'place_forward_speed': float(self.place_forward_speed),
            'place_forward_duration': float(self.place_forward_duration),
            'place_calibrated': bool(self.place_calibrated),
        }
        try:
            os.makedirs(os.path.dirname(self.config_path), exist_ok=True)
            with open(self.config_path, 'w', encoding='utf-8') as f:
                yaml.dump(data, f, default_flow_style=False, allow_unicode=True, sort_keys=False)
            self.calibrated = True
            self.get_logger().info(
                f'\033[1;32mSaved pick config → {self.config_path} '
                f'(center_x={self.img_center_x}, pick_y={self.pick_y_threshold})\033[0m')
            return True
        except Exception as e:
            self.get_logger().error(f'Save pick config failed: {e}')
            return False

    def _is_busy(self):
        return self.state in BUSY_STATES

    def _reject_if_busy(self, resp):
        if not self._is_busy():
            return False
        resp.success = False
        resp.message = f'busy: {self.state}'
        return True

    def _status_payload(self):
        gripper = 'closed' if self.grip_pos <= (GRIP_CLOSE + GRIP_OPEN) // 2 else 'open'
        arm = 'up' if self.arm_pos >= (ARM_DOWN + ARM_UP) // 2 else 'down'
        box = None
        if self.target_box is not None:
            box = [int(v) for v in self.target_box]
        busy = self._is_busy()
        ready = (not busy) and self.state in ('IDLE', 'WAIT_TARGET', 'FAILED')
        return {
            'state': self.state,
            'busy': busy,
            'ready': ready,
            'holding': bool(self.has_picked),
            'held_color': self.held_color,
            'gripper': {'status': gripper, 'pwm': int(self.grip_pos)},
            'arm': {'status': arm, 'pwm': int(self.arm_pos)},
            'target_mode': self.target_mode,
            'target_color': self.target_color_name,
            'target_box': box,
            'place_mode': self.place_mode,
            'place_color': self.place_color_name,
            'calibrated': bool(self.calibrated),
            'place_calibrated': bool(self.place_calibrated),
            'calib': {
                'img_center_x': int(self.img_center_x),
                'pick_y_threshold': int(self.pick_y_threshold),
                'approach_y_min': int(self.approach_y_min),
                'place_img_center_x': int(self.place_img_center_x),
                'place_y_threshold': int(self.place_y_threshold),
                'place_forward_speed': float(self.place_forward_speed),
                'place_forward_duration': float(self.place_forward_duration),
            },
            'last_error': self.last_error or '',
        }

    def _publish_gripper_status(self, force=False):
        if not force and not self._status_dirty:
            return
        msg = String()
        msg.data = json.dumps(self._status_payload(), ensure_ascii=False)
        self.gripper_status_pub.publish(msg)
        self._status_dirty = False

    def _status_heartbeat(self):
        self._publish_gripper_status(force=True)

    def _mark_status_dirty(self):
        self._status_dirty = True
        self._publish_gripper_status(force=True)

    def _goto_place_pose(self, duration=0.5):
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self._set_servos(
            [SERVO_ARM, ARM_DOWN],
            [SERVO_GRIPPER, GRIP_OPEN],
            duration=duration)

    def _enter_calibrate(self):
        self._stop_body()
        self.state = 'CALIBRATING'
        self.state_timer = time.time()
        self._calib_samples = []
        self._goto_place_pose(duration=0.5)
        self._publish_state()
        self.get_logger().info(
            '\033[1;33mCALIBRATE: holding place pose, put block '
            'in gripper center...\033[0m')

    def _enter_place_calibrate(self):
        self._stop_body()
        self.state = 'PLACE_CALIBRATING'
        self.state_timer = time.time()
        self._calib_samples = []
        self._goto_place_pose(duration=0.5)
        self.running = True
        self._publish_state()
        color = self.place_color_name or 'marker'
        self.get_logger().info(
            f'\033[1;33mPLACE CALIBRATE: arm down, put {color} marker '
            f'in gripper center (or at drop line)...\033[0m')

    def calibrate_place_callback(self, req, resp):
        if self._reject_if_busy(resp):
            return resp
        color_name = (req.data or '').strip().lower()
        if color_name not in PLACE_COLORS:
            resp.success = False
            resp.message = 'calibrate_place color: red|green|blue|yellow'
            return resp
        color = self.lab_data.get(color_name)
        if color is None:
            resp.success = False
            resp.message = f'unknown color: {color_name}'
            return resp
        self.place_mode = 'color'
        self.place_color_name = color_name
        self.place_color = color
        self.has_picked = False
        self._enter_place_calibrate()
        resp.success = True
        resp.message = f'place calibrating with {color_name}'
        return resp

    def init_finish_callback(self, req, resp):
        resp.success = True
        return resp

    def get_status_callback(self, req, resp):
        resp.success = True
        resp.message = json.dumps(self._status_payload(), ensure_ascii=False)
        return resp

    def set_running_callback(self, req, resp):
        if self.state in ('CALIBRATING', 'PLACE_CALIBRATING'):
            resp.success = True
            resp.message = 'calibrating'
            return resp
        self.running = req.data
        if req.data:
            self.state = 'TRACKING'
            self.has_picked = False
            resp.message = 'started'
        else:
            self.state = 'IDLE'
            self._stop_body()
            resp.message = 'stopped'
        resp.success = True
        self._publish_state()
        return resp

    def place_callback(self, req, resp):
        if self._reject_if_busy(resp):
            return resp
        if not self.has_picked:
            resp.success = False
            resp.message = 'not holding'
            self.last_error = resp.message
            self._mark_status_dirty()
            return resp
        self.last_error = ''
        target = (req.data or '').strip().lower()
        if not target and self.held_color:
            target = self.held_color
        if target in PLACE_COLORS:
            color = self.lab_data.get(target)
            if color is None:
                resp.success = False
                resp.message = f'unknown place color: {target}'
                self.last_error = resp.message
                self._mark_status_dirty()
                return resp
            self.place_mode = 'color'
            self.place_color_name = target
            self.place_color = color
            self.running = True
            if self.place_debug and not self.place_calibrated:
                self._enter_place_calibrate()
                resp.success = True
                resp.message = f'place calibrating then place {target}'
            else:
                self.state = 'PLACE_TRACKING'
                self.state_timer = time.time()
                resp.success = True
                resp.message = f'place color {target}'
        elif target in (PLACE_FORWARD_KEY, 'shipping'):
            self.place_mode = 'forward'
            self.place_color_name = None
            self.place_color = None
            self.state = 'PLACE_FORWARD'
            self.state_timer = time.time()
            self.running = True
            resp.success = True
            resp.message = 'place forward'
        elif target in (PLACE_DROP_KEY, ''):
            self.place_mode = 'drop'
            self.place_color_name = None
            self.place_color = None
            self.state = 'PLACING'
            self.state_timer = time.time()
            self._place_arm_sent = False
            self._place_grip_sent = False
            self.running = True
            resp.success = True
            resp.message = 'place drop'
        else:
            resp.success = False
            resp.message = 'place target: red|green|blue|yellow|forward|drop'
            self.last_error = resp.message
            self._mark_status_dirty()
            return resp
        self._publish_state()
        self.get_logger().info(f'\033[1;33mPlace: {resp.message}\033[0m')
        return resp

    def set_target_color_callback(self, req, resp):
        if self._reject_if_busy(resp):
            return resp
        if self.has_picked:
            resp.success = False
            resp.message = 'already holding; place first'
            self.last_error = resp.message
            self._mark_status_dirty()
            return resp
        color_name = req.data.strip().lower()
        color = self.lab_data.get(color_name)
        if color is None:
            resp.success = False
            resp.message = f'unknown color: {color_name}'
            self.last_error = resp.message
            self._mark_status_dirty()
            return resp
        self._stop_body()
        self.target_color = color
        self.target_color_name = color_name
        self.target_mode = 'color'
        self.target_box = None
        self.running = True
        self.has_picked = False
        self.last_error = ''
        if self.debug and not self.calibrated:
            self._enter_calibrate()
            resp.message = f'calibrating then pick {color_name}'
        else:
            self.state = 'TRACKING'
            self._publish_state()
            resp.message = f'set to {color_name}'
        resp.success = True
        self.get_logger().info(f'\033[1;36mTarget color: {color_name} ({resp.message})\033[0m')
        return resp

    def set_target_box_callback(self, req, resp):
        if self._reject_if_busy(resp):
            return resp
        if self.has_picked:
            resp.success = False
            resp.message = 'already holding; place first'
            self.last_error = resp.message
            self._mark_status_dirty()
            return resp
        xmin, ymin, xmax, ymax = int(req.x_min), int(req.y_min), int(req.x_max), int(req.y_max)
        if xmax <= xmin or ymax <= ymin:
            resp.success = False
            resp.message = 'invalid box'
            self.last_error = resp.message
            self._mark_status_dirty()
            return resp
        xmin = max(0, min(IMG_SIZE[0] - 1, xmin))
        xmax = max(0, min(IMG_SIZE[0] - 1, xmax))
        ymin = max(0, min(IMG_SIZE[1] - 1, ymin))
        ymax = max(0, min(IMG_SIZE[1] - 1, ymax))
        self._stop_body()
        self.target_box = (xmin, ymin, xmax, ymax)
        self.target_mode = 'box'
        self.target_color = None
        self.target_color_name = None
        self.running = True
        self.has_picked = False
        self.last_error = ''
        if self.debug and not self.calibrated:
            self._enter_calibrate()
            resp.message = 'calibrating then pick box'
        else:
            self.state = 'TRACKING'
            self._publish_state()
            resp.message = f'box set {[xmin, ymin, xmax, ymax]}'
        resp.success = True
        self.get_logger().info(f'\033[1;36mTarget box: {self.target_box}\033[0m')
        return resp

    def image_callback(self, msg):
        if self.img_queue.full():
            try:
                self.img_queue.get_nowait()
            except queue.Empty:
                pass
        self.img_queue.put_nowait(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def _init_servos(self):
        self._goto_place_pose(duration=0.5)
        self._init_timer.cancel()
        self.get_logger().info(
            '\033[1;36mInit place pose (arm down, grip open)\033[0m')
        self._mark_status_dirty()

    def _stop_body(self):
        self.cmd_pub.publish(Twist())

    def _set_servos(self, *servos, duration=0.05):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for s in servos:
            st = PWMServoState()
            st.id = [int(s[0])]
            st.position = [int(s[1])]
            msg.state.append(st)
        self.pwm_pub.publish(msg)

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.picked_pub.publish(Bool(data=self.has_picked))
        self._mark_status_dirty()

    def main_loop(self):
        while rclpy.ok():
            try:
                img = self.img_queue.get(timeout=0.05)
            except queue.Empty:
                time.sleep(0.01)
                continue

            active = self.running or self.state in (
                'CALIBRATING', 'PLACE_CALIBRATING', 'PLACING', 'PLACE_TRACKING',
                'PLACE_APPROACHING', 'PLACE_FORWARD')
            if active:
                result = self.process(img)
            else:
                result = self._draw_overlays(img, img.shape[1], img.shape[0])
            self.img_pub.publish(self.bridge.cv2_to_imgmsg(result, 'bgr8'))
            if self.display:
                now = time.monotonic()
                if now >= self.next_display_at:
                    cv2.imshow('Factory Pick Place', result)
                    cv2.waitKey(1)
                    self.next_display_at = now + self.display_period

    def _color_mask(self, lab, color):
        mask = cv2.inRange(
            lab,
            (color['min'][0], color['min'][1], color['min'][2]),
            (color['max'][0], color['max'][1], color['max'][2]))
        eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        return dilated

    def _lock_color_from_box(self, lab):
                                                                      
        if self.target_box is None:
            return False
        xmin, ymin, xmax, ymax = self.target_box
        xmin = max(0, xmin - BOX_EXPAND_PX)
        ymin = max(0, ymin - BOX_EXPAND_PX)
        xmax = min(IMG_SIZE[0] - 1, xmax + BOX_EXPAND_PX)
        ymax = min(IMG_SIZE[1] - 1, ymax + BOX_EXPAND_PX)
        best_name, best_color, best_area = None, None, 0
        for name in KNOWN_COLORS:
            color = self.lab_data.get(name)
            if color is None:
                continue
            mask = self._color_mask(lab, color)
            region = mask[ymin:ymax + 1, xmin:xmax + 1]
            area = int(cv2.countNonZero(region))
            if area > best_area:
                best_area = area
                best_name = name
                best_color = color
        if best_color is None or best_area < 20:
            return False
        self.target_color = best_color
        self.target_color_name = best_name
        self.get_logger().info(
            f'\033[1;36mBox locked color={best_name} area={best_area}\033[0m')
        return True

    def _find_color_blob(self, lab, color, prefer_cx=None, prefer_cy=None, min_area=20):
        if color is None:
            return False, 0, 0, 0
        dilated = self._color_mask(lab, color)
        roi_mask = np.zeros(IMG_SIZE[::-1], dtype=np.uint8)
        rx = (IMG_SIZE[0] - ROI_W) // 2
        ry = (IMG_SIZE[1] - ROI_H) // 2
        cv2.rectangle(roi_mask, (rx, ry), (rx + ROI_W, ry + ROI_H), 255, -1)
        dilated = cv2.bitwise_and(dilated, dilated, mask=roi_mask)
        contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
        if not contours:
            return False, 0, 0, 0
        valid = [(cv2.contourArea(c), c) for c in contours if cv2.contourArea(c) > min_area]
        if not valid:
            return False, 0, 0, 0

        def score(item):
            (cx, cy), _ = cv2.minEnclosingCircle(item[1])
            if prefer_cx is not None:
                return abs(prefer_cx - cx) + abs(prefer_cy - cy)
            return abs(self.img_center_x - cx)

        best = min(valid, key=score)
        (cx, cy), radius = cv2.minEnclosingCircle(best[1])
        return True, int(cx), int(cy), int(radius)

    def _find_target(self, lab):
        if self.target_mode == 'box' and self.target_color is None:
            if not self._lock_color_from_box(lab):
                return False, 0, 0, 0
        prefer_cx = prefer_cy = None
        if self.target_mode == 'box' and self.target_box is not None:
            prefer_cx = (self.target_box[0] + self.target_box[2]) // 2
            prefer_cy = (self.target_box[1] + self.target_box[3]) // 2
        return self._find_color_blob(lab, self.target_color, prefer_cx, prefer_cy)

    def _find_place_target(self, lab):
        return self._find_color_blob(lab, self.place_color, min_area=30)

    def process(self, img):
        h, w = img.shape[:2]
        resized = cv2.resize(img, IMG_SIZE, interpolation=cv2.INTER_NEAREST)
        blurred = cv2.GaussianBlur(resized, (3, 3), 3)
        lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)

        if self.state in ('PLACE_TRACKING', 'PLACE_APPROACHING', 'PLACE_CALIBRATING'):
            found, cx, cy, radius = self._find_place_target(lab)
        else:
            found, cx, cy, radius = self._find_target(lab)
        self._last_found = found

        if found:
            cx_orig = int(cx * w / IMG_SIZE[0])
            cy_orig = int(cy * h / IMG_SIZE[1])
            r_orig = int(radius * w / IMG_SIZE[0])
            cv2.circle(img, (cx_orig, cy_orig), r_orig, (0, 255, 0), 2)
            cv2.circle(img, (cx_orig, cy_orig), 3, (0, 0, 255), -1)

        if self.target_box is not None and self.state not in (
                'PLACE_TRACKING', 'PLACE_APPROACHING', 'PLACE_FORWARD', 'PLACING'):
            bx0 = int(self.target_box[0] * w / IMG_SIZE[0])
            by0 = int(self.target_box[1] * h / IMG_SIZE[1])
            bx1 = int(self.target_box[2] * w / IMG_SIZE[0])
            by1 = int(self.target_box[3] * h / IMG_SIZE[1])
            cv2.rectangle(img, (bx0, by0), (bx1, by1), (255, 0, 255), 2)

        if self.target_mode == 'box' and self.target_color is None and self.state == 'TRACKING':
            if not found:
                self.state = 'FAILED'
                self.last_error = 'box color lock failed'
                self.running = False
                self._stop_body()
                self._publish_state()
                self.get_logger().error('\033[1;31mBox color lock failed\033[0m')

        self._state_machine(found, cx, cy, radius)
        return self._draw_overlays(img, w, h)

    def _draw_overlays(self, img, w, h):
        rx_orig = int((IMG_SIZE[0] - ROI_W) // 2 * w / IMG_SIZE[0])
        ry_orig = int((IMG_SIZE[1] - ROI_H) // 2 * h / IMG_SIZE[1])
        rw_orig = int(ROI_W * w / IMG_SIZE[0])
        rh_orig = int(ROI_H * h / IMG_SIZE[1])
        cv2.rectangle(
            img, (rx_orig, ry_orig), (rx_orig + rw_orig, ry_orig + rh_orig), (255, 255, 0), 1)

        if self.state != 'IDLE':
            if self.state in ('PLACE_TRACKING', 'PLACE_APPROACHING', 'PLACE_CALIBRATING', 'PLACE_FORWARD', 'PLACING'):
                ref_x = int(self.place_img_center_x * w / IMG_SIZE[0])
                ref_y = int(self.place_y_threshold * h / IMG_SIZE[1])
                color = (255, 128, 0)
            else:
                ref_x = int(self.img_center_x * w / IMG_SIZE[0])
                ref_y = int(self.pick_y_threshold * h / IMG_SIZE[1])
                color = (0, 255, 255)
            cv2.line(img, (ref_x, 0), (ref_x, h), color, 2)
            cv2.line(img, (0, ref_y), (w, ref_y), color, 2)

        label = f'{self.state} holding={self.has_picked}'
        if self.place_color_name:
            label += f' place={self.place_color_name}'
        elif self.place_mode:
            label += f' place={self.place_mode}'
        elif self.target_color_name:
            label += f' color={self.target_color_name}'
        cv2.putText(img, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        if self.state == 'CALIBRATING':
            n = len(self._calib_samples)
            cv2.putText(
                img, f'CALIBRATING {n}/{CALIB_STABLE_FRAMES}',
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
        elif self.state == 'PLACE_CALIBRATING':
            n = len(self._calib_samples)
            cv2.putText(
                img, f'PLACE CALIB {n}/{CALIB_STABLE_FRAMES}',
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 128, 0), 2)
        elif self.state == 'WAIT_TARGET':
            cv2.putText(
                img, 'Put block on table ahead',
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
        elif self.state == 'FAILED':
            cv2.putText(
                img, self.last_error or 'FAILED',
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
        return img

    def _finish_calibration(self, cx, cy):
        self.img_center_x = int(cx)
        self.pick_y_threshold = int(cy)
        self.pid_angular.SetPoint = self.img_center_x
        self._save_pick_config()
        self._calib_samples = []
        self._stop_body()
        self.state = 'WAIT_TARGET'
        self._publish_state()
        self.get_logger().info(
            f'\033[1;32mCalibration done (center_x={self.img_center_x}, '
            f'pick_y={self.pick_y_threshold}). Place block on table ahead.\033[0m')

    def _finish_place_calibration(self, cx, cy):
        self.place_img_center_x = int(cx)
        self.place_y_threshold = int(cy)
        self.place_pid.SetPoint = self.place_img_center_x
        self.place_calibrated = True
        self._save_pick_config()
        self._calib_samples = []
        self._stop_body()
        if self.has_picked and self.place_mode == 'color':
            self.state = 'PLACE_TRACKING'
            self.state_timer = time.time()
            self.running = True
            msg = 'place calib done; continue place tracking'
        else:
            self.state = 'IDLE'
            self.running = False
            self.place_mode = None
            self.place_color_name = None
            self.place_color = None
            msg = 'place calib done'
        self._publish_state()
        self.get_logger().info(
            f'\033[1;32mPlace calibration done '
            f'(place_x={self.place_img_center_x}, place_y={self.place_y_threshold}). '
            f'{msg}\033[0m')

    def _can_publish_cmd(self):
        return self.state in (
            'APPROACHING', 'PICKING', 'PLACING',
            'PLACE_APPROACHING', 'PLACE_FORWARD')

    def _start_drop_place(self):
        self.state = 'PLACING'
        self.state_timer = time.time()
        self._place_arm_sent = False
        self._place_grip_sent = False
        self._publish_state()

    def _clear_place_target(self):
        self.place_mode = None
        self.place_color_name = None
        self.place_color = None
        self.held_color = None

    def _verify_pick_cleared(self):
                                                                                       
        if not self.verify_pick:
            return True
        deadline = time.time() + 1.0
        still_visible = 0
        samples = 0
        while time.time() < deadline and samples < 5:
            try:
                img = self.img_queue.get(timeout=0.2)
            except queue.Empty:
                break
            samples += 1
            resized = cv2.resize(img, IMG_SIZE, interpolation=cv2.INTER_NEAREST)
            blurred = cv2.GaussianBlur(resized, (3, 3), 3)
            lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)
            found, cx, cy, radius = self._find_target(lab)
            if found and radius > 8 and abs(cy - self.pick_y_threshold) < 40:
                still_visible += 1
        if samples == 0:
            return True
        if still_visible >= max(2, samples // 2):
            return False
        return True

    def _state_machine(self, found, cx, cy, radius):
        now = time.time()

        if self.state == 'CALIBRATING':
            if now - self.state_timer < CALIB_SETTLE_SEC:
                return
            if found:
                self._calib_samples.append((cx, cy))
                if len(self._calib_samples) >= CALIB_STABLE_FRAMES:
                    xs = [p[0] for p in self._calib_samples]
                    ys = [p[1] for p in self._calib_samples]
                    self._finish_calibration(int(np.mean(xs)), int(np.mean(ys)))
            else:
                self._calib_samples = []
            return

        if self.state == 'PLACE_CALIBRATING':
            if now - self.state_timer < CALIB_SETTLE_SEC:
                return
            if found:
                self._calib_samples.append((cx, cy))
                if len(self._calib_samples) >= CALIB_STABLE_FRAMES:
                    xs = [p[0] for p in self._calib_samples]
                    ys = [p[1] for p in self._calib_samples]
                    self._finish_place_calibration(int(np.mean(xs)), int(np.mean(ys)))
            else:
                self._calib_samples = []
            return

        if self.state == 'WAIT_TARGET':
            self._stop_body()
            ready_y = self.pick_y_threshold - APPROACH_START_MARGIN
            if found and not self.has_picked and self.approach_y_min < cy < ready_y:
                self.state = 'APPROACHING'
                self.state_timer = now
                self._publish_state()
                self.get_logger().info(
                    '\033[1;35mTarget ahead — approaching forward\033[0m')
            return

        if self.state == 'TRACKING':
            if found and not self.has_picked and cy > self.approach_y_min:
                if cy >= self.pick_y_threshold:
                    return
                self.state = 'APPROACHING'
                self.state_timer = now
                self._publish_state()
                self.get_logger().info('\033[1;35mTarget detected\033[0m')

        elif self.state == 'APPROACHING':
            if not found:
                self._stop_body()
                self.state = 'TRACKING'
                self._publish_state()
                self.get_logger().info('\033[1;31mTarget lost\033[0m')
                return

            twist = Twist()
            error_x = self.img_center_x - cx
            if abs(error_x) > 12:
                self.pid_angular.update(cx)
                twist.angular.z = float(np.clip(self.pid_angular.output, -1.0, 1.0))

            if cy < self.pick_y_threshold - 8:
                twist.linear.x = APPROACH_SPEED
            elif cy > self.pick_y_threshold + 8:
                twist.linear.x = -RETREAT_SPEED
            else:
                twist.linear.x = 0.0

            if cy > self.pick_y_threshold and abs(error_x) < 35:
                self._stop_body()
                self.state = 'PICKING'
                self.state_timer = now
                self._pick_grip_sent = False
                self._pick_arm_sent = False
                self._pick_hold_sent = False
                self._publish_state()
                self.get_logger().info('\033[1;35mPicking\033[0m')
            elif self._can_publish_cmd():
                self.cmd_pub.publish(twist)

        elif self.state == 'PICKING':
            elapsed = now - self.state_timer
            if elapsed < 0.85:
                if not self._pick_grip_sent:
                    self.grip_pos = GRIP_CLOSE
                    self._set_servos(
                        [SERVO_ARM, ARM_DOWN],
                        [SERVO_GRIPPER, GRIP_CLOSE],
                        duration=0.6)
                    self._pick_grip_sent = True
                self._stop_body()
            elif elapsed < 1.8:
                if not self._pick_arm_sent:
                    self.arm_pos = ARM_UP
                    self._set_servos(
                        [SERVO_ARM, ARM_UP],
                        [SERVO_GRIPPER, GRIP_CLOSE],
                        duration=0.7)
                    self._pick_arm_sent = True
                self._stop_body()
            elif elapsed < 2.4:
                if not self._pick_hold_sent:
                    self._set_servos(
                        [SERVO_ARM, ARM_UP],
                        [SERVO_GRIPPER, GRIP_CLOSE],
                        duration=0.35)
                    self._pick_hold_sent = True
                self._stop_body()
            elif elapsed < 4.2:
                if self._can_publish_cmd():
                    twist = Twist()
                    twist.linear.x = -PICK_RETREAT_SPEED
                    self.cmd_pub.publish(twist)
            else:
                self._stop_body()
                if self._verify_pick_cleared():
                    self.state = 'IDLE'
                    self.has_picked = True
                    self.held_color = self.target_color_name
                    self.running = False
                    self._publish_state()
                    self.get_logger().info('\033[1;32mPick done\033[0m')
                else:
                    self.has_picked = False
                    self.held_color = None
                    self.grip_pos = GRIP_OPEN
                    self.arm_pos = ARM_DOWN
                    self._goto_place_pose(duration=0.5)
                    self.state = 'FAILED'
                    self.last_error = 'pick verify failed; block still visible'
                    self.running = False
                    self._publish_state()
                    self.get_logger().error('\033[1;31mPick verify failed\033[0m')

        elif self.state == 'PLACE_TRACKING':
            if now - self.state_timer > PLACE_APPROACH_TIMEOUT:
                self._stop_body()
                self.state = 'FAILED'
                self.last_error = 'place color timeout'
                self.running = False
                self._publish_state()
                return
            if found and cy > self.approach_y_min:
                if cy >= self.place_y_threshold:
                    return
                self.state = 'PLACE_APPROACHING'
                self.state_timer = now
                self._publish_state()
                self.get_logger().info(
                    f'\033[1;35mPlace target {self.place_color_name} detected\033[0m')

        elif self.state == 'PLACE_APPROACHING':
            if now - self.state_timer > PLACE_APPROACH_TIMEOUT:
                self._stop_body()
                self.state = 'FAILED'
                self.last_error = 'place approach timeout'
                self.running = False
                self._publish_state()
                return
            if not found:
                self._stop_body()
                self.state = 'PLACE_TRACKING'
                self.state_timer = now
                self._publish_state()
                return
            twist = Twist()
            error_x = self.place_img_center_x - cx
            if abs(error_x) > 12:
                self.place_pid.update(cx)
                twist.angular.z = float(np.clip(self.place_pid.output, -1.0, 1.0))
            if cy < self.place_y_threshold - 8:
                twist.linear.x = APPROACH_SPEED
            elif cy > self.place_y_threshold + 8:
                twist.linear.x = -RETREAT_SPEED
            else:
                twist.linear.x = 0.0
            if cy > self.place_y_threshold and abs(error_x) < 35:
                self._stop_body()
                self._start_drop_place()
                self.get_logger().info('\033[1;35mPlace aligned — dropping\033[0m')
            elif self._can_publish_cmd():
                self.cmd_pub.publish(twist)

        elif self.state == 'PLACE_FORWARD':
            elapsed = now - self.state_timer
            if elapsed < self.place_forward_duration:
                if self._can_publish_cmd():
                    twist = Twist()
                    twist.linear.x = self.place_forward_speed
                    self.cmd_pub.publish(twist)
            else:
                self._stop_body()
                self._start_drop_place()
                self.get_logger().info('\033[1;35mPlace forward done — dropping\033[0m')

        elif self.state == 'PLACING':
            elapsed = now - self.state_timer
            if elapsed < 0.7:
                if not self._place_arm_sent:
                    self.arm_pos = ARM_DOWN
                    self._set_servos(
                        [SERVO_ARM, ARM_DOWN],
                        [SERVO_GRIPPER, self.grip_pos],
                        duration=0.55)
                    self._place_arm_sent = True
                self._stop_body()
            elif elapsed < 1.4:
                if not self._place_grip_sent:
                    self.grip_pos = GRIP_OPEN
                    self._set_servos(
                        [SERVO_ARM, ARM_DOWN],
                        [SERVO_GRIPPER, GRIP_OPEN],
                        duration=0.4)
                    self._place_grip_sent = True
                self._stop_body()
            elif elapsed < 3.2:
                if self._can_publish_cmd():
                    twist = Twist()
                    twist.linear.x = -PLACE_RETREAT_SPEED
                    self.cmd_pub.publish(twist)
            else:
                self._stop_body()
                self.state = 'IDLE'
                self.has_picked = False
                self._place_arm_sent = False
                self._place_grip_sent = False
                self.running = False
                self.target_mode = None
                self.target_box = None
                self.target_color = None
                self.target_color_name = None
                self._clear_place_target()
                self._publish_state()
                self.get_logger().info('\033[1;32mPlace done\033[0m')


def main():
    rclpy.init()
    node = FactoryPickPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
