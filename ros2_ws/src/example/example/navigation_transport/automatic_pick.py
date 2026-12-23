#!/usr/bin/env python3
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
from interfaces.srv import SetString
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros_robot_controller_msgs.msg import PWMServoState, SetPWMServoState
from sdk.pid import PID
import sdk.yaml_handle as yaml_handle
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

# 与 navigation_transport 订阅端一致，否则 DURABILITY 不匹配 → 永远收不到 HOLDING
_STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)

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

SRC_CONFIG_PATH = (
    '/home/ubuntu/ros2_ws/src/example/example/navigation_transport/'
    'config/pick_config.yaml'
)


def resolve_config_path(preferred=''):
    if preferred and os.path.isfile(preferred):
        return preferred
    if os.path.isfile(SRC_CONFIG_PATH):
        return SRC_CONFIG_PATH
    try:
        share = get_package_share_directory('example')
        for rel in (
            'config/pick_config.yaml',
            'example/navigation_transport/config/pick_config.yaml',
        ):
            share_path = os.path.join(share, rel)
            if os.path.isfile(share_path):
                return share_path
    except Exception:
        pass
    return SRC_CONFIG_PATH


class AutomaticPick(Node):
    def __init__(self):
        super().__init__('automatic_pick', namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.declare_parameter('display', False)
        self.declare_parameter('debug', False)
        self.declare_parameter('config_path', SRC_CONFIG_PATH)
        self.display = bool(self.get_parameter('display').value)
        self.debug = bool(self.get_parameter('debug').value)
        self.config_path = resolve_config_path(
            str(self.get_parameter('config_path').value))

        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        self.lab_data = raw_data.get('lab', {}).get('Mono', {})
        self.target_color = None

        self.img_center_x = DEFAULT_IMG_CENTER_X
        self.pick_y_threshold = DEFAULT_PICK_Y_THRESHOLD
        self.approach_y_min = DEFAULT_APPROACH_Y_MIN
        self._load_pick_config()

        self.bridge = CvBridge()
        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.cmd_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.img_pub = self.create_publisher(Image, '~/image_result', 1)
        self.picked_pub = self.create_publisher(Bool, '~/picked', _STATE_QOS)
        self.state_pub = self.create_publisher(String, '~/state_topic', _STATE_QOS)

        self.image_sub = self.create_subscription(
            Image, 'usb_cam/image_raw', self.image_callback, 1)

        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)
        self.create_service(SetBool, '~/place', self.place_callback)
        self.create_service(SetString, '~/set_target_color', self.set_target_color_callback)
        self.create_service(Trigger, '~/start_track', self.start_track_callback)
        self.create_service(Trigger, '~/calibrate', self.calibrate_callback)

        self.running = False
        self.state = 'IDLE'
        self.state_timer = 0.0
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self.has_picked = False
        self._calib_samples = []

        self.pid_angular = PID(P=0.012, I=0.0, D=0.0)
        self.pid_angular.SetPoint = self.img_center_x
        self.pid_approach = PID(P=0.003, I=0.0001, D=0.0)
        self.pid_approach.SetPoint = self.pick_y_threshold

        self.init_timer = self.create_timer(0.0, self.init_servos)

        self.img_queue = queue.Queue(maxsize=2)
        self.thread = threading.Thread(target=self.main_loop, daemon=True)
        self.thread.start()

        mode = 'DEBUG calibrate+pick' if self.debug else 'normal'
        self.get_logger().info(
            f'\033[1;32mAutomatic pick ready ({mode}) '
            f'center_x={self.img_center_x} pick_y={self.pick_y_threshold}\033[0m')

    def _load_pick_config(self):
        if not os.path.isfile(self.config_path):
            self.get_logger().warn(
                f'\033[1;33mPick config missing, using defaults: '
                f'{self.config_path}\033[0m')
            return
        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                data = yaml.load(f, Loader=yaml.FullLoader) or {}
            self.img_center_x = int(data.get('img_center_x', DEFAULT_IMG_CENTER_X))
            self.pick_y_threshold = int(
                data.get('pick_y_threshold', DEFAULT_PICK_Y_THRESHOLD))
            self.approach_y_min = int(
                data.get('approach_y_min', DEFAULT_APPROACH_Y_MIN))
            self.get_logger().info(
                f'\033[1;36mLoaded pick config: {self.config_path}\033[0m')
        except Exception as e:
            self.get_logger().error(f'Load pick config failed: {e}')

    def _save_pick_config(self):
        data = {
            'img_center_x': int(self.img_center_x),
            'pick_y_threshold': int(self.pick_y_threshold),
            'approach_y_min': int(self.approach_y_min),
        }
        try:
            os.makedirs(os.path.dirname(self.config_path), exist_ok=True)
            with open(self.config_path, 'w', encoding='utf-8') as f:
                yaml.dump(
                    data, f, default_flow_style=False,
                    allow_unicode=True, sort_keys=False)
            self.get_logger().info(
                f'\033[1;32mSaved pick config → {self.config_path} '
                f'(center_x={self.img_center_x}, '
                f'pick_y={self.pick_y_threshold})\033[0m')
            return True
        except Exception as e:
            self.get_logger().error(f'Save pick config failed: {e}')
            return False

    def _goto_place_pose(self, duration=0.5):
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self.set_servos(
            [SERVO_ARM, ARM_DOWN],
            [SERVO_GRIPPER, GRIP_OPEN],
            duration=duration)

    def _enter_calibrate(self):
        self.stop_body()
        self.state = 'CALIBRATING'
        self.state_timer = time.time()
        self._calib_samples = []
        self._goto_place_pose(duration=0.5)
        self.publish_state()
        self.get_logger().info(
            '\033[1;33mCALIBRATE: place pose — put block in gripper '
            'center...\033[0m')

    def _finish_calibration(self, cx, cy):
        self.img_center_x = int(cx)
        self.pick_y_threshold = int(cy)
        self.pid_angular.SetPoint = self.img_center_x
        self.pid_approach.SetPoint = self.pick_y_threshold
        self._save_pick_config()
        self._calib_samples = []
        self.stop_body()
        self.state = 'WAIT_TARGET'
        self.publish_state()
        self.get_logger().info(
            f'\033[1;32mCalibration done (center_x={self.img_center_x}, '
            f'pick_y={self.pick_y_threshold}). Put block on table ahead, '
            f'then auto approach.\033[0m')

    def init_finish_callback(self, req, resp):
        resp.success = True
        return resp

    def calibrate_callback(self, req, resp):
        if self.target_color is None:
            resp.success = False
            resp.message = 'set target color first'
            return resp
        if self.state not in ('IDLE', 'TRACKING', 'WAIT_TARGET', 'HOLDING'):
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        self.running = True
        self.has_picked = False
        self._enter_calibrate()
        resp.success = True
        resp.message = 'calibrating'
        return resp

    def set_running_callback(self, req, resp):
        if self.state == 'CALIBRATING':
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
            self.stop_body()
            resp.message = 'stopped'
        resp.success = True
        self.publish_state()
        self.get_logger().info(f'\033[1;36m{resp.message}\033[0m')
        return resp

    def place_callback(self, req, resp):
        if req.data and self.has_picked:
            self.running = True
            self.state = 'PLACING'
            self.state_timer = time.time()
            resp.success = True
            resp.message = 'placing'
            self.publish_state()
            self.get_logger().info('\033[1;33mPlace triggered\033[0m')
        else:
            resp.success = False
            resp.message = 'not holding'
        return resp

    def set_target_color_callback(self, req, resp):
        color_name = req.data.strip().lower()
        color = self.lab_data.get(color_name)
        if color is None:
            resp.success = False
            resp.message = f'unknown color: {color_name}'
            return resp

        self.target_color = color
        self.running = True
        self.has_picked = False
        if self.debug:
            self._enter_calibrate()
            resp.message = f'calibrating then pick {color_name}'
        else:
            self.state = 'TRACKING'
            self.publish_state()
            resp.message = f'set to {color_name}'
        resp.success = True
        self.get_logger().info(
            f'\033[1;36mTarget color: {color_name} ({resp.message})\033[0m')
        return resp

    def start_track_callback(self, req, resp):
        if self.state in ('IDLE', 'WAIT_TARGET'):
            self.running = True
            self.has_picked = False
            if self.debug:
                self._enter_calibrate()
                resp.message = 'calibrating'
            else:
                self.state = 'TRACKING'
                self.publish_state()
                resp.message = 'tracking'
            resp.success = True
            self.get_logger().info(f'\033[1;36mStart: {resp.message}\033[0m')
        else:
            resp.success = False
            resp.message = f'busy: {self.state}'
        return resp

    def image_callback(self, msg):
        if self.img_queue.full():
            try:
                self.img_queue.get_nowait()
            except queue.Empty:
                pass
        self.img_queue.put_nowait(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def init_servos(self):
        self.init_timer.cancel()
        self.get_logger().info('\033[1;36mInit arm/gripper (no gimbal)\033[0m')
        self._goto_place_pose(duration=0.5)

    def stop_body(self):
        self.cmd_pub.publish(Twist())

    def set_servos(self, *servos, duration=0.05):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for servo in servos:
            state = PWMServoState()
            state.id = [int(servo[0])]
            state.position = [int(servo[1])]
            msg.state.append(state)
        self.pwm_pub.publish(msg)

    def sync_arm_grip(self, duration=0.05):
        self.set_servos(
            [SERVO_ARM, self.arm_pos],
            [SERVO_GRIPPER, self.grip_pos],
            duration=duration)

    def publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.picked_pub.publish(Bool(data=self.has_picked))

    def main_loop(self):
        while rclpy.ok():
            try:
                img = self.img_queue.get(timeout=0.05)
            except queue.Empty:
                time.sleep(0.01)
                continue

            result = self.process(img)
            if self.display:
                cv2.imshow('Automatic Pick', result)
                cv2.waitKey(1)
            self.img_pub.publish(self.bridge.cv2_to_imgmsg(result, 'bgr8'))

    def process(self, img):
        h, w = img.shape[:2]
        resized = cv2.resize(img, IMG_SIZE, interpolation=cv2.INTER_NEAREST)
        blurred = cv2.GaussianBlur(resized, (3, 3), 3)
        lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)

        if self.target_color is None:
            self.state_machine(False, 0, 0, 0)
            return self.draw_overlays(img, w, h)

        mask = cv2.inRange(
            lab,
            (self.target_color['min'][0], self.target_color['min'][1],
             self.target_color['min'][2]),
            (self.target_color['max'][0], self.target_color['max'][1],
             self.target_color['max'][2]),
        )
        eroded = cv2.erode(
            mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        dilated = cv2.dilate(
            eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

        roi_mask = np.zeros(IMG_SIZE[::-1], dtype=np.uint8)
        rx = (IMG_SIZE[0] - ROI_W) // 2
        ry = (IMG_SIZE[1] - ROI_H) // 2
        cv2.rectangle(roi_mask, (rx, ry), (rx + ROI_W, ry + ROI_H), 255, -1)
        dilated = cv2.bitwise_and(dilated, dilated, mask=roi_mask)

        contours = cv2.findContours(
            dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
        found = False
        cx, cy, radius = 0, 0, 0

        if contours:
            valid = [
                (cv2.contourArea(c), c)
                for c in contours if cv2.contourArea(c) > 20
            ]
            if valid:
                best = min(
                    valid,
                    key=lambda item: abs(
                        self.img_center_x
                        - int(cv2.minEnclosingCircle(item[1])[0][0])))
                (cx, cy), radius = cv2.minEnclosingCircle(best[1])
                cx, cy, radius = int(cx), int(cy), int(radius)
                found = True

                cx_orig = int(cx * w / IMG_SIZE[0])
                cy_orig = int(cy * h / IMG_SIZE[1])
                r_orig = int(radius * w / IMG_SIZE[0])
                cv2.circle(img, (cx_orig, cy_orig), r_orig, (0, 255, 0), 2)
                cv2.circle(img, (cx_orig, cy_orig), 3, (0, 0, 255), -1)
                cv2.putText(
                    img, f'X:{cx_orig} Y:{cy_orig} R:{r_orig}',
                    (cx_orig + r_orig + 5, cy_orig),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        self.state_machine(found, cx, cy, radius)
        return self.draw_overlays(img, w, h)

    def draw_overlays(self, img, w, h):
        rx_orig = int((IMG_SIZE[0] - ROI_W) // 2 * w / IMG_SIZE[0])
        ry_orig = int((IMG_SIZE[1] - ROI_H) // 2 * h / IMG_SIZE[1])
        rw_orig = int(ROI_W * w / IMG_SIZE[0])
        rh_orig = int(ROI_H * h / IMG_SIZE[1])
        cv2.rectangle(
            img, (rx_orig, ry_orig),
            (rx_orig + rw_orig, ry_orig + rh_orig), (255, 255, 0), 1)

        if self.state not in ('IDLE', 'HOLDING'):
            ref_x = int(self.img_center_x * w / IMG_SIZE[0])
            ref_y = int(self.pick_y_threshold * h / IMG_SIZE[1])
            cv2.line(img, (ref_x, 0), (ref_x, h), (0, 255, 255), 2)
            cv2.line(img, (0, ref_y), (w, ref_y), (0, 255, 255), 2)

        if self.state == 'CALIBRATING':
            n = len(self._calib_samples)
            cv2.putText(
                img, f'CALIBRATING {n}/{CALIB_STABLE_FRAMES}',
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
            cv2.putText(
                img, 'Place pose — put block in gripper',
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
        elif self.state == 'WAIT_TARGET':
            cv2.putText(
                img, 'WAIT TARGET',
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(
                img, 'Put block on table ahead (above yellow line)',
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
        return img

    def state_machine(self, found, cx, cy, radius):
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

        if self.state == 'WAIT_TARGET':
            self.stop_body()
            ready_y = self.pick_y_threshold - APPROACH_START_MARGIN
            if (found and not self.has_picked
                    and self.approach_y_min < cy < ready_y):
                self.state = 'APPROACHING'
                self.state_timer = now
                self.publish_state()
                self.get_logger().info(
                    '\033[1;35mTarget ahead — approaching\033[0m')
            return

        if self.state == 'TRACKING':
            if found and not self.has_picked and cy > self.approach_y_min:
                if cy >= self.pick_y_threshold:
                    return
                self.state = 'APPROACHING'
                self.state_timer = now
                self.publish_state()
                self.get_logger().info('\033[1;35mTarget detected\033[0m')

        elif self.state == 'APPROACHING':
            if not found:
                self.stop_body()
                self.state = 'TRACKING'
                self.publish_state()
                self.get_logger().info('\033[1;31mTarget lost\033[0m')
                return

            twist = Twist()
            error_x = self.img_center_x - cx

            if abs(error_x) > 12:
                self.pid_angular.update(cx)
                twist.angular.z = float(
                    np.clip(self.pid_angular.output, -0.5, 0.5))

            self.pid_approach.update(cy)
            twist.linear.x = float(
                np.clip(self.pid_approach.output, 0.05, 0.25))

            if cy > self.pick_y_threshold and abs(error_x) < 35:
                self.stop_body()
                self.state = 'PICKING'
                self.state_timer = now
                self.publish_state()
                self.get_logger().info('\033[1;35mPicking\033[0m')
            else:
                self.cmd_pub.publish(twist)

        elif self.state == 'PICKING':
            elapsed = now - self.state_timer
            if elapsed < 0.5:
                self.grip_pos = GRIP_CLOSE
            elif elapsed < 1.2:
                self.arm_pos = ARM_UP
            elif elapsed < 2.0:
                pass
            else:
                self.state = 'HOLDING'
                self.has_picked = True
                self.stop_body()
                self.publish_state()
                self.get_logger().info('\033[1;32mPick done\033[0m')
            self.sync_arm_grip()

        elif self.state == 'PLACING':
            elapsed = now - self.state_timer
            if elapsed < 0.6:
                self.arm_pos = ARM_DOWN
            elif elapsed < 1.2:
                self.grip_pos = GRIP_OPEN
            elif elapsed < 2.2:
                self.stop_body()
            else:
                self.state = 'IDLE'
                self.running = False
                self.has_picked = False
                self.stop_body()
                self.publish_state()
                self.get_logger().info('\033[1;32mPlace done\033[0m')
            if elapsed < 1.2:
                self.sync_arm_grip()


def main():
    rclpy.init()
    node = AutomaticPick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
