import os
import cv2
import json
import math
import time
import rclpy
import queue
import threading
import numpy as np
import sdk.pid as pid
import sdk.common as common
import sdk.yaml_handle as yaml_handle
from rclpy.node import Node
from sdk.common import Heart, ColorPicker
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, Trigger
from sensor_msgs.msg import Image, LaserScan
from interfaces.srv import SetPoint, SetFloat64
from large_models_msgs.srv import SetString
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

ENTER_POSE = [1200, 2450, 1300, 1500]  # id 1-4
EXIT_POSE = [1200, 1500, 1500, 1500]


def _qvga():
    try:
        width = int(os.environ.get('MICROROS_CAMERA_WIDTH', '640'))
        height = int(os.environ.get('MICROROS_CAMERA_HEIGHT', '480'))
    except ValueError:
        return False
    return width == 320 and height == 240


_LINE_AREA = 8 if _qvga() else 30
# 巡线速度：太快会在纠偏完成前冲出线
_LINE_SPEED = 0.10          # 直线巡线线速度 m/s
_LINE_SPEED_MIN = 0.04      # 大偏角时最低速度
_LINE_ANG_MAX = 1.2         # 最大角速度 rad/s（原 ±8 过大）
_LINE_PID_P = 1.6           # 纠偏 P（输入为归一化偏移约[-1,1]）
_LINE_PID_D = 0.05          # 轻微 D，少抖动


class LineFollower:

    def __init__(self, color, node, set_color, set_status = False):
        self.node = node
        self.set_status = set_status
        self.set_color = set_color
        self.lab_data = None
        if color is not None:
            self.target_lab, self.target_rgb = color
            
        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        self.lab_data = raw_data.get('lab', {}).get('Mono', {}) if isinstance(raw_data, dict) else {}
        self.rois = ((0.9, 0.92, 0, 1, 0.6), (0.71, 0.73, 0, 1, 0.3), (0.5, 0.52, 0, 1, 0.1))
        self.weight_sum = 1.0  # 仅作兼容；实际用本帧检测到的权重和

    @staticmethod
    def get_area_max_contour(contours, threshold=100):

        contour_area = zip(contours, tuple(map(lambda c: math.fabs(cv2.contourArea(c)), contours)))
        contour_area = tuple(filter(lambda c_a: c_a[1] > threshold, contour_area))
        if len(contour_area) > 0:
            max_c_a = max(contour_area, key=lambda c_a: c_a[1])
            return max_c_a
        return None

    def __call__(self, image, result_image, threshold):
        centroid_sum = 0.0
        weight_used = 0.0
        h, w = image.shape[:2]
        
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
            
        for roi in self.rois:
            y0, y1 = int(roi[0] * h), int(roi[1] * h)
            x0, x1 = int(roi[2] * w), int(roi[3] * w)
            blob = image[y0:y1, x0:x1]
            img_lab = cv2.cvtColor(blob, cv2.COLOR_RGB2LAB)
            img_blur = cv2.GaussianBlur(img_lab, (3, 3), 3)
            mask = cv2.inRange(img_blur, tuple(target_color[1]), tuple(target_color[2]))
            eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
            dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

            contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
            max_contour_area = self.get_area_max_contour(contours, _LINE_AREA)
            if max_contour_area is not None:
                rect = cv2.minAreaRect(max_contour_area[0])
                box = np.intp(cv2.boxPoints(rect))
                for j in range(4):
                    box[j, 0] = box[j, 0] + x0
                    box[j, 1] = box[j, 1] + y0
                cv2.drawContours(result_image, [box], -1, (0, 255, 255), 2)

                # minAreaRect 中心在 blob 坐标里，要加 ROI 偏移
                line_center_x = float(rect[0][0]) + x0
                line_center_y = float(rect[0][1]) + y0

                cv2.circle(result_image, (int(line_center_x), int(line_center_y)), 5, (0, 0, 255), -1)
                w_i = float(roi[-1])
                centroid_sum += line_center_x * w_i
                weight_used += w_i
        if weight_used <= 1e-6:
            return result_image, None
        # 必须用本帧实际权重，否则只检出一条带时中心会被错误拉向左侧
        center_pos = centroid_sum / weight_used
        cv2.circle(result_image, (int(center_pos), h // 2), 6, (0, 255, 0), 2)
        # 归一化横向偏差：>0 线在画面右侧，<0 在左侧（约 [-1, 1]）
        offset = (center_pos - (w / 2.0)) / max(w / 2.0, 1.0)
        return result_image, offset

class LineFollowingNode(Node):

    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)
        
        self.name = name
        self.set_callback = False
        self.is_running = False
        self.color_picker = None
        self.follower = None
        self.scan_angle = math.radians(45)
        self.pid = pid.PID(_LINE_PID_P, 0.0, _LINE_PID_D)
        self.threshold = 0.5
        self.stop_threshold = 0.4
        self.stop = False
        self.count = 0
        self.line_detected = False
        self.lock = threading.RLock()
        self.set_model = False
        self.exit_funcation = False
        self.__target_color = None
        self.image_sub = None
        self.lidar_sub = None
        self.image_height = None
        self.image_width = None
        self.bridge = CvBridge()
        self.last_target_time = 0
        self.heart = None

        self.image_queue = queue.Queue(2)
        self.servo_data = yaml_handle.get_yaml_data(yaml_handle.servo_file_path)
        if not self.has_parameter('debug'):
            self.declare_parameter('debug', False)
        self.debug = bool(self.get_parameter('debug').value)
        if not self.has_parameter('display'):
            self.declare_parameter('display', False)
        self.display = bool(self.get_parameter('display').value)
        if not self.has_parameter('stop_threshold'):
            self.declare_parameter('stop_threshold', 0.4)
        self.stop_threshold = float(self.get_parameter('stop_threshold').value)
        self._debug_auto_timer = None
        self.pwm_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        self.create_service(SetPoint, '~/set_target_color', self.set_target_color_srv_callback)

        self.create_service(SetString, '~/set_large_model_target_color', self.set_large_model_target_color_srv_callback)

        self.create_service(Trigger, '~/get_target_color', self.get_target_color_srv_callback)
        self.create_service(Trigger, '~/get_status', self.get_status_srv_callback)
        self.create_service(SetFloat64, '~/set_threshold', self.set_threshold_srv_callback)
        self.heart = Heart(self, self.name + '/heartbeat', 5, self._on_heartbeat_timeout)

        if self.display:
            threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info(
            f'\033[1;32mstart (debug={self.debug}, display={self.display})\033[0m')
        if self.debug:
            self._debug_auto_timer = self.create_timer(1.0, self._debug_auto_start)

        self.no_target_time = 0
        self.no_target_threshold = 5

        self.exit_allowed = True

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
        self.get_logger().info('\033[1;32mdebug auto: enter + set_running\033[0m')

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

    def get_node_state(self, request, response):

        response.success = True
        return response

    def main(self):
        while True:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                continue

            result = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.imshow("result", result)
            if self.debug and not self.set_callback:
                self.set_callback = True

                cv2.setMouseCallback("result", self.mouse_callback)
            k = cv2.waitKey(1)
            if k != -1:
                break
        self.mecanum_pub.publish(Twist())
        rclpy.shutdown()

    def mouse_callback(self, event, x, y, flags, param):

        if event == cv2.EVENT_LBUTTONDOWN:
            self.get_logger().info("x:{} y{}".format(x, y))
            msg = SetPoint.Request()
            if self.image_height is not None and self.image_width is not None:
                msg.data.x = x / self.image_width
                msg.data.y = y / self.image_height
                self.set_target_color_srv_callback(msg, SetPoint.Response())

    def enter_srv_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "line following enter")
        self.pwm_controller(ENTER_POSE)
        with self.lock:
            self.stop = False
            self.count = 0
            self.is_running = False
            self.color_picker = None
            self.pid = pid.PID(_LINE_PID_P, 0.0, _LINE_PID_D)
            self.follower = None
            self.threshold = 0.5
            self.line_detected = False
            if self.image_sub is None:
                self.image_sub = self.create_subscription(
                    Image, 'usb_cam/image_raw', self.image_callback, 1)
            if self.lidar_sub is None:
                qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
                self.lidar_sub = self.create_subscription(
                    LaserScan, 'scan', self.lidar_callback, qos)
            self.mecanum_pub.publish(Twist())

            self.no_target_time = 0
            self.exit_allowed = True

            self.heart.heartbeat_stamp = 0
        response.success = True
        response.message = "Enter succeeded"
        return response

    def exit_srv_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "line following exit")

        with self.lock:
            if not self.exit_allowed:
                self.get_logger().info("exit_srv_callback blocked by flag.")
                response.success = True
                response.message = "Exit blocked"
                return response

            self.exit_allowed = False

            self.pwm_controller(EXIT_POSE)
            try:
                if self.image_sub is not None:
                    self.destroy_subscription(self.image_sub)
                    self.image_sub = None
                if self.lidar_sub is not None:
                    self.destroy_subscription(self.lidar_sub)
                    self.lidar_sub = None
            except Exception as e:
                self.get_logger().error(str(e))

            self.is_running = False
            self.stop = False
            self.count = 0
            self.color_picker = None
            self.pid = pid.PID(0.00, 0.001, 0.0)
            self.follower = None
            self.threshold = 0.5
            self.line_detected = False
            self.mecanum_pub.publish(Twist())
            self.no_target_time = 0

            self.heart.heartbeat_stamp = 0

        response.success = True
        response.message = "Exit succeeded"
        return response

    def set_target_color_srv_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "set_target_color")
        with self.lock:
            self.set_model = False
            self.__target_color = None
            x, y = request.data.x, request.data.y
            self.follower = None
            if x == -1 and y == -1:
                self.color_picker = None
            else:
                self.color_picker = ColorPicker(request.data, 5)
                self.mecanum_pub.publish(Twist())
                self.no_target_time = 0
        response.success = True
        response.message = "Target color set successfully"
        return response
    
    def set_large_model_target_color_srv_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "set_large_model_target_color")
        with self.lock:           
            self.__target_color = request.data
            self.set_model = True
            self.mecanum_pub.publish(Twist())
            self.no_target_time = 0
            self.exit_funcation = True
        response.success = True
        response.message = "Target color set successfully"
        return response

    def get_target_color_srv_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "get_target_color")
        response.success = False
        response.message = "Get target color"
        with self.lock:
            if self.follower is not None:
                response.success = True
                rgb = self.follower.target_rgb
                response.message = "{},{},{}".format(int(rgb[0]), int(rgb[1]), int(rgb[2]))
        return response

    def set_running_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_running")
        with self.lock:
            self.is_running = request.data
            if not self.is_running:
                self.stop = False
                self.count = 0
                self.mecanum_pub.publish(Twist())
            if self.is_running:
                self.no_target_time = 0
        response.success = True
        response.message = "Running state set successfully"
        return response

    def get_status_srv_callback(self, request, response):
        with self.lock:
            if self.stop:
                state = 'obstacle_stopped'
            elif self.is_running and self.follower is not None:
                state = 'following' if self.line_detected else 'searching_line'
            else:
                state = 'stopped'
            payload = {
                'state': state,
                'running': bool(self.is_running),
                'obstacle_detected': bool(self.stop),
                'line_detected': bool(self.line_detected),
            }
        response.success = True
        response.message = json.dumps(payload, separators=(',', ':'))
        return response

    def set_threshold_srv_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "set threshold")
        with self.lock:
            self.threshold = request.data
            response.success = True
            response.message = "Threshold set successfully"
            return response

    def lidar_callback(self, lidar_data):
        # Front obstacle check on filtered /scan (0=+x forward, CCW positive)
        if lidar_data.angle_increment == 0:
            return

        half = self.scan_angle / 2.0
        left_vals = []
        right_vals = []
        for i, dist in enumerate(lidar_data.ranges):
            a = lidar_data.angle_min + i * lidar_data.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if 0.0 <= a <= half:
                left_vals.append(dist)
            elif -half <= a < 0.0:
                right_vals.append(dist)

        left_range = np.array(left_vals, dtype=float)
        right_range = np.array(right_vals, dtype=float)
        left_valid = left_range[np.isfinite(left_range) & (left_range > 0.0)]
        right_valid = right_range[np.isfinite(right_range) & (right_range > 0.0)]

        if len(left_valid) > 0 and len(right_valid) > 0:
            min_dist_left = left_valid.min()
            min_dist_right = right_valid.min()
            if min_dist_left < self.stop_threshold or min_dist_right < self.stop_threshold:
                self.stop = True
                self.count = 0
            else:
                self.count += 1
                if self.count > 5:
                    self.count = 0
                    self.stop = False

    def image_callback(self, ros_image):

        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        self.image_height, self.image_width = rgb_image.shape[:2]
        result_image = np.copy(rgb_image)
        target_detected = False

        with self.lock:

            if self.color_picker is not None:
                try:
                    target_color, result_image = self.color_picker(rgb_image, result_image)
                    if target_color is not None:
                        self.color_picker = None
                        self.follower = LineFollower(target_color, self, None, False)
                        self.get_logger().info("target color: {}".format(target_color))
                        target_detected = True
                except Exception as e:
                    self.get_logger().error(str(e))

            elif self.color_picker is None and self.set_model:
                self.set_model = False
                self.follower = LineFollower(None, self, self.__target_color, True)
                self.get_logger().info("self.follower:{}".format(self.follower))
                target_detected = True
            else:
                twist = Twist()
                if self.follower is not None:
                    try:
                        result_image, line_offset = self.follower(
                            rgb_image, result_image, self.threshold)
                        if line_offset is not None and self.is_running and not self.stop:
                            # 底盘转向与画面左右相反时：偏右用 -wz，偏左用 +wz
                            self.pid.SetPoint = 0.0
                            self.pid.update(line_offset)
                            twist.angular.z = common.set_range(
                                self.pid.output, -_LINE_ANG_MAX, _LINE_ANG_MAX)
                            err = min(abs(line_offset), 1.0)
                            twist.linear.x = _LINE_SPEED - (_LINE_SPEED - _LINE_SPEED_MIN) * err
                            self.mecanum_pub.publish(twist)
                            target_detected = True
                            self.line_detected = True
                            self.last_target_time = time.time()
                        elif self.stop:
                            self.mecanum_pub.publish(Twist())
                            self.line_detected = line_offset is not None
                            if line_offset is not None:
                                target_detected = True
                                self.last_target_time = time.time()
                        else:
                            # Lost line: stop immediately (do not keep last cmd_vel).
                            self.pid.clear()
                            self.line_detected = False
                            self.mecanum_pub.publish(Twist())
                    except Exception as e:
                        self.get_logger().error(str(e))

            if target_detected:
                self.no_target_time = 0
            else:
                if self.is_running:
                    if time.time() - self.last_target_time > self.no_target_threshold and self.exit_funcation:
                        self.exit_funcation = False
                        self.get_logger().warn("no target for more than 5 seconds, exiting line following")
                        self.exit_srv_callback(Trigger.Request(), Trigger.Response())
                        return

        if self.display:
            if self.image_queue.full():
                self.image_queue.get()
            self.image_queue.put(result_image)
        self.result_publisher.publish(
            self.bridge.cv2_to_imgmsg(result_image, "rgb8"))

    def destroy_node(self):

        self.heart.destroy()
        super().destroy_node()

def main():
    node = LineFollowingNode('line_following')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.mecanum_pub.publish(Twist())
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
