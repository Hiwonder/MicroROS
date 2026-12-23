import os
import cv2
import json
import time
import queue
import rclpy
import threading
import numpy as np
import sdk.pid as pid
from sdk import common
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, Empty
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

from speech import speech
from large_models.config import *
from large_models_msgs.srv import SetString, SetModel
from large_models_examples.track_anything import ObjectTracker

# Tuned against 320x240; scaled by MICROROS_CAMERA_WIDTH/HEIGHT.
_BASE_W = 320.0
_BASE_H = 240.0

ENTER_POSE = [1200, 2450, 1300, 1500]  # id 1-4, fixed camera for chassis track
EXIT_POSE = [1200, 1500, 1500, 1500]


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

if os.environ["ASR_LANGUAGE"] == 'Chinese':
    PROMPT = '''
你作为图像识别专家，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
## 1. 理解用户指令
我会给你一句话，你需要根据我的话做出最佳决策，从做出的决策中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
## 2. 理解图片
我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标, **不要输出没有提及到的物体**
【特别注意】： 要深刻理解物体的方位关系
## 输出格式（请仅输出以下内容，不要说任何多余的话)
{
    "object": name, 
    "xyxy": [xmin, ymin, xmax, ymax]
}
'''
else:
    PROMPT = '''
**Role
You are a smart car with advanced visual recognition capabilities. Your task is to analyze an image sent by the user, perform object detection, and follow the detected object. Finally, return the result strictly following the specified output format.

Step 1: Understand User Instructions
You will receive a sentence. From this sentence, extract the object name to be detected.
Note: Use English for the object value, do not include any objects not explicitly mentioned in the instruction.

Step 2: Understand the Image
You will also receive an image. Locate the target object in the image and return its coordinates as the top-left and bottom-right pixel positions in the form [xmin, ymin, xmax, ymax].
Note: If the object is not found, then "xyxy" should be an empty list: [], only detect and report objects mentioned in the user instruction.The coordinates (xmin, ymin, xmax, ymax) must be normalized to the range [0, 1]

**Important: Accurately understand the spatial position of the object. The "response" must reflect both the user's instruction and the detection result.

**Output Format (strictly follow this format, do not output anything else.The coordinates (xmin, ymin, xmax, ymax) must be normalized to the range [0, 1])
{
    "object": "name", 
    "xyxy": [xmin, ymin, xmax, ymax],
    "response": "reflect both the user's instruction and the detection result (5-30 characters)"
}

**Example
Input: track the person
Output:
{
    "object": "person",
    "xyxy": [0.1, 0.3, 0.4, 0.6],
    "response": "I have detected a person in a white T-shirt and will track him now."
}
    '''


class VLLMTrack(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''

        self.running = True
        self.start_track = False

        self.declare_parameter('task_start', True)
        self.task_start = self.get_parameter('task_start').value
        self.get_logger().info(f'Parameter task_start={self.task_start}')

        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value
        self.get_logger().info(f'Parameter start_app={self.start_app}')
        self.bridge = CvBridge()

        self.track = ObjectTracker(use_mouse=False, automatic=True, log=self.get_logger())
        timer_cb_group = ReentrantCallbackGroup()
        self.client = speech.OpenAIAPI(api_key, base_url)

        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)

        # Chassis control (same tuning as app/tracking.py)
        _p_scale = _BASE_W / IMG_W
        self.pid_yaw = pid.PID(0.012 * _p_scale, 0.0, 0.00004 * _p_scale)
        self.pid_dist = pid.PID(0.006 * _p_scale, 0.0, 0.000005 * _p_scale)
        self.max_linear_x = 0.22
        self.max_linear_x_rev = 0.12
        self.yaw_kp_base = 0.005
        self.yaw_max_rate = 0.34
        self.yaw_far_max_rate = 0.26
        self.yaw_accel = 1.2
        self.yaw_stop_px = 10.0
        self.yaw_start_px = 15.0
        self.linear_smooth = 0.55
        self.linear_deadzone = 0.02
        self.x_stop_deadband = 10 * _SX
        self.y_stop_deadband = 30 * _SY
        self.x_release_deadband = 18 * _SX
        self.y_release_deadband = 48 * _SY
        self.x_center_first = 20 * _SX
        self.fine_dist_zone = 40 * _SY
        self.fine_max_linear_x = 0.10
        self.fine_max_linear_x_rev = 0.06
        self.far_approach_dist_base = 50.0
        self.far_x_gate_base = 90.0

        self.img_w = IMG_W
        self.img_h = IMG_H
        self.declare_parameter('x_stop', float(self.img_w / 2.0))
        self.declare_parameter('y_stop', float(135.0 * _SY))
        self.x_stop = float(self.get_parameter('x_stop').value)
        self.y_stop = float(self.get_parameter('y_stop').value)
        self.image_width = None
        self.image_height = None

        self.last_linear_x = 0.0
        self.last_angular_z = 0.0
        self._yaw_turning = False
        self._yaw_control_time = None
        self._yaw_err_prev = 0.0
        self._parked = False
        self.last_target_time = time.time()

        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(
            Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1,
            callback_group=timer_cb_group)
        self.create_subscription(String, 'agent_process/result', self.vllm_result_callback, 1)
        self.create_subscription(Bool, 'vocal_detect/wakeup', self.wakeup_callback, 1)
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_model_client.wait_for_service()
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.set_prompt_client.wait_for_service()

        self.create_service(Trigger, '~/task_start', self.task_start_callback)
        self.create_service(Trigger, '~/task_stop', self.task_stop_callback)
        self.create_service(Trigger, '~/enter', self.enter_callback)

        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)
        self.get_logger().info(
            f'chassis track camera={int(self.img_w)}x{int(self.img_h)} '
            f'x_stop={self.x_stop:.0f} y_stop={self.y_stop:.0f}')

    def set_servos(self, position_data, duration=0.2):
        msg = SetPWMServoState()
        msg.duration = duration
        msg.state = []
        for i, pos in enumerate(position_data):
            s = PWMServoState()
            s.id = [i + 1]
            s.position = [int(pos)]
            s.offset = [0]
            msg.state.append(s)
        self.pwm_pub.publish(msg)

    def send_twist(self, linear_x, linear_y, angular_z):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.linear.y = float(linear_y)
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(twist)

    def smooth_value(self, current_value, previous_value, alpha):
        return alpha * current_value + (1 - alpha) * previous_value

    def _reset_motion_state(self):
        self.pid_yaw.clear()
        self.pid_dist.clear()
        self.last_linear_x = 0.0
        self.last_angular_z = 0.0
        self._yaw_turning = False
        self._yaw_control_time = None
        self._yaw_err_prev = 0.0
        self._parked = False

    def get_node_state(self, request, response):
        return response

    def task_start_callback(self, request, response):
        self.task_start = True
        self.configure_agent()
        self.send_twist(0.0, 0.0, 0.0)
        self._reset_motion_state()
        self.set_servos(ENTER_POSE)
        response.success = True
        response.message = 'task_start set to True'
        self.get_logger().info('\033[1;32mTask started (task_start=True)\033[0m')
        return response

    def task_stop_callback(self, request, response):
        self.task_start = False
        self.start_track = False
        self.track.stop()
        self.send_twist(0.0, 0.0, 0.0)
        self._reset_motion_state()
        response.success = True
        response.message = 'task_start set to False'
        self.get_logger().info('\033[1;33mTask stopped (task_start=False)\033[0m')
        return response

    def enter_callback(self, req, res):
        if self.start_app:
            self.send_twist(0.0, 0.0, 0.0)
            self._reset_motion_state()
            self.set_servos(ENTER_POSE)
        res.success = True
        res.message = 'Enter succeeded'
        return res

    def configure_agent(self):
        req = SetModel.Request()
        req.model_type = 'vllm'
        if os.environ['ASR_LANGUAGE'] == 'Chinese':
            req.model, req.api_key, req.base_url = aliyun_vllm_model, aliyun_api_key, aliyun_base_url
        else:
            req.model, req.api_key, req.base_url = vllm_model, vllm_api_key, vllm_base_url
        self.set_model_client.call_async(req)

        req = SetString.Request()
        req.data = PROMPT
        self.set_prompt_client.call_async(req)

    def init_process(self):
        self.timer.cancel()
        if not self.start_app:
            self.configure_agent()
            self.set_servos(ENTER_POSE)
            speech.play_audio(start_audio_path)
        threading.Thread(target=self.process, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        if not self.start_app:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def wakeup_callback(self, msg):
        if msg.data:
            self.start_track = False
            self.track.stop()
            self.send_twist(0.0, 0.0, 0.0)
            self._reset_motion_state()

    def vllm_result_callback(self, msg):
        self.vllm_result = msg.data

    def play_audio_finish_callback(self, msg):
        if msg.data:
            self.play_audio_finish = True

    def handle_target_lost_chassis(self):
        self.send_twist(0.0, 0.0, 0.0)
        self._reset_motion_state()

    def control_chassis(self, x, y):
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

    def process(self):
        while self.running:
            image = self.image_queue.get(block=True)
            h, w = image.shape[:2]
            self.image_height = h
            self.image_width = w

            if self.vllm_result:
                try:
                    text = self.vllm_result.strip()
                    if text.startswith("```"):
                        text = "\n".join(text.splitlines()[1:-1]).strip()
                    result = json.loads(text)
                    box = result.get("xyxy", [])
                    if box:
                        w_, h_ = (320, 240) if (
                            os.environ.get('MICROROS_CAMERA_WIDTH', '640') == '320'
                            and os.environ.get('MICROROS_CAMERA_HEIGHT', '480') == '240'
                        ) else (640, 480)
                        if os.environ["ASR_LANGUAGE"] == "Chinese":
                            box = self.client.data_process(box, w_, h_)
                        else:
                            box = [
                                int(box[0] * w_),
                                int(box[1] * h_),
                                int(box[2] * w_),
                                int(box[3] * h_)
                            ]
                        box = [
                            box[0],
                            box[1],
                            box[2] - box[0],
                            box[3] - box[1]
                        ]
                        self.track.set_track_target(box, image)
                        self.start_track = True
                        self._reset_motion_state()
                        self.last_target_time = time.time()
                        speech.play_audio(start_track_audio_path, block=False)

                except Exception as e:
                    self.start_track = False
                    self.send_twist(0.0, 0.0, 0.0)
                    self._reset_motion_state()
                    self.get_logger().error(str(e))
                    self.get_logger().error(repr(self.vllm_result))

                    msg = String()
                    msg.data = self.vllm_result
                    self.tts_text_pub.publish(msg)

                    speech.play_audio(track_fail_audio_path, block=False)

                self.vllm_result = None

            if self.start_track:
                image, box = self.track.get_target(image)
                if box is not None and min(box) > 0:
                    p1 = (int(box[0]), int(box[1]))
                    p2 = (int(p1[0] + box[2]), int(p1[1] + box[3]))
                    cv2.rectangle(image, p1, p2, (0, 255, 0), 2, 1)
                    center_x = (p1[0] + p2[0]) / 2.0
                    center_y = (p1[1] + p2[1]) / 2.0
                    cv2.circle(image, (int(center_x), int(center_y)), 5, (0, 255, 255), -1)
                    self.control_chassis(center_x, center_y)
                    self.last_target_time = time.time()
                else:
                    self.handle_target_lost_chassis()
            else:
                self.send_twist(0.0, 0.0, 0.0)

            if not self.start_app:
                cv2.imshow('image', image)
                cv2.waitKey(1)
            self.result_publisher.publish(self.bridge.cv2_to_imgmsg(image, "bgr8"))

    def image_callback(self, msg):
        bgr_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.image_queue.full():
            self.image_queue.get()
        self.image_queue.put(bgr_image)

    def destroy_node(self):
        try:
            self.send_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        super().destroy_node()


def main():
    node = VLLMTrack('vllm_track')
    executor = MultiThreadedExecutor()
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
        node.destroy_node()


if __name__ == "__main__":
    main()
