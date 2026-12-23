import os
import cv2
import queue
import rclpy
import threading
import time
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, SetBool, Empty
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from speech import speech
from large_models.config import *
from large_models_msgs.srv import SetModel, SetString

if os.environ.get('ASR_LANGUAGE') == 'English':
    VLLM_PROMPT = '''
You are a witty robot with a camera. Look at the image and describe what you see in a short, vivid, and fun way.
Keep your response between 20 to 30 words. Be playful and engaging, like a friend sharing an interesting observation.
Do not ask questions. Just describe.
'''
else:
    VLLM_PROMPT = '''
你是一个配有摄像头的风趣机器人。请观察画面并用简短、生动、有趣的方式描述你看到的内容。
字数控制在20到30字之间。语气活泼有趣，像一个朋友在分享有趣的观察。
不要反问，只做描述。
'''

class VLLMWithCamera(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        self.running = True
        self.bridge = CvBridge()
        self.capture_deadline = 0.0

        self.declare_parameter('task_start', True)
        self.task_start = self.get_parameter('task_start').value
        self.get_logger().info(f'Parameter task_start={self.task_start}')

        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value
        self.get_logger().info(f'Parameter start_app={self.start_app}')
        timer_cb_group = ReentrantCallbackGroup()
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.create_subscription(String, 'agent_process/result', self.vllm_result_callback, 1)
        self.create_subscription(String, 'vocal_detect/asr_result', self.asr_result_callback, 1)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_callback, 1, callback_group=timer_cb_group)
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_model_client.wait_for_service()
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.set_prompt_client.wait_for_service()

        self.create_service(SetBool, '~/set_running', self.set_running_callback, callback_group=timer_cb_group)
        self.create_service(Trigger, '~/enter', self.enter_callback)
        self.create_service(Trigger, '~/exit', self.exit_callback)

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def get_node_state(self, request, response):
        return response

    def configure_agent(self):

        req = SetModel.Request()
        req.model_type = 'vllm'
        if os.environ['ASR_LANGUAGE'] == 'Chinese':
            req.model, req.api_key, req.base_url = aliyun_vllm_model, aliyun_api_key, aliyun_base_url
        else:
            req.model, req.api_key, req.base_url = vllm_model, vllm_api_key, vllm_base_url
        self.set_model_client.call_async(req)

        req = SetString.Request()
        req.data = VLLM_PROMPT
        self.set_prompt_client.call_async(req)

    def set_running_callback(self, req, res):
        self.task_start = req.data
        if req.data:
            self.configure_agent()
            speech.play_audio(start_audio_path)
            self.get_logger().info('\033[1;32mTask started\033[0m')
        else:
            self.vllm_result = ''
            self.get_logger().info('\033[1;33mTask stopped\033[0m')
        res.success = True; res.message = 'ok'
        return res

    def enter_callback(self, req, res):
        self.get_logger().info('enter')
        res.success = True; res.message = 'Enter succeeded'
        return res

    def exit_callback(self, req, res):
        self.task_start = False
        self.vllm_result = ''
        self.capture_deadline = 0.0
        self.get_logger().info('exit')
        res.success = True; res.message = 'Exit succeeded'
        return res

    def init_process(self):
        self.timer.cancel()
        if not self.start_app:
            self.configure_agent()
            speech.play_audio(start_audio_path)
        threading.Thread(target=self.process, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        if not self.start_app:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def vllm_result_callback(self, msg):
        if not self.task_start:
            return
        self.vllm_result = msg.data

    def asr_result_callback(self, msg):
        if self.task_start and self.start_app and msg.data.strip():
            self.capture_deadline = time.monotonic() + 3.0

    def wait_for_capture_preview(self):

        while self.task_start:
            remaining = self.capture_deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.05, remaining))
        self.capture_deadline = 0.0

    def process(self):
        if not self.start_app:
            cv2.namedWindow('image', cv2.WINDOW_NORMAL)
            cv2.waitKey(10)
        while self.running:
            image = self.image_queue.get(block=True)
            if not self.start_app:
                height, width = image.shape[:2]
                cv2.resizeWindow('image', width, height)

            if self.vllm_result:
                self.wait_for_capture_preview()
                if not self.task_start:
                    self.vllm_result = ''
                    continue
                msg = String()
                msg.data = self.vllm_result
                self.tts_text_pub.publish(msg)
                self.vllm_result = ''

            if not self.start_app:
                cv2.imshow('image', image)
                cv2.waitKey(1)
        if not self.start_app:
            cv2.destroyAllWindows()

    def play_audio_callback(self, msg):
        if not self.task_start:
            return

    def image_callback(self, ros_image):
        try:
            rgb_image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding='bgr8')
            if self.image_queue.full():
                self.image_queue.get()
            self.image_queue.put(rgb_image)
        except Exception as e:
            self.get_logger().error(f"Error converting image: {e}")

def main():
    node = VLLMWithCamera('vllm_with_camera')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
