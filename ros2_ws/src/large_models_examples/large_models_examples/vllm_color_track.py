import os, json, time, queue, threading
import cv2, numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, SetBool, Empty
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from interfaces.srv import SetPoint
from speech import speech
from large_models.config import *
from large_models_msgs.srv import SetModel, SetString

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
    "xyxy": [xmin, ymin, xmax, ymax],
    "response": "提取物体名称，并简短友好回复（5-15字）"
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
You will also receive an image. Locate the target object in the image and return its coordinates as [xmin, ymin, xmax, ymax].
Note: If the object is not found, then "xyxy" should be an empty list: [].

**Output Format (strictly follow this format, do not output anything else)
{
    "object": "name",
    "xyxy": [xmin, ymin, xmax, ymax],
    "response": "short reply (5-30 words)"
}
    '''

class LLMColorTrack(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        self.running = True
        self.bridge = CvBridge()

        self.declare_parameter('task_start', True)
        self.task_start = self.get_parameter('task_start').value
        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value

        timer_cb = ReentrantCallbackGroup()
        self.client = speech.OpenAIAPI(api_key, base_url)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.result_pub = self.create_publisher(Image, '~/image_result', 1)

        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.create_subscription(Image, 'object_tracking/image_result', self.tracking_result_callback, 1)
        self.create_subscription(String, 'agent_process/result', self.vllm_result_callback, 1)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1, callback_group=timer_cb)
        self.create_subscription(Bool, 'vocal_detect/wakeup', self.wakeup_callback, 1)
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_model_client.wait_for_service()
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.set_prompt_client.wait_for_service()

        self.enter_client_ot = self.create_client(Trigger, 'object_tracking/enter')
        self.enter_client_ot.wait_for_service()
        self.exit_client_ot = self.create_client(Trigger, 'object_tracking/exit')
        self.exit_client_ot.wait_for_service()
        self.start_client_ot = self.create_client(SetBool, 'object_tracking/set_running')
        self.start_client_ot.wait_for_service()
        self.set_point_client_ot = self.create_client(SetPoint, 'object_tracking/set_target_color')
        self.set_point_client_ot.wait_for_service()

        self.create_service(SetBool, '~/set_running', self.set_running_callback, callback_group=timer_cb)
        self.create_service(Trigger, '~/enter', self.enter_callback)
        self.create_service(Trigger, '~/exit', self.exit_callback)
        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb)

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def image_callback(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.image_queue.full():
            self.image_queue.get()
        self.image_queue.put(img)

    def tracking_result_callback(self, msg):

        self.result_pub.publish(msg)
#        if not self.start_app:
#            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
#            cv2.imshow('Color Track', img)
#            cv2.waitKey(1)

    def get_node_state(self, req, res): return res

    def configure_agent(self):

        req = SetModel.Request(); req.model_type = 'vllm'
        if os.environ['ASR_LANGUAGE'] == 'Chinese':
            req.model, req.api_key, req.base_url = aliyun_vllm_model, aliyun_api_key, aliyun_base_url
        else:
            req.model, req.api_key, req.base_url = vllm_model, vllm_api_key, vllm_base_url
        self.set_model_client.call_async(req)

        req = SetString.Request(); req.data = PROMPT
        self.set_prompt_client.call_async(req)

    def set_running_callback(self, req, res):
        self.task_start = req.data
        if req.data:
            self.configure_agent()
            speech.play_audio(start_audio_path)
            self.get_logger().info('\033[1;32mColor Track started\033[0m')
        else:
            self.vllm_result = ''

            req_p = SetPoint.Request()
            req_p.data = Point(x=-1.0, y=-1.0, z=0.0)
            self.set_point_client_ot.call_async(req_p)
            req_s = SetBool.Request(); req_s.data = False
            self.start_client_ot.call_async(req_s)
            self.get_logger().info('\033[1;33mColor Track stopped\033[0m')
        res.success = True; res.message = 'ok'
        return res

    def enter_callback(self, req, res):

        self.get_logger().info('enter')
        self.enter_client_ot.call_async(Trigger.Request())
        res.success = True; res.message = 'Enter succeeded'
        return res

    def exit_callback(self, req, res):
        self.task_start = False
        self.vllm_result = ''
        req_p = SetPoint.Request()
        req_p.data = Point(x=-1.0, y=-1.0, z=0.0)
        self.set_point_client_ot.call_async(req_p)
        req_s = SetBool.Request(); req_s.data = False
        self.start_client_ot.call_async(req_s)
        self.get_logger().info('exit')
        self.exit_client_ot.call_async(Trigger.Request())
        res.success = True; res.message = 'Exit succeeded'
        return res

    def init_process(self):
        self.timer.cancel()
        if not self.start_app:
            self.configure_agent()
            speech.play_audio(start_audio_path)

            self.enter_client_ot.call_async(Trigger.Request())
            req = SetBool.Request(); req.data = True
            self.start_client_ot.call_async(req)
        threading.Thread(target=self.process, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        if not self.start_app:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'Color Track ready')

    def vllm_result_callback(self, msg):
        if not self.task_start: return
        self.vllm_result = msg.data

    def play_audio_finish_callback(self, msg):
        if not self.task_start:
            return
        if msg.data:
            self.play_audio_finish = True

    def wakeup_callback(self, msg):
        if not self.task_start:
            return
        if msg.data:
            req_p = SetPoint.Request()
            req_p.data = Point(x=-1.0, y=-1.0, z=0.0)
            self.set_point_client_ot.call_async(req_p)
            req_s = SetBool.Request(); req_s.data = False
            self.start_client_ot.call_async(req_s)

    def process(self):
        while self.running:
            if self.vllm_result and self.task_start:
                img = self.image_queue.queue[-1] if not self.image_queue.empty() else None
                try:
                    raw = self.vllm_result
                    r = json.loads(raw[raw.find('{'):raw.rfind('}') + 1])
                    box = r.get('xyxy', [])

                    if box and img is not None:
                        h, w = img.shape[:2]
                        if os.environ["ASR_LANGUAGE"] == 'Chinese':
                            box = self.client.data_process(box, w, h)
                        else:
                            box = [int(box[0]*w), int(box[1]*h), int(box[2]*w), int(box[3]*h)]
                        cx, cy = (box[0]+box[2])//2, (box[1]+box[3])//2
                        cx, cy = max(0, min(w-1, cx)), max(0, min(h-1, cy))
                        self.get_logger().info(f'Detected: {r.get("object")}, center=({cx},{cy})')

                        if not self.start_app:
                            self.enter_client_ot.call_async(Trigger.Request())
                        req_p = SetPoint.Request()
                        req_p.data = Point(x=float(cx)/w, y=float(cy)/h, z=0.0)
                        self.set_point_client_ot.call_async(req_p)
                        req_s = SetBool.Request(); req_s.data = True
                        self.start_client_ot.call_async(req_s)

                        reply = r.get('response', f'已锁定目标')
                        m = String(); m.data = reply
                        self.tts_text_pub.publish(m)

                    else:
                        m = String(); m.data = r.get('response', '未找到目标')
                        self.tts_text_pub.publish(m)
                except (ValueError, TypeError, json.JSONDecodeError) as e:
                    self.get_logger().warn(f'Parse error: {e}')
                self.vllm_result = ''
                time.sleep(0.01)

def main():
    node = LLMColorTrack('vllm_track')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
