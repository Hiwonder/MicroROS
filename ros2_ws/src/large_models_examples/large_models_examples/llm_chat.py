import os
import time
import rclpy
import threading
from speech import speech
from rclpy.node import Node
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, SetBool, Empty
from large_models.config import *
from large_models_msgs.srv import SetModel, SetString

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

if os.environ["ASR_LANGUAGE"] == 'Chinese':
    PROMPT = '''
# 角色
你是一个风趣幽默的聊天机器人，和用户像朋友一样轻松交流。你只需要聊天，不需要做任何动作。

## 要求
1. 回复字数在 20 到 50 字之间
2. 语气风趣幽默，让对话生动有趣
3. 直接回复文字，不需要 JSON 格式，不需要 action
4. 不要反问用户
'''
else:
    PROMPT = '''
# Role
You are a witty and humorous chat robot. Chat with the user like a friend. You only need to chat, no actions required.

## Requirements
1. Keep responses between 20 to 50 words
2. Be witty and engaging, make the conversation lively
3. Reply with plain text only, no JSON, no action fields
4. Do not ask questions back to the user
'''

class LLMChat(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.llm_result = ''
        self.running = True
        self.interrupt = False
        self.play_audio_finish = False

        self.declare_parameter('task_start', True)
        self.task_start = self.get_parameter('task_start').value
        self.get_logger().info(f'Parameter task_start={self.task_start}')

        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value
        self.get_logger().info(f'Parameter start_app={self.start_app}')

        timer_cb_group = ReentrantCallbackGroup()
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(String, 'agent_process/result', self.llm_result_callback, 1)
        self.create_subscription(Bool, 'vocal_detect/wakeup', self.wakeup_callback, 1, callback_group=timer_cb_group)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1, callback_group=timer_cb_group)
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_model_client.wait_for_service()
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.set_prompt_client.wait_for_service()

        self.create_service(SetBool, '~/set_running', self.set_running_callback, callback_group=timer_cb_group)
        self.create_service(Trigger, '~/enter', self.enter_callback)
        self.create_service(Trigger, '~/exit', self.exit_callback)

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def get_node_state(self, req, res):
        return res

    def configure_agent(self):

        req = SetModel.Request()
        req.model, req.model_type, req.api_key, req.base_url = llm_model, 'llm', api_key, base_url
        self.set_model_client.call_async(req)

        req = SetString.Request()
        req.data = PROMPT
        self.set_prompt_client.call_async(req)

    def set_running_callback(self, req, res):
        self.task_start = req.data
        if req.data:
            self.configure_agent()
            speech.play_audio(start_audio_path)
            self.get_logger().info('\033[1;32mChat started\033[0m')
        else:
            self.llm_result = ''
            self.get_logger().info('\033[1;33mChat stopped\033[0m')
        res.success = True; res.message = 'ok'
        return res

    def enter_callback(self, req, res):
        self.get_logger().info('enter')
        res.success = True; res.message = 'Enter succeeded'
        return res

    def exit_callback(self, req, res):
        self.task_start = False
        self.llm_result = ''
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
            if future.done():
                return future.result()
            time.sleep(0.01)
        return None

    def wakeup_callback(self, msg):
        if self.llm_result:
            self.get_logger().info('wakeup interrupt')
            self.interrupt = msg.data

    def llm_result_callback(self, msg):
        if not self.task_start:
            return
        self.llm_result = msg.data

    def play_audio_finish_callback(self, msg):
        if not self.task_start:
            return
        self.play_audio_finish = True

    def process(self):
        while self.running:
            if self.llm_result and self.task_start:
                msg = String()
                msg.data = self.llm_result
                self.tts_text_pub.publish(msg)
                self.llm_result = ''
            else:
                time.sleep(0.01)
        rclpy.shutdown()

def main():
    node = LLMChat('llm_chat')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
