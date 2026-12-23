import os
import json
import queue
import rclpy
import time
import threading
import numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from std_msgs.msg import String
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger, SetBool, Empty

from speech import speech
from large_models.config import *
from large_models_msgs.msg import Tools
from large_models_msgs.srv import SetString, SetModel, SetContent, SetTools

class AgentProcess(Node):
    
    def __init__(self, name):
        
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.prompt = ''
        self.model = llm_model
        self.chat_text = ''
        self.model_type = 'llm'
        self.asr_result = ''
        self.enable_search = False
        self.enable_think = False
        self.tools = []
        self.tools_result = ''
        self.wait_for_tools_result = False
        self.start_record_chat = False
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)

        self.offline = False
        self.client = speech.OpenAIAPI(api_key, base_url)

        self.result_pub = self.create_publisher(String, '~/result', 1)
        self.tools_pub = self.create_publisher(Tools, '~/tools', 1)
        self.create_subscription(Tools, '~/tools_result', self.tools_process_callback, 1)
        self.create_subscription(String, 'vocal_detect/asr_result', self.asr_callback, 1)
        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        
        self.create_service(SetModel, '~/set_model', self.set_model_srv)
        self.create_service(SetString, '~/set_prompt', self.set_prompt_srv)
        self.create_service(SetContent, '~/set_llm_content', self.set_llm_content_srv)
        self.create_service(SetContent, '~/set_vllm_content', self.set_vllm_content_srv)
        self.create_service(SetTools, '~/set_tool', self.set_tools_srv)

        self.create_service(SetBool, '~/record_chat', self.record_chat)
        self.create_service(Trigger, '~/get_chat', self.get_chat)
        self.create_service(Empty, '~/clear_chat', self.clear_chat)
        self.timer = self.create_timer(0.0, self.init_process)

    def get_node_state(self, request, response):
        
        return response

    def init_process(self):
        self.timer.cancel()

        threading.Thread(target=self.tools_process, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        self.create_service(Trigger, 'status', self.status_srv)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def status_srv(self, request, response):
        response.success = True
        response.message = 'ready'
        return response

    def record_chat(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'record chat')
        self.start_record_chat = request.data
        response.success = True
        return response

    def get_chat(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'get chat')
        response.message = self.chat_text.rstrip(",")
        response.success = True
        return response

    def clear_chat(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'clear chat')
        self.chat_text = ''
        self.record_chat = False
        return response

    def asr_callback(self, msg):
        
        if msg.data != '':
            self.get_logger().info('\033[1;32m%s\033[0m' % 'thinking...')
            if self.start_record_chat:
                self.chat_text += msg.data + ','
                self.get_logger().info('\033[1;32m%s\033[0m' % 'record chat:' + self.chat_text)
            res = ''
            if self.model_type == 'llm':
                if os.environ["ASR_LANGUAGE"] != 'Chinese':
                    self.enable_think = None
                    self.enable_search = None
                res = self.client.llm(msg.data, self.prompt, model=self.model, enable_search=self.enable_search, enable_think=self.enable_think)
                self.get_logger().info('\033[1;32m%s\033[0m' % 'publish llm result:' + str(res))
            elif self.model_type == 'llm_tools':
                self.asr_result = msg
            elif self.model_type == 'vllm':
                image = self.image_queue.get(block=True)
                res = self.client.vllm(msg.data, image, prompt=self.prompt, model=self.model)
                self.get_logger().info('\033[1;32m%s\033[0m' % 'publish vllm result:' + str(res))
            if self.model_type != 'llm_tools':
                msg = String()
                msg.data = res
                self.result_pub.publish(msg)
        else:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'asr result none')

    def image_callback(self, ros_image):
        
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        bgr_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():

            self.image_queue.get()

        self.image_queue.put(bgr_image)

    def set_model_srv(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'set model')

        self.model = request.model
        self.model_type = request.model_type
        self.enable_think = request.enable_think
        if self.offline:
            self.enable_search = None
            self.client = speech.OllamaAPI(request.base_url)
            self.get_logger().info(f"loading finish: {self.client.llm('请回复ready', '', model=self.model, enable_search=self.enable_search, enable_think=self.enable_think)}")
        else:
            self.enable_search = request.enable_search
            self.client = speech.OpenAIAPI(request.api_key, request.base_url)
        response.success = True
        return response

    def set_prompt_srv(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'set prompt')
        self.prompt = request.data
        response.success = True
        return response

    def set_tools_srv(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'set tools')
        tools_list = []
            
        for tool_json in request.tools:
            tool = json.loads(tool_json)
            tools_list.append(tool)
        self.tools = tools_list.copy()

        response.success = True
        return response

    def set_llm_content_srv(self, request, response):
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'thinking...')
        if self.offline:
            client = speech.OllamaAPI(request.base_url)
        else:
            client = speech.OpenAIAPI(request.api_key, request.base_url)
        response.message = client.llm(request.query, request.prompt, model=request.model)
        response.success = True
        return response

    def set_vllm_content_srv(self, request, response):
        
        if request.image.data:
            self.get_logger().info(f'receive image')
            image = self.bridge.imgmsg_to_cv2(request.image, desired_encoding="bgr8")
        else:
            image = self.image_queue.get(block=True)
            self.get_logger().info(f'wait for image22222222222222222222222222222')
        if self.offline:
            client = speech.OllamaAPI(request.base_url)
        else:
            client = speech.OpenAIAPI(request.api_key, request.base_url)
        res = client.vllm(request.query, image, prompt=request.prompt, model=request.model)
        response.message = res
        response.success = True
        return response

    def tools_process(self):
        
        while rclpy.ok():
            if not self.wait_for_tools_result:
                if self.asr_result:

                    if os.environ["ASR_LANGUAGE"] != 'Chinese':
                        self.enable_think = None
                        self.enable_search = None
                    try:
                        res = self.client.llm_tools(self.asr_result.data, self.prompt, self.model, self.tools, enable_search=self.enable_search, enable_think=self.enable_think)
                    except json.decoder.JSONDecodeError as e:
                        self.get_logger().error(f'llm_tools JSON parse error: {e}. Recreating client and retrying...')

                        if self.offline:
                            self.client = speech.OllamaAPI(base_url)
                        else:
                            self.client = speech.OpenAIAPI(api_key, base_url)

                        try:
                            res = self.client.llm_tools(self.asr_result.data, self.prompt, self.model, self.tools, enable_search=self.enable_search, enable_think=self.enable_think)
                        except Exception as e2:
                            self.get_logger().error(f'llm_tools retry also failed: {e2}. Skipping this request.')
                            self.asr_result = ''
                            continue
                    except Exception as e:
                        self.get_logger().error(f'llm_tools error: {e}. Skipping this request.')
                        self.asr_result = ''
                        continue
                    self.asr_result = ''

                    if res[1]:

                        tools_msg = Tools()
                        tools_msg.id = res[1][0]
                        tools_msg.name = res[1][1]
                        data = json.dumps(res[1][2], ensure_ascii=False, indent=2)
                        if data:
                            tools_msg.data = data
                        self.tools_pub.publish(tools_msg)
                        self.wait_for_tools_result = True

                    if res[0] and not res[1]:
                        msg = String()
                        msg.data = res[0]
                        self.result_pub.publish(msg)
                else:
                    time.sleep(0.02)
            else:
                if self.tools_result:

                    try:
                        res = self.client.llm_tools_result(self.tools_result.id, self.tools_result.data)
                    except json.decoder.JSONDecodeError as e:
                        self.get_logger().error(f'llm_tools_result JSON parse error: {e}. Recreating client...')
                        if self.offline:
                            self.client = speech.OllamaAPI(base_url)
                        else:
                            self.client = speech.OpenAIAPI(api_key, base_url)
                        self.wait_for_tools_result = False
                        self.tools_result = ''
                        continue
                    except Exception as e:
                        self.get_logger().error(f'llm_tools_result error: {e}.')
                        self.wait_for_tools_result = False
                        self.tools_result = ''
                        continue

                    self.tools_result = ''
                    if res[1]:

                        tools_msg = Tools()
                        tools_msg.id = res[1][0]
                        tools_msg.name = res[1][1]
                        data = json.dumps(res[1][2], ensure_ascii=False, indent=2)
                        if data:
                            tools_msg.data = data

                        self.tools_pub.publish(tools_msg)
                    else:
                        self.wait_for_tools_result = False

                        try:
                            self.client.reset_tools()
                        except Exception:
                            pass

                    if res[0] and not res[1]:
                        msg = String()
                        msg.data = res[0]
                        self.result_pub.publish(msg)
                else:
                    time.sleep(0.02)

    def tools_process_callback(self, msg):
        
        self.tools_result = msg

def main():
    
    node = AgentProcess('agent_process')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('shutdown')
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()
