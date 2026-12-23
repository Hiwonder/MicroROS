import json
import math
import os
import queue
import re
import textwrap
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from large_models.config import *
from large_models_msgs.msg import Tools
from large_models_msgs.srv import SetModel, SetString, SetTools
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from speech import speech
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
from interfaces.srv import SetBox
from interfaces.srv import SetString as SetColor

IMG_W = 320
IMG_H = 240
MOVE_TIMEOUT_SEC = 120.0
PICK_TIMEOUT_SEC = 60.0
PLACE_TIMEOUT_SEC = 90.0
DETECT_FRAME_TIMEOUT = 3.0

COLOR_CN = {
    'red': '红',
    'green': '绿',
    'blue': '蓝',
}
COLOR_EN = {v: k for k, v in COLOR_CN.items()}
COLOR_EN.update({'红色': 'red', '绿色': 'green', '蓝色': 'blue', '红': 'red', '绿': 'green', '蓝': 'blue'})

SRC_LOCATIONS = '/home/ubuntu/ros2_ws/src/factory_scene/config/factory_locations.yaml'


def resolve_locations_path(preferred=''):
    if preferred and os.path.isfile(preferred):
        return preferred
    if os.path.isfile(SRC_LOCATIONS):
        return SRC_LOCATIONS
    try:
        share = get_package_share_directory('factory_scene')
        path = os.path.join(share, 'config', 'factory_locations.yaml')
        if os.path.isfile(path):
            return path
    except Exception:
        pass
    return SRC_LOCATIONS


def xyxy1000_to_img(xyxy):
    xmin, ymin, xmax, ymax = [float(v) for v in xyxy]
    return [
        int(xmin / 1000.0 * IMG_W),
        int(ymin / 1000.0 * IMG_H),
        int(xmax / 1000.0 * IMG_W),
        int(ymax / 1000.0 * IMG_H),
    ]


def build_tools(location_enum):
    return [
        {
            'type': 'function',
            'function': {
                'name': 'move',
                'description': 'Navigate to a factory zone via road network.',
                'parameters': {
                    'type': 'object',
                    'properties': {
                        'location': {
                            'type': 'string',
                            'description': 'Factory zone name',
                            'enum': location_enum,
                        }
                    },
                    'required': ['location'],
                },
            },
        },
        {
            'type': 'function',
            'function': {
                'name': 'pick',
                'description': 'Pick a block. Use color for named color; use box xyxy from detect for left-first or unlabeled targets.',
                'parameters': {
                    'type': 'object',
                    'properties': {
                        'color': {
                            'type': 'string',
                            'description': 'Target color name such as red/green/blue or 红/绿/蓝',
                        },
                        'box': {
                            'type': 'array',
                            'items': {'type': 'number'},
                            'description': 'xyxy in 0-1000 from detect',
                        },
                    },
                },
            },
        },
        {
            'type': 'function',
            'function': {
                'name': 'place',
                'description': 'Place held block. Production bin: red/green/blue. Waste: yellow. Shipping/QC: forward.',
                'parameters': {
                    'type': 'object',
                    'properties': {
                        'target': {
                            'type': 'string',
                            'description': 'Place target',
                            'enum': ['red', 'green', 'blue', 'yellow', 'forward'],
                        }
                    },
                    'required': ['target'],
                },
            },
        },
        {
            'type': 'function',
            'function': {
                'name': 'detect',
                'description': 'Detect blocks in camera view. Returns JSON with description, objects(xyxy 0-1000 left-to-right), counts.',
                'parameters': {
                    'type': 'object',
                    'properties': {
                        'question': {
                            'type': 'string',
                            'description': 'What to look for, e.g. left-first block, inventory, defect',
                        }
                    },
                    'required': ['question'],
                },
            },
        },
    ]


def build_prompt(language, location_names):
    if language == 'Chinese':
        locs = '、'.join(location_names)
        return textwrap.dedent(f"""
            # 角色
            你是工厂路网物流机器人助手，用第一人称简短交流。

            # 地点与工具
            可用地点：{locs}
            可用工具：move / pick / place / detect
            每次只调用一个工具，等回传成功后再继续。

            # 规则
            1. 有颜色目标：直接 pick(color)，不要先 detect。
            2. 无颜色目标（如左边第一个方块、不良品）：先 detect，再立即 pick(box) 传入 xyxy，中间不插其它动作。
            3. place 必须带 target：生产区放对应色仓用 red/green/blue；废料用 yellow；发货区与质检区用 forward（Twist 前进再放）。
            4. 已持有再 pick、未持有再 place 会失败，按失败原因停下。
            5. 发货区盘点后、质检区发现不良品后，停下等用户确认。
            6. 补货优先于清理不良品。
            7. 任一步失败立即停止并报告。
            8. 每次工具调用前后各给一句短提示。

            # 标准流程
            1. 配送：move(原料区) → detect(左边第一个方块) → pick(box) → move(生产区) → place(方块颜色) → move(发货区) → detect(库存) → 报缺货并等确认
            2. 补货确认：move(质检区) → detect(不良品与各色) → 报不良并等确认
            3. 补货后清理：pick(缺货色) → move(发货区) → place(forward) → move(质检区) → detect(不良品) → pick(box) → move(原料区) → place(yellow)
            4. 生产补质检：move(生产区) → pick(缺色) → move(质检区) → place(forward)
        """).strip()

    locs = ', '.join(location_names)
    return textwrap.dedent(f"""
        # Role
        You are a factory road-network logistics robot assistant. Speak briefly in first person. Answer in English.

        # Locations and Tools
        Locations: {locs}
        Tools: move / pick / place / detect
        Call one tool at a time and wait for success before the next.

        # Rules
        1. Colored target: pick(color) directly; do not detect first.
        2. Unlabeled target (e.g. leftmost block, defect): detect, then immediately pick(box) with xyxy; no other action in between.
        3. place requires target: production bin red/green/blue; waste yellow; shipping and QC use forward.
        4. pick while holding or place while empty will fail; stop and report.
        5. After shipping inventory or QC defect report, stop and wait for user confirm.
        6. Restock before cleaning defects.
        7. On any failure, stop and report immediately.
        8. Give a short text reply before and after every tool call.

        # Standard Flow
        1. Deliver: move(原料区) → detect(leftmost block) → pick(box) → move(生产区) → place(block color) → move(发货区) → detect(inventory) → report shortage and wait
        2. Restock check: move(质检区) → detect(defects and colors) → report defects and wait
        3. Restock then clean: pick(missing color) → move(发货区) → place(forward) → move(质检区) → detect(defect) → pick(box) → move(原料区) → place(yellow)
        4. Production to QC: move(生产区) → pick(missing color) → move(质检区) → place(forward)
    """).strip()


class LogColors:
    RESET = '\033[0m'
    BOLD = '\033[1m'
    YELLOW = '\033[93m'
    GREEN = '\033[92m'


class FactoryLLMTool(Node):
    def __init__(self, name='factory_llm_tool'):
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.language = os.environ.get('ASR_LANGUAGE', 'Chinese')
        self.cb_group = ReentrantCallbackGroup()
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)
        self.tools = []
        self.running = True
        self.reach_goal = False
        self.moving = False
        self.tool_busy = False
        self.picked = False
        self.pick_state = 'IDLE'
        self.last_detect = None
        self.cached_missing_color = None
        self.cached_defect_box = None

        self.declare_parameter('locations_path', SRC_LOCATIONS)
        self.locations_path = resolve_locations_path(
            str(self.get_parameter('locations_path').value))
        self._load_locations()

        if self.language == 'Chinese':
            self.vllm_model_name = 'qwen3.7-max'
        else:
            self.vllm_model_name = vllm_model

        if self.language == 'English':
            self.client = speech.OpenAIAPI(vllm_api_key, vllm_base_url)
        else:
            self.client = speech.OpenAIAPI(api_key, base_url)

        self.set_tool_client = self.create_client(SetTools, 'agent_process/set_tool')
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.nav_stop_client = self.create_client(Trigger, 'road_network_navigator/stop')
        self.pick_color_client = self.create_client(SetColor, 'factory_pick_place/set_target_color')
        self.pick_box_client = self.create_client(SetBox, 'factory_pick_place/set_target_box')
        self.place_client = self.create_client(SetColor, 'factory_pick_place/place')
        self.status_client = self.create_client(Trigger, 'factory_pick_place/get_status')

        self.create_subscription(Tools, 'agent_process/tools', self.tools_callback, 1, callback_group=self.cb_group)
        self.create_subscription(String, 'agent_process/result', self.llm_result_callback, 1)
        self.tools_result_pub = self.create_publisher(Tools, 'agent_process/tools_result', 1)
        self.create_subscription(Bool, 'road_network_navigator/reach_final', self.reach_goal_callback, 1, callback_group=self.cb_group)
        self.waypoint_pub = self.create_publisher(Int32, 'request_waypoint', 1)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.create_subscription(Bool, 'factory_pick_place/picked', self.picked_callback, 1, callback_group=self.cb_group)
        self.create_subscription(String, 'factory_pick_place/state_topic', self.pick_state_callback, 1, callback_group=self.cb_group)

        self.timer = self.create_timer(0.0, self.init_process, callback_group=self.cb_group)

    def _load_locations(self):
        with open(self.locations_path, 'r', encoding='utf-8') as f:
            data = yaml.load(f, Loader=yaml.FullLoader) or {}
        self.locations = data.get('locations', {})
        self.product_colors = [c.lower() for c in data.get('product_colors', ['red', 'green', 'blue'])]
        self.location_enum = list(self.locations.keys())
        self.tools_spec = build_tools(self.location_enum)
        self.prompt = build_prompt(self.language, self.location_enum)

    def _resolve_location(self, location):
        name = str(location).strip()
        if name in self.locations:
            return name, self.locations[name]
        return None, None

    def _normalize_color(self, color):
        if color is None:
            return None
        c = str(color).strip().lower()
        if c in self.product_colors:
            return c
        if color in COLOR_EN:
            return COLOR_EN[color]
        if c in COLOR_EN:
            return COLOR_EN[c]
        return c if c in ('red', 'green', 'blue') else None

    def _action_result(self, success, message):
        return json.dumps({'success': bool(success), 'message': str(message)}, ensure_ascii=False)

    def _get_gripper_status(self, timeout=2.0):
        if not self.status_client.wait_for_service(timeout_sec=timeout):
            return None
        future = self.status_client.call_async(Trigger.Request())
        start = time.time()
        while rclpy.ok() and time.time() - start < timeout:
            if future.done():
                try:
                    resp = future.result()
                    return json.loads(resp.message)
                except Exception:
                    return None
            time.sleep(0.02)
        return None

    def _ensure_pick_ready(self):
        status = self._get_gripper_status()
        if status is None:
            return None, self._action_result(False, 'get_status unavailable')
        if status.get('busy'):
            return status, self._action_result(False, f"busy: {status.get('state')}")
        if status.get('state') == 'FAILED':
            return status, self._action_result(
                False, f"pick node failed: {status.get('last_error', '')}")
        if status.get('holding'):
            return status, self._action_result(False, 'already holding; place first')
        return status, None

    def _ensure_place_ready(self):
        status = self._get_gripper_status()
        if status is None:
            return None, self._action_result(False, 'get_status unavailable')
        if status.get('busy'):
            return status, self._action_result(False, f"busy: {status.get('state')}")
        if status.get('state') == 'FAILED':
            return status, self._action_result(
                False, f"pick node failed: {status.get('last_error', '')}")
        if not status.get('holding') and not self.picked:
            return status, self._action_result(False, 'not holding')
        return status, None

    def _stop_navigation(self):
        self.moving = False
        if self.nav_stop_client.wait_for_service(timeout_sec=1.0):
            try:
                future = self.nav_stop_client.call_async(Trigger.Request())
                start = time.time()
                while rclpy.ok() and time.time() - start < 2.0:
                    if future.done():
                        break
                    time.sleep(0.02)
            except Exception as e:
                self.get_logger().warn(f'nav stop failed: {e}')

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, 'bgr8')
        bgr_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                pass
        self.image_queue.put(bgr_image)

    def reach_goal_callback(self, msg):
        arrived = bool(msg.data)
        self.reach_goal = arrived
        if arrived:
            self.moving = False
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}reach_final={self.reach_goal}{LogColors.RESET}')

    def picked_callback(self, msg):
        self.picked = bool(msg.data)

    def pick_state_callback(self, msg):
        self.pick_state = msg.data

    def llm_result_callback(self, msg):
        text_to_speak = msg.data
        is_list_response = re.search(r'^\s*\d+\.', text_to_speak, re.MULTILINE)
        if not is_list_response:
            tts_msg = String()
            tts_msg.data = text_to_speak
            self.tts_text_pub.publish(tts_msg)

    def tools_callback(self, msg):
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tool {msg.name}: {msg.data}{LogColors.RESET}')
        self.tools = [msg.id, msg.name, json.loads(msg.data)]

    def _wait_for_services(self, timeout_sec=5.0):
        for client, name in [
            (self.set_model_client, 'set_model'),
            (self.set_prompt_client, 'set_prompt'),
            (self.set_tool_client, 'set_tool'),
        ]:
            if not client.wait_for_service(timeout_sec=timeout_sec):
                self.get_logger().warn(f'Service {name} not available')

    def send_request(self, client, msg, timeout_sec=5.0):
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=timeout_sec):
                self.get_logger().error(f'service unavailable: {client.srv_name}')
                return None
        future = client.call_async(msg)
        start = time.time()
        while rclpy.ok() and time.time() - start < timeout_sec:
            if future.done():
                try:
                    return future.result()
                except Exception as e:
                    self.get_logger().error(f'Service call failed: {e}')
                    return None
            time.sleep(0.01)
        self.get_logger().error(f'service call timeout: {client.srv_name}')
        return None

    def init_process(self):
        self.timer.cancel()
        self._wait_for_services()

        msg = SetModel.Request()
        msg.model_type = 'llm_tools'
        if self.language == 'Chinese':
            msg.model = 'qwen3.7-max'
            msg.api_key = api_key
            msg.base_url = base_url
        else:
            msg.model = 'qwen/qwen3.7-max'
            msg.api_key = vllm_api_key
            msg.base_url = vllm_base_url
        self.send_request(self.set_model_client, msg)

        prompt_msg = SetString.Request()
        prompt_msg.data = self.prompt
        self.send_request(self.set_prompt_client, prompt_msg)

        tools_json = [json.dumps(tool, ensure_ascii=False) for tool in self.tools_spec]
        tools_msg = SetTools.Request()
        tools_msg.tools = tools_json
        self.send_request(self.set_tool_client, tools_msg)

        threading.Thread(target=self.process, daemon=True).start()
        try:
            speech.play_audio(start_audio_path)
        except Exception:
            pass
        self.create_service(Trigger, '~/init_finish', lambda req, resp: resp)
        self.get_logger().info('\033[1;32mfactory_llm_tool start\033[0m')

    def move(self, location):
        canon, node_id = self._resolve_location(location)
        if node_id is None:
            return self._action_result(False, f'unknown location: {location}')
        status = self._get_gripper_status()
        if status and status.get('busy'):
            return self._action_result(False, f"busy: {status.get('state')}")
        if self.moving:
            self._stop_navigation()
            time.sleep(0.2)
        self.reach_goal = False
        self.moving = True
        msg = Int32()
        msg.data = int(node_id)
        self.waypoint_pub.publish(msg)
        self.get_logger().info(f'move to {canon} id={node_id}')
        start = time.time()
        while rclpy.ok() and time.time() - start < MOVE_TIMEOUT_SEC:
            if self.reach_goal:
                self.moving = False
                return self._action_result(True, f'arrived {canon}')
            time.sleep(0.1)
        self._stop_navigation()
        return self._action_result(False, f'move timeout to {canon}')

    def pick(self, color=None, box=None):
        self._stop_navigation()
        _, err = self._ensure_pick_ready()
        if err is not None:
            return err

        color_name = self._normalize_color(color)
        box_vals = box
        if box_vals is None and self.last_detect and self.last_detect.get('objects'):
            if color_name is None:
                box_vals = self.last_detect['objects'][0].get('xyxy')

        self.picked = False
        self.pick_state = 'TRACKING'

        if color_name:
            if not self.pick_color_client.wait_for_service(timeout_sec=2.0):
                return self._action_result(False, 'set_target_color unavailable')
            req = SetColor.Request()
            req.data = color_name
            resp = self.send_request(self.pick_color_client, req)
            if resp is None or not resp.success:
                return self._action_result(False, getattr(resp, 'message', 'set color failed'))
        elif box_vals and len(box_vals) == 4:
            if not self.pick_box_client.wait_for_service(timeout_sec=2.0):
                return self._action_result(False, 'set_target_box unavailable')
            px = xyxy1000_to_img(box_vals)
            req = SetBox.Request()
            req.x_min, req.y_min, req.x_max, req.y_max = px
            resp = self.send_request(self.pick_box_client, req)
            if resp is None or not resp.success:
                return self._action_result(False, getattr(resp, 'message', 'set box failed'))
        else:
            return self._action_result(False, 'pick needs color or box')

        start = time.time()
        while rclpy.ok() and time.time() - start < PICK_TIMEOUT_SEC:
            if self.pick_state == 'FAILED':
                status = self._get_gripper_status()
                err = (status or {}).get('last_error') or 'pick failed'
                return self._action_result(False, err)
            if self.picked:
                status = self._get_gripper_status()
                if status is None or status.get('holding') or status.get('state') == 'IDLE':
                    return self._action_result(True, 'pick success')
            time.sleep(0.1)

        status = self._get_gripper_status()
        if status and status.get('holding'):
            return self._action_result(True, 'pick success')
        return self._action_result(False, 'pick timeout')

    def place(self, target=None):
        self._stop_navigation()
        status, err = self._ensure_place_ready()
        if err is not None:
            return err
        if not self.place_client.wait_for_service(timeout_sec=2.0):
            return self._action_result(False, 'place service unavailable')
        place_target = (target or '').strip().lower()
        if not place_target and status:
            place_target = (status.get('held_color') or 'forward')
        if not place_target:
            place_target = 'forward'
        req = SetColor.Request()
        req.data = place_target
        resp = self.send_request(self.place_client, req)
        if resp is None or not resp.success:
            return self._action_result(False, getattr(resp, 'message', 'place rejected'))

        start = time.time()
        while rclpy.ok() and time.time() - start < PLACE_TIMEOUT_SEC:
            if self.pick_state == 'FAILED':
                status = self._get_gripper_status()
                return self._action_result(
                    False, (status or {}).get('last_error') or 'place failed')
            if self.pick_state == 'IDLE' and not self.picked:
                return self._action_result(True, f'place success ({place_target})')
            status = self._get_gripper_status()
            if status and status.get('state') == 'FAILED':
                return self._action_result(False, status.get('last_error') or 'place failed')
            if status and status.get('state') == 'IDLE' and not status.get('holding'):
                return self._action_result(True, f'place success ({place_target})')
            time.sleep(0.1)
        return self._action_result(False, 'place timeout')

    def _parse_detect_json(self, raw):
        start = raw.find('{')
        end = raw.rfind('}')
        if start < 0 or end <= start:
            raise ValueError('no json')
        data = json.loads(raw[start:end + 1])
        objects = data.get('objects') or []
        normalized = []
        for obj in objects:
            xyxy = obj.get('xyxy') or []
            if len(xyxy) != 4:
                continue
            vals = [float(v) for v in xyxy]
            if not all(math.isfinite(v) and 0.0 <= v <= 1000.0 for v in vals):
                continue
            color = self._normalize_color(obj.get('color')) or str(obj.get('color', '')).lower()
            quality = obj.get('quality', 'unknown')
            normalized.append({
                'label': obj.get('label') or obj.get('object') or 'block',
                'color': color,
                'quality': quality,
                'xyxy': vals,
            })
        normalized.sort(key=lambda o: o['xyxy'][0])
        counts = {c: 0 for c in self.product_colors}
        for obj in normalized:
            c = obj['color']
            if c in counts:
                counts[c] += 1
        for c in self.product_colors:
            if c in (data.get('counts') or {}):
                try:
                    counts[c] = int(data['counts'][c])
                except Exception:
                    pass
        if all(v == 0 for v in counts.values()) and normalized:
            counts = {c: 0 for c in self.product_colors}
            for obj in normalized:
                if obj['color'] in counts:
                    counts[obj['color']] += 1
        description = data.get('description') or ''
        return {
            'description': description,
            'objects': normalized,
            'counts': counts,
        }

    def detect(self, question):
        try:
            rgb_image = self.image_queue.get(block=True, timeout=DETECT_FRAME_TIMEOUT)
        except queue.Empty:
            return self._action_result(False, 'no camera frame')

        q = question or ''
        if self.language == 'Chinese':
            prompt = textwrap.dedent(f"""
                观察画面中的彩色方块。只返回 JSON，不要其它文字：
                {{
                  "description": "一句画面描述",
                  "objects": [
                    {{"label":"block","color":"red|green|blue","quality":"good|defect|unknown","xyxy":[xmin,ymin,xmax,ymax]}}
                  ],
                  "counts": {{"red":0,"green":0,"blue":0}}
                }}
                xyxy 每个值必须是 0 到 1000。objects 按从左到右排序。
                问题："{q}"
            """).strip()
        else:
            prompt = textwrap.dedent(f"""
                Observe colored blocks. Return JSON only:
                {{
                  "description": "one sentence",
                  "objects": [
                    {{"label":"block","color":"red|green|blue","quality":"good|defect|unknown","xyxy":[xmin,ymin,xmax,ymax]}}
                  ],
                  "counts": {{"red":0,"green":0,"blue":0}}
                }}
                Every xyxy value must be 0 to 1000. Sort objects left to right.
                Question: "{q}"
            """).strip()

        try:
            raw = self.client.vllm(q, rgb_image, prompt=prompt, model=self.vllm_model_name)
            parsed = self._parse_detect_json(raw)
        except Exception as e:
            self.get_logger().error(f'detect failed: {e}')
            return self._action_result(False, f'detect failed: {e}')

        if '库存' in q or 'inventory' in q.lower() or '发货' in q:
            missing_list = [c for c in self.product_colors if parsed['counts'].get(c, 0) == 0]
            parsed['missing_colors'] = missing_list
            self.cached_missing_color = missing_list[0] if missing_list else None
            if missing_list:
                names = '、'.join(COLOR_CN.get(c, c) for c in missing_list)
                hint = f'；库存 {parsed["counts"]}；缺少{names}色成品，是否需要补充？'
            else:
                hint = f'；库存 {parsed["counts"]}；各色齐全'
            parsed['description'] = (parsed.get('description', '') + hint).strip('；')

        if '不良' in q or 'defect' in q.lower() or '质检' in q:
            defect_objs = [o for o in parsed['objects'] if o.get('quality') == 'defect']
            if defect_objs:
                self.cached_defect_box = defect_objs[0]['xyxy']
                colors = sorted({o['color'] for o in defect_objs})
                names = '、'.join(COLOR_CN.get(c, c) for c in colors)
                hint = f'；发现{names}色不良品，是否要清理不良品？'
            else:
                hint = '；未发现不良品'
            parsed['description'] = (parsed.get('description', '') + hint).strip('；')

        self.last_detect = parsed

        tts_msg = String()
        tts_msg.data = parsed.get('description', '')
        if tts_msg.data:
            self.tts_text_pub.publish(tts_msg)

        return json.dumps(parsed, ensure_ascii=False)

    def process(self):
        while rclpy.ok() and self.running:
            if self.tools:
                if self.tool_busy:
                    time.sleep(0.05)
                    continue
                tool_id, tool_name, args_dict = self.tools
                self.tools = []
                self.tool_busy = True
                res = None
                try:
                    if tool_name == 'move':
                        res = self.move(args_dict.get('location'))
                    elif tool_name == 'pick':
                        res = self.pick(color=args_dict.get('color'), box=args_dict.get('box'))
                    elif tool_name == 'place':
                        res = self.place(target=args_dict.get('target'))
                    elif tool_name == 'detect':
                        res = self.detect(args_dict.get('question'))
                    else:
                        res = self._action_result(False, f'unknown tool {tool_name}')
                    if res is not None:
                        self.tools_result_pub.publish(Tools(id=tool_id, name=tool_name, data=res))
                except Exception as e:
                    self.get_logger().error(f'Tool {tool_name} error: {e}')
                    res = self._action_result(False, f'tool error: {e}')
                    self.tools_result_pub.publish(Tools(id=tool_id, name=tool_name, data=res))
                finally:
                    self.tool_busy = False
                time.sleep(0.3)
            else:
                time.sleep(0.02)


def main():
    rclpy.init()
    node = FactoryLLMTool('factory_llm_tool')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
