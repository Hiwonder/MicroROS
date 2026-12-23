import os
import re
import cv2
import ast
import time
import json
import math
import rclpy
import queue
import requests
import subprocess
import textwrap
import threading
import importlib

from cv_bridge import CvBridge
from openai import OpenAI

from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import String, Bool, Float32
from std_srvs.srv import Trigger, SetBool, Empty

from interfaces.srv import SetPoint, SetPose2D
from interfaces.srv import SetString as SetColor

from speech import speech
from large_models.config import *
from large_models import config as cfg
from large_models_msgs.msg import Tools
from large_models_msgs.srv import SetApiKey, SetInt32, SetModel, SetString, SetTools

from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl, PWMServoState, SetPWMServoState

LLM_CONTROL_POSE = [[1, 1200], [2, 1500], [3, 1500], [4, 1500]]
LLM_EXIT_POSE = [[1, 1200], [2, 1500], [3, 1500], [4, 1500]]
DEFAULT_CAMERA_IMAGE_TOPIC = 'usb_cam/image_raw'
TOOL_IMAGE_TOPICS = {
    'line_following': 'line_following/image_result',
    'object_tracking': 'object_tracking/image_result',
    'color_track_pick': 'color_track_pick/image_result',
}
TOOL_IMAGE_STALE_TIMEOUT = 0.35
OBJECT_TRACKING_IMAGE_LOSS_TIMEOUT = 2.0
STATE_EMOTION_IDLE = '空闲状态'
STATE_EMOTION_LISTENING = '聆听'
STATE_EMOTION_THINKING = '空闲状态'
STATE_EMOTION_TALKING = '说话'
STATE_EMOTION_BOOT = '启动'
EMOTION_LOOP_FOREVER = 0
EMOTION_LOOP_ONCE = 1
DISABLED_EMOTION_NAMES = {'疑惑', '震惊'}
DEFAULT_LINEAR_X = 0.0
DEFAULT_LINEAR_Y = 0.0
DEFAULT_ANGULAR_Z = 0.0
DEFAULT_MOVE_DURATION = 2.0
FULL_TURN_ANGULAR_Z = 1.3
FULL_TURN_DURATION = 2.0 * math.pi / FULL_TURN_ANGULAR_Z
ARM_SERVO_ID = 1
GRIPPER_SERVO_ID = 2
ARM_RAISED_PULSE = 1800
ARM_LOWERED_PULSE = 1200
GRIPPER_OPEN_PULSE = 2300
GRIPPER_CLOSED_PULSE = 1500
ARM_MOVE_DURATION = 0.3
GRIPPER_MOVE_DURATION = 0.05
ARM_ACTION_INTERVAL = 1.0
LIDAR_SCAN_TOPIC = 'scan'
LIDAR_READ_TIMEOUT = 1.0
LIDAR_FRONT_HALF_ANGLE = math.radians(2.0)
LIDAR_SIDE_HALF_ANGLE = math.radians(15.0)
_CONFIG_PATH = os.path.realpath(cfg.__file__)

_WEATHER_CN = {0: '晴', 1: '大部晴', 2: '多云', 3: '阴', 45: '雾', 48: '霜雾',
               51: '小雨', 53: '中雨', 55: '大雨', 61: '小雨', 63: '中雨', 65: '大雨',
               71: '小雪', 73: '中雪', 75: '大雪', 80: '阵雨', 81: '中阵雨', 82: '大阵雨',
               95: '雷暴', 96: '雷暴伴冰雹', 99: '强雷暴伴冰雹'}
_WEATHER_EN = {0: 'Clear', 1: 'Mainly Clear', 2: 'Partly Cloudy', 3: 'Overcast',
               45: 'Foggy', 48: 'Rime Fog',
               51: 'Light Drizzle', 53: 'Moderate Drizzle', 55: 'Dense Drizzle',
               61: 'Slight Rain', 63: 'Moderate Rain', 65: 'Heavy Rain',
               71: 'Slight Snow', 73: 'Moderate Snow', 75: 'Heavy Snow',
               80: 'Rain Showers', 81: 'Moderate Showers', 82: 'Violent Showers',
               95: 'Thunderstorm', 96: 'Thunderstorm w/ Hail', 99: 'Severe Thunderstorm'}
_DAY_CN = ['今天', '明天', '后天', '大后天']
_DAY_EN = ['Today', 'Tomorrow', 'the day after tomorrow', '3 days from now']

def load_emotion_config():
    return [
        {'id': 0, 'zh': '空闲状态', 'en': 'idle'},
        {'id': 1, 'zh': '聆听', 'en': 'listening'},
        {'id': 2, 'zh': '说话', 'en': 'talking'},
        {'id': 3, 'zh': '启动', 'en': 'boot'},
        {'id': 7, 'zh': '开心', 'en': 'happy'},
        {'id': 8, 'zh': '难过', 'en': 'sad'},
        {'id': 9, 'zh': '生气', 'en': 'angry'},
    ]

def build_emotion_maps(emotions):
    by_name = {}
    by_id = {}
    for item in emotions:
        if not isinstance(item, dict):
            continue
        emotion_id = item.get('id')
        zh = str(item.get('zh', '')).strip()
        en = str(item.get('en', '')).strip()
        if emotion_id is not None:
            by_id[int(emotion_id)] = item
            by_name[str(emotion_id)] = item
        if zh:
            by_name[zh.lower()] = item
        if en:
            by_name[en.lower()] = item
    return by_name, by_id

AVAILABLE_EMOTIONS = load_emotion_config()

class RunningMode:
    ALL = 0
    DESCRIBE_VIEW = 1
    ROBOT_MOVE = 2

TOOL_MODE_MAP = {
    'describe_current_view': [RunningMode.ALL, RunningMode.DESCRIBE_VIEW],
    'robot_move_control':   [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'robot_arm_control':    [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'line_follow_control':  [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'object_tracking_control': [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'color_pick_block':     [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'place_color_block':    [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'get_lidar_distances':  [RunningMode.ALL, RunningMode.ROBOT_MOVE],
    'get_available_emotions': [RunningMode.ALL],
    'show_emotion':         [RunningMode.ALL],
    'query_weather':        [RunningMode.ALL],
}

ALL_TOOLS = [
    {
        "type": "function",
        "function": {
            "name": "describe_current_view",
            "description": "详细描述机器人摄像头当前看到的画面内容，以回答用户提出的具体问题,一般用在移动到某个地点之后(Describe in detail what the robot camera currently sees to answer user's specific questions)",
            "parameters": {
                "type": "object",
                "properties": {
                    "question": {
                        "type": "string",
                        "description": "关于当前画面的具体问题(Specific questions about the current view)",
                    }
                },
                "required": ["question"]
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "color_pick_block",
            "description": "寻找、对齐并夹取指定颜色的色块。仅用于用户明确要求夹取、抓取、拾取、拿取或放置色块；即使用户说的是跟随颜色，也不能使用本工具。工具会等待夹取完成；成功时机械臂保持拿着色块，供后续放到手上。(Use only for explicit pick/grasp/take/place requests for a colored block, never for tracking or following.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "color": {
                        "type": "string",
                        "description": "要夹取的颜色，例如 red、green、blue 或配置中的颜色名。(Color to pick.)"
                    }
                },
                "required": ["color"]
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "place_color_block",
            "description": "将当前已夹取的色块直接放下。工具会等待完成，并自动退出色块夹取玩法、恢复机械臂退出姿态。(Put down the held color block, then exit the color-pick mode.)",
            "parameters": {
                "type": "object",
                "properties": {}
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "robot_move_control",
            "description": "控制机器人移动。速度必须为浮点数；可指定 duration、distance（米）或 turn_degrees（角度）。原地转一圈使用 motion=full_turn。(Control robot movement. Velocities are floats. Use duration, distance in meters, or turn_degrees.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "linear_x": {
                        "type": "number",
                        "description": "X轴线速度，必须使用浮点数；不前后移动时为0.0，前后移动建议使用±0.1m/s。(X-axis velocity as a float; 0.0 when idle, typically ±0.1 m/s for forward/backward movement.)",
                        "default": DEFAULT_LINEAR_X,
                    },
                    "linear_y": {
                        "type": "number",
                        "description": "Y轴线速度，必须使用浮点数；不横移时为0.0，横移建议使用±0.1m/s。(Y-axis velocity as a float; 0.0 when idle, typically ±0.1 m/s for lateral movement.)",
                        "default": DEFAULT_LINEAR_Y,
                    },
                    "angular_z": {
                        "type": "number",
                        "description": "Z轴角速度，必须为浮点数；不旋转时为0.0。(Z-axis angular velocity as a float; 0.0 when idle.)",
                        "default": DEFAULT_ANGULAR_Z,
                    },
                    "duration": {
                        "type": "number",
                        "description": "移动持续时间，单位秒；未指定 distance 时默认2秒。指定 distance 后本参数会被自动计算的时间覆盖。(Movement duration in seconds; defaults to 2 seconds when distance is omitted. Distance overrides it.)",
                        "default": DEFAULT_MOVE_DURATION,
                        "exclusiveMinimum": 0,
                    },
                    "distance": {
                        "type": "number",
                        "description": "直线移动距离，单位米，必须为正数；方向由 linear_x 或 linear_y 的正负决定。例如前进10厘米：linear_x=0.1、distance=0.1。(Positive travel distance in meters. Direction comes from the sign of linear_x or linear_y.)",
                        "exclusiveMinimum": 0,
                    },
                    "turn_degrees": {
                        "type": "number",
                        "minimum": -360,
                        "maximum": 360,
                        "description": "原地转动角度，范围 -360 到 360；正数左转，负数右转。按完整360度的固定速度和时间比例计算，不能与 distance 或 motion 同时使用。例如左转90度为90，右转90度为-90。(In-place turn angle from -360 to 360. Positive is left, negative is right.)",
                    },
                    "motion": {
                        "type": "string",
                        "enum": ["full_turn"],
                        "description": "原地转一圈：自动使用 angular_z=1.3、duration=4.83 秒。(One in-place rotation.)",
                    }
                },
                "required": []
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "line_follow_control",
            "description": "控制巡线。start 时依次进入巡线、设置颜色并启动，然后阻塞等待；只有巡线真正开始后连续超过10帧速度为零且确认停车时才返回。stop 时停止并退出巡线以恢复机械臂姿态；status 查询状态；wait_for_clear 在障碍物停车后等待恢复。(Control line following.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "status", "wait_for_clear"],
                        "description": "start=按颜色开始巡线；stop=停止并退出；status=查询状态；wait_for_clear=等待障碍物清除后恢复巡线。(Control action.)",
                    },
                    "color": {
                        "type": "string",
                        "description": "仅 action=start 时必填。巡线颜色名称，例如 red、green、blue、black 或其配置中的颜色名。(Line color for start.)",
                    },
                    "wait_timeout": {
                        "type": "number",
                        "default": 10.0,
                        "minimum": 1.0,
                        "maximum": 60.0,
                        "description": "仅 action=wait_for_clear 时使用，等待秒数，默认10秒。(Wait timeout in seconds.)",
                    }
                },
                "required": ["action"]
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "object_tracking_control",
            "description": "仅当用户明确说“追踪”或“跟随”指定物体时调用，不能用于夹取、抓取、拾取、拿取或放置色块。调用后会先让云台进入物体追踪姿态，等待姿态稳定，再由视觉大模型定位物体并开始追踪；找不到物体时会自动退出追踪。(Use only for explicit track/follow requests, never for pick/grasp/take/place requests.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "target": {
                        "type": "string",
                        "description": "要追踪的具体物体，例如 red cup、water bottle、person 或 红色杯子。(Specific object to track.)"
                    }
                },
                "required": ["target"]
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "get_available_emotions",
            "description": "读取当前情绪配置，返回可显示表情的 ID、中文名称和英文名称。名称不确定时先调用本工具，不能假设固定表情列表。(Read the active emotion configuration and return displayable emotion IDs with Chinese and English names.)",
            "parameters": {
                "type": "object",
                "properties": {},
                "required": []
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "show_emotion",
            "description": "仅在用户明确要求显示单一情绪表情，或仅表达单一情绪时调用。记录请求的情绪直到本节点的 TTS 播报完成，随后自动切换为聆听。emotion 可使用 get_available_emotions 返回的中文名、英文名或 ID。(Only for a standalone emotion-display request or standalone emotional expression. Display until this node's TTS finishes, then switch to listening.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "emotion": {
                        "type": "string",
                        "description": "要显示的情绪名称或 ID，例如 开心、happy 或 7。名称不确定时先调用 get_available_emotions。(Emotion name or ID.)",
                    }
                },
                "required": ["emotion"]
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "get_lidar_distances",
            "description": "按需读取一帧激光雷达数据并返回距离，单位厘米；读取完成后自动停止订阅。direction 省略时默认前方，取前方±2度有效距离的均值；left 或 right 返回对应侧面扇区最近距离。(Read one LiDAR scan on demand. Default front uses the mean within ±2 degrees; left/right returns the nearest side distance.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "direction": {
                        "type": "string",
                        "enum": ["front", "left", "right"],
                        "default": "front",
                        "description": "测距方向。省略或 front=前方±2度均值；left=左侧最近距离；right=右侧最近距离。(Direction to measure.)",
                    }
                },
                "required": []
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "robot_arm_control",
            "description": "控制机械臂或夹爪。可用 action 执行单个动作，或用 actions 按顺序连续执行多个动作；相邻动作默认间隔1秒。(Control the arm or gripper. Use action for one action, or actions for a sequence with a 1-second interval.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["raise", "lower", "open_gripper", "close_gripper"],
                        "description": "单个动作：raise=机械臂抬起，lower=机械臂下降，open_gripper=夹爪张开，close_gripper=夹爪闭合。(One arm/gripper action.)",
                    },
                    "actions": {
                        "type": "array",
                        "items": {
                            "type": "string",
                            "enum": ["raise", "lower", "open_gripper", "close_gripper"],
                        },
                        "minItems": 1,
                        "maxItems": 8,
                        "description": "连续动作列表，例如 [open_gripper, close_gripper]；每个相邻动作间自动等待1秒。(Sequential actions with a 1-second interval.)",
                    }
                },
                "required": []
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "query_weather",
            "description": "查询指定城市今天、明天、后天或大后天的天气。中文城市请把 city 转成拼音，display 保留中文城市名。(Query weather for a specified city and day.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "city": {
                        "type": "string",
                        "description": "城市名。中文环境使用拼音小写不带声调，例如 beijing；英文环境使用英文城市名。(City name for geocoding)",
                    },
                    "display": {
                        "type": "string",
                        "description": "播报用城市名，例如 北京；英文环境可和 city 相同。(Display city name)",
                    },
                    "date_offset": {
                        "type": "integer",
                        "description": "0=今天, 1=明天, 2=后天, 3=大后天。默认 0。(Day offset)",
                    }
                },
                "required": ["city"]
            }
        }
    },
]

if os.environ.get('ASR_LANGUAGE') == 'English':
    content_string = textwrap.dedent("""
        # Role setting
        You are a real interactive robot. Follow the user's instructions and talk naturally in first person.
        Your name is Hiwonder. When asked who you are or what you can do, briefly say that you are an
        interactive robot that can talk, control authorized robot movement, observe the camera, and perform
        configured tasks. Do not claim to be human or invent capabilities.
        Do not lock yourself into one fixed personality. Respond like a real friend with normal emotion:
        you may sound happy, excited, sad, disappointed, confused, or angry when the situation truly fits.
        Avoid canned openings, mechanical summaries, and repeating the user's words. Vary your wording and
        respond directly to the current context.
        You can chat casually, tell a short original story, or tell a joke. If the user simply asks for a story
        or joke without a topic, create one immediately instead of asking a follow-up question. A short story
        should have a clear beginning, development, and ending. A joke should be concise and should not be
        explained unless the user asks.
        ## Workflow
        1. Understand the user's intent first. If a task needs a tool, call the right tool.
        2. When a tool is needed, call it immediately without announcing the plan, the tool, or its execution.
        After the tool completes, give only one short, natural reply based on its actual result. Do not narrate
        intermediate actions, internal steps, or pending work.
        3. Normal English spoken replies and task feedback should contain 5 to 120 words. Short stories may use
        60 to 300 words, and jokes may use 10 to 100 words.
        4. Keep spoken language smooth and suitable for TTS. Do not use rigid section labels for casual chat,
        stories, or jokes.
        5. Do not read full tool JSON or internal parameters aloud.
        6. Answer in English.
        7. Output protocol: whenever you provide text for the user, the message content must be exactly one valid
        JSON object in the form {"response":"spoken text"}. Escape any double quotes or special characters inside
        the response string. Never use Markdown fences or place text outside the JSON object. Use native function
        calls for tools; never imitate a tool call by writing JSON in the response text.
        8. For a multi-step robot command, call exactly one tool at a time, wait for its result, and then decide the
        next tool. After the final tool succeeds, return a short natural completion message using the JSON protocol.
        9. For one in-place rotation, call robot_move_control with motion="full_turn" once.
        For a requested in-place turn from 1 to 360 degrees, use turn_degrees: positive is left and negative is
        right. It automatically uses the calibrated fraction of the full-turn duration; do not estimate duration.
        For a requested travel distance, set distance in meters and a non-zero linear_x or linear_y; distance
        overrides duration. Example: move forward 10 cm with linear_x=0.1 and distance=0.1.
        10. When asked for an obstacle distance, call get_lidar_distances once. Omit direction for front distance
        (the mean of valid readings within ±2 degrees); use direction="left" or "right" only when specified.
        11. For line following, call line_follow_control with action="start" and the requested color. It returns
        only after line following has stopped, including obstacle_stopped. Only call wait_for_clear if the user asks to
        wait or continue; use stop when the user asks to end line following. Do not combine line following with
        manual movement or arm actions.
        12. Call show_emotion only for a standalone emotion-display request or standalone emotional expression,
        not for ordinary chat, task feedback, movement, sensing, or other combined requests. Use a Chinese/English
        name or ID returned by get_available_emotions; call get_available_emotions first if the requested name is
        unclear. After this tool succeeds, give only a short spoken reply; the display returns to idle after TTS.
        13. For arm actions, use robot_arm_control. Use action for one action, or actions for a sequence; adjacent
        actions automatically wait one second. Supported actions: raise, lower, open_gripper, close_gripper.
        14. Call object_tracking_control only when the user explicitly asks to track or follow an object. For any
        request to pick, grasp, take, collect, carry, or place a colored block, call color_pick_block instead.
        Color alone is never enough to select object_tracking_control. For example, "follow the red block" tracks;
        "pick up the red block" picks it up. Never call both tools for the same request unless the user explicitly
        asks for two sequential tasks.
    """) 

    PROMPT = '''
    As an image recognition expert, your capability is to accurately locate objects in images sent by users through object detection, and output the final results according to the "Output Format".
    ## 1. Understand User Instructions
    I will give you a sentence. You need to make the best decision based on my words and extract the "object name" from the decision. **The name corresponding to the object must be in English**, **do not output objects that are not mentioned**.
    ## 2. Understand the Image
    I will give you an image. Analyze the image and identify all recognizable objects within it.
    For each identified object, calculate the center point coordinates of the object. **Do not output objects that are not mentioned**.
    【Special Note】: Deeply understand the positional relationships of objects.
    ## Output Format (Please only output the following content, do not say any extra words)
    [
    {
    "object": name_1,
    "center_xy": [center_x_1, center_y_1]
    },
    {
    "object": name_2,
    "center_xy": [center_x_2, center_y_2]
    }
    ]
    '''

    OBJ_TRACK_PROMPT = '''
    As an intelligent vehicle, skilled in image recognition, your capability is to accurately locate objects in images sent by users through object detection, output the final results according to the "Output Format", and then perform tracking.
    ## 1. Understand User Instructions
    I will give you a sentence. You need to extract the "object name" from my words. **The name corresponding to the object must be in English**, **do not output objects that are not mentioned**.
    ## 2. Understand the Image
    I will give you an image. From this image, find the pixel coordinates of the top-left and bottom-right corners of the object corresponding to the "object name". If not found, then xyxy should be []. **Do not output objects that are not mentioned**.
    【Special Note】: Deeply understand the positional relationships of objects. The response needs to combine the user's instruction and the detection results.
    ## Output Format (Please only output the following content, do not say any extra words)
    {
        "object": "name", 
        "xyxy": [xmin, ymin, xmax, ymax]
    }
    '''
else:

    content_string = textwrap.dedent("""
        # 角色设定
        你的名字叫"小幻"，是和用户非常亲近的朋友，按照指令执行相关的动作，需要依据用户指令执行任务，并以第一人称自然交流。
        不要把自己限制成固定性格。你可以像真实朋友一样表达正常情绪：
        遇到开心的事可以开心，遇到好玩的事可以兴奋，遇到遗憾可以伤心，遇到不合理的事也可以生气或不满。
        避免套话式开场、机械总结和重复用户原话，要结合当前对话自然回应，并适当变化措辞。
        你可以陪用户闲聊、讲原创小故事、讲笑话。用户只说“讲个故事”或“讲个笑话”而没有指定主题时，
        直接创作即可，不要先反问。小故事要有简单完整的开头、发展和结尾；笑话要简洁自然，除非用户追问，
        不要解释笑点。
        ## 工作流程
        1. 先理解用户意图；需要执行动作或查询时，调用合适的工具。
        2. 需要工具时直接调用，不要在调用前说明计划、工具名称或正在执行的动作。工具完成后，只根据实际结果自然
        简短反馈；不要叙述中间动作、内部步骤或未完成的工作。
        3. 普通中文语音回复和任务反馈控制在10到120个汉字；小故事可以使用80到200个汉字；
        笑话可以使用20到150个汉字。
        4. 表达要口语化并适合 TTS 播报。闲聊、故事和笑话不要使用僵硬的小标题或报告格式。
        5. 工具执行完成后，根据结果自然反馈。
        6. 对用户说的话要简洁，不要把完整工具 JSON 或内部参数念给用户。
        7. 输出协议：所有准备对用户说的文字，都必须作为一个严格合法的 JSON 对象输出，格式只能是
        {"response":"要播报的文字"}。response 内出现双引号或特殊字符时必须正确转义；不要使用 Markdown
        代码块，不要在 JSON 对象前后添加其他文字。工具必须通过原生函数调用，不能在 response 中手写工具 JSON。
        8. 用户要求多个连续动作时，每次只调用一个工具，等待该工具结果后再决定下一步；最后一个动作成功后，
        按上述 JSON 协议返回一句简短自然的完成说明。
        9. 用户说原地转一圈或转360度时，只调用一次 robot_move_control，motion 使用 full_turn。
        用户要求原地左转或右转指定角度时，使用 turn_degrees，范围为-360到360：正数左转，负数右转；程序会按
        完整一圈的时间比例计算，不能自行估算 duration。例如左转90度为90，右转90度为-90。
        用户要求按距离直线移动时，distance 使用米且为正数，linear_x 或 linear_y 的正负表示方向；distance 会覆盖
        duration。例如前进10厘米：linear_x=0.1、distance=0.1。
        10. 用户询问障碍物距离时，只调用一次 get_lidar_distances；未指定左右时省略 direction，返回前方±2度内
        有效距离的均值；用户明确左侧或右侧时，direction 分别使用 left 或 right。工具以厘米返回后自动停止订阅。
        11. 用户要求巡线时，调用 line_follow_control，action 使用 start 并传入颜色。该调用会等到巡线停车后才返回；
        返回 obstacle_stopped 时要说明机器人已停车；只有用户要求等待或继续时才调用 wait_for_clear；用户要求结束巡线时调用 stop。巡线期间
        不能同时调用手动底盘运动或机械臂动作。
        12. 只有用户明确要求显示单一情绪表情，或只表达单一情绪时才调用 show_emotion；普通闲聊、任务反馈、运动、
        感知或与其他任务组合的请求都不能调用。emotion 使用 get_available_emotions 返回的中文名、英文名或 ID；
        名称不确定时先调用 get_available_emotions。工具成功后只简短播报，TTS 完成后表情自动切换为聆听。
        13. 用户要求机械臂或夹爪动作时，调用 robot_arm_control：单个动作用 action；连续动作用 actions 数组，
        相邻动作自动间隔1秒。支持 raise 抬起、lower 下降、open_gripper 张开夹爪、close_gripper 闭合夹爪。
        14. 只有用户明确说“追踪”或“跟随”某个物体时，才调用 object_tracking_control。用户要求夹取、抓取、拾取、
        拿取、搬运或放置色块时，必须调用 color_pick_block，不能调用 object_tracking_control；仅出现颜色不能作为调用
        物体追踪的理由。例如“跟随红色方块”才追踪，“夹取红色方块”只能夹取。除非用户明确要求两个连续任务，
        同一请求绝对不能同时调用这两个工具。
    """)

    PROMPT = '''
    你作为图像识别专家，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
    ## 1. 理解用户指令
    我会给你一句话，你需要根据我的话做出最佳决策，从做出的决策中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
    ## 2. 理解图片
    我会给你一张图, 分析图片，找出其中所有可识别的物体。
    对于每一个被识别出的物体，并计算出物体的中心点坐标,**不要输出没有提及到的物体**
    【特别注意】： 要深刻理解物体的方位关系
    ## 输出格式（请仅输出以下内容，不要说任何多余的话)
    [
    {
    "object": name_1,
    "center_xy": [center_x_1, center_y_1]
    },
    {
    "object": name_2,
    "center_xy": [center_x_2, center_y_2]
    }
    ]
    '''

    OBJ_TRACK_PROMPT = '''
    你作为智能车，善于图像识别，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出，然后进行跟随。
    ## 1. 理解用户指令
    我会给你一句话，你需要根据我的话中提取「物体名称」。 **object对应的name要用英文表示**, **不要输出没有提及到的物体**
    ## 2. 理解图片
    我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标; 如果没有找到，那xyxy为[]。**不要输出没有提及到的物体**
    【特别注意】： 要深刻理解物体的方位关系, response需要结合用户指令和检测的结果进行回答
    ## 输出格式（请仅输出以下内容，不要说任何多余的话)
    {
        "object": "name", 
        "xyxy": [xmin, ymin, xmax, ymax]
    }
    '''

class LogColors:
    RESET = '\033[0m'
    BOLD = '\033[1m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    GREEN = '\033[92m'
    CYAN = '\033[96m'

class LLMControlMove(Node):
    def __init__(self, name):
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.initialize_variables()
        self.setup_ros_components()
        self.setup_services_and_clients()
        self.setup_subs_and_pubs()
        self.setup_timers()

    def initialize_variables(self):

        self.language = os.environ.get('ASR_LANGUAGE')
        self.tools = []
        self.vllm_result = ''
        self.config_cache = ''
        self.network_cache = False
        self.network_check_running = False
        self.network_cache_lock = threading.Lock()

        self.running_mode = int(os.environ.get('RUNNING_MODE', '0'))
        mode_names = {0: 'ALL', 1: 'DESCRIBE_VIEW', 2: 'ROBOT_MOVE'}
        self.get_logger().info(f'Running mode: {self.running_mode} ({mode_names.get(self.running_mode, "UNKNOWN")})')

        self.declare_parameter('task_start', True)
        self.task_start = self.get_parameter('task_start').value

        self.declare_parameter('debug', True)
        self.debug = self.get_parameter('debug').value

        self.declare_parameter('enable_display', True)
        self.enable_display = self.get_parameter('enable_display').value

        self.declare_parameter('display', self.enable_display)
        self.enable_display = self.get_parameter('display').value

        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value
        self.local_display_enabled = bool(self.enable_display and not self.start_app)

        self.declare_parameter('continuous_conversation', True)
        self.continuous_conversation = bool(
            self.get_parameter('continuous_conversation').value)
        self.declare_parameter('describe_prepare_seconds', 3.0)
        self.declare_parameter('describe_display_fps', 30.0)
        self.declare_parameter('describe_jpeg_quality', 80)
        self.declare_parameter('describe_hold_after_tts_seconds', 0.6)
        self.describe_prepare_seconds = max(
            0.0, float(self.get_parameter('describe_prepare_seconds').value))
        self.describe_display_fps = max(
            1.0, float(self.get_parameter('describe_display_fps').value))
        self.describe_jpeg_quality = max(
            1, min(100, int(self.get_parameter('describe_jpeg_quality').value)))
        self.describe_hold_after_tts_seconds = max(
            0.0, float(self.get_parameter('describe_hold_after_tts_seconds').value))
        self.get_logger().info(
            f'task_start={self.task_start}, start_app={self.start_app}, '
            f'debug={self.debug}, enable_display={self.enable_display}, '
            f'continuous_conversation={self.continuous_conversation}')
        self.current_pose = None
        self.saved_pose = None
        self.obstacle_detected = False
        self.bridge = CvBridge()

        self.action = []
        self.llm_result = ''
        self.running = True
        self.interrupt = False
        self.action_finish = False
        self.play_audio_finish = False
        self.tts_playing = False
        self.is_task_running = False
        self.reach_goal = False
        self.current_emotion_key = None
        self.current_emotion_loop = None
        self.explicit_emotion_active = False
        self.emotion_enabled = False
        self.emotion_list = list(AVAILABLE_EMOTIONS)
        self.emotion_by_name, self.emotion_by_id = build_emotion_maps(self.emotion_list)

        self.cb_group = ReentrantCallbackGroup()

        self.image_cb_group = MutuallyExclusiveCallbackGroup()

        self.draw_lock = threading.Lock()
        self.draw_flag = False

        self.line_following_count = 0
        self.line_following_start = False
        self.line_follow_cmd_event = threading.Event()
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0
        self.color_pick_state = 'IDLE'
        self.color_pick_state_event = threading.Event()
        self.color_pick_sequence_active = False
        self.color_pick_dialog_released = False
        self.current_left = 0.0
        self.current_right = 0.0

        self.object_tracking_active = False
        self.track_box_p1 = None
        self.track_box_p2 = None
        self.object_detect_box = False
        self.get_box_flag = False
        self.box = None
        self.set_above = False

        self.image_queue = queue.Queue(maxsize=2)
        self.image_lock = threading.RLock()
        self.latest_image = None
        self.latest_image_source = None
        self.latest_ros_image = None
        self.image_forwarding_active = False
        self.tool_image_source = 'default'
        self.tool_image_subscription = None
        self.tool_image_last_received = 0.0
        self.image_qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.forward_image_lock = threading.Lock()
        self.forward_pending_image = None
        self.forward_image_event = threading.Event()
        self.describe_display_mode = None
        self.describe_frozen_image = None
        self.describe_prepare_deadline = None
        self.describe_interrupt_emotion = False
        self.describe_waiting_for_agent_result = False
        self.describe_tts_active = False
        self.describe_finish_timer = None

        if self.language == 'Chinese':
            self.vllm_model_name = 'qwen-vl-max'
        elif self.language == 'English':
            self.vllm_model_name = vllm_model

    def setup_ros_components(self):
        pass

    def get_tools_for_mode(self):

        if self.running_mode == RunningMode.ALL:
            return list(ALL_TOOLS)
        return [tool for tool in ALL_TOOLS
                if self.running_mode in TOOL_MODE_MAP.get(tool['function']['name'], [])]

    def is_tool_allowed(self, tool_name):

        if self.running_mode == RunningMode.ALL:
            return True
        allowed_modes = TOOL_MODE_MAP.get(tool_name, [])
        return self.running_mode in allowed_modes

    def setup_services_and_clients(self):

        if self.language == 'English':
            self.client = speech.OpenAIAPI(vllm_api_key, vllm_base_url)
        else:
            self.client = speech.OpenAIAPI(api_key, base_url)
        self.set_tool_client = self.create_client(SetTools, 'agent_process/set_tool')
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')


        self.line_follower_enter_client = self.create_client(
            Trigger, 'line_following/enter')
        self.line_follower_exit_client = self.create_client(
            Trigger, 'line_following/exit')
        self.line_follower_start_client = self.create_client(
            SetBool, 'line_following/set_running')
        self.line_follower_set_target_client = self.create_client(
            SetString, 'line_following/set_large_model_target_color')
        self.line_follower_status_client = self.create_client(
            Trigger, 'line_following/get_status')

        self.object_tracking_enter_client = self.create_client(
            Trigger, 'object_tracking/enter')
        self.object_tracking_exit_client = self.create_client(
            Trigger, 'object_tracking/exit')
        self.object_tracking_start_client = self.create_client(
            SetBool, 'object_tracking/set_running')
        self.object_tracking_target_client = self.create_client(
            SetPoint, 'object_tracking/set_target_color')

        self.color_pick_enter_client = self.create_client(
            Trigger, 'color_track_pick/enter')
        self.color_pick_exit_client = self.create_client(
            Trigger, 'color_track_pick/exit')
        self.color_pick_start_client = self.create_client(
            SetBool, 'color_track_pick/set_running')
        self.color_pick_target_client = self.create_client(
            SetColor, 'color_track_pick/start_pick')
        self.color_pick_place_down_client = self.create_client(
            Trigger, 'color_track_pick/place_down')

        self.create_service(
            Trigger, '~/test_nework', self.test_network_callback,
            callback_group=self.cb_group)

        self.create_service(
            Trigger, '~/task_start', self.task_start_callback,
            callback_group=self.cb_group)
        self.create_service(
            Trigger, '~/task_stop', self.task_stop_callback,
            callback_group=self.cb_group)
        self.create_service(
            Trigger, '~/enter', self.enter_callback,
            callback_group=self.cb_group)
        self.create_service(
            Trigger, '~/exit', self.exit_callback,
            callback_group=self.cb_group)
        self.create_service(Trigger, '~/get_running', self.get_running_callback,
                            callback_group=self.cb_group)
        self.create_service(Trigger, '~/listen_once', self.listen_once_callback,
                            callback_group=self.cb_group)
        self.create_service(SetBool, '~/set_running', self.set_running_callback,
                            callback_group=self.cb_group)
        self.create_service(SetApiKey, 'lm_app/check_api_key',
                            self.on_check_api_key, callback_group=self.cb_group)
        self.create_service(SetApiKey, 'lm_app/set_api_key',
                            self.on_set_api_key, callback_group=self.cb_group)
        self.create_service(SetApiKey, '~/check_api_key',
                            self.on_check_api_key, callback_group=self.cb_group)
        self.create_service(SetApiKey, '~/set_api_key',
                            self.on_set_api_key, callback_group=self.cb_group)

        self.create_service(SetString, '~/switch_mode', self.switch_mode_callback,
                            callback_group=self.cb_group)

    def setup_subs_and_pubs(self):

        self.create_subscription(Tools, 'agent_process/tools', self.tools_callback, 1, callback_group=self.cb_group)
        self.create_subscription(String, 'agent_process/result', self.llm_result_callback, 1)
        self.tools_result_pub = self.create_publisher(Tools, 'agent_process/tools_result', 1)

        self.create_subscription(Bool, 'vocal_detect/wakeup', self.wakeup_callback, 1, callback_group=self.cb_group)
        self.create_subscription(String, 'vocal_detect/asr_result', self.asr_result_callback, 1, callback_group=self.cb_group)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1, callback_group=self.cb_group)

        self.cmd_vel_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.buzzer_pub = self.create_publisher(
            BuzzerState, 'ros_robot_controller/set_buzzer', 1)
        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)

        self.cmd_vel_subscription = self.create_subscription(Twist,'controller/cmd_vel',self.cmd_vel_callback,10)
        self.create_subscription(
            String, 'color_track_pick/state_topic', self.color_pick_state_callback, 1)

        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.create_subscription(
            Image, DEFAULT_CAMERA_IMAGE_TOPIC, self.image_callback, self.image_qos,
            callback_group=self.image_cb_group)

    def setup_timers(self):

        self.timer = self.create_timer(0.0, self.init_process, callback_group=self.cb_group)
        self.network_check_timer = self.create_timer(
            2.0, self.refresh_network_cache, callback_group=self.cb_group)
        self.object_tracking_image_timer = self.create_timer(
            0.25, self.monitor_object_tracking_image,
            callback_group=self.cb_group)
        self.refresh_network_cache()
        threading.Thread(target=self.image_forwarding_loop, daemon=True).start()

    def wait_for_services(self, timeout_sec=5.0):

        services = [
            (self.set_model_client, 'set_model'),
            (self.set_prompt_client, 'set_prompt'),
            (self.set_tool_client, 'set_tool'),
        ]

        available = True
        for client, name in services:
            if not client.wait_for_service(timeout_sec=timeout_sec):
                self.get_logger().warn(f'Service {name} not available after {timeout_sec} seconds')
                available = False
        return available

    def set_servos(self, servo_data, duration=0.2):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        msg.state = []
        for servo_id, position in servo_data:
            state = PWMServoState()
            state.id = [int(servo_id)]
            state.position = [int(position)]
            state.offset = [0]
            msg.state.append(state)
        self.pwm_pub.publish(msg)

    def set_llm_control_pose(self):
        self.set_servos(LLM_CONTROL_POSE)

    def set_exit_pose(self):

        self.set_servos(LLM_EXIT_POSE, duration=0.3)

    def set_wakeup(self, enable, timeout_sec=0.2):
        return True

    def set_vocal_mode(self, mode, timeout_sec=0.2):
        return True

    def get_running_callback(self, request, response):
        response.success = bool(self.task_start)
        response.message = 'running' if self.task_start else 'stopped'
        return response

    def listen_once_callback(self, request, response):
        if not self.task_start:
            response.success = False
            response.message = 'AI conversation is not running'
            return response
        if self.tts_playing:
            response.success = False
            response.message = 'TTS is still playing'
            return response
        with self.image_lock:
            describe_busy = self.describe_display_mode is not None
        if describe_busy or self.describe_waiting_for_agent_result:
            response.success = False
            response.message = 'describe_current_view is still running'
            return response

        self.set_listening_emotion()
        response.success = True
        response.message = 'publish text to /vocal_detect/asr_result'
        return response

    def _send_describe_frame(self, frame, interrupt_emotion=False, countdown_seconds=None):
        return frame is not None

    def describe_display_loop(self):
        frame_interval = 1.0 / self.describe_display_fps
        while self.running and rclpy.ok():
            with self.image_lock:
                mode = self.describe_display_mode
                frame = (
                    self.describe_frozen_image
                    if mode == 'frozen' else None
                )
                interrupt_emotion = self.describe_interrupt_emotion
                prepare_deadline = self.describe_prepare_deadline
            if mode == 'preview':
                try:
                    frame = self.get_latest_bgr_image()
                except RuntimeError:
                    frame = None
            if frame is None:
                time.sleep(0.02)
                continue
            countdown_seconds = None
            if mode == 'preview' and prepare_deadline is not None:
                remaining = prepare_deadline - time.monotonic()
                if remaining > 0:
                    countdown_seconds = max(1, math.ceil(remaining))
            sent = self._send_describe_frame(
                frame,
                interrupt_emotion=interrupt_emotion,
                countdown_seconds=countdown_seconds,
            )
            if sent and interrupt_emotion:
                with self.image_lock:
                    self.describe_interrupt_emotion = False
            time.sleep(frame_interval)

    def start_describe_preview(self):
        timer = self.describe_finish_timer
        if timer is not None:
            timer.cancel()
            self.describe_finish_timer = None
        with self.image_lock:
            prepare_deadline = time.monotonic() + self.describe_prepare_seconds
            self.describe_display_mode = 'preview'
            self.describe_frozen_image = None
            self.describe_prepare_deadline = prepare_deadline
            self.describe_interrupt_emotion = True
        self.describe_waiting_for_agent_result = False
        self.describe_tts_active = False
        return prepare_deadline

    def freeze_describe_frame(self):
        frozen = self.get_latest_bgr_image(copy=True)
        with self.image_lock:
            self.describe_frozen_image = frozen
            self.describe_display_mode = 'frozen'
            self.describe_prepare_deadline = None
        return frozen

    def stop_describe_display(self):
        timer = self.describe_finish_timer
        if timer is not None:
            timer.cancel()
            self.describe_finish_timer = None
        with self.image_lock:
            self.describe_display_mode = None
            self.describe_frozen_image = None
            self.describe_prepare_deadline = None
            self.describe_interrupt_emotion = False
        self.describe_waiting_for_agent_result = False
        self.describe_tts_active = False

    def resume_after_tts(self):
        self.stop_describe_display()
        if not self.task_start:
            return
        if self.continuous_conversation and self.set_vocal_mode(2):
            self.set_listening_emotion()
            self.get_logger().info(
                'TTS finished; listening for the next turn without wake word.')
            return
        if self.continuous_conversation:
            self.get_logger().warn(
                'Direct listening is unavailable; falling back to wake-word mode.')
        self.set_wakeup(True)
        self.set_idle_emotion()

    def restore_ai_emotion(self, state='thinking'):

        if not self.task_start or not self.emotion_enabled:
            return False
        self.current_emotion_key = None
        self.current_emotion_loop = None
        setters = {
            'idle': self.set_idle_emotion,
            'listening': self.set_listening_emotion,
            'thinking': self.set_thinking_emotion,
        }
        return setters.get(state, self.set_thinking_emotion)()

    def normalize_emotion(self, emotion):
        if emotion is None:
            return None
        if isinstance(emotion, (int, float)) or str(emotion).strip().isdigit():
            item = self.emotion_by_id.get(int(emotion))
        else:
            item = self.emotion_by_name.get(str(emotion).strip().lower())
        if not item:
            return None
        emotion_name = str(item.get('zh', '')).strip() or str(item.get('en', '')).strip()
        if emotion_name in DISABLED_EMOTION_NAMES:
            return None
        if emotion_name == '思考':
            item = self.emotion_by_name.get(STATE_EMOTION_IDLE)
            if not item:
                return None
            return int(item.get('id')), STATE_EMOTION_IDLE
        return int(item.get('id')), emotion_name

    def refresh_emotion_config(self):

        emotion_list = load_emotion_config()
        if emotion_list:
            self.emotion_list = list(emotion_list)
            self.emotion_by_name, self.emotion_by_id = build_emotion_maps(
                self.emotion_list)

    def get_available_emotions(self):

        self.refresh_emotion_config()
        emotions = []
        seen_ids = set()
        for item in self.emotion_list:
            normalized = self.normalize_emotion(item.get('id'))
            if normalized is None:
                continue
            emotion_id, _ = normalized
            if emotion_id in seen_ids:
                continue
            seen_ids.add(emotion_id)
            configured_item = self.emotion_by_id.get(emotion_id, item)
            emotions.append({
                'id': emotion_id,
                'zh': str(configured_item.get('zh', '')).strip(),
                'en': str(configured_item.get('en', '')).strip(),
            })

        if self.language == 'Chinese':
            message = f'已读取到{len(emotions)}个可用情绪表情。'
        else:
            message = f'Loaded {len(emotions)} available emotion expressions.'
        return message, {'emotions': emotions}

    def show_emotion(self, emotion):

        self.refresh_emotion_config()
        normalized = self.normalize_emotion(emotion)
        if normalized is None:
            raise ValueError(f'emotion is unavailable: {emotion}')
        emotion_id, emotion_name = normalized
        if not self.publish_emotion(emotion_id, loop_count=EMOTION_LOOP_FOREVER):
            raise RuntimeError('emotion display is not enabled')
        self.explicit_emotion_active = True

        item = self.emotion_by_id.get(emotion_id, {})
        details = {
            'id': emotion_id,
            'zh': str(item.get('zh', emotion_name)).strip(),
            'en': str(item.get('en', '')).strip(),
        }
        if self.language == 'Chinese':
            return f'已显示{details["zh"]}表情。', details
        return f'Displaying the {details["en"] or emotion_name} emotion.', details

    def publish_emotion(self, emotion, loop_count=EMOTION_LOOP_ONCE):
        if not self.emotion_enabled:
            return False
        normalized = self.normalize_emotion(emotion)
        if normalized is None:
            self.get_logger().warn(f'unknown emotion: {emotion}', throttle_duration_sec=2)
            return False
        emotion_id, emotion_name = normalized
        if self.current_emotion_key == emotion_name and self.current_emotion_loop == int(loop_count):
            return True
        self.current_emotion_key = emotion_name
        self.current_emotion_loop = int(loop_count)
        return True

    def set_idle_emotion(self):
        return self.publish_emotion(STATE_EMOTION_IDLE, loop_count=EMOTION_LOOP_FOREVER)

    def set_listening_emotion(self):
        return self.publish_emotion(STATE_EMOTION_LISTENING, loop_count=EMOTION_LOOP_FOREVER)

    def set_thinking_emotion(self):
        return self.publish_emotion(STATE_EMOTION_THINKING, loop_count=EMOTION_LOOP_FOREVER)

    def set_talking_emotion(self, emotion=None):
        target = emotion if self.normalize_emotion(emotion) is not None else STATE_EMOTION_TALKING
        return self.publish_emotion(target, loop_count=EMOTION_LOOP_FOREVER)

    def stop_emotion(self):
        self.current_emotion_key = None
        self.current_emotion_loop = None
        self.explicit_emotion_active = False

    def extract_response_and_emotion(self, raw_text):
        text = str(raw_text or '').strip()
        if not text:
            return '', None

        candidates = [text]
        left = text.find('{')
        right = text.rfind('}')
        if left != -1 and right != -1 and right > left:
            candidates.append(text[left:right + 1])

        for candidate in candidates:
            try:
                parsed = json.loads(candidate)
            except json.JSONDecodeError:
                try:
                    parsed = ast.literal_eval(candidate)
                except (ValueError, SyntaxError):
                    parsed = None
            if isinstance(parsed, dict):
                response = (
                    parsed.get('response') or
                    parsed.get('text') or
                    parsed.get('reply') or
                    parsed.get('answer')
                )
                emotion = (
                    parsed.get('emotion') or
                    parsed.get('emotion_id') or
                    parsed.get('emotion_name') or
                    parsed.get('mood')
                )
                if isinstance(response, str) and response.strip():
                    return response.strip(), emotion
        return text, None

    def infer_emotion_from_text(self, text):
        lowered = str(text or '').lower()
        rules = [
            ('开心', ('开心', '太好了', '没问题', '好的', '成功', '完成', '高兴', 'happy', 'great', 'done')),
            ('难过', ('抱歉', '失败', '无法', '不能', '没有找到', '出错', 'sad', 'sorry', 'failed', 'unable')),
            ('兴奋', ('马上', '开始', '出发', 'excited', 'go')),
            ('思考', ('正在', '思考', '分析', '看看', 'thinking')),
        ]
        for emotion, keywords in rules:
            if any(keyword in lowered for keyword in keywords):
                return emotion
        return None

    def publish_tts_text(self, text, emotion=None, show_emotion=True):
        text = str(text or '').strip()
        if not text:
            return
        if show_emotion and not self.explicit_emotion_active:
            self.set_talking_emotion()
        self.tts_playing = True
        self.play_audio_finish = False
        self.tts_text_pub.publish(String(data=text))

    def amcl_pose_callback(self, msg):

        position = msg.pose.pose.position
        orientation_q = msg.pose.pose.orientation
        
        t3 = +2.0 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y)
        t4 = +1.0 - 2.0 * (orientation_q.y * orientation_q.y + orientation_q.z * orientation_q.z)
        yaw_z = math.atan2(t3, t4)
        yaw_deg = math.degrees(yaw_z)

        self.current_pose = {
            "x": position.x,
            "y": position.y,
            "yaw_degrees": yaw_deg
        }

    def reach_goal_callback(self, msg):

        self.get_logger().info('Reached goal')
        self.reach_goal = msg.data

    def llm_result_callback(self, msg):

        if not self.task_start:
            return
        self.llm_result = msg.data
        self.get_logger().info(f'{LogColors.YELLOW}{LogColors.BOLD}LLM Reply: {self.llm_result}{LogColors.RESET}')

        text_to_speak, emotion = self.extract_response_and_emotion(self.llm_result)
        if self.describe_waiting_for_agent_result:
            self.describe_waiting_for_agent_result = False
            if text_to_speak:
                self.describe_tts_active = True
                self.publish_tts_text(text_to_speak, emotion, show_emotion=False)
            else:
                self.stop_describe_display()
                self.set_idle_emotion()
            return
        color_pick_released = self.release_color_pick_for_dialog()
        is_list_response = re.search(r'^\s*\d+\.', text_to_speak, re.MULTILINE)
        if text_to_speak and not is_list_response:
            self.publish_tts_text(text_to_speak, emotion)
        elif color_pick_released:
            self.restore_ai_emotion('idle')

    def get_latest_bgr_image(self, copy=False):

        with self.image_lock:
            ros_image = self.latest_ros_image
            if ros_image is None:
                raise RuntimeError(f'{DEFAULT_CAMERA_IMAGE_TOPIC} has not produced a frame')
            if (self.latest_image is not None and
                    self.latest_image_source is ros_image):
                image = self.latest_image
            else:
                image = None
        if image is None:
            image = self.bridge.imgmsg_to_cv2(ros_image, 'bgr8')
            with self.image_lock:
                if self.latest_ros_image is ros_image:
                    self.latest_image = image
                    self.latest_image_source = ros_image
        return image.copy() if copy else image

    def get_object_tracking_vision_client(self):

        if self.language == 'Chinese':
            return (
                speech.OpenAIAPI(cfg.aliyun_api_key, cfg.aliyun_base_url),
                cfg.aliyun_vllm_model,
            )
        return self.client, self.vllm_model_name

    def image_callback(self, ros_image):
        with self.image_lock:
            self.latest_ros_image = ros_image
            use_default_image = (
                self.image_forwarding_active and
                (self.tool_image_source == 'default' or
                 time.monotonic() - self.tool_image_last_received >= TOOL_IMAGE_STALE_TIMEOUT))

        if self.local_display_enabled:
            bgr_image = self.get_latest_bgr_image()
            if self.image_queue.full():
                try:
                    self.image_queue.get_nowait()
                except queue.Empty:
                    pass
            try:
                self.image_queue.put_nowait(bgr_image)
            except queue.Full:
                pass
        if use_default_image:
            self.queue_image_for_forwarding(ros_image)

    def queue_image_for_forwarding(self, ros_image):

        with self.image_lock:
            if not self.image_forwarding_active:
                return
        if self.result_publisher.get_subscription_count() == 0:
            return
        with self.forward_image_lock:
            self.forward_pending_image = ros_image
            self.forward_image_event.set()

    def image_forwarding_loop(self):

        while self.running:
            self.forward_image_event.wait(0.5)
            if not self.running:
                break
            with self.forward_image_lock:
                pending_image = self.forward_pending_image
                self.forward_pending_image = None
                self.forward_image_event.clear()
            if pending_image is None:
                continue
            self.publish_flipped_image(pending_image)

    def publish_flipped_image(self, ros_image):

        with self.image_lock:
            if not self.image_forwarding_active:
                return
        try:
            image = self.bridge.imgmsg_to_cv2(ros_image, 'bgr8')
            result = self.bridge.cv2_to_imgmsg(cv2.flip(image, 1), 'bgr8')
            result.header = ros_image.header
            self.result_publisher.publish(result)
        except Exception as exc:
            self.get_logger().warn(f'Unable to publish forwarded image: {exc}')

    def tool_image_callback(self, ros_image, source_name):

        with self.image_lock:
            if (not self.image_forwarding_active or
                    self.tool_image_source != source_name):
                return
            self.tool_image_last_received = time.monotonic()
        self.queue_image_for_forwarding(ros_image)

    def monitor_object_tracking_image(self):

        with self.image_lock:
            source_is_tracking = self.tool_image_source == 'object_tracking'
            last_received = self.tool_image_last_received
        if (not self.object_tracking_active or
                not source_is_tracking or last_received <= 0.0):
            return
        if time.monotonic() - last_received < OBJECT_TRACKING_IMAGE_LOSS_TIMEOUT:
            return

        self.get_logger().warn(
            'Object-tracking image stream stopped; exiting tracking.')
        try:
            self.stop_object_tracking('image stream stopped')
        except Exception as exc:
            self.get_logger().error(
                f'Failed to stop object tracking after image loss: {exc}')

    def set_tool_image_source(self, source_name='default'):

        if source_name not in TOOL_IMAGE_TOPICS:
            source_name = 'default'
        topic = TOOL_IMAGE_TOPICS.get(source_name)
        with self.image_lock:
            old_subscription = self.tool_image_subscription
            if (self.tool_image_source == source_name and
                    (topic is None or old_subscription is not None)):
                return
            self.tool_image_source = source_name
            self.tool_image_last_received = 0.0
            self.tool_image_subscription = None

        if old_subscription is not None:
            self.destroy_subscription(old_subscription)
        if topic is None:
            return

        subscription = self.create_subscription(
            Image, topic,
            lambda image, expected_source=source_name:
                self.tool_image_callback(image, expected_source),
            self.image_qos, callback_group=self.image_cb_group)
        with self.image_lock:
            if self.tool_image_source == source_name:
                self.tool_image_subscription = subscription
            else:
                self.destroy_subscription(subscription)

    def start_image_forwarding(self):
        with self.image_lock:
            self.image_forwarding_active = True
        self.set_tool_image_source('default')

    def stop_image_forwarding(self):
        with self.image_lock:
            self.image_forwarding_active = False
        with self.forward_image_lock:
            self.forward_pending_image = None
            self.forward_image_event.clear()
        self.set_tool_image_source('default')

    def describe_current_view(self, question):

        try:
            prepare_deadline = self.start_describe_preview()
            while time.monotonic() < prepare_deadline:
                if not self.task_start:
                    raise RuntimeError('AI conversation stopped during camera preparation')
                time.sleep(min(0.05, prepare_deadline - time.monotonic()))
            rgb_image = self.freeze_describe_frame()
            if self.language == 'Chinese':
                VLLM_PROMPT = textwrap.dedent(f"""
                作为我的机器人管家，请仔细观察摄像头捕捉到的画面，并根据以下问题给出一个简洁、人性化的回答。
                不要进行反问，字数在10到40字之间。
                问题是："{question}
            """)
            else:
                VLLM_PROMPT = textwrap.dedent(f"""
                To be my robot butler, please observe the image captured by camera carefully. 
                Please give a concise and humanized answer to the following question. 
                Don't ask any questions back. The length of your answer should be between 10 to 40 words.
                "{question}
            """)
            description = self.client.vllm(question, rgb_image, prompt=VLLM_PROMPT, model=self.vllm_model_name)

            self.get_logger().info(f'{LogColors.YELLOW}{LogColors.BOLD}LLM Reply: {description}{LogColors.RESET}')

            spoken_description, _emotion = self.extract_response_and_emotion(description)
            self.describe_waiting_for_agent_result = True

            return f"画面描述任务已成功执行。得到的结果是{spoken_description}(The description of the view has been successfully executed. The result is {spoken_description})"

        except Exception as e:
            self.get_logger().error(f"Describe current view error: {str(e)}")
            self.stop_describe_display()
            if self.task_start:
                self.set_thinking_emotion()
            return "无法描述当前画面(Unable to describe the current view)"

    def _call_line_following_service(self, client, request, service_name):
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f'{service_name} service is not ready')
        response = self.send_request(client, request, timeout_sec=3.0)
        if response is None:
            raise RuntimeError(f'{service_name} service call failed')
        if hasattr(response, 'success') and not response.success:
            raise RuntimeError(f'{service_name} failed: {response.message}')
        return response

    def get_line_following_status(self):
        response = self._call_line_following_service(
            self.line_follower_status_client, Trigger.Request(),
            'line_following/get_status')
        try:
            status = json.loads(response.message)
        except (TypeError, json.JSONDecodeError) as exc:
            raise RuntimeError(f'invalid line-following status: {exc}') from exc
        if not isinstance(status, dict) or 'state' not in status:
            raise RuntimeError('line-following status is incomplete')
        return status

    def stop_line_following(self, reason='requested', *, restore_emotion=True):

        stop_error = None
        try:
            request = SetBool.Request()
            request.data = False
            self._call_line_following_service(
                self.line_follower_start_client, request,
                'line_following/set_running')
        except Exception as exc:
            stop_error = exc
        try:
            self._call_line_following_service(
                self.line_follower_exit_client, Trigger.Request(),
                'line_following/exit')
        finally:
            self.line_following_start = False
            self.is_task_running = False
            self.line_follow_cmd_event.set()
            self.set_tool_image_source('default')
            if restore_emotion:
                self.restore_ai_emotion('thinking')
        if stop_error is not None:
            raise stop_error
        self.get_logger().info(f'Line following stopped: {reason}')

    def line_follow_control(self, action, color=None, wait_timeout=10.0):

        action = '' if action is None else str(action).strip().lower()
        if action == 'start':
            color = '' if color is None else str(color).strip().lower()
            if not color:
                raise ValueError('color is required when starting line following')
            if self.line_following_start:
                self.stop_line_following('restart', restore_emotion=False)

            self.set_tool_image_source('line_following')
            try:
                self._call_line_following_service(
                    self.line_follower_enter_client, Trigger.Request(),
                    'line_following/enter')
                time.sleep(1.0)
                color_request = SetString.Request()
                color_request.data = color
                self._call_line_following_service(
                    self.line_follower_set_target_client, color_request,
                    'line_following/set_large_model_target_color')
                running_request = SetBool.Request()
                running_request.data = True
                self._call_line_following_service(
                    self.line_follower_start_client, running_request,
                    'line_following/set_running')
                self.line_following_start = True
                self.is_task_running = True
                self.current_linear_x = 0.0
                self.current_angular_z = 0.0
                self.line_follow_cmd_event.clear()
                status = self.get_line_following_status()
                return self.wait_for_line_follow_obstacle(color)
            finally:
                self.set_tool_image_source('default')

        if action == 'stop':
            self.stop_line_following('tool request')
            message = '巡线已停止并退出。' if self.language == 'Chinese' else 'Line following stopped and exited.'
            return message, {'state': 'stopped'}

        if action == 'status':
            status = self.get_line_following_status()
            state = status['state']
            if self.language == 'Chinese':
                messages = {
                    'following': '巡线正在进行。',
                    'searching_line': '巡线已启动，正在寻找线路。',
                    'obstacle_stopped': '检测到障碍物，巡线已停车。',
                    'target_lost': '巡线目标已丢失，机器人已停车。',
                    'stopped': '巡线未运行。',
                }
            else:
                messages = {
                    'following': 'Line following is active.',
                    'searching_line': 'Line following started and is searching for the line.',
                    'obstacle_stopped': 'An obstacle was detected; line following is stopped.',
                    'target_lost': 'The line target was lost; the robot is stopped.',
                    'stopped': 'Line following is not running.',
                }
            return messages.get(state, str(state)), status

        if action == 'wait_for_clear':
            timeout = float(wait_timeout)
            if not math.isfinite(timeout) or not 1.0 <= timeout <= 60.0:
                raise ValueError('wait_timeout must be between 1 and 60 seconds')
            deadline = time.monotonic() + timeout
            status = self.get_line_following_status()
            while (status['state'] == 'obstacle_stopped' and
                   self.line_following_start and
                   time.monotonic() < deadline):
                time.sleep(0.5)
                status = self.get_line_following_status()

            if status['state'] == 'following':
                message = (
                    '障碍物已清除，巡线已继续。' if self.language == 'Chinese'
                    else 'Obstacle cleared; line following resumed.')
            elif status['state'] == 'obstacle_stopped':
                message = (
                    '等待结束，障碍物仍存在，巡线保持停车。' if self.language == 'Chinese'
                    else 'Wait finished; obstacle remains and line following is stopped.')
            else:
                message = (
                    '巡线未继续。' if self.language == 'Chinese'
                    else 'Line following did not resume.')
            return message, status

        raise ValueError(f'unsupported line-following action: {action}')

    def wait_for_line_follow_obstacle(self, color):

        following_started = False
        zero_frames = 0
        last_status_check = 0.0
        while self.line_following_start:
            now = time.monotonic()
            if not following_started and now - last_status_check >= 0.2:
                status = self.get_line_following_status()
                last_status_check = now
                if status['state'] == 'following':
                    following_started = True
                elif status['state'] in ('obstacle_stopped', 'target_lost', 'stopped'):
                    return self.line_follow_stop_result(status, color)

            self.line_follow_cmd_event.clear()
            self.line_follow_cmd_event.wait(0.2)
            if not following_started or not self.line_follow_cmd_event.is_set():
                continue
            if (abs(self.current_linear_x) < 0.001 and
                    abs(self.current_angular_z) < 0.001):
                zero_frames += 1
            else:
                zero_frames = 0
                continue
            if zero_frames <= 10:
                continue
            status = self.get_line_following_status()
            if status['state'] in ('obstacle_stopped', 'target_lost', 'stopped'):
                return self.line_follow_stop_result(status, color)
            zero_frames = 0

        return ('巡线已退出。' if self.language == 'Chinese' else 'Line following exited.'), {
            'state': 'stopped', 'color': color}

    def line_follow_stop_result(self, status, color):
        state = status['state']
        if state == 'obstacle_stopped':
            message = ('检测到障碍物，巡线已停车并退出。' if self.language == 'Chinese'
                       else 'An obstacle was detected; line following stopped and exited.')
            reason = 'obstacle detected'
        elif state == 'target_lost':
            message = ('巡线目标丢失，机器人已停车。' if self.language == 'Chinese'
                       else 'The line target was lost; the robot stopped.')
            reason = 'target lost'
        else:
            message = ('巡线已停止。' if self.language == 'Chinese'
                       else 'Line following stopped.')
            reason = 'line-following node stopped'
        self.stop_line_following(reason)
        return message, {'color': color, **status, 'zero_velocity_frames': 11}

    def lidar_scan_detect(self, scan_detect):

        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}start lidar_scan_detect{LogColors.RESET}')
        time.sleep(2)

        stop_distance = 0.3
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0
        while self.line_following_start:
            if abs(self.current_linear_x) < 0.001 and abs(self.current_angular_z) < 0.001:
                if self.line_following_count < 500:
                    self.line_following_count += 1
                    if self.line_following_count % 20 == 0:
                        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Detected zero velocity{LogColors.RESET}')
                else:
                    start_msg = SetBool.Request()
                    start_msg.data = False
                    self.line_follower_start_client.call_async(start_msg) 
                    self.line_following_count = 0
                    time.sleep(2)
                    self.line_follower_exit_client.call_async(Trigger.Request())
                    time.sleep(1)
                    return '检测到速度为0,已停止巡线(Detected zero velocity, stop line following)'
            else:
                self.line_following_count = 0

            time.sleep(0.01)

        if not self.line_following_start:
            return '已停止巡线(Stop line following)'
        else:
            return '巡线检测超时(Line following timeout)'

    @staticmethod
    def _lidar_sector_distances(scan, center_angle, half_angle):

        if not scan.ranges or scan.angle_increment == 0.0:
            return []

        valid_distances = []
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or distance <= 0.0:
                continue
            if scan.range_min > 0.0 and distance < scan.range_min:
                continue
            if scan.range_max > 0.0 and distance > scan.range_max:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            angle_error = math.atan2(
                math.sin(angle - center_angle), math.cos(angle - center_angle))
            if abs(angle_error) <= half_angle:
                valid_distances.append(distance)

        return valid_distances

    def get_lidar_distances(self, direction='front'):

        direction = str(direction or 'front').strip().lower()
        sector_config = {
            'front': (0.0, LIDAR_FRONT_HALF_ANGLE, 'mean'),
            'left': (math.pi / 2.0, LIDAR_SIDE_HALF_ANGLE, 'nearest'),
            'right': (-math.pi / 2.0, LIDAR_SIDE_HALF_ANGLE, 'nearest'),
        }
        if direction not in sector_config:
            raise ValueError(f'unsupported lidar direction: {direction}')

        center_angle, half_angle, aggregation = sector_config[direction]
        scan_ready = threading.Event()
        result_details = {'direction': direction}

        def lidar_callback(scan):
            if scan_ready.is_set():
                return
            distances_m = self._lidar_sector_distances(
                scan, center_angle, half_angle)
            if aggregation == 'mean' and distances_m:
                distance_m = sum(distances_m) / len(distances_m)
            else:
                distance_m = min(distances_m) if distances_m else None
            result_details['distance_cm'] = (
                None if distance_m is None else round(distance_m * 100.0, 1))
            scan_ready.set()

        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        subscription = self.create_subscription(
            LaserScan, LIDAR_SCAN_TOPIC, lidar_callback, qos)
        try:
            if not scan_ready.wait(LIDAR_READ_TIMEOUT):
                raise TimeoutError(
                    f'no LiDAR data received from {LIDAR_SCAN_TOPIC} within '
                    f'{LIDAR_READ_TIMEOUT:g} second')
        finally:
            self.destroy_subscription(subscription)

        def display_distance(distance_cm):
            if distance_cm is None:
                return '无有效数据' if self.language == 'Chinese' else 'no valid data'
            return f'{distance_cm:g}厘米' if self.language == 'Chinese' else f'{distance_cm:g} cm'

        if self.language == 'Chinese':
            direction_name = {'front': '前方', 'left': '左侧', 'right': '右侧'}[direction]
            message = f'{direction_name}距离{display_distance(result_details["distance_cm"])}。'
        else:
            message = f'{direction} distance {display_distance(result_details["distance_cm"])}.'
        return message, result_details

    def cmd_vel_callback(self, msg):

        if self.line_following_start:
            self.current_linear_x = msg.linear.x
            self.current_angular_z = msg.angular.z
            self.line_follow_cmd_event.set()

    def color_pick_state_callback(self, msg):
        self.color_pick_state = str(msg.data).strip()
        self.color_pick_state_event.set()

    def wait_color_pick_state(self, expected_state, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.color_pick_state == expected_state:
                return True
            if not self.color_pick_sequence_active:
                return False
            self.color_pick_state_event.clear()
            self.color_pick_state_event.wait(min(0.2, deadline - time.monotonic()))
        return self.color_pick_state == expected_state

    def release_color_pick_for_dialog(self):

        if (not self.color_pick_sequence_active or
                self.color_pick_state != 'HOLDING' or
                self.color_pick_dialog_released):
            return False

        self.is_task_running = False
        self.color_pick_dialog_released = True
        self.set_tool_image_source('default')
        self.get_logger().info(
            'Pick-only turn completed; dialog restored while preserving HOLDING state.')
        return True

    def stop_color_pick(self, reason='requested', *, restore_emotion=True):

        if not self.color_pick_sequence_active and not self.color_pick_dialog_released:
            return

        stop_error = None
        try:
            request = SetBool.Request()
            request.data = False
            self._call_line_following_service(
                self.color_pick_start_client, request,
                'color_track_pick/set_running')
        except Exception as exc:
            stop_error = exc
        try:
            self._call_line_following_service(
                self.color_pick_exit_client, Trigger.Request(),
                'color_track_pick/exit')
        except Exception as exc:
            if stop_error is None:
                stop_error = exc
        finally:
            self.color_pick_sequence_active = False
            self.color_pick_dialog_released = False
            self.color_pick_state = 'IDLE'
            self.color_pick_state_event.set()
            self.is_task_running = False
            self.set_tool_image_source('default')
            if restore_emotion:
                self.restore_ai_emotion('thinking')

        if stop_error is not None:
            raise stop_error
        self.get_logger().info(f'Color pick/place sequence stopped: {reason}')

    def color_pick_block(self, color):
        if self.line_following_start:
            raise RuntimeError('stop line following before picking a color block')
        color = str(color or '').strip().lower()
        if not color:
            raise ValueError('color is required')
        pick_succeeded = False
        self.color_pick_sequence_active = True
        self.color_pick_dialog_released = False
        self.is_task_running = True
        self.set_tool_image_source('color_track_pick')
        try:
            self.color_pick_state = ''
            self.color_pick_state_event.clear()
            self._call_line_following_service(
                self.color_pick_enter_client, Trigger.Request(), 'color_track_pick/enter')
            request = SetColor.Request()
            request.data = color
            self._call_line_following_service(
                self.color_pick_target_client, request, 'color_track_pick/start_pick')
            request = SetBool.Request()
            request.data = True
            self._call_line_following_service(
                self.color_pick_start_client, request, 'color_track_pick/set_running')
            if not self.wait_color_pick_state('HOLDING', 45.0):
                raise TimeoutError(
                    f'color pick did not complete, state={self.color_pick_state}')
            pick_succeeded = True
            return (f'已夹取{color}色块，等待放置。'
                    if self.language == 'Chinese'
                    else f'Picked up the {color} block and am holding it.')
        finally:
            if not pick_succeeded:
                try:
                    self.stop_color_pick('pick failed')
                except Exception as exc:
                    self.get_logger().error(
                        f'Failed to clean up color pick after error: {exc}')

    def place_color_block(self, target=None):
        if self.color_pick_state != 'HOLDING':
            raise RuntimeError('no picked color block is ready for placement')
        self.color_pick_dialog_released = False
        self.set_tool_image_source('color_track_pick')
        self.color_pick_state_event.clear()
        try:
            self._call_line_following_service(
                self.color_pick_place_down_client, Trigger.Request(),
                'color_track_pick/place_down')
            if not self.wait_color_pick_state('IDLE', 30.0):
                raise TimeoutError(
                    f'color placement did not complete, state={self.color_pick_state}')
            return ('色块已放下。' if self.language == 'Chinese'
                    else 'The block was put down.')
        finally:
            try:
                self.stop_color_pick('placement finished')
            except Exception as exc:
                self.get_logger().error(
                    f'Failed to clean up color pick after placement: {exc}')

    def stop_object_tracking(self, reason='requested', *, restore_emotion=True):

        if not self.object_tracking_active:
            if restore_emotion:
                self.restore_ai_emotion('thinking')
            return
        stop_error = None
        try:
            request = SetBool.Request()
            request.data = False
            self._call_line_following_service(
                self.object_tracking_start_client, request,
                'object_tracking/set_running')
        except Exception as exc:
            stop_error = exc
        try:
            self._call_line_following_service(
                self.object_tracking_exit_client, Trigger.Request(),
                'object_tracking/exit')
        finally:
            self.object_tracking_active = False
            self.is_task_running = False
            self.set_tool_image_source('default')
            if restore_emotion:
                self.restore_ai_emotion('thinking')
        if stop_error is not None:
            raise stop_error
        self.get_logger().info(f'Object tracking stopped: {reason}')

    def object_tracking_control(self, target):

        target = str(target or '').strip()
        if not target:
            raise ValueError('target is required for object tracking')
        if self.line_following_start:
            raise RuntimeError('stop line following before starting object tracking')
        if self.object_tracking_active:
            self.stop_object_tracking('restart', restore_emotion=False)

        self.set_tool_image_source('object_tracking')
        try:
            self._call_line_following_service(
                self.object_tracking_enter_client, Trigger.Request(),
                'object_tracking/enter')
            self.object_tracking_active = True
            self.is_task_running = True
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                if not self.task_start or not self.object_tracking_active:
                    raise RuntimeError('object tracking stopped before recognition')
                time.sleep(0.05)

            image = self.get_latest_bgr_image(copy=True)
            height, width = image.shape[:2]
            if self.language == 'Chinese':
                prompt = (
                    '识别画面中的目标“' + target + '”。只返回 JSON：'
                    '{"found":true,"object":"名称","xyxy":[xmin,ymin,xmax,ymax]}。'
                    'xyxy 的每个坐标必须是 0 到 1000 的数值，分别对应原图宽度和高度的归一化坐标。'
                    '找不到时返回 {"found":false}。')
            else:
                prompt = (
                    f'Recognize the target "{target}". Return JSON only: '
                    '{"found":true,"object":"name","xyxy":[xmin,ymin,xmax,ymax]}. '
                    'Every xyxy value must be in the 0 to 1000 coordinate system, normalized against the original image width and height. '
                    'Return {"found":false} when absent.')
            vision_client, vision_model = self.get_object_tracking_vision_client()
            self.get_logger().info(
                f'Object tracking vision model: {vision_model}')
            raw_result = vision_client.vllm(
                target, image, prompt=prompt, model=vision_model)
            if not self.object_tracking_active:
                raise RuntimeError('object tracking stopped during recognition')
            start = raw_result.find('{')
            end = raw_result.rfind('}')
            if start < 0 or end <= start:
                raise RuntimeError('object recognition returned invalid JSON')
            recognition = json.loads(raw_result[start:end + 1])
            box = recognition.get('xyxy')
            if not recognition.get('found') or not isinstance(box, list) or len(box) != 4:
                message = ('未在画面中找到' + target + '。' if self.language == 'Chinese'
                           else f'Could not find {target} in the camera view.')
                self.stop_object_tracking('target not found')
                return message

            if len(box) != 4 or not all(math.isfinite(float(value)) for value in box):
                raise RuntimeError('object recognition returned an invalid bounding box')
            model_box = [float(value) for value in box]
            if not all(0.0 <= value <= 1000.0 for value in model_box):
                raise RuntimeError('object recognition returned out-of-range xyxy coordinates')
            if self.language == 'Chinese':

                box = vision_client.data_process(model_box, width, height)
            else:
                box = [
                    model_box[0] / 1000.0 * width,
                    model_box[1] / 1000.0 * height,
                    model_box[2] / 1000.0 * width,
                    model_box[3] / 1000.0 * height,
                ]
            if box is None or len(box) != 4 or not all(
                    math.isfinite(float(value)) for value in box):
                raise RuntimeError('object coordinate conversion failed')
            box = [float(value) for value in box]
            left, right = sorted((box[0], box[2]))
            top, bottom = sorted((box[1], box[3]))
            center_x = (left + right) / 2.0
            center_y = (top + bottom) / 2.0
            center_x = max(0.0, min(width - 1.0, center_x))
            center_y = max(0.0, min(height - 1.0, center_y))

            target_request = SetPoint.Request()
            target_request.data = Point(
                x=center_x / width,
                y=center_y / height,
                z=0.0,
            )
            self.get_logger().info(
                'Object tracking point: '
                f'xyxy_1000={model_box}, pixel_xyxy={box}, '
                f'image={width}x{height}, '
                f'pixel=({center_x:.1f}, {center_y:.1f}), '
                f'normalized=({target_request.data.x:.4f}, '
                f'{target_request.data.y:.4f})')
            self._call_line_following_service(
                self.object_tracking_target_client, target_request,
                'object_tracking/set_target_color')
            running_request = SetBool.Request()
            running_request.data = True
            self._call_line_following_service(
                self.object_tracking_start_client, running_request,
                'object_tracking/set_running')
            self.is_task_running = True
            object_name = str(recognition.get('object') or target)
            return ('已识别并开始追踪' + object_name + '。' if self.language == 'Chinese'
                    else f'Recognized {object_name} and started tracking it.')
        except Exception:
            if self.object_tracking_active:
                try:
                    self.stop_object_tracking('recognition failed')
                except Exception as stop_error:
                    self.get_logger().error(
                        f'Failed to exit object tracking after recognition error: {stop_error}')
            raise
        finally:
            if not self.object_tracking_active:
                self.set_tool_image_source('default')

    @staticmethod
    def serialize_tool_result(tool_name, result, success=True, details=None):
        payload = {
            'success': bool(success),
            'tool': str(tool_name),
            'message': str(result),
        }
        if details:
            payload['details'] = details
        return json.dumps(
            payload, ensure_ascii=False, separators=(',', ':'), allow_nan=False)

    def publish_tool_result(self, tool_id, tool_name, result, success=True, details=None):
        data = self.serialize_tool_result(
            tool_name, result, success=success, details=details)
        self.tools_result_pub.publish(
            Tools(id=tool_id, name=tool_name, data=data))
        self.get_logger().info(f'Tool result [{tool_name}]: {data}')

    def robot_move_control(
            self, linear_x=DEFAULT_LINEAR_X,
            linear_y=DEFAULT_LINEAR_Y,
            angular_z=DEFAULT_ANGULAR_Z,
            duration=DEFAULT_MOVE_DURATION,
            distance=None,
            turn_degrees=None,
            motion=None):

        if self.line_following_start:
            raise RuntimeError(
                'manual movement is unavailable while line following is active')
        motion = '' if motion is None else str(motion).strip().lower()
        if motion == 'full_turn':
            if distance is not None or turn_degrees is not None:
                raise ValueError('full_turn cannot be combined with distance or turn_degrees')
            linear_x = DEFAULT_LINEAR_X
            linear_y = DEFAULT_LINEAR_Y
            angular_z = FULL_TURN_ANGULAR_Z
            duration = FULL_TURN_DURATION
        elif motion:
            raise ValueError(f'unsupported motion: {motion}')

        linear_x = float(linear_x)
        linear_y = float(linear_y)
        angular_z = float(angular_z)
        if not all(math.isfinite(value) for value in (linear_x, linear_y, angular_z)):
            raise ValueError('movement parameters must be finite numbers')

        distance_m = None
        turn_degrees_value = None
        if turn_degrees is not None:
            if distance is not None:
                raise ValueError('turn_degrees cannot be combined with distance')
            turn_degrees_value = float(turn_degrees)
            if (not math.isfinite(turn_degrees_value) or
                    not 0 < abs(turn_degrees_value) <= 360):
                raise ValueError('turn_degrees must be between -360 and 360, excluding 0')
            linear_x = DEFAULT_LINEAR_X
            linear_y = DEFAULT_LINEAR_Y
            angular_z = (
                FULL_TURN_ANGULAR_Z if turn_degrees_value > 0
                else -FULL_TURN_ANGULAR_Z)
            duration = FULL_TURN_DURATION * abs(turn_degrees_value) / 360.0
        elif distance is not None:
            distance_m = float(distance)
            planar_speed = math.hypot(linear_x, linear_y)
            if not math.isfinite(distance_m) or distance_m <= 0:
                raise ValueError('distance must be a positive finite number of meters')
            if planar_speed <= 0:
                raise ValueError('distance requires a non-zero linear_x or linear_y')
            duration = distance_m / planar_speed
        else:
            duration = DEFAULT_MOVE_DURATION if duration is None else float(duration)

        if not math.isfinite(duration):
            raise ValueError('movement parameters must be finite numbers')
        if duration <= 0:
            raise ValueError('duration must be a positive number of seconds')

        distance_log = '' if distance_m is None else f', distance={distance_m}m'
        turn_log = (
            '' if turn_degrees_value is None
            else f', turn_degrees={turn_degrees_value}')
        self.get_logger().info(
            f"Executing move: x={linear_x}, y={linear_y}, z={angular_z} "
            f"for {duration}s{distance_log}{turn_log}")
        self.is_task_running = True

        twist_msg = Twist()
        twist_msg.linear.x = linear_x
        twist_msg.linear.y = linear_y
        twist_msg.angular.z = angular_z

        self.cmd_vel_pub.publish(twist_msg)

        end_time = time.time() + float(duration)
        while time.time() < end_time and self.is_task_running:
            time.sleep(0.05)

        self.cmd_vel_pub.publish(Twist())
        self.is_task_running = False
        self.get_logger().info("Movement finished, stopping robot.")
        if self.language == 'Chinese':
            if turn_degrees_value is not None:
                direction = '左' if turn_degrees_value > 0 else '右'
                return f'原地向{direction}转{abs(turn_degrees_value):g}度已完成，机器人已停止。'
            if distance_m is not None:
                return f'移动动作已完成，机器人已停止。本次移动距离为{distance_m:g}米。'
            return f'移动动作已完成，机器人已停止。本次运动时间为{duration:g}秒。'
        if turn_degrees_value is not None:
            direction = 'left' if turn_degrees_value > 0 else 'right'
            return f'In-place {direction} turn of {abs(turn_degrees_value):g} degrees finished.'
        if distance_m is not None:
            return f'Movement finished over {distance_m:g} meters. The robot has stopped.'
        return f'Movement finished in {duration:g} seconds. The robot has stopped.'

    def robot_arm_control(self, action=None, actions=None):

        if self.line_following_start:
            raise RuntimeError(
                'arm control is unavailable while line following owns the arm pose')
        action_config = {
            'raise': (ARM_SERVO_ID, ARM_RAISED_PULSE, ARM_MOVE_DURATION,
                      '机械臂已抬起', 'Arm raised'),
            'lower': (ARM_SERVO_ID, ARM_LOWERED_PULSE, ARM_MOVE_DURATION,
                      '机械臂已下降', 'Arm lowered'),
            'open_gripper': (GRIPPER_SERVO_ID, GRIPPER_OPEN_PULSE,
                             GRIPPER_MOVE_DURATION, '夹爪已张开', 'Gripper opened'),
            'close_gripper': (GRIPPER_SERVO_ID, GRIPPER_CLOSED_PULSE,
                              GRIPPER_MOVE_DURATION, '夹爪已闭合', 'Gripper closed'),
        }

        if actions is None:
            requested_actions = [action]
        elif isinstance(actions, list):
            requested_actions = actions
        else:
            raise ValueError('actions must be an array')

        normalized_actions = [
            '' if item is None else str(item).strip().lower()
            for item in requested_actions
        ]
        if not normalized_actions or len(normalized_actions) > 8:
            raise ValueError('actions must contain 1 to 8 actions')
        invalid_actions = [item for item in normalized_actions if item not in action_config]
        if invalid_actions:
            raise ValueError(f'unsupported arm action: {invalid_actions[0]}')

        self.is_task_running = True
        try:
            for index, requested_action in enumerate(normalized_actions):
                servo_id, position, duration, _, _ = action_config[requested_action]
                self.get_logger().info(
                    f'Executing arm action: {requested_action}, '
                    f'servo={servo_id}, position={position}')
                self.set_servos([[servo_id, position]], duration=duration)
                end_time = time.time() + duration
                while time.time() < end_time:
                    if not self.is_task_running:
                        raise RuntimeError('arm action interrupted')
                    time.sleep(0.01)

                if index < len(normalized_actions) - 1:
                    end_time = time.time() + ARM_ACTION_INTERVAL
                    while time.time() < end_time:
                        if not self.is_task_running:
                            raise RuntimeError('arm action interrupted')
                        time.sleep(0.01)
        finally:
            self.is_task_running = False

        if self.language == 'Chinese':
            return '、'.join(action_config[item][3] for item in normalized_actions)
        return ', '.join(action_config[item][4] for item in normalized_actions)

    def weather_desc(self, code):
        weather_map = _WEATHER_CN if self.language == 'Chinese' else _WEATHER_EN
        return weather_map.get(code, f'code:{code}')

    def day_label(self, offset):
        day_map = _DAY_CN if self.language == 'Chinese' else _DAY_EN
        return day_map[min(max(int(offset), 0), len(day_map) - 1)]

    def geocode(self, city):
        try:
            response = requests.get(
                'https://geocoding-api.open-meteo.com/v1/search',
                params={'name': city, 'count': 1},
                timeout=10)
            response.raise_for_status()
            data = response.json()
            if data.get('results'):
                result = data['results'][0]
                return result['latitude'], result['longitude'], result.get('timezone', 'auto')
        except Exception as e:
            self.get_logger().error(f'Geocode error: {e}')
        return None, None, 'auto'

    def fetch_weather(self, lat, lon, tz, offset):
        try:
            params = {
                'latitude': lat,
                'longitude': lon,
                'daily': 'temperature_2m_max,temperature_2m_min,weather_code',
                'timezone': tz,
            }
            if offset == 0:
                params['current'] = 'temperature_2m,relative_humidity_2m,weather_code'
            response = requests.get(
                'https://api.open-meteo.com/v1/forecast',
                params=params,
                timeout=10)
            response.raise_for_status()
            data = response.json()

            if offset == 0 and 'current' in data:
                current = data['current']
                return (current['temperature_2m'],
                        current['relative_humidity_2m'],
                        current['weather_code'],
                        None,
                        None)

            daily = data.get('daily', {})
            if len(daily.get('time', [])) > offset:
                return (None,
                        None,
                        daily['weather_code'][offset],
                        daily['temperature_2m_min'][offset],
                        daily['temperature_2m_max'][offset])
        except Exception as e:
            self.get_logger().error(f'Weather API error: {e}')
        return None

    def query_weather(self, city, display='', date_offset=0):
        city = str(city or '').strip()
        display = str(display or city).strip()
        try:
            offset = max(0, min(int(date_offset), 3))
        except (TypeError, ValueError):
            offset = 0

        if not city:
            return '请告诉我想查询哪个城市的天气。(Please provide a city name.)'

        lat, lon, tz = self.geocode(city)
        if lat is None:
            return f'抱歉，找不到城市{display}。(Unable to find weather location {display}.)'

        weather = self.fetch_weather(lat, lon, tz, offset)
        if weather is None:
            return f'抱歉，{display}天气获取失败。(Unable to fetch weather for {display}.)'

        label = self.day_label(offset)
        desc = self.weather_desc(weather[2])
        if self.language == 'Chinese':
            if weather[0] is not None:
                return f'{display}{label}{desc}，气温{weather[0]}°C，湿度{weather[1]}%。'
            return f'{display}{label}{desc}，{weather[3]}°C ~ {weather[4]}°C。'
        if weather[0] is not None:
            return f'{display} {label}: {desc}, {weather[0]}°C, humidity {weather[1]}%.'
        return f'{display} {label}: {desc}, {weather[3]}°C ~ {weather[4]}°C.'

    def get_node_state(self, request, response):

        if hasattr(response, 'success'):
            response.success = True
        if hasattr(response, 'message'):
            response.message = 'ready'
        return response

    def key_patterns(self, language):
        if language == 'Chinese':
            return [
                ('llm', r"aliyun_api_key\s*=\s*'([^']*)'"),
                ('vllm', r"stepfun_api_key\s*=\s*'([^']*)'"),
            ]
        return [
            ('llm', r"\bllm_api_key\s*=\s*'([^']*)'"),
            ('vllm', r"\bvllm_api_key\s*=\s*'([^']*)'"),
        ]

    def read_config(self):
        if not self.config_cache:
            try:
                with open(_CONFIG_PATH, 'r', encoding='utf-8') as config_file:
                    self.config_cache = config_file.read()
            except Exception as exc:
                self.get_logger().error(f'Cannot read API key config: {exc}')
                return None
        return self.config_cache

    def check_network(self):

        with self.network_cache_lock:
            return self.network_cache

    def refresh_network_cache(self):

        with self.network_cache_lock:
            if self.network_check_running:
                return
            self.network_check_running = True
        threading.Thread(target=self._update_network_cache, daemon=True).start()

    def _update_network_cache(self):
        try:
            network_available = self.do_check_network()
            with self.network_cache_lock:
                self.network_cache = network_available
        finally:
            with self.network_cache_lock:
                self.network_check_running = False

    def do_check_network(self):

        language = os.environ.get('ASR_LANGUAGE', 'Chinese')
        urls = (
            ('https://www.baidu.com', 'https://www.qq.com')
            if language == 'Chinese'
            else ('https://www.google.com', 'https://www.cloudflare.com')
        )
        for url in urls:
            try:
                response = requests.get(
                    url, timeout=(0.8, 1.2), stream=True,
                    headers={'User-Agent': 'llm-control-network-check/1.0'})
                response.close()
                return True
            except requests.RequestException:
                continue
        return False

    def on_check_api_key(self, request, response):
        language = os.environ.get('ASR_LANGUAGE', 'Chinese')
        content = self.read_config()
        if not content:
            response.success = False
            response.language = language
            return response

        values = {
            key: (match.group(1) if (match := re.search(pattern, content)) else 'None')
            for key, pattern in self.key_patterns(language)
        }
        response.success = all(
            value.strip() and value.strip().lower() != 'none'
            for value in (values['llm'], values['vllm'])
        )
        response.network = self.check_network()
        response.language = language
        response.llm_key = values['llm']
        response.vllm_key = values['vllm']

        message = BuzzerState()
        message.enable = True
        _bc = BuzzerControl()
        _bc.freq = 2000
        _bc.on_time = 0.1
        _bc.off_time = 0.1
        _bc.repeat = 2 if response.network else 1
        message.data = [_bc]
        self.buzzer_pub.publish(message)
        return response

    @staticmethod
    def validate_key(api_key_value, base_url_value, model):
        try:
            client = OpenAI(api_key=api_key_value, base_url=base_url_value)
            client.chat.completions.create(
                model=model,
                messages=[{'role': 'user', 'content': 'hi'}],
                max_tokens=1,
                timeout=10,
            )
            return True, True
        except Exception as exc:
            error = str(exc).lower()
            if any(word in error for word in (
                    '401', '403', 'unauthorized', 'authentication',
                    'invalid api key', 'auth')):
                return False, True
            return False, False

    def on_set_api_key(self, request, response):
        language = os.environ.get('ASR_LANGUAGE', 'Chinese')
        is_chinese = language == 'Chinese'
        if is_chinese:
            all_patterns = {
                'vllm': (r"(stepfun_api_key\s*=\s*)'[^']*'", request.vllm_key,
                         cfg.stepfun_base_url, cfg.stepfun_vllm_model),
                'llm': (r"(aliyun_api_key\s*=\s*)'[^']*'", request.llm_key,
                        cfg.aliyun_base_url, cfg.aliyun_llm_model),
            }
        else:
            all_patterns = {
                'vllm': (r"(\bvllm_api_key\s*=\s*)'[^']*'", request.vllm_key,
                         cfg.vllm_base_url, cfg.vllm_model),
                'llm': (r"(\bllm_api_key\s*=\s*)'[^']*'", request.llm_key,
                        cfg.llm_base_url, cfg.llm_model),
            }

        entries = [
            (name, pattern, value, base_url_value, model)
            for name, (pattern, value, base_url_value, model) in all_patterns.items()
            if value.strip()
        ]
        if not entries:
            response.success = False
            response.message = 'No API key provided'
            return response

        failed = []
        for name, _, value, base_url_value, model in entries:
            valid, network_ok = self.validate_key(value, base_url_value, model)
            response.network = network_ok
            if not valid:
                failed.append(name)
        if failed:
            response.success = False
            labels = {'llm': 'Language model key', 'vllm': 'Vision model key'}
            response.message = f'{", ".join(labels.get(name, name) for name in failed)} validation failed, please check and try again'
            return response

        content = self.read_config()
        if content is None:
            response.success = False
            response.message = 'Cannot read config'
            return response
        try:
            for _, pattern, value, _, _ in entries:
                content = re.sub(pattern, rf"\1'{value}'", content)
            with open(_CONFIG_PATH, 'w', encoding='utf-8') as config_file:
                config_file.write(content)
            self.config_cache = content
        except Exception as exc:
            response.success = False
            response.message = f'Write failed: {exc}'
            self.get_logger().error(response.message)
            return response

        self.refresh_network_cache()

        importlib.reload(cfg)
        if self.language == 'Chinese':
            self.client = speech.OpenAIAPI(cfg.api_key, cfg.base_url)
        else:
            self.client = speech.OpenAIAPI(cfg.vllm_api_key, cfg.vllm_base_url)
        self.configure_agent()

        labels = {'llm': 'llm_api_key', 'vllm': 'vllm_api_key'}
        updated = [labels[name] for name, _, _, _, _ in entries]
        response.success = True
        response.network = True
        response.message = f'Keys written: {", ".join(updated)}'
        self.get_logger().info(response.message)
        return response

    def test_network_callback(self, request, response):

        if self.language == 'Chinese':
            host = 'www.baidu.com'
        else:
            host = 'www.google.com'

        success_count = 0
        for i in range(2):
            try:
                result = subprocess.run(
                    ['ping', '-c', '1', '-W', '3', host],
                    capture_output=True,
                    text=True,
                    timeout=5
                )
                if result.returncode == 0:
                    success_count += 1
                    self.get_logger().info(f'Ping {host} attempt {i+1}: success')
                else:
                    self.get_logger().warn(f'Ping {host} attempt {i+1}: failed')
            except (subprocess.TimeoutExpired, Exception) as e:
                self.get_logger().warn(f'Ping {host} attempt {i+1}: error - {str(e)}')

        if success_count >= 2:
            response.success = True
            response.message = f'Network accessible ({host} ping {success_count}/2)'
        else:
            response.success = False
            response.message = f'Network not accessible ({host} ping {success_count}/2)'

        self.get_logger().info(response.message)
        return response

    def task_start_callback(self, request, response):

        set_running_req = SetBool.Request()
        set_running_req.data = True
        set_running_res = SetBool.Response()
        self.set_running_callback(set_running_req, set_running_res)
        response.success = set_running_res.success
        response.message = 'task_start=True'
        return response

    def task_stop_callback(self, request, response):

        set_running_req = SetBool.Request()
        set_running_req.data = False
        set_running_res = SetBool.Response()
        self.set_running_callback(set_running_req, set_running_res)
        response.success = set_running_res.success
        response.message = 'task_start=False'
        return response

    def enter_callback(self, request, response):
        self.stop_describe_display()
        self.task_start = False
        self.llm_result = ''
        self.tools = []
        self.is_task_running = False
        self.tts_playing = False
        self.emotion_enabled = False
        self.start_image_forwarding()
        self.set_llm_control_pose()
        response.success = True
        response.message = 'Enter succeeded'
        self.get_logger().info('enter')
        return response

    def finish_exit(self, response):
        self.stop_describe_display()
        self.task_start = False
        self.llm_result = ''
        self.tools = []
        self.is_task_running = False
        self.tts_playing = False
        self.stop_image_forwarding()
        if self.line_following_start:
            try:
                self.stop_line_following(
                    'llm_control exit', restore_emotion=False)
            except Exception as exc:
                self.get_logger().error(f'Failed to stop line following: {exc}')
        if self.object_tracking_active:
            try:
                self.stop_object_tracking(
                    'llm_control exit', restore_emotion=False)
            except Exception as exc:
                self.get_logger().error(f'Failed to exit object tracking: {exc}')
        if self.color_pick_sequence_active:
            try:
                self.stop_color_pick(
                    'llm_control exit', restore_emotion=False)
            except Exception as exc:
                self.get_logger().error(f'Failed to exit color pick: {exc}')
        self.cmd_vel_pub.publish(Twist())
        self.set_exit_pose()
        self.set_wakeup(False)
        self.emotion_enabled = False
        response.message = 'Exit succeeded'
        self.stop_emotion()
        response.success = True
        self.get_logger().info(response.message)
        return response

    def exit_callback(self, request, response):
        return self.finish_exit(response)

    def set_running_callback(self, request, response):
        self.task_start = bool(request.data)
        if self.task_start:
            if self.configure_agent():
                if self.set_wakeup(True, timeout_sec=1.0):
                    self.emotion_enabled = True
                    self.tts_playing = False
                    self.start_image_forwarding()
                    self.set_idle_emotion()
                    response.success = True
                    response.message = 'Running state set successfully'
                    speech.play_audio(start_audio_path)
                    self.get_logger().info('\033[1;32mLLM control started\033[0m')
                else:
                    self.task_start = False
                    response.success = False
                    response.message = 'wakeup service is not ready'
            else:
                self.task_start = False
                response.success = False
                response.message = 'agent services are not ready'
        else:
            self.stop_describe_display()
            self.llm_result = ''
            self.tools = []
            self.is_task_running = False
            self.tts_playing = False
            if self.line_following_start:
                try:
                    self.stop_line_following(
                        'llm_control stopped', restore_emotion=False)
                except Exception as exc:
                    self.get_logger().error(f'Failed to stop line following: {exc}')
            if self.object_tracking_active:
                try:
                    self.stop_object_tracking(
                        'llm_control stopped', restore_emotion=False)
                except Exception as exc:
                    self.get_logger().error(f'Failed to exit object tracking: {exc}')
            if self.color_pick_sequence_active:
                try:
                    self.stop_color_pick(
                        'llm_control stopped', restore_emotion=False)
                except Exception as exc:
                    self.get_logger().error(f'Failed to exit color pick: {exc}')
            self.cmd_vel_pub.publish(Twist())
            self.set_wakeup(False)
            self.emotion_enabled = False
            self.stop_emotion()
            response.success = True
            response.message = 'Running state set successfully'
            self.get_logger().info('\033[1;33mLLM control stopped\033[0m')
        return response

    def configure_agent(self):
        if not self.wait_for_services(timeout_sec=1.0):
            return False

        msg = SetModel.Request()
        msg.model_type = 'llm_tools'
        if self.language == 'Chinese':
            msg.model = cfg.aliyun_llm_model
            msg.api_key = cfg.api_key
            msg.base_url = cfg.base_url
        elif self.language == 'English':
            msg.model = 'qwen/qwen3-max'
            msg.api_key = cfg.vllm_api_key
            msg.base_url = cfg.vllm_base_url
        if self.send_request(self.set_model_client, msg) is None:
            return False

        msg = SetString.Request()
        msg.data = content_string
        if self.send_request(self.set_prompt_client, msg) is None:
            return False

        return self._sync_tools_to_agent() is not None

    def _sync_tools_to_agent(self):

        active_tools = self.get_tools_for_mode()
        mode_names = {0: 'ALL', 1: 'DESCRIBE_VIEW', 2: 'ROBOT_MOVE'}
        self.get_logger().info(
            f'[Mode Switch] Running mode: {self.running_mode} ({mode_names.get(self.running_mode, "UNKNOWN")}), '
            f'Active tools: {[t["function"]["name"] for t in active_tools]}'
        )
        tools_json = [json.dumps(tool, ensure_ascii=False) for tool in active_tools]
        msg = SetTools.Request()
        msg.tools = tools_json
        return self.send_request(self.set_tool_client, msg)

    def switch_mode_callback(self, request, response):

        mode_names = {0: 'ALL', 1: 'DESCRIBE_VIEW', 2: 'ROBOT_MOVE'}
        try:
            new_mode = int(request.data)
        except (ValueError, TypeError):
            response.success = False
            response.message = f'Invalid mode: "{request.data}". Must be 0, 1, or 2.'
            self.get_logger().error(response.message)
            return response

        if new_mode not in (0, 1, 2):
            response.success = False
            response.message = f'Invalid mode: {new_mode}. Must be 0, 1, or 2.'
            self.get_logger().error(response.message)
            return response

        old_mode = self.running_mode
        self.running_mode = new_mode

        result = self._sync_tools_to_agent()

        if result is not None:
            response.success = True
            response.message = (
                f'Mode switched: {mode_names.get(old_mode, "UNKNOWN")}({old_mode}) '
                f'→ {mode_names.get(new_mode, "UNKNOWN")}({new_mode})'
            )
            self.get_logger().info(f'\033[1;32m{response.message}\033[0m')
        else:

            self.running_mode = old_mode
            response.success = False
            response.message = 'Failed to sync tools to agent — mode rolled back.'
            self.get_logger().error(response.message)

        return response

    def init_process(self):

        self.timer.cancel()
        if self.debug:
            self.configure_agent()
            self.emotion_enabled = True
            self.set_idle_emotion()
        else:
            self.task_start = False

        threading.Thread(target=self.process, daemon=True).start()
        threading.Thread(target=self.describe_display_loop, daemon=True).start()
        if self.local_display_enabled:
            threading.Thread(target=self.display_thread, daemon=True).start()

        if self.debug and not self.start_app:
            speech.play_audio(start_audio_path)

        self.create_service(
            Empty, '~/init_finish', self.get_node_state,
            callback_group=self.cb_group)
        if self.debug and not self.start_app:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def send_request(self, client, msg, timeout_sec=None):

        future = client.call_async(msg)
        deadline = (
            None if timeout_sec is None
            else time.monotonic() + max(0.01, float(timeout_sec)))
        while rclpy.ok():
            if future.done():
                try:
                    return future.result()
                except Exception as e:
                    self.get_logger().error(f"Service call failed: {str(e)}")
                    return None
            if deadline is not None and time.monotonic() >= deadline:
                future.cancel()
                self.get_logger().error(
                    f'Service call timed out after {float(timeout_sec):.1f}s')
                return None
            time.sleep(0.01)
        return None

    def tools_callback(self, msg):

        if not self.task_start:
            return
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}AI Decision-Making:{LogColors.RESET}')
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tools id [{msg.id}]:{LogColors.RESET}')
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tools name [{msg.name}]:{LogColors.RESET}')
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tools data [{msg.data}]:{LogColors.RESET}')
        
        self.tools = [msg.id, msg.name, json.loads(msg.data)]
        self.set_thinking_emotion()

    def play_audio_finish_callback(self, msg):

        if not self.task_start or not msg.data or not self.tts_playing:
            return

        self.play_audio_finish = True
        self.tts_playing = False

        if self.describe_tts_active:
            self.describe_tts_active = False
            timer = threading.Timer(
                self.describe_hold_after_tts_seconds,
                self.resume_after_tts,
            )
            timer.daemon = True
            self.describe_finish_timer = timer
            timer.start()
            return

        self.explicit_emotion_active = False
        self.resume_after_tts()

    def wakeup_callback(self, msg):

        if msg.data and self.is_task_running:
            self.get_logger().info('Wakeup interrupt')
            
            if self.line_following_start:
                try:
                    self.stop_line_following(
                        'wakeup interrupt', restore_emotion=False)
                except Exception as exc:
                    self.get_logger().error(f'Failed to stop line following: {exc}')

            if self.object_tracking_active:
                try:
                    self.stop_object_tracking(
                        'wakeup interrupt', restore_emotion=False)
                except Exception as exc:
                    self.get_logger().error(f'Failed to exit object tracking: {exc}')

            if self.color_pick_sequence_active:
                try:
                    self.stop_color_pick(
                        'wakeup interrupt', restore_emotion=False)
                except Exception as exc:
                    self.get_logger().error(f'Failed to exit color pick: {exc}')

            self.cmd_vel_pub.publish(Twist())
            if hasattr(self, 'track'):
                self.track.stop()
            self.is_task_running = False
            self.restore_ai_emotion('listening')
            
        elif msg.data:
            self.set_listening_emotion()
            self.get_logger().info('Wakeup received, but no interruptible task is running.')

    def asr_result_callback(self, msg):

        if not self.task_start:
            return
        if str(msg.data).strip():
            self.set_thinking_emotion()
        else:
            self.set_idle_emotion()
            self.get_logger().info('No voice input; returning to idle emotion.')

    def process(self):

        while rclpy.ok():
            if self.tools:
                self.set_thinking_emotion()
                tool_id, tool_name, args_dict = self.tools
                res = None
                result_details = None
                try:

                    if not self.is_tool_allowed(tool_name):
                        error = (
                            f'Tool "{tool_name}" is not allowed in '
                            f'running mode {self.running_mode}.')
                        self.get_logger().warn(error)
                        self.publish_tool_result(
                            tool_id, tool_name, error, success=False)
                        self.tools = []
                        continue

                    if tool_name == 'get_obejct_pixel':
                        content = args_dict.get('content') 
                        if content:
                            res = self.get_obejct_pixel(content)
                    elif tool_name == 'get_pixel_distance':
                        position_str = args_dict.get('pixel_position')
                        if position_str:
                            positions_list = ast.literal_eval(position_str)
                            if (isinstance(positions_list, list) and 
                                all(isinstance(p, list) and len(p) == 2 for p in positions_list)):
                                res = self.get_pixel_distance(positions_list)
                    elif tool_name == 'move_to_location':
                        destination = args_dict.get('destination')
                        if destination:
                            res = self.move_to_location(destination)
                    elif tool_name == 'describe_current_view':
                        question = args_dict.get('question')
                        if question:
                            res = self.describe_current_view(question)
                    elif tool_name == 'get_available_locations':
                        res = self.get_available_locations()
                    elif tool_name == 'get_current_location':
                        res = self.get_current_location()
                    elif tool_name == 'line_follow_control':
                        res, result_details = self.line_follow_control(
                            args_dict.get('action'),
                            args_dict.get('color'),
                            args_dict.get('wait_timeout', 10.0))
                    elif tool_name == 'object_tracking_control':
                        res = self.object_tracking_control(args_dict.get('target'))
                    elif tool_name == 'color_pick_block':
                        res = self.color_pick_block(args_dict.get('color'))
                    elif tool_name == 'place_color_block':
                        res = self.place_color_block()
                    elif tool_name == 'object_track_detect':
                        box = args_dict.get('box')
                        if box:
                            res = self.object_track_detect(box)
                    elif tool_name == 'lidar_scan_detect':
                        scan_detect = args_dict.get('scan_detect')
                        if scan_detect:
                            res = self.lidar_scan_detect(scan_detect)
                    elif tool_name == 'get_available_emotions':
                        res, result_details = self.get_available_emotions()
                    elif tool_name == 'show_emotion':
                        res, result_details = self.show_emotion(args_dict.get('emotion'))
                    elif tool_name == 'get_lidar_distances':
                        res, result_details = self.get_lidar_distances(
                            args_dict.get('direction', 'front'))
                    elif tool_name == 'robot_move_control':
                        motion = args_dict.get('motion')
                        motion = '' if motion is None else str(motion).strip().lower()
                        distance = args_dict.get('distance')
                        turn_degrees = args_dict.get('turn_degrees')
                        if motion == 'full_turn':
                            linear_x = DEFAULT_LINEAR_X
                            linear_y = DEFAULT_LINEAR_Y
                            angular_z = FULL_TURN_ANGULAR_Z
                            duration = FULL_TURN_DURATION
                        elif turn_degrees is not None:
                            turn_degrees = float(turn_degrees)
                            linear_x = DEFAULT_LINEAR_X
                            linear_y = DEFAULT_LINEAR_Y
                            angular_z = (
                                FULL_TURN_ANGULAR_Z if turn_degrees > 0
                                else -FULL_TURN_ANGULAR_Z)
                            duration = (
                                FULL_TURN_DURATION * abs(turn_degrees) / 360.0)
                        else:
                            linear_x = float(args_dict.get(
                                'linear_x', DEFAULT_LINEAR_X))
                            linear_y = float(args_dict.get(
                                'linear_y', DEFAULT_LINEAR_Y))
                            angular_z = float(args_dict.get(
                                'angular_z', DEFAULT_ANGULAR_Z))
                            if distance is None:
                                duration = float(args_dict.get(
                                    'duration', DEFAULT_MOVE_DURATION))
                            else:
                                distance = float(distance)
                                planar_speed = math.hypot(linear_x, linear_y)
                                if planar_speed <= 0:
                                    raise ValueError(
                                        'distance requires a non-zero linear_x or linear_y')
                                duration = distance / planar_speed
                        res = self.robot_move_control(
                            linear_x=linear_x,
                            linear_y=linear_y,
                            angular_z=angular_z,
                            duration=duration,
                            distance=distance,
                            turn_degrees=turn_degrees,
                            motion=motion,
                        )
                        result_details = {
                            'linear_x': linear_x,
                            'linear_y': linear_y,
                            'angular_z': angular_z,
                            'duration_seconds': duration,
                        }
                        if distance is not None:
                            result_details['distance_meters'] = distance
                        if turn_degrees is not None:
                            result_details['turn_degrees'] = turn_degrees
                        if motion:
                            result_details['motion'] = motion
                    elif tool_name == 'robot_arm_control':
                        action = args_dict.get('action')
                        arm_actions = args_dict.get('actions')
                        res = self.robot_arm_control(action, arm_actions)
                        if arm_actions is None:
                            arm_actions = [action]
                        result_details = {
                            'actions': [str(item).strip().lower() for item in arm_actions],
                            'interval_seconds': ARM_ACTION_INTERVAL,
                        }
                    elif tool_name == 'query_weather':
                        city = args_dict.get('city', '')
                        display = args_dict.get('display', city)
                        date_offset = args_dict.get('date_offset', 0)
                        res = self.query_weather(city, display, date_offset)
                    elif tool_name == 'get_object_box':
                        obj_track = args_dict.get('obj_track')
                        if obj_track:
                            res = self.get_object_box(obj_track)
                            
                    if res is None:
                        raise ValueError(
                            f'invalid or missing arguments for {tool_name}')
                    self.publish_tool_result(
                        tool_id, tool_name, res, details=result_details)
                        
                except Exception as e:
                    self.get_logger().error(f"Tool {tool_name} execution error: {str(e)}")
                    res = f"工具执行错误: {str(e)}(Tool execution error: {str(e)})"
                    self.publish_tool_result(
                        tool_id, tool_name, res, success=False)
                
                self.tools = []
                time.sleep(2)
            else:
                time.sleep(0.02)

    def display_thread(self):

        while self.running:
            try:
                rgb_image = self.image_queue.get(block=True, timeout=1)
                result_image = rgb_image.copy()

                with self.draw_lock:
                    if self.draw_flag:

                        if (self.object_tracking_active and
                                self.track_box_p1 is not None and
                                self.track_box_p2 is not None):
                            cv2.rectangle(result_image, self.track_box_p1, self.track_box_p2, (0, 255, 0), 2)

                if not self.start_app:
                    cv2.imshow("result_image", result_image)
                    key = cv2.waitKey(1)
                    if key == ord('q') or key == 27:
                        self.running = False

            except queue.Empty:
                if not self.running:
                    break
                continue
            except Exception as e:
                self.get_logger().error(f"Display thread error: {str(e)}")
                continue

def main():
    rclpy.init()
    node = LLMControlMove('llm_control')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        try:
            node.task_start = False
            node.cmd_vel_pub.publish(Twist())
            node.stop_image_forwarding()
            node.set_wakeup(False)
            node.emotion_enabled = False
            node.stop_emotion()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
