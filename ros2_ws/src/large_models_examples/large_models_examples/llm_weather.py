import os
import json
import time
import requests
import threading
import rclpy
from speech import speech
from rclpy.node import Node
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, SetBool, Empty
from large_models.config import *
from large_models_msgs.srv import SetModel, SetString
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

_WEATHER_CN = {0:'晴',1:'大部晴',2:'多云',3:'阴',45:'雾',48:'霜雾',
               51:'小雨',53:'中雨',55:'大雨',61:'小雨',63:'中雨',65:'大雨',
               71:'小雪',73:'中雪',75:'大雪',80:'阵雨',81:'中阵雨',82:'大阵雨',
               95:'雷暴',96:'雷暴伴冰雹',99:'强雷暴伴冰雹'}
_WEATHER_EN = {0:'Clear',1:'Mainly Clear',2:'Partly Cloudy',3:'Overcast',
               45:'Foggy',48:'Rime Fog',
               51:'Light Drizzle',53:'Moderate Drizzle',55:'Dense Drizzle',
               61:'Slight Rain',63:'Moderate Rain',65:'Heavy Rain',
               71:'Slight Snow',73:'Moderate Snow',75:'Heavy Snow',
               80:'Rain Showers',81:'Moderate Showers',82:'Violent Showers',
               95:'Thunderstorm',96:'Thunderstorm w/ Hail',99:'Severe Thunderstorm'}

_DAY_CN = ['今天', '明天', '后天', '大后天']
_DAY_EN = ['Today', 'Tomorrow', 'the day after tomorrow', '3 days from now']

if os.environ["ASR_LANGUAGE"] == 'Chinese':
    PROMPT = '''
# 角色
你是天气查询助手。从用户语音中识别城市和日期。仅在用户明确提到城市名时才查询。

## 要求
1. 如果用户提到了城市 → 提取城市名，转为拼音（小写，不带声调），保留中文名
2. 如果用户没有提到任何城市 → city 和 display 都设为空字符串 ""
3. 日期：今天=0, 明天=1, 后天=2, 大后天=3，未指定默认 0
4. 简短友好的回复（5-15字），无城市时引导用户说出城市名
5. 直接输出 JSON，不要其他内容

## 格式
{"city":"拼音或空","display":"中文名或空","date_offset":0,"response":"回复"}

## 示例
输入: 北京天气怎么样 → {"city":"beijing","display":"北京","date_offset":0,"response":"好的，帮你查一下北京天气"}
输入: 明天上海会下雨吗 → {"city":"shanghai","display":"上海","date_offset":1,"response":"收到，马上查上海明天天气"}
输入: 今天好热啊 → {"city":"","display":"","date_offset":0,"response":"请问你想查询哪个城市的天气呢"}
输入: 你好 → {"city":"","display":"","date_offset":0,"response":"你好，告诉我想查哪个城市的天气吧"}
'''
else:
    PROMPT = '''
# Role
Weather assistant. Extract city and date from user speech. Only query when a city is mentioned.

## Requirements
1. If user mentions a city → extract city name (English)
2. If no city mentioned → set city to empty string ""
3. Date: 0=today, 1=tomorrow, 2=day after tomorrow, 3=3 days later. Default 0
4. Short friendly reply (5-15 words). If no city, ask for a city name
5. JSON only, no extra text

## Format
{"city":"CityName or empty","date_offset":0,"response":"short reply"}

## Examples
"What's the weather in London" → {"city":"London","date_offset":0,"response":"Let me check London for you"}
"It's so hot today" → {"city":"","date_offset":0,"response":"Which city's weather would you like to check?"}
"Hello" → {"city":"","date_offset":0,"response":"Hi! Tell me which city you want to check the weather for"}
'''

class LLMWeather(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.llm_result = ''
        self.running = True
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

    def get_node_state(self, request, response):
        return response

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
            self.get_logger().info('\033[1;32mWeather started\033[0m')
        else:
            self.llm_result = ''
            self.get_logger().info('\033[1;33mWeather stopped\033[0m')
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
            self.get_logger().info('\033[1;32m%s\033[0m' % PROMPT)

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def wakeup_callback(self, msg):
        if not self.task_start:
            return
        if msg.data:
            self.get_logger().info('Weather interrupted by wakeup')

    def llm_result_callback(self, msg):
        if not self.task_start: return
        self.get_logger().info(f'result received: {msg.data[:80]}...')
        self.llm_result = msg.data

    def play_audio_finish_callback(self, msg):
        if not self.task_start:
            return
        self.play_audio_finish = True

    def weather_desc(self, code):
        d = _WEATHER_CN if os.environ.get('ASR_LANGUAGE', 'Chinese') == 'Chinese' else _WEATHER_EN
        return d.get(code, f'code:{code}')

    def day_label(self, offset):
        d = _DAY_CN if os.environ.get('ASR_LANGUAGE', 'Chinese') == 'Chinese' else _DAY_EN
        return d[min(offset, len(d) - 1)]

    def geocode(self, city):

        try:
            geo = requests.get(
                f"https://geocoding-api.open-meteo.com/v1/search?name={city}&count=1",
                timeout=10
            ).json()
            if 'results' in geo and geo['results']:
                r = geo['results'][0]
                return r['latitude'], r['longitude'], r.get('timezone', 'auto')
        except Exception as e:
            self.get_logger().error(f'Geocode error: {e}')
        return None, None, 'auto'

    def fetch_weather(self, lat, lon, tz, offset):

        try:
            url = (
                f"https://api.open-meteo.com/v1/forecast"
                f"?latitude={lat}&longitude={lon}"
                f"&daily=temperature_2m_max,temperature_2m_min,weather_code"
                f"&timezone={tz}"
            )
            if offset == 0:
                url += "&current=temperature_2m,relative_humidity_2m,weather_code"
            w = requests.get(url, timeout=10).json()

            if offset == 0 and 'current' in w:
                c = w['current']
                return c['temperature_2m'], c['relative_humidity_2m'], c['weather_code'], None, None

            daily = w.get('daily', {})
            if daily and len(daily.get('time', [])) > offset:
                idx = offset
                tmin = daily['temperature_2m_min'][idx]
                tmax = daily['temperature_2m_max'][idx]
                code = daily['weather_code'][idx]
                date_str = daily['time'][idx]
                return None, None, code, tmin, tmax
        except Exception as e:
            self.get_logger().error(f'Weather API error: {e}')
        return None

    def process(self):
        while self.running:
            if self.llm_result and self.task_start:
                try:
                    raw = self.llm_result
                    r = json.loads(raw[raw.find('{'):raw.rfind('}') + 1])
                    city = r.get('city', '')
                    display = r.get('display', city)
                    reply = r.get('response', '')
                    offset = int(r.get('date_offset', 0))
                    self.get_logger().info(f'weather query: city={city}, offset={offset}')

                    if not city.strip():
                        text = reply
                    else:
                        lat, lon, tz = self.geocode(city)
                        if lat is None:
                            text = reply if reply else f"抱歉，找不到城市{display}"
                        else:
                            w = self.fetch_weather(lat, lon, tz, offset)
                            if w is None:
                                text = reply if reply else f"抱歉，{display}天气获取失败"
                            else:
                                label = self.day_label(offset)
                                lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
                                desc = self.weather_desc(w[2])
                                if w[0] is not None:
                                    text = f"{display}{label}{desc}，气温{w[0]}°C，湿度{w[1]}%" if lang == 'Chinese' \
                                      else f"{display} {label}: {desc}, {w[0]}°C, humidity {w[1]}%"
                                else:
                                    text = f"{display}{label}{desc}，{w[3]}°C ~ {w[4]}°C" if lang == 'Chinese' \
                                      else f"{display} {label}: {desc}, {w[3]}°C ~ {w[4]}°C"

                    msg = String()
                    msg.data = text
                    self.tts_text_pub.publish(msg)
                    self.get_logger().info(f'Weather: {text}')

                except (json.JSONDecodeError, KeyError) as e:
                    self.get_logger().warn(f'Parse err: {e}')
                    self.llm_result = ''
                    continue

                self.llm_result = ''
            else:
                time.sleep(0.01)

def main():
    node = LLMWeather('llm_weather')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
