import importlib
import json
import os
import re
import subprocess
import threading
import time

import rclpy
from openai import OpenAI
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger, Empty, SetBool
from large_models_msgs.srv import SetApiKey, SetModel
from interfaces.srv import SetInt64
from sdk.common import Heart
from large_models import config as cfg
from large_models.config import start_audio_path

_CONFIG_PATH = os.path.realpath(cfg.__file__)

APP_INDEX = {
    1: 'llm_chat', 2: 'llm_control_move', 3: 'llm_visual_patrol',
    4: 'vllm_track', 5: 'vllm_with_camera', 6: 'llm_weather',
}

APP_NODES = {
    'llm_chat':          {'node': 'llm_chat'},
    'llm_control_move':  {'node': 'llm_control_move'},
    'vllm_track':        {'node': 'vllm_track'},
    'llm_visual_patrol': {'node': 'llm_visual_patrol'},
    'vllm_with_camera':  {'node': 'vllm_with_camera'},
    'llm_weather':       {'node': 'llm_weather'},
}

KEY2_GAMEPLAY_NODES = (
    'face_track',
    'arm_hand_control',
    'body_control',
    'llm_control',
)

class LargeModelAppController(Node):
    def __init__(self, name):
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.log = self.get_logger()
        self.current_app = None
        self.app_init_status = {k: False for k in APP_NODES}
        self.network_cache = False
        self.config_cache = ''
        self.cmd_vel_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, 'ros_robot_controller/set_buzzer', 5)
        self.agent_set_model = self.create_client(SetModel, 'agent_process/set_model')
        self.key2_exit_clients = [
            self.create_client(Trigger, f'{node}/exit')
            for node in KEY2_GAMEPLAY_NODES
        ]

        self.running = {}; self.init = {}; self.enter = {}; self.exit = {}
        for key, cfg_d in APP_NODES.items():
            node = cfg_d['node']
            self.running[key] = self.create_client(SetBool, f'{node}/set_running')
            self.init[key] = self.create_client(Empty, f'{node}/init_finish')
            self.enter[key] = self.create_client(Trigger, f'{node}/enter')
            self.exit[key] = self.create_client(Trigger, f'{node}/exit')

        cb = ReentrantCallbackGroup()
        self.create_service(SetInt64, '~/function', self.on_function, callback_group=cb)
        self.create_service(Trigger, '~/get_status', self.on_get_status, callback_group=cb)
        self.create_service(Trigger, '~/stop_large_model_apps', self.on_stop_all, callback_group=cb)

        self.all_ready = False
        self.ready_check_finished = False
        self.create_timer(1.0, self.wait_ready)
        self.create_timer(2.0, self.check_network_timer_cb)
        self.check_api_keys_on_startup()
        Heart(self, self.get_name() + '/heartbeat', 10, lambda _: self.stop_all())
        self.create_service(
            Trigger, '~/init_finish', self.get_node_state, callback_group=cb)

    def invoke(self, client, data=True):

        if client.wait_for_service(timeout_sec=0.5):
            if client.srv_type == SetBool:
                req = SetBool.Request(); req.data = data
                client.call_async(req)
            else:
                client.call_async(Trigger.Request())
        else:
            self.log.warn(f'[{client.srv_name}] unreachable', throttle_duration_sec=5.0)

    def invoke_sync(self, client, data=True, timeout_sec=1.0):

        if not client.wait_for_service(timeout_sec=0.5):
            self.log.warn(f'[{client.srv_name}] unreachable', throttle_duration_sec=5.0)
            return None
        if client.srv_type == SetBool:
            req = SetBool.Request(); req.data = data
        else:
            req = Trigger.Request()
        future = client.call_async(req)
        end_time = self.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
        while rclpy.ok() and not future.done():
            if self.get_clock().now().nanoseconds >= end_time:
                self.log.warn(f'[{client.srv_name}] timeout', throttle_duration_sec=5.0)
                return None
            time.sleep(0.01)
        return future.result() if future.done() else None

    def stop_key2_gameplays(self):

        for client in self.key2_exit_clients:
            if not client.wait_for_service(timeout_sec=0.05):
                continue
            response = self.invoke_sync(client, timeout_sec=0.8)
            if response is not None and not response.success:
                self.log.warn(
                    f'[{client.srv_name}] refused lm_app takeover: {response.message}')

    def set_wakeup(self, enable):
        # 无麦克风：忽略唤醒开关
        pass

    def play_start_audio(self):

        def play():
            try:
                from speech import speech
                speech.play_audio(start_audio_path)
            except Exception as e:
                self.log.error(f'[audio] failed to play startup audio: {e}')

        threading.Thread(target=play, daemon=True).start()

    def stop_all(self):

        threading.Thread(target=lambda: self.cmd_vel_pub.publish(Twist()), daemon=True).start()
        for k in APP_NODES:
            self.invoke(self.running[k], False)
            self.invoke_sync(self.exit[k])
        self.current_app = None
        self.set_wakeup(False)

    def key_patterns(self, lang):

        if lang == 'Chinese':
            return [('llm', r"aliyun_api_key\s*=\s*'([^']*)'"), ('vllm', r"stepfun_api_key\s*=\s*'([^']*)'")]
        return [('llm', r"\bllm_api_key\s*=\s*'([^']*)'"), ('vllm', r"\bvllm_api_key\s*=\s*'([^']*)'")]

    def read_config(self):

        if not self.config_cache:
            try:
                with open(_CONFIG_PATH, 'r') as f:
                    self.config_cache = f.read()
            except Exception:
                return None
        return self.config_cache

    def wait_ready(self):
        if self.all_ready:
            return
        self.all_ready = True
        for k in APP_NODES:
            if not self.running[k].wait_for_service(timeout_sec=0.0):
                self.all_ready = False
            if not self.app_init_status[k]:
                if self.init[k].wait_for_service(timeout_sec=0.0):
                    self.app_init_status[k] = True
                    self.log.info(f'[{k}] init_ok')
                else:
                    self.all_ready = False
        self.ready_check_finished = True
        if self.all_ready:
            self.log.info('[init] all_ready')
            self.stop_all()
            self.set_wakeup(False)

    def get_node_state(self, request, response):
        if not self.ready_check_finished:
            response.success = False
            response.message = 'checking'
            return response

        response.success = self.all_ready
        response.message = 'ready' if self.all_ready else 'some app services are not ready'
        return response

    def on_get_status(self, req, res):
        res.success = True
        res.message = f'current=[{self.current_app or "None"}]\n' + '\n'.join(
            f'  {k}: {"ACTIVE" if self.current_app == k else "idle"}({"ready" if v else "wait"})'
            for k, v in self.app_init_status.items())
        return res

    def on_stop_all(self, req, res):
        active_app = self.current_app
        if active_app:
            self.invoke(self.running[active_app], False)
            self.invoke_sync(self.exit[active_app])
        self.current_app = None
        self.set_wakeup(False)
        res.success = True; res.message = f'[{self.current_app or "None"}] stopped'
        self.log.info('[stop] app stopped')
        return res

    def on_function(self, req, res):
        target = APP_INDEX.get(req.data)
        if target is None:
            res.success = False; res.message = f'[{req.data}] unknown, avail={APP_INDEX}'
            self.log.error(res.message); return res
        if not self.app_init_status.get(target):
            res.success = False; res.message = f'[{target}] not ready'
            self.log.warn(res.message); return res

        old = self.current_app
        if old:
            self.invoke(self.running[old], False)
            self.invoke_sync(self.exit[old])
        else:
            self.stop_key2_gameplays()
        self.current_app = target

        self.play_start_audio()
        enter_response = self.invoke_sync(self.enter[target])
        if enter_response is None or not enter_response.success:
            self.current_app = None
            self.set_wakeup(False)
            res.success = False
            res.message = f'[{target}] enter failed'
            self.log.error(res.message)
            return res
        self.invoke(self.running[target], True)
        self.set_wakeup(True)

        res.success = True; res.message = f'[{old or "None"}] -> [{target}]'
        self.log.info(f'\033[1;32m{res.message}\033[0m')
        return res

    def check_network(self):
        return self.network_cache

    def check_network_timer_cb(self):
        self.network_cache = self.do_check_network()

    def do_check_network(self):

        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        url = 'www.baidu.com' if lang == 'Chinese' else 'www.google.com'
        success = 0
        for _ in range(5):
            try:
                r = subprocess.run(
                    ['curl', '-s', '--connect-timeout', '2', '--max-time', '3', url],
                    capture_output=True, timeout=5)
                if r.returncode == 0:
                    success += 1
                    if success >= 2:
                        return True
            except Exception:
                pass
        return False

    def check_api_keys_on_startup(self):
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        content = self.read_config()
        if not content:
            self.log.warn('[api_key] cannot read config'); return
        vals = {k: (m.group(1) if (m := re.search(p, content)) else 'None') for k, p in self.key_patterns(lang)}
        net = self.check_network()
        self.log.info(f'[api_key] {{"network":{json.dumps(net)},"language":{json.dumps(lang)},"llm_key":{json.dumps(vals["llm"])},"vllm_key":{json.dumps(vals["vllm"])}}}')

    def on_check_api_key(self, req, res):
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        content = self.read_config()
        if not content:
            res.success = False; res.language = lang; return res
        vals = {k: (m.group(1) if (m := re.search(p, content)) else 'None') for k, p in self.key_patterns(lang)}
        res.success = 'None' not in (vals['llm'], vals['vllm'])
        net = self.check_network()
        res.network = net
        res.language = lang; res.llm_key = vals['llm']; res.vllm_key = vals['vllm']

        def beep(repeat):
            msg = BuzzerState()
            msg.enable = True
            _bc = BuzzerControl()
            _bc.freq = 2000
            _bc.on_time = 0.1
            _bc.off_time = 0.1
            _bc.repeat = repeat
            msg.data = [_bc]
            self.buzzer_pub.publish(msg)
        threading.Thread(target=beep, args=(2 if net else 1,), daemon=True).start()
        return res

    @staticmethod
    def validate_key(api_key, base_url, model):

        try:
            client = OpenAI(api_key=api_key, base_url=base_url)
            client.chat.completions.create(
                model=model, messages=[{'role': 'user', 'content': 'hi'}], max_tokens=1, timeout=10
            )
            return True, True
        except Exception as e:
            err = str(e).lower()

            if any(kw in err for kw in ['401', '403', 'unauthorized', 'authentication', 'invalid api key', 'auth']):
                return False, True
            return False, False

    def on_set_api_key(self, req, res):
        lang = os.environ.get('ASR_LANGUAGE', 'Chinese')
        if lang == 'Chinese':
            all_pat = {
                'vllm': (r"(stepfun_api_key\s*=\s*)'[^']*'", req.vllm_key,
                         cfg.aliyun_base_url, cfg.aliyun_vllm_model),
                'llm':  (r"(aliyun_api_key\s*=\s*)'[^']*'",   req.llm_key,
                         cfg.aliyun_base_url, cfg.aliyun_llm_model),
            }
        else:
            all_pat = {
                'vllm': (r"(\bvllm_api_key\s*=\s*)'[^']*'", req.vllm_key,
                         cfg.vllm_base_url, cfg.vllm_model),
                'llm':  (r"(\bllm_api_key\s*=\s*)'[^']*'",    req.llm_key,
                         cfg.llm_base_url, cfg.llm_model),
            }

        entries = [(pat, val, burl, mdl, kid) for kid, (pat, val, burl, mdl) in all_pat.items() if val.strip()]
        if not entries:
            res.success = False
            res.message = 'No API key provided'
            return res

        failed = []
        for pat, val, burl, mdl, kid in entries:
            valid, net_ok = self.validate_key(val, burl, mdl)
            res.network = net_ok
            if not valid:
                failed.append(kid)
        if failed:
            res.success = False
            names = {'llm': 'Language model key', 'vllm': 'Vision model key'}
            parts = [names.get(k, k) for k in failed]
            res.message = f'{", ".join(parts)} validation failed, please check and try again'
            return res

        content = self.read_config()
        if content is None:
            res.success = False
            res.message = 'Cannot read config'
            return res
        try:
            for pat, val, *__ in entries:
                content = re.sub(pat, rf"\1'{val}'", content)
            with open(_CONFIG_PATH, 'w') as f:
                f.write(content)
            self.config_cache = content
        except Exception as e:
            res.success = False
            res.message = f'Write failed: {e}'
            self.log.error(res.message); return res

        importlib.reload(cfg)

        m = SetModel.Request()
        m.model, m.model_type, m.api_key, m.base_url = cfg.llm_model, 'llm', cfg.api_key, cfg.base_url
        self.agent_set_model.call_async(m)
        if self.current_app:
            self.invoke(self.running[self.current_app], True)

        updated = [{'llm': 'llm_api_key', 'vllm': 'vllm_api_key'}.get(k, k) for k, (_, v, *__) in all_pat.items() if v.strip()]
        res.success = True; res.network = True
        res.message = f'Keys written: {", ".join(updated)}'
        self.log.info(res.message)
        return res

    def destroy_node(self):
        self.current_app = None
        return super().destroy_node()

def main():
    rclpy.init()
    node = LargeModelAppController('lm_app')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
