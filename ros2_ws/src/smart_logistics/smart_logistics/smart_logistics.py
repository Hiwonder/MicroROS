import os
#!/usr/bin/env python3
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetString

U_TURN_WAIT_TICKS = 12

# 地图拓扑（车头朝向为离开站点并掉头后；start 出发朝北无需先掉头）:
#                 B
#                 |
#   A ----[T1]---+---[T2]---- C
#           |    |    |
#        drop1 start drop2
# T1: 左岔 A / 右岔中心 / 下岔 drop1
# T2: 右岔 C / 左岔中心 / 下岔 drop2
# 中心+: 上 B / 下 start / 左 T1 / 右 T2
# 字母为依次路口动作；路线耗尽后下一路口自动停车。
# start 出发多一个前导 C（驶离启动区横杠）。
ROUTES = {
    ('start', 'A'): 'CLC',      # 离场C → 中心L(西) → T1C(进A)
    ('start', 'B'): 'CC',       # 离场C → 中心C(北)
    ('start', 'C'): 'CRC',      # 离场C → 中心R(东) → T2C(进C)
    ('start', 'drop1'): 'CLL',  # 离场C → 中心L → T1L(南进放置1)
    ('start', 'drop2'): 'CRR',  # 离场C → 中心R → T2R(南进放置2)

    ('A', 'start'): 'CR',       # T1C(东) → 中心R(南)
    ('A', 'B'): 'CL',           # T1C → 中心L(北)
    ('A', 'C'): 'CCC',          # T1C → 中心C → T2C
    ('A', 'drop1'): 'R',        # T1R(南) — 朝东时下为右
    ('A', 'drop2'): 'CCR',      # T1C → 中心C → T2R

    ('B', 'start'): 'C',        # 中心C(南)
    ('B', 'A'): 'RC',           # 中心R(西) → T1C(进A)
    ('B', 'C'): 'LC',           # 中心L(东) → T2C(进C)
    ('B', 'drop1'): 'RL',       # 中心R → T1L(南)
    ('B', 'drop2'): 'LR',       # 中心L → T2R(南)

    ('C', 'start'): 'CL',       # T2C(西) → 中心L(南)
    ('C', 'A'): 'CCC',          # T2C → 中心C → T1C
    ('C', 'B'): 'CR',           # T2C → 中心R(北)
    ('C', 'drop1'): 'CCL',      # T2C → 中心C → T1L(南) — 朝西时下为左
    ('C', 'drop2'): 'L',        # T2L(南) — 朝西时下为左

    ('drop1', 'start'): 'RR',   # T1R(东) → 中心R(南)
    ('drop1', 'A'): 'L',        # T1L(西进A)
    ('drop1', 'B'): 'RL',       # T1R → 中心L(北)
    ('drop1', 'C'): 'RCC',      # T1R → 中心C → T2C

    ('drop2', 'start'): 'LL',   # T2L(西) → 中心L(南)
    ('drop2', 'A'): 'LCC',      # T2L → 中心C → T1C
    ('drop2', 'B'): 'LR',       # T2L → 中心R(北)
    ('drop2', 'C'): 'R',        # T2R(东进C)
}

class SmartLogistics(Node):
    def __init__(self):
        super().__init__('smart_logistics', namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.lf_cmd_cli = self.create_client(SetString, 'line_follow/cmd')
        self.lf_run_cli = self.create_client(SetBool, 'line_follow/set_running')
        self.lf_uturn_cli = self.create_client(Trigger, 'line_follow/u_turn')

        self.ctp_color_cli = self.create_client(SetString, 'color_track_pick/set_target_color')
        self.ctp_track_cli = self.create_client(Trigger, 'color_track_pick/start_track')
        self.ctp_place_cli = self.create_client(SetBool, 'color_track_pick/place')
        self.ctp_run_cli = self.create_client(SetBool, 'color_track_pick/set_running')

        self.crossroads_stop = False
        self.create_subscription(Bool, 'line_follow/crossroads_stop', self._on_crossroads_stop, 1)
        self.create_subscription(Bool, 'color_track_pick/picked', self._on_picked, 1)

        self.state = 'IDLE'
        self.current_location = 'start'
        self.task = {}
        self._retry = 0
        self._pick_pending = False
        self._place_pending = False
        self.holding_object = False
        self.last_action = ''
        self.last_error = ''

        self.create_service(SetString, '~/execute', self.execute_callback)
        self.create_service(SetString, '~/pick', self.pick_callback)
        self.create_service(Trigger, '~/place', self.place_callback)
        self.create_service(Trigger, '~/get_location', self.get_location_callback)
        self.create_service(Trigger, '~/reset_location', self.reset_location_callback)
        self.create_service(Trigger, '~/get_status', self.get_status_callback)
        self.create_timer(0.5, self._tick)

        self._warm_start_timer = self.create_timer(1.5, self._warm_start_ctp)
        self.get_logger().info('\033[1;32mSmart logistics ready\033[0m')

    def _on_crossroads_stop(self, msg):
        if msg.data:
            self.crossroads_stop = True

    def _on_picked(self, msg):
        self.holding_object = msg.data
        if msg.data:
            if self._pick_pending:
                self._pick_pending = False
                self.last_action = 'pick_done'
                self.get_logger().info('\033[1;35mPick complete\033[0m')
        elif self._place_pending:
            self._place_pending = False
            self.last_action = 'place_done'
            self.get_logger().info('\033[1;35mPlace complete\033[0m')

    def execute_callback(self, req, resp):
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        if self._pick_pending or self._place_pending:
            resp.success = False
            resp.message = 'busy: manipulation task pending'
            return resp

        parts = [p.strip() for p in req.data.split(',')]
        locs = [p for p in parts if p in ('A', 'B', 'C', 'drop1', 'drop2', 'start')]
        if len(locs) != 1:
            resp.success = False
            resp.message = 'format: <loc> with optional U'
            return resp

        loc = locs[0]
        if loc != self.current_location and (self.current_location, loc) not in ROUTES:
            resp.success = False
            resp.message = f'no route: {self.current_location} -> {loc}'
            self.last_error = resp.message
            return resp

        self.task = {
            'from': self.current_location,
            'to': loc,
            'u_before': parts[0] == 'U',
            'u_after': parts[-1] == 'U' and len(parts) > 1,
        }
        self.crossroads_stop = False
        self._retry = 0
        self.last_action = f'move:{self.current_location}->{loc}'
        self.last_error = ''

        if self.task['u_before']:
            self.state = 'PRE_U_TURN'
        else:
            self.state = 'MOVING'

        resp.success = True
        resp.message = f'{self.current_location} → {loc}'
        self.get_logger().info(f'\033[1;36mTask: {resp.message}\033[0m')
        return resp

    def pick_callback(self, req, resp):
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        if self._pick_pending or self._place_pending:
            resp.success = False
            resp.message = 'busy: manipulation task pending'
            return resp

        color_name = req.data.strip().lower()
        if not self.ctp_color_cli.wait_for_service(timeout_sec=2.0):
            resp.success = False
            resp.message = 'CTP unavailable'
            self.last_error = resp.message
            return resp
        future = self.ctp_color_cli.call_async(SetString.Request(data=color_name))
        future.add_done_callback(self._pick_response_callback)
        self._pick_pending = True
        self.last_action = f'pick:{color_name}'
        self.last_error = ''
        resp.success = True
        resp.message = f'picking {color_name}'
        self.get_logger().info(f'\033[1;36mPick: {color_name}\033[0m')
        return resp

    def place_callback(self, req, resp):
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        if self._pick_pending or self._place_pending:
            resp.success = False
            resp.message = 'busy: manipulation task pending'
            return resp
        if not self.holding_object:
            resp.success = False
            resp.message = 'not holding object'
            return resp

        if not self.ctp_place_cli.wait_for_service(timeout_sec=2.0):
            resp.success = False
            resp.message = 'CTP unavailable'
            self.last_error = resp.message
            return resp
        future = self.ctp_place_cli.call_async(SetBool.Request(data=True))
        future.add_done_callback(self._place_response_callback)
        self._place_pending = True
        self.last_action = 'place'
        self.last_error = ''
        resp.success = True
        resp.message = 'placing'
        self.get_logger().info('\033[1;36mPlace\033[0m')
        return resp

    def get_location_callback(self, req, resp):
        resp.success = True
        resp.message = self.current_location
        self.get_logger().info(f'\033[1;36mLocation: {self.current_location}\033[0m')
        return resp

    def reset_location_callback(self, req, resp):
        prev = self.current_location
        if self.state != 'IDLE':
            self._set_lf_running(False)
            self.state = 'IDLE'
            self.task = {}
            self._retry = 0
            self.crossroads_stop = False
        self.current_location = 'start'
        self.last_action = f'reset_location:{prev}->start'
        self.last_error = ''
        resp.success = True
        resp.message = f'{prev} → start'
        self.get_logger().info(
            f'\033[1;36mLocation reset: {resp.message}\033[0m')
        return resp

    def get_status_callback(self, req, resp):
        status = {
            'state': self.state,
            'current_location': self.current_location,
            'moving': self.state in ('PRE_U_TURN', 'MOVING', 'POST_U_TURN'),
            'pick_pending': self._pick_pending,
            'place_pending': self._place_pending,
            'holding_object': self.holding_object,
            'last_action': self.last_action,
            'last_error': self.last_error,
        }
        resp.success = True
        resp.message = json.dumps(status, ensure_ascii=False)
        return resp

    def _pick_response_callback(self, future):
        try:
            result = future.result()
        except Exception as e:
            self._pick_pending = False
            self.last_error = f'pick service error: {e}'
            self.get_logger().error(self.last_error)
            return
        if not result.success:
            self._pick_pending = False
            self.last_error = result.message
            self.get_logger().error(f'Pick rejected: {result.message}')

    def _place_response_callback(self, future):
        try:
            result = future.result()
        except Exception as e:
            self._place_pending = False
            self.last_error = f'place service error: {e}'
            self.get_logger().error(self.last_error)
            return
        if not result.success:
            self._place_pending = False
            self.last_error = result.message
            self.get_logger().error(f'Place rejected: {result.message}')

    def _send_route(self, from_loc, to_loc):
        route = ROUTES.get((from_loc, to_loc), '')
        if from_loc == to_loc:
            return True
        if not route:
            self.get_logger().warn(f'\033[1;31mNo route: {from_loc}->{to_loc}\033[0m')
            return False
        if not self.lf_cmd_cli.wait_for_service(timeout_sec=1.0):
            return False
        req = SetString.Request()
        req.data = route
        self.lf_cmd_cli.call_async(req)
        self.get_logger().info(f'Route {from_loc}->{to_loc}: "{route}"')
        return True

    def _set_lf_running(self, enable):
        if not self.lf_run_cli.wait_for_service(timeout_sec=1.0):
            return False
        req = SetBool.Request()
        req.data = enable
        self.lf_run_cli.call_async(req)
        return True

    def _warm_start_ctp(self):
        self._warm_start_timer.cancel()
        if not self.ctp_run_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('\033[1;31mCTP warm-start failed\033[0m')
            return
        req = SetBool.Request()
        req.data = True
        self.ctp_run_cli.call_async(req)
        self.get_logger().info('\033[1;36mCTP warm-started\033[0m')

    def _u_turn(self):
        if not self.lf_uturn_cli.wait_for_service(timeout_sec=1.0):
            return
        self.lf_uturn_cli.call_async(Trigger.Request())

    def _tick(self):
        if self.state == 'PRE_U_TURN':
            if self._retry == 0:
                self._u_turn()
            self._retry += 1
            if self._retry > U_TURN_WAIT_TICKS:
                self.state = 'MOVING'
                self._retry = 0

        elif self.state == 'MOVING':
            if self._retry == 0:
                if self.task['from'] == self.task['to']:
                    self.current_location = self.task['to']
                    self.state = 'POST_U_TURN' if self.task.get('u_after') else 'IDLE'
                    return
                if not self._send_route(self.task['from'], self.task['to']):
                    self.state = 'IDLE'
                    return
                if not self._set_lf_running(True):
                    self.state = 'IDLE'
                    return
            self._retry += 1
            if self.crossroads_stop:
                self.crossroads_stop = False
                self._set_lf_running(False)
                self.current_location = self.task['to']
                self.last_action = f'arrived:{self.current_location}'
                self.get_logger().info(f'\033[1;33mArrived at {self.task["to"]}\033[0m')
                self._retry = 0
                if self.task.get('u_after'):
                    self.state = 'POST_U_TURN'
                else:
                    self.get_logger().info('\033[1;32mDone\033[0m')
                    self.state = 'IDLE'

        elif self.state == 'POST_U_TURN':
            if self._retry == 0:
                self._u_turn()
            self._retry += 1
            if self._retry > U_TURN_WAIT_TICKS:
                self.get_logger().info('\033[1;32mDone\033[0m')
                self.state = 'IDLE'
                self._retry = 0

def main():
    rclpy.init()
    node = SmartLogistics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
