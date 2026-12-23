import os
import math
import threading
import time
from enum import Enum
from types import SimpleNamespace

import numpy as np
import rclpy
import sdk.common as common
from geometry_msgs.msg import PoseStamped, Twist
from interfaces.srv import SetString
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray

# map 坐标：x, y, roll, pitch, yaw（角度）；服务 call true 时用这些点
# 实测：常提前停在 ~0.39；放点 -1.5/-135° 易在 y≈-1.1 空转
PICK_POSE = {'x': 0.6, 'y': -0.9, 'roll': 0.0, 'pitch': 0.0, 'yaw': -5.0}
PLACE_POSE = {'x': 0.15, 'y': -1.45, 'roll': 0.0, 'pitch': 0.0, 'yaw': -135.0}

_STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)

class JobType(Enum):
    PICK = 'pick'
    PLACE = 'place'

class NavigationTransport(Node):
    def __init__(self):
        super().__init__('navigation_transport', namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('nav_goal', 'nav_goal')
        self.declare_parameter('target_color', 'red')
        self.declare_parameter('pick_timeout', 45.0)
        self.declare_parameter('place_timeout', 15.0)
        self.declare_parameter('pick_node_name', 'automatic_pick')
        self.declare_parameter('default_nav_goal_job', 'auto')
        # After Nav2 reports success, wait until chassis is truly still
        self.declare_parameter('settle_delay', 0.6)
        self.declare_parameter('stop_stable_time', 0.5)
        self.declare_parameter('stop_timeout', 4.0)
        self.declare_parameter('stop_lin_thresh', 0.03)
        self.declare_parameter('stop_ang_thresh', 0.08)

        self.map_frame = self.get_parameter('map_frame').value
        self.nav_goal = self.get_parameter('nav_goal').value
        self.target_color = self.get_parameter('target_color').value
        self.pick_timeout = float(self.get_parameter('pick_timeout').value)
        self.place_timeout = float(self.get_parameter('place_timeout').value)
        self.pick_node_name = str(self.get_parameter('pick_node_name').value).strip().strip('/')
        self.pick_node_prefix = self.pick_node_name
        self.default_nav_goal_job = str(self.get_parameter('default_nav_goal_job').value).strip().lower()
        self.settle_delay = float(self.get_parameter('settle_delay').value)
        self.stop_stable_time = float(self.get_parameter('stop_stable_time').value)
        self.stop_timeout = float(self.get_parameter('stop_timeout').value)
        self.stop_lin_thresh = float(self.get_parameter('stop_lin_thresh').value)
        self.stop_ang_thresh = float(self.get_parameter('stop_ang_thresh').value)

        self.pick_pose = SimpleNamespace(**PICK_POSE)
        self.place_pose = SimpleNamespace(**PLACE_POSE)

        self.navigator = BasicNavigator(namespace=self.get_namespace())
        timer_cb_group = ReentrantCallbackGroup()

        self.nav_pub = self.create_publisher(PoseStamped, self.nav_goal, 1)
        self.mark_pub = self.create_publisher(MarkerArray, 'path_point', 1)
        self.reach_pub = self.create_publisher(Bool, '~/reach_goal', 1)
        self.cmd_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)

        self._odom_vx = 0.0
        self._odom_wz = 0.0
        self.create_subscription(Odometry, 'odom', self._odom_callback, 10)

        # RViz 2D Goal Pose → /nav_goal；也听 /goal_pose 方便手动发点
        # depth 加大，减轻 ros2 topic pub --once 发现未完成就丢消息的问题
        goal_topics = {self.nav_goal, 'goal_pose'}
        for topic in goal_topics:
            self.create_subscription(
                PoseStamped, topic, self.goal_callback, 10,
                callback_group=timer_cb_group)

        self.create_subscription(
            Bool, f'{self.pick_node_prefix}/picked', self.picked_callback, _STATE_QOS)
        self.create_subscription(
            String, f'{self.pick_node_prefix}/state_topic', self.state_callback, _STATE_QOS)

        self.create_service(SetBool, '~/pick', self.pick_callback, callback_group=timer_cb_group)
        self.create_service(SetBool, '~/place', self.place_callback, callback_group=timer_cb_group)
        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)

        self.ctp_init_cli = self.create_client(
            Trigger, f'{self.pick_node_prefix}/init_finish', callback_group=timer_cb_group)
        self.ctp_run_cli = self.create_client(
            SetBool, f'{self.pick_node_prefix}/set_running', callback_group=timer_cb_group)
        self.ctp_color_cli = self.create_client(
            SetString, f'{self.pick_node_prefix}/set_target_color', callback_group=timer_cb_group)
        self.ctp_place_cli = self.create_client(
            SetBool, f'{self.pick_node_prefix}/place', callback_group=timer_cb_group)

        self.current_job = None
        self.ctp_picked = False
        self.ctp_state = 'IDLE'
        self._goal_busy = False
        self._abort_job = False

        self.get_logger().info('waiting for Nav2...')
        self.navigator.waitUntilNav2Active()
        self.get_logger().info(
            '\033[1;32mNavigation transport ready '
            f'(rviz goals on {sorted(goal_topics)}; '
            f'auto job by claw state)\033[0m')

    def init_finish_callback(self, request, response):
        response.success = True
        return response

    def picked_callback(self, msg):
        if self.ctp_picked != msg.data:
            self.get_logger().info(
                f'claw picked={msg.data} (state={self.ctp_state})')
        self.ctp_picked = msg.data

    def state_callback(self, msg):
        if self.ctp_state != msg.data:
            self.get_logger().info(
                f'claw state={msg.data} (picked={self.ctp_picked})')
        self.ctp_state = msg.data
        if msg.data == 'HOLDING':
            self.ctp_picked = True

    def _is_holding(self):
        return bool(self.ctp_picked or self.ctp_state == 'HOLDING')

    def pick_callback(self, request, response):
        if not request.data:
            response.success = False
            response.message = 'data must be true'
            return response
        if self.current_job is not None or self._goal_busy:
            response.success = False
            response.message = f'busy: {self.current_job.value if self.current_job else "navigating"}'
            return response
        self.get_logger().info(
            f'navigation pick requested → '
            f'({self.pick_pose.x:.3f}, {self.pick_pose.y:.3f}, yaw={self.pick_pose.yaw})')
        # 不要只靠自发自收 /nav_goal：同节点订阅经常丢，导致到位后不夹取
        goal = self._pose_from_data(self.pick_pose)
        self._publish_pose(self.pick_pose, clear_markers=True)
        self.current_job = JobType.PICK
        self._spawn_job(JobType.PICK, goal, source='service pick')
        response.success = True
        response.message = 'navigation pick'
        return response

    def place_callback(self, request, response):
        if not request.data:
            response.success = False
            response.message = 'data must be true'
            return response
        # 夹取任务还占着（含等 picked 超时）：已夹住或用户要放 → 打断后改 place
        if self.current_job == JobType.PICK or (
                self._goal_busy and self.current_job == JobType.PICK):
            self.get_logger().warn(
                'place requested while busy pick — aborting pick job '
                f'(holding={self._is_holding()}, state={self.ctp_state})')
            self._abort_job = True
            try:
                self.navigator.cancelTask()
            except Exception:
                pass
            t0 = time.time()
            while rclpy.ok() and self._goal_busy and (time.time() - t0) < 5.0:
                time.sleep(0.05)
        if self.current_job is not None or self._goal_busy:
            response.success = False
            response.message = f'busy: {self.current_job.value if self.current_job else "navigating"}'
            return response
        self.get_logger().info(
            f'navigation place requested → '
            f'({self.place_pose.x:.3f}, {self.place_pose.y:.3f}, yaw={self.place_pose.yaw})')
        self._abort_job = False
        goal = self._pose_from_data(self.place_pose)
        self._publish_pose(self.place_pose, clear_markers=False)
        self.current_job = JobType.PLACE
        self._spawn_job(JobType.PLACE, goal, source='service place')
        response.success = True
        response.message = 'navigation place'
        return response

    def _normalize_goal(self, msg):
        """补全 frame / stamp，避免 stamp=0 导致 TF/Nav2 直接失败。"""
        goal = PoseStamped()
        goal.header.frame_id = msg.header.frame_id or self.map_frame
        if (msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0):
            goal.header.stamp = self.get_clock().now().to_msg()
        else:
            goal.header.stamp = msg.header.stamp
        goal.pose = msg.pose
        return goal

    def _pose_from_data(self, data):
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(data.x)
        pose.pose.position.y = float(data.y)
        pose.pose.orientation = common.rpy2qua(
            math.radians(data.roll), math.radians(data.pitch), math.radians(data.yaw))
        return pose

    def _spawn_job(self, job, goal, source=''):
        """后台跑导航+夹取/放置，避免堵住 executor（否则 set_running 服务回不来）。"""
        if self._goal_busy:
            self.get_logger().warn(f'{source}: already busy, skip')
            return
        threading.Thread(
            target=self._execute_job,
            args=(job, goal, source),
            daemon=True,
            name=f'nav_job_{job.value}',
        ).start()

    def _execute_job(self, job, goal, source=''):
        self._goal_busy = True
        self._abort_job = False
        self.current_job = job
        try:
            self.get_logger().info(
                f'start navigation: {job.value} ({source}) '
                f'x={goal.pose.position.x:.3f} y={goal.pose.position.y:.3f} '
                f'frame={goal.header.frame_id}')
            self.navigator.goToPose(goal)
            result = self._wait_navigation_result()

            reached = Bool()
            reached.data = result == TaskResult.SUCCEEDED
            self.reach_pub.publish(reached)

            if self._abort_job:
                self.get_logger().warn(f'{job.value} aborted')
            elif result == TaskResult.SUCCEEDED:
                self.get_logger().info('Goal succeeded — start claw sequence')
                self._wait_until_stopped()
                if self._abort_job:
                    self.get_logger().warn(f'{job.value} aborted after nav')
                elif job == JobType.PICK:
                    self._run_pick_sequence()
                else:
                    self._run_place_sequence()
            elif result == TaskResult.CANCELED:
                self.get_logger().warn('Goal was canceled — skip claw')
            elif result == TaskResult.FAILED:
                self.get_logger().warn('Goal failed — skip claw')
            else:
                self.get_logger().warn(
                    f'Goal invalid status={result} — skip claw')
        except Exception as exc:
            self.get_logger().error(f'job {job.value} crashed: {exc}')
        finally:
            if self.current_job == job:
                self.current_job = None
            self._goal_busy = False
            self._abort_job = False

    def goal_callback(self, msg):
        if self._goal_busy:
            self.get_logger().warn('nav goal ignored: already navigating')
            return

        goal = self._normalize_goal(msg)
        job = self.current_job
        if job is None:
            job = self._job_from_claw()
            if job is None:
                self.get_logger().warn(
                    'nav goal ignored: no pick/place job selected '
                    '(call ~/pick or ~/place, or set default_nav_goal_job:=auto)')
                return
            self.get_logger().info(
                f'rviz/goal → {job.value} '
                f'(holding={self._is_holding()}, picked={self.ctp_picked}, '
                f'state={self.ctp_state})')
        else:
            # 服务已直接 _spawn_job；忽略自发自收的重复目标
            self.get_logger().info(
                f'ignore topic goal while service job={job.value} already queued/running')
            return

        self._spawn_job(job, goal, source='rviz/topic')

    def _job_from_claw(self):
        """RViz 打点：按爪子是否夹着判定 pick / place。"""
        mode = self.default_nav_goal_job
        if mode in ('', 'none', 'off', 'false', 'disabled'):
            return None
        if mode in ('place', 'put', 'drop'):
            return JobType.PLACE
        if mode in ('pick', 'pickup'):
            return JobType.PICK
        if mode in ('auto', 'transport', 'alternate'):
            return JobType.PLACE if self._is_holding() else JobType.PICK
        self.get_logger().warn(f'unknown default_nav_goal_job: {mode}, use none')
        return None

    def _publish_pose(self, data, clear_markers=False):
        if clear_markers:
            marker_array = MarkerArray()
            marker = Marker()
            marker.header.frame_id = self.map_frame
            marker.action = Marker.DELETEALL
            marker_array.markers.append(marker)
            self.mark_pub.publish(marker_array)

        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.navigator.get_clock().now().to_msg()
        pose.pose.position.x = data.x
        pose.pose.position.y = data.y
        pose.pose.orientation = common.rpy2qua(
            math.radians(data.roll), math.radians(data.pitch), math.radians(data.yaw))
        self._publish_marker(pose.pose.position)
        self.nav_pub.publish(pose)

    def _publish_marker(self, position):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.MESH_RESOURCE
        marker.mesh_resource = 'package://example/resource/flag.dae'
        marker.action = Marker.ADD
        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.1
        color = list(np.random.choice(range(256), size=3) / 255.0)
        marker.color.a = 1.0
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.pose.position = position
        marker_array.markers.append(marker)
        self.mark_pub.publish(marker_array)

    def _wait_navigation_result(self):
        while rclpy.ok():
            if self._abort_job:
                try:
                    self.navigator.cancelTask()
                except Exception:
                    pass
                return TaskResult.CANCELED
            if self.navigator.isTaskComplete():
                break
            feedback = self.navigator.getFeedback()
            if feedback:
                eta = Duration.from_msg(feedback.estimated_time_remaining)
                if eta.nanoseconds / 1e9 > 600.0:
                    self.get_logger().info(
                        f'Estimated time of arrival: '
                        f'{feedback.navigation_time.sec}.'
                        f'{feedback.navigation_time.nanosec}')
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                    self.get_logger().warn('navigation timeout, canceling task')
                    self.navigator.cancelTask()
            time.sleep(0.1)
        return self.navigator.getResult()

    def _odom_callback(self, msg):
        self._odom_vx = float(msg.twist.twist.linear.x)
        self._odom_wz = float(msg.twist.twist.angular.z)

    def _wait_until_stopped(self):
        """Nav2 success ≠ chassis still; wait settle + sustained near-zero twist."""
        self.get_logger().info(
            f'waiting for stop (settle {self.settle_delay:.1f}s, '
            f'stable {self.stop_stable_time:.1f}s)')
        if self.settle_delay > 0:
            time.sleep(self.settle_delay)
        zero = Twist()
        for _ in range(3):
            self.cmd_pub.publish(zero)
            time.sleep(0.05)
        t0 = time.time()
        stable_t0 = None
        while rclpy.ok() and (time.time() - t0) < max(self.stop_timeout, 0.5):
            if (abs(self._odom_vx) < self.stop_lin_thresh and
                    abs(self._odom_wz) < self.stop_ang_thresh):
                if stable_t0 is None:
                    stable_t0 = time.time()
                elif (time.time() - stable_t0) >= self.stop_stable_time:
                    self.get_logger().info(
                        f'\033[1;32mChassis stopped (vx={self._odom_vx:.3f}, '
                        f'wz={self._odom_wz:.3f})\033[0m')
                    return
            else:
                stable_t0 = None
            self.cmd_pub.publish(zero)
            time.sleep(0.05)
        self.get_logger().warn(
            f'stop wait timeout — continue anyway (vx={self._odom_vx:.3f}, '
            f'wz={self._odom_wz:.3f})')

    def _run_pick_sequence(self):
        self.get_logger().info(
            f'pick sequence: color={self.target_color}, '
            f'timeout={self.pick_timeout:.0f}s')
        self._call_service(self.ctp_init_cli, Trigger.Request(), self.pick_node_name)
        ok_run = self._set_running(True)
        ok_color = self._set_target_color(self.target_color)
        self.get_logger().info(
            f'pick sequence armed: set_running={ok_run}, set_color={ok_color}, '
            f'claw_state={self.ctp_state}')
        if not (ok_run or ok_color):
            self.get_logger().error(
                'failed to start automatic_pick (set_running/set_target_color)')
            return
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < self.pick_timeout:
            if self._abort_job:
                self.get_logger().warn('pick sequence aborted')
                self._set_running(False)
                return
            if self.ctp_picked or self.ctp_state == 'HOLDING':
                self.get_logger().info('pick done')
                self._set_running(False)
                return
            time.sleep(0.1)
        self.get_logger().warn(
            f'pick timeout (state={self.ctp_state}, picked={self.ctp_picked})')
        self._set_running(False)

    def _run_place_sequence(self):
        if not self._is_holding():
            self.get_logger().warn(
                f'{self.pick_node_name} is not holding an object (picked='
                f'{self.ctp_picked}, state={self.ctp_state})')
        self._place()
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < self.place_timeout:
            if self.ctp_state == 'IDLE' and not self.ctp_picked:
                self.get_logger().info('place done')
                self._set_running(False)
                return
            time.sleep(0.1)
        self._set_running(False)

    def _wait_service(self, client, name):
        if not client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(f'{name} service not available')
            return False
        return True

    def _call_service(self, client, request, name, timeout=5.0):
        if not self._wait_service(client, name):
            return None
        fut = client.call_async(request)
        t0 = time.time()
        while rclpy.ok() and not fut.done() and (time.time() - t0) < timeout:
            time.sleep(0.05)
        if not fut.done():
            self.get_logger().warn(f'{name} service call timeout')
            return None
        return fut.result()

    def _set_running(self, enable):
        req = SetBool.Request()
        req.data = bool(enable)
        res = self._call_service(self.ctp_run_cli, req, self.pick_node_name)
        return bool(res and res.success)

    def _set_target_color(self, color):
        req = SetString.Request()
        req.data = color
        res = self._call_service(self.ctp_color_cli, req, self.pick_node_name)
        if not (res and res.success):
            self.get_logger().warn(f'set_target_color failed: {color}')
            return False
        self.get_logger().info(f'target color → {color}')
        return True

    def _place(self):
        req = SetBool.Request()
        req.data = True
        res = self._call_service(self.ctp_place_cli, req, self.pick_node_name)
        if not (res and res.success):
            self.get_logger().warn('place service failed')
            return False
        self.get_logger().info('place requested')
        return True

def main():
    rclpy.init()
    node = NavigationTransport()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
