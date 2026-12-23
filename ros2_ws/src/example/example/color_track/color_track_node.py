import os
import time
import rclpy
import signal
import threading
import sdk.pid as pid
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from interfaces.msg import ColorsInfo, ColorDetect
from rclpy.callback_groups import ReentrantCallbackGroup
from interfaces.srv import SetColorDetectParam, SetString

def _qvga():
    try:
        width = int(os.environ.get('MICROROS_CAMERA_WIDTH', '640'))
        height = int(os.environ.get('MICROROS_CAMERA_HEIGHT', '480'))
    except ValueError:
        return False
    return width == 320 and height == 240


TARGET_RADIUS = 30 if _qvga() else 60
MAX_LINEAR_X = 0.12
MAX_ANGULAR_Z = 0.5


class ColorTrackNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.center = None
        self.running = True
        self.start = False
        self.name = name

        # 图像水平偏差 → 角速度；半径偏差 → 线速度
        self.pid_yaw = pid.PID(0.004, 0.0, 0.0001)
        self.pid_dist = pid.PID(0.002, 0.0, 0.00005)

        signal.signal(signal.SIGINT, self.shutdown)

        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.create_subscription(ColorsInfo, 'color_detect/color_info', self.get_color_callback, 1)

        timer_cb_group = ReentrantCallbackGroup()
        self.create_service(Trigger, '~/start', self.start_srv_callback)
        self.create_service(Trigger, '~/stop', self.stop_srv_callback, callback_group=timer_cb_group)
        self.create_service(SetString, '~/set_color', self.set_color_srv_callback, callback_group=timer_cb_group)
        self.set_color_client = self.create_client(SetColorDetectParam, 'color_detect/set_param', callback_group=timer_cb_group)
        self.set_color_client.wait_for_service()

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def init_process(self):
        self.timer.cancel()
        self.init_action()
        if self.get_parameter('start').value:
            self.start_srv_callback(Trigger.Request(), Trigger.Response())
            request = SetString.Request()
            request.data = 'red'
            self.set_color_srv_callback(request, SetString.Response())

        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.running = False

    def init_action(self):
        self.mecanum_pub.publish(Twist())
        time.sleep(0.5)

    def stop_chassis(self):
        self.mecanum_pub.publish(Twist())
        self.pid_yaw.clear()
        self.pid_dist.clear()

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def set_color_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_color")
        msg = SetColorDetectParam.Request()
        msg_red = ColorDetect()
        msg_red.color_name = request.data
        msg_red.detect_type = 'circle'
        msg.data = [msg_red]
        res = self.send_request(self.set_color_client, msg)
        if res.success:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'start_track_%s' % msg_red.color_name)
        else:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'track_fail')
        response.success = True
        response.message = "Target color set successfully"
        return response

    def start_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start color track")
        self.start = True
        response.success = True
        response.message = "Start succeeded"
        return response

    def stop_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "stop color track")
        self.start = False
        self.stop_chassis()
        response.success = True
        response.message = "Stop succeeded"
        return response

    def get_color_callback(self, msg):
        if msg.data != []:
            if msg.data[0].radius > 10:
                self.center = msg.data[0]
            else:
                self.center = None
        else:
            self.center = None

    def track_chassis(self, color):
        mid_x = color.width / 2.0
        x = color.x
        if abs(x - mid_x) < 15:
            x = mid_x

        # 目标在右侧 → 误差为负 → 右转（angular.z < 0）
        self.pid_yaw.SetPoint = mid_x
        self.pid_yaw.update(x)
        angular_z = max(-MAX_ANGULAR_Z, min(MAX_ANGULAR_Z, self.pid_yaw.output))

        # 半径偏小（远）→ 误差为正 → 前进；偏大（近）→ 后退
        self.pid_dist.SetPoint = float(TARGET_RADIUS)
        self.pid_dist.update(float(color.radius))
        linear_x = max(-MAX_LINEAR_X, min(MAX_LINEAR_X, self.pid_dist.output))

        # 未对准时先少前进，避免冲偏
        if abs(x - mid_x) > color.width * 0.15:
            linear_x *= 0.3

        if abs(linear_x) < 0.02:
            linear_x = 0.0
        if abs(angular_z) < 0.05:
            angular_z = 0.0

        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.mecanum_pub.publish(twist)

    def main(self):
        while self.running:
            if self.center is not None and self.start:
                t1 = time.time()
                self.track_chassis(self.center)
                t2 = time.time()
                t = t2 - t1
                if t < 0.02:
                    time.sleep(0.02 - t)
            else:
                if self.start:
                    self.stop_chassis()
                time.sleep(0.01)

        self.stop_chassis()
        self.init_action()
        rclpy.shutdown()


def main():
    node = ColorTrackNode('color_track')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()


if __name__ == "__main__":
    main()
