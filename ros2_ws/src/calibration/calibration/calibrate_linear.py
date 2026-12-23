import os
import time
import signal
import threading

import rclpy
from rclpy.node import Node
from tf2_ros.buffer import Buffer
from math import copysign, sqrt, pow
from geometry_msgs.msg import Twist, Point
from tf2_ros.transform_listener import TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

class CalibrateLinear(Node):
    def __init__(self, name):
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        signal.signal(signal.SIGINT, self.shutdown)

        self.declare_parameter('test_distance', 1.0)
        self.declare_parameter('speed', 0.2)
        self.declare_parameter('tolerance', 0.03)
        self.declare_parameter('odom_linear_scale_correction', 1.0)
        self.declare_parameter('start_test', False)
        self.update_param()

        self.odom_frame = self.get_namespace().strip('/') + '/odom' if self.get_namespace().strip('/') else 'odom'
        self.base_frame = self.get_namespace().strip('/') + '/base_footprint' if self.get_namespace().strip('/') else 'base_footprint'
        self.cmd_vel = self.create_publisher(Twist, 'controller/cmd_vel', 1)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.position = Point()
        self.x_start = self.position.x
        self.y_start = self.position.y

        threading.Thread(target=self.main, daemon=True).start()
        self.get_logger().info('Bring up rqt_reconfigure to control the test')

    def update_param(self):
        self.start_test = self.get_parameter('start_test').value
        self.test_distance = self.get_parameter('test_distance').value
        self.speed = self.get_parameter('speed').value
        self.tolerance = self.get_parameter('tolerance').value
        self.odom_linear_scale_correction = self.get_parameter(
            'odom_linear_scale_correction').value

    def main(self):
        while rclpy.ok():
            self.update_param()
            move_cmd = Twist()
            if self.start_test:
                self.position = self.get_position()
                if self.position is None:
                    time.sleep(0.05)
                    continue

                original_distance = sqrt(
                    pow((self.position.transform.translation.x - self.x_start), 2) +
                    pow((self.position.transform.translation.y - self.y_start), 2))
                calib_distance = original_distance * self.odom_linear_scale_correction
                error = calib_distance - self.test_distance

                if not self.start_test or abs(error) < self.tolerance:
                    self.start_test = rclpy.parameter.Parameter(
                        'start_test', rclpy.Parameter.Type.BOOL, False)
                    self.set_parameters([self.start_test])
                    self.get_logger().info('finish')
                else:
                    move_cmd.linear.x = copysign(self.speed, -1 * error)
            else:
                self.position = self.get_position()
                if self.position is not None:
                    self.x_start = self.position.transform.translation.x
                    self.y_start = self.position.transform.translation.y

            self.cmd_vel.publish(move_cmd)
            time.sleep(0.05)

    def get_position(self):
        try:
            return self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1))
        except (LookupException, ConnectivityException, ExtrapolationException):
            self.get_logger().info('TF Exception')
            return None

    def shutdown(self, signum, frame):
        self.get_logger().info('Stopping the robot...')
        self.start_test = False
        self.cmd_vel.publish(Twist())
        rclpy.shutdown()

def main():
    rclpy.init()
    node = CalibrateLinear('calibrate_linear')
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
