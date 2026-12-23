import os
import signal
import threading
import time
from math import atan2, copysign, degrees

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


def yaw_from_quat(quat):
    """Return yaw in radians, range (-pi, pi]."""
    x, y, z, w = quat.x, quat.y, quat.z, quat.w
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle_deg(angle_deg):
    """Wrap degrees to (-180, 180]."""
    res = angle_deg
    while res > 180.0:
        res -= 360.0
    while res <= -180.0:
        res += 360.0
    return res


class CalibrateAngular(Node):
    def __init__(self, name):
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        signal.signal(signal.SIGINT, self.shutdown)

        self.declare_parameter('test_angle', 360.0)
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('tolerance', 1.5)
        self.declare_parameter('odom_angular_scale_correction', 1.0)
        self.declare_parameter('start_test', False)
        self.update_param()

        self.odom_frame = self.get_namespace().strip('/') + '/odom' if self.get_namespace().strip('/') else 'odom'
        self.base_frame = self.get_namespace().strip('/') + '/base_footprint' if self.get_namespace().strip('/') else 'base_footprint'
        self.cmd_vel = self.create_publisher(Twist, 'controller/cmd_vel', 1)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.last_angle = None
        self.reverse = 1
        self.calib_angle = 0.0
        self._was_running = False

        threading.Thread(target=self.main, daemon=True).start()
        self.get_logger().info('Bring up rqt_reconfigure to control the test')

    def update_param(self):
        self.start_test = bool(self.get_parameter('start_test').value)
        self.test_angle = float(self.get_parameter('test_angle').value)
        self.speed = float(self.get_parameter('speed').value)
        self.tolerance = float(self.get_parameter('tolerance').value)
        self.odom_angular_scale_correction = float(
            self.get_parameter('odom_angular_scale_correction').value)

    def _stop_test(self):
        self.calib_angle = 0.0
        self.last_angle = None
        self._was_running = False
        self.reverse = -self.reverse
        self.set_parameters([
            rclpy.parameter.Parameter('start_test', rclpy.Parameter.Type.BOOL, False),
        ])
        self.start_test = False
        self.cmd_vel.publish(Twist())
        self.get_logger().info('finish')

    def main(self):
        while rclpy.ok():
            self.update_param()
            move_cmd = Twist()

            if self.start_test:
                if not self._was_running:
                    # 刚勾选：从当前朝向重新累计
                    self.calib_angle = 0.0
                    self.last_angle = None
                    self._was_running = True
                    self.get_logger().info(
                        f'start angular test: target={copysign(abs(self.test_angle), self.reverse):.1f} deg')

                odom_angle = self.get_odom_angle()
                if odom_angle is None:
                    self.cmd_vel.publish(Twist())
                    time.sleep(0.05)
                    continue

                original_angle = degrees(odom_angle)
                if self.last_angle is None:
                    self.last_angle = original_angle

                target = copysign(abs(self.test_angle), self.reverse)
                delta = self.odom_angular_scale_correction * normalize_angle_deg(
                    original_angle - self.last_angle)
                self.calib_angle += delta
                self.last_angle = original_angle
                error = target - self.calib_angle

                if abs(error) > self.tolerance:
                    move_cmd.angular.z = copysign(self.speed, error)
                    self.get_logger().info(
                        f'calib={self.calib_angle:.1f} target={target:.1f} err={error:.1f}',
                        throttle_duration_sec=1.0)
                else:
                    self._stop_test()
            else:
                if self._was_running:
                    # 手动取消勾选也停车
                    self._was_running = False
                    self.calib_angle = 0.0
                    self.last_angle = None
                    self.get_logger().info('test cancelled, stopped')
                move_cmd = Twist()

            self.cmd_vel.publish(move_cmd)
            time.sleep(0.05)

    def get_odom_angle(self):
        try:
            trans = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2))
            return yaw_from_quat(trans.transform.rotation)
        except (LookupException, ConnectivityException, ExtrapolationException):
            self.get_logger().warn('TF Exception', throttle_duration_sec=2.0)
            return None

    def shutdown(self, signum, frame):
        self.get_logger().info('Stopping the robot...')
        self.start_test = False
        self.cmd_vel.publish(Twist())
        rclpy.shutdown()


def main():
    rclpy.init()
    node = CalibrateAngular('calibrate_angular')
    try:
        rclpy.spin(node)
    finally:
        node.cmd_vel.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
