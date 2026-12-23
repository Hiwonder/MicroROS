import os
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl


class BuzzerNode(Node):
    def __init__(self):
        super().__init__('buzzer_node', namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.declare_parameter('enable', True)
        self.declare_parameter('freq', 1900)
        self.declare_parameter('on_time', 0.1)
        self.declare_parameter('off_time', 0.2)
        self.declare_parameter('repeat', 10)
        self.declare_parameter('once', True)
        # micro-ROS 发现常需 1~3s；未匹配前 publish 会被丢掉
        self.declare_parameter('match_timeout', 10.0)

        self.pub = self.create_publisher(
            BuzzerState, 'ros_robot_controller/set_buzzer', 1)
        self._sent = False
        self._warned = False
        self._start = self.get_clock().now()
        self.create_timer(0.2, self._tick)
        self.get_logger().info('buzzer_node ready (wait subscriber then publish)')

    def _make_msg(self):
        msg = BuzzerState()
        msg.enable = bool(self.get_parameter('enable').value)
        ctrl = BuzzerControl()
        ctrl.freq = int(self.get_parameter('freq').value)
        ctrl.on_time = float(self.get_parameter('on_time').value)
        ctrl.off_time = float(self.get_parameter('off_time').value)
        ctrl.repeat = int(self.get_parameter('repeat').value)
        msg.data = [ctrl]
        return msg

    def _tick(self):
        if bool(self.get_parameter('once').value) and self._sent:
            return

        if self.pub.get_subscription_count() < 1:
            timeout = float(self.get_parameter('match_timeout').value)
            elapsed = (self.get_clock().now() - self._start).nanoseconds * 1e-9
            if elapsed >= timeout:
                if not self._warned:
                    self.get_logger().error(
                        f'no subscriber on /ros_robot_controller/set_buzzer '
                        f'within {timeout:.1f}s (check agent / ROS_DOMAIN_ID)')
                    self._warned = True
                    self._sent = True
            return

        msg = self._make_msg()
        self.pub.publish(msg)
        self._sent = True
        self.get_logger().info(
            f'buzzer enable={msg.enable} freq={msg.data[0].freq} '
            f'on={msg.data[0].on_time} off={msg.data[0].off_time} '
            f'repeat={msg.data[0].repeat}')


def main():
    rclpy.init()
    node = BuzzerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
