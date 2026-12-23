import math
import time
import signal
import threading

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Twist, Pose2D, PoseWithCovarianceStamped, TransformStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from ros_robot_controller_msgs.msg import MotorsState, MotorState

from controller import differential


def _normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

ODOM_POSE_COVARIANCE = list(map(float,
                        [1e-3, 0, 0, 0, 0, 0,
                        0, 1e-3, 0, 0, 0, 0,
                        0, 0, 1e6, 0, 0, 0,
                        0, 0, 0, 1e6, 0, 0,
                        0, 0, 0, 0, 1e6, 0,
                        0, 0, 0, 0, 0, 1e3]))

ODOM_POSE_COVARIANCE_STOP = list(map(float,
                            [1e-9, 0, 0, 0, 0, 0,
                             0, 1e-3, 1e-9, 0, 0, 0,
                             0, 0, 1e6, 0, 0, 0,
                             0, 0, 0, 1e6, 0, 0,
                             0, 0, 0, 0, 1e6, 0,
                             0, 0, 0, 0, 0, 1e-9]))

ODOM_TWIST_COVARIANCE = list(map(float,
                        [1e-3, 0, 0, 0, 0, 0,
                         0, 1e-3, 0, 0, 0, 0,
                         0, 0, 1e6, 0, 0, 0,
                         0, 0, 0, 1e6, 0, 0,
                         0, 0, 0, 0, 1e6, 0,
                         0, 0, 0, 0, 0, 1e-2]))

ODOM_TWIST_COVARIANCE_STOP = list(map(float,
                            [1e-9, 0, 0, 0, 0, 0,
                              0, 1e-3, 1e-9, 0, 0, 0,
                              0, 0, 1e6, 0, 0, 0,
                              0, 0, 0, 1e6, 0, 0,
                              0, 0, 0, 0, 1e6, 0,
                              0, 0, 0, 0, 0, 1e-9]))

def rpy2qua(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Pose()
    q.orientation.w = cy * cp * cr + sy * sp * sr
    q.orientation.x = cy * cp * sr - sy * sp * cr
    q.orientation.y = sy * cp * sr + cy * sp * cr
    q.orientation.z = sy * cp * cr - cy * sp * sr
    return q.orientation

def qua2rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(2 * (w * y - x * z))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (z * z + y * y))
    return roll, pitch, yaw

class Controller(Node):

    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.x = 0.0
        self.y = 0.0
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        self.pose_yaw = 0.0
        self.last_time = None
        self.current_time = None
        self.estop = False

        self._cmd_lock = threading.Lock()
        self._imu_lock = threading.Lock()
        self._stopping = False
        self._imu_yaw = None
        self._imu_wz = 0.0
        self._imu_yaw_offset = 0.0
        self._imu_ready = False
        self._imu_stamp = None
        self._imu_recv_wall = 0.0

        self.declare_parameter('pub_odom_topic', True)
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('linear_correction_factor', 1.00)
        self.declare_parameter('angular_correction_factor', 1.00)
        self.declare_parameter('imu_topic', 'imu')
        # z 轴航向/角速度用 IMU，不用轮式 cmd 积分
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('odom_rate', 50.0)

        self.pub_odom_topic = self.get_parameter('pub_odom_topic').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.linear_factor = self.get_parameter('linear_correction_factor').value
        self.angular_factor = self.get_parameter('angular_correction_factor').value
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.odom_rate = max(10.0, float(self.get_parameter('odom_rate').value))
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        # MicroROS_Differential only
        self.chassis = differential.DifferentialChassis()

        self.clock = self.get_clock()
        if self.pub_odom_topic:
            self.odom = Odometry()
            self.odom.header.frame_id = self.odom_frame_id
            self.odom.child_frame_id = self.base_frame_id

            self.odom.pose.covariance = ODOM_POSE_COVARIANCE
            self.odom.twist.covariance = ODOM_TWIST_COVARIANCE

            self.odom_pub = self.create_publisher(Odometry, 'odom_raw', 1)
            self.dt = 1.0 / self.odom_rate
            self._odom_period = 1.0 / self.odom_rate
            threading.Thread(target=self.cal_odom_fun, daemon=True).start()

        self.motor_pub = self.create_publisher(MotorsState, 'motor_cmd', 1)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'set_pose', 1)
        self.create_subscription(Pose2D, 'set_odom', self.set_odom, 1)
        self.create_subscription(Twist, 'controller/cmd_vel', self.cmd_vel_callback, 1)
        self.create_subscription(Bool, 'emergency_stop', self.estop_callback, 1)
        if self.use_imu_yaw:
            self.create_subscription(Imu, self.imu_topic, self.imu_callback, 50)

        self.create_service(Trigger, 'controller/load_calibrate_param', self.load_calibrate_param)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)

        self._clear_and_stop()
        self._startup_stop_timer = self.create_timer(1.5, self._startup_stop_once)

    def _startup_stop_once(self):
        if self._startup_stop_timer is not None:
            self._startup_stop_timer.cancel()
            self.destroy_timer(self._startup_stop_timer)
            self._startup_stop_timer = None
        self._clear_and_stop()
        self.get_logger().info('startup: cleared /controller/cmd_vel and stopped chassis')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def _emit_stop(self, times=3, gap=0.05):
        for _ in range(times):
            try:
                self._clear_and_stop()
            except Exception:
                pass
            time.sleep(gap)

    def load_calibrate_param(self, request, response):
        self.linear_factor = self.get_parameter('linear_correction_factor').value or 1.00
        self.angular_factor = self.get_parameter('angular_correction_factor').value or 1.00
        response.success = True
        return response

    def imu_callback(self, msg):
        q = msg.orientation
        _, _, yaw = qua2rpy(q.x, q.y, q.z, q.w)
        wz = float(msg.angular_velocity.z)
        with self._imu_lock:
            if not self._imu_ready:
                self._imu_yaw_offset = yaw - self.pose_yaw
                self._imu_ready = True
            self._imu_yaw = yaw
            self._imu_wz = wz
            self._imu_stamp = msg.header.stamp
            self._imu_recv_wall = time.time()

    def set_odom(self, msg):
        self.odom = Odometry()
        self.odom.header.frame_id = self.odom_frame_id
        self.odom.child_frame_id = self.base_frame_id

        self.odom.pose.covariance = ODOM_POSE_COVARIANCE
        self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
        self.odom.pose.pose.position.x = msg.x
        self.odom.pose.pose.position.y = msg.y
        self.pose_yaw = float(msg.theta)
        self.x = msg.x
        self.y = msg.y
        self.odom.pose.pose.orientation = rpy2qua(0, 0, self.pose_yaw)

        with self._cmd_lock:
            self.linear_x = 0.0
            self.linear_y = 0.0
            self.angular_z = 0.0

        with self._imu_lock:
            if self._imu_yaw is not None:
                self._imu_yaw_offset = self._imu_yaw - self.pose_yaw
                self._imu_ready = True

        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = self.odom_frame_id
        pose.header.stamp = self.clock.now().to_msg()
        pose.pose.pose = self.odom.pose.pose
        pose.pose.covariance = ODOM_POSE_COVARIANCE
        self.pose_pub.publish(pose)

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self._clear_and_stop()

    def _is_zero_twist(self, lx, ly, az):
        return abs(lx) < 1e-9 and abs(ly) < 1e-9 and abs(az) < 1e-9

    def _publish_stop(self):
        stop = MotorsState()
        for sid in (1, 2):
            m = MotorState()
            m.id = sid
            m.speed = 0.0
            stop.data.append(m)
        self.motor_pub.publish(stop)

    def _clear_and_stop(self):
        with self._cmd_lock:
            self.linear_x = 0.0
            self.linear_y = 0.0
            self.angular_z = 0.0
        self._publish_stop()

    def cmd_vel_callback(self, msg):
        if self._stopping:
            return
        if self.estop:
            self._clear_and_stop()
            return

        lx = float(msg.linear.x)
        ly = 0.0
        az = float(msg.angular.z)

        if self._is_zero_twist(lx, ly, az):
            self._clear_and_stop()
            return

        with self._cmd_lock:
            self.linear_x = lx
            self.linear_y = ly
            self.angular_z = az

        out = self.chassis.set_velocity(lx, ly, az)
        if not out.data:
            self._clear_and_stop()
            return
        self.motor_pub.publish(out)

    def cal_odom_fun(self):
        while not self._stopping:
            self.current_time = time.time()
            if self.last_time is None:
                self.dt = 0.0
            else:
                self.dt = self.current_time - self.last_time

            with self._cmd_lock:
                lx = self.linear_x
                ly = self.linear_y
                az_cmd = self.angular_z

            # 航向：IMU 绝对姿态；角速度：IMU wz。无 IMU 时才用 cmd 积分
            use_imu = False
            imu_wz = 0.0
            if self.use_imu_yaw:
                with self._imu_lock:
                    if self._imu_ready and self._imu_yaw is not None:
                        self.pose_yaw = _normalize_angle(
                            self._imu_yaw - self._imu_yaw_offset)
                        imu_wz = self._imu_wz
                        use_imu = True
            if not use_imu:
                self.pose_yaw = _normalize_angle(
                    self.pose_yaw + az_cmd * self.angular_factor * self.dt)
            az_pub = imu_wz if use_imu else (az_cmd * self.angular_factor)

            try:
                stamp = None
                if use_imu:
                    with self._imu_lock:
                        if (self._imu_stamp is not None
                                and (time.time() - self._imu_recv_wall) < 0.05):
                            stamp = self._imu_stamp
                self.odom.header.stamp = stamp if stamp is not None else self.clock.now().to_msg()
            except Exception:
                break

            c = math.cos(self.pose_yaw)
            s = math.sin(self.pose_yaw)
            delta_x = (lx * c - ly * s) * self.dt
            delta_y = (lx * s + ly * c) * self.dt

            self.x += delta_x
            self.y += delta_y

            self.odom.pose.pose.position.x = self.linear_factor * self.x
            self.odom.pose.pose.position.y = self.linear_factor * self.y
            self.odom.pose.pose.orientation = rpy2qua(0.0, 0.0, self.pose_yaw)
            self.odom.twist.twist.linear.x = lx
            self.odom.twist.twist.linear.y = ly
            self.odom.twist.twist.angular.z = az_pub

            if self._is_zero_twist(lx, ly, az_cmd) and abs(az_pub) < 1e-3:
                self.odom.pose.covariance = ODOM_POSE_COVARIANCE_STOP
                self.odom.twist.covariance = ODOM_TWIST_COVARIANCE_STOP
            else:
                self.odom.pose.covariance = ODOM_POSE_COVARIANCE
                self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
                if use_imu:
                    self.odom.pose.covariance[35] = 1e-2
                    self.odom.twist.covariance[35] = 1e-3

            try:
                self.odom_pub.publish(self.odom)
                if self.tf_broadcaster is not None:
                    t = TransformStamped()
                    t.header.stamp = self.odom.header.stamp
                    t.header.frame_id = self.odom_frame_id
                    t.child_frame_id = self.base_frame_id
                    t.transform.translation.x = self.odom.pose.pose.position.x
                    t.transform.translation.y = self.odom.pose.pose.position.y
                    t.transform.translation.z = 0.0
                    t.transform.rotation = self.odom.pose.pose.orientation
                    self.tf_broadcaster.sendTransform(t)
            except Exception:
                break
            self.last_time = self.current_time
            elapsed = time.time() - self.current_time
            time.sleep(max(0.0, self._odom_period - elapsed))

def main():
    node = Controller('odom_publisher')
    stop_requested = threading.Event()

    def _on_signal(signum, frame):
        node._stopping = True
        stop_requested.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        while rclpy.ok() and not stop_requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node._stopping = True
        stop_requested.set()
    finally:
        node._stopping = True
        try:
            node._emit_stop(times=5, gap=0.05)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()
