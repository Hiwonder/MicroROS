import os
import cv2
import queue
import rclpy
import signal
import time
import threading
import numpy as np
import faulthandler
import sdk.pid as pid
from sdk import common
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from interfaces.msg import ObjectsInfo
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

faulthandler.enable()

SERVO_ID = 3
SERVO_TRACK_POSITION = 1750
SERVO_INIT_POSITION = 1500

class BodyControlNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.name = name

        def get_param(param_name, default):
            if not self.has_parameter(param_name):
                self.declare_parameter(param_name, default)
            return self.get_parameter(param_name).value

        def get_bool_param(param_name, default):
            value = get_param(param_name, default)
            if isinstance(value, str):
                return value.lower() in ('true', '1', 'yes', 'on')
            return bool(value)
       
        self.pid_y = pid.PID(0.0015, 0, 0)
        self.pid_x = pid.PID(0.003, 0, 0)
        self.x_deadband = 35
        self.y_deadband = 35
        self.max_linear_speed = 0.25
        self.max_angular_speed = 0.7
        self.display = get_bool_param('display', True)
        self.image_topic = 'usb_cam/image_raw'
        self.target_class = get_param('target_class', 'person')
        self.servo_id = SERVO_ID
        self.servo_track_position = SERVO_TRACK_POSITION
        self.servo_init_position = SERVO_INIT_POSITION
        self.running = True
        self.tracking_stopped = False
        self.image_count = 0
        self.last_image_wait_log_time = 0.0
        self.last_image_error_log_time = 0.0
        self.last_target_log_time = 0.0
        signal.signal(signal.SIGINT, self.shutdown)
        self.image_queue = queue.Queue(maxsize=2)

        self.center = None
        self.target_box = None
        self.target_score = 0.0
        self.last_target_time = 0.0
        self.target_timeout = 0.5
        self.bridge = CvBridge()

        self.create_subscription(Image, self.image_topic, self.image_callback, 1)
        self.create_subscription(ObjectsInfo, 'yolo/object_detect', self.get_object_callback, 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.pwm_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)

        self.controller_client = self.create_client(Trigger, 'controller_manager/init_finish')
        self.yolo_start_client = self.create_client(Trigger, 'yolo/start')
        self.yolo_stop_client = self.create_client(Trigger, 'yolo/stop')

        self.mecanum_pub.publish(Twist())

        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        threading.Thread(target=self.enter_servo_pose, daemon=True).start()
        threading.Thread(target=self.start_tracking_services, daemon=True).start()
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.running = False

    def set_servo(self, position, duration=0.2):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        servo = PWMServoState()
        servo.id = [self.servo_id]
        servo.position = [int(position)]
        msg.state = [servo]
        self.pwm_pub.publish(msg)

    def enter_servo_pose(self):
        time.sleep(0.2)
        self.set_servo(self.servo_track_position, 0.2)
        time.sleep(0.1)
        self.set_servo(self.servo_track_position, 0.2)

    def start_tracking_services(self):
        self.get_logger().info('waiting for /yolo/start')
        self.yolo_start_client.wait_for_service()

        future = self.yolo_start_client.call_async(Trigger.Request())
        while self.running and not future.done():
            time.sleep(0.05)
        if future.done():
            response = future.result()
            if response is not None:
                self.get_logger().info(f'/yolo/start response: success={response.success}, message="{response.message}"')

        if self.controller_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info('/controller_manager/init_finish is available')
        else:
            self.get_logger().warn('/controller_manager/init_finish is not available yet; image display and YOLO tracking still run')

    def stop_tracking(self):
        if self.tracking_stopped:
            return
        self.tracking_stopped = True
        self.mecanum_pub.publish(Twist())
        self.set_servo(self.servo_init_position, 0.2)
        time.sleep(0.05)
        self.set_servo(self.servo_init_position, 0.2)
        if self.yolo_stop_client.service_is_ready():
            self.yolo_stop_client.call_async(Trigger.Request())

    def get_object_callback(self, msg):
        best_target = None
        best_score = -1.0
        for i in msg.objects:
            class_name = i.class_name
            if class_name == self.target_class and i.score > best_score and len(i.box) >= 4:
                best_target = i
                best_score = i.score

        if best_target is None:
            self.center = None
            self.target_box = None
            self.target_score = 0.0
            return

        x1, y1, x2, y2 = best_target.box[:4]
        self.target_box = [int(x1), int(y1), int(x2), int(y2)]
        self.target_score = best_score
        self.center = [int((x1 + x2) / 2), int((y1 + y2) / 2)]
        self.last_target_time = time.time()
        if self.last_target_time - self.last_target_log_time > 2.0:
            self.last_target_log_time = self.last_target_time
            self.get_logger().info(
                f'track target {self.target_class}: center=({self.center[0]}, {self.center[1]}), score={best_score:.2f}')

    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
            bgr_image = np.array(cv_image, dtype=np.uint8)
            if self.image_queue.full():
                self.image_queue.get()
            self.image_queue.put(bgr_image)
            self.image_count += 1
            if self.image_count == 1:
                self.get_logger().info(
                    f'received first image from {self.image_topic}: {ros_image.width}x{ros_image.height}, encoding={ros_image.encoding}')
        except Exception as e:
            now = time.time()
            if now - self.last_image_error_log_time > 2.0:
                self.last_image_error_log_time = now
                self.get_logger().error(f'image convert failed: {e}')

    def image_proc(self, bgr_image):
        twist = Twist()
        h, w = bgr_image.shape[:-1]
        image_center = [int(w / 2), int(h / 2)]

        if self.center is None or time.time() - self.last_target_time > self.target_timeout:
            self.center = None
            self.target_box = None
            self.target_score = 0.0
            self.pid_x.clear()
            self.pid_y.clear()
            self.mecanum_pub.publish(twist)
            return bgr_image

        target_x, target_y = self.center
        if self.target_box is not None:
            x1, y1, x2, y2 = self.target_box
            cv2.rectangle(bgr_image, (x1, y1), (x2, y2), (0, 255, 255), 2)
            cv2.putText(
                bgr_image,
                f'{self.target_class} {self.target_score:.2f}',
                (x1, max(y1 - 8, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 255),
                2)
        cv2.circle(bgr_image, (target_x, target_y), 10, (0, 255, 255), -1)
        cv2.circle(bgr_image, (target_x, target_y), 4, (0, 0, 255), -1)

        error_x = target_x - image_center[0]
        error_y = target_y - image_center[1]

        if abs(error_x) <= self.x_deadband:
            twist.angular.z = 0.0
            self.pid_x.clear()
        else:
            self.pid_x.SetPoint = image_center[0]
            self.pid_x.update(target_x)
            twist.angular.z = common.set_range(self.pid_x.output, -self.max_angular_speed, self.max_angular_speed)

        if abs(error_y) <= self.y_deadband:
            twist.linear.x = 0.0
            self.pid_y.clear()
        else:
            self.pid_y.SetPoint = image_center[1]
            self.pid_y.update(target_y)
            twist.linear.x = common.set_range(self.pid_y.output, -self.max_linear_speed, self.max_linear_speed)

        self.mecanum_pub.publish(twist)
        return bgr_image

    def main(self):
        if self.display:
            cv2.namedWindow(self.name, cv2.WINDOW_NORMAL)
        while self.running:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                now = time.time()
                if now - self.last_image_wait_log_time > 3.0:
                    self.last_image_wait_log_time = now
                    self.get_logger().warn(f'waiting for image on {self.image_topic}')
                if not self.running:
                    break
                else:
                    continue
            try:
                result_image = self.image_proc(image)
            except BaseException as e:
                result_image = image.copy()
                self.get_logger().info('\033[1;32m%s\033[0m' % e)
            self.result_publisher.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))
            if self.display:
                cv2.imshow(self.name, result_image)
                key = cv2.waitKey(1)
                if key == ord('q') or key == 27:
                    self.running = False

        self.stop_tracking()
        if self.display:
            cv2.destroyWindow(self.name)
        rclpy.shutdown()

def main():
    node = BodyControlNode('body_control')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.main()
    finally:
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()

if __name__ == "__main__":
    main()
