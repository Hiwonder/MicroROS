import os
import ast
import cv2
import time
import math
import queue
import rclpy
import threading
import numpy as np
from sdk import common
from sdk.pid import PID
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import SetBool, Trigger
from sensor_msgs.msg import Image
from interfaces.msg import Pose2D
from geometry_msgs.msg import Twist
from interfaces.srv import SetString
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult


def _qvga():
    try:
        width = int(os.environ.get('MICROROS_CAMERA_WIDTH', '640'))
        height = int(os.environ.get('MICROROS_CAMERA_HEIGHT', '480'))
    except ValueError:
        return False
    return width == 320 and height == 240


_QVGA = _qvga()
from rcl_interfaces.srv import SetParametersAtomically
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

class AutomaticPickNode(Node):
    config_path = '/home/ubuntu/ros2_ws/src/example/config/self_driving_automatic_pick_roi.yaml'

    lab_data = common.get_yaml_data("/home/ubuntu/software/lab_tool/lab_config.yaml")
    
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.name = name

        self.image_proc_size = (320, 240)

        self.running = True
        self.detect_count = 0
        self.start_pick = False
        self.start_place = False
        self.target_color = ""
        self.linear_base_speed = 0.007
        self.angular_base_speed = 0.03

        self.yaw_pid = PID(P=0.012, I=0, D=0.000)

        self.linear_pid = PID(P=0.002, I=0, D=0)

        self.angular_pid = PID(P=0.006, I=0, D=0)

        self.linear_speed = 0
        self.angular_speed = 0
        self.yaw_angle = 90

        self.pick_stop_x = 160 if _QVGA else 320
        self.pick_stop_y = 194 if _QVGA else 388
        self.place_stop_x = 160 if _QVGA else 320
        self.place_stop_y = 194 if _QVGA else 388
        self.stop = True

        self.d_y = 5 if _QVGA else 10
        self.d_x = 5 if _QVGA else 10

        self.pick = False
        self.place = False

        self.broadcast_status = ''
        self.status = "approach"
        self.count_stop = 0
        self.count_turn = 0

        self.declare_parameter('status', 'start')
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)
        
        self.start = self.get_parameter('start').value
        self.broadcast = self.get_parameter('broadcast').value
        self.enable_display = self.get_parameter('enable_display').value
        self.place_position = self.get_parameter('place_position').value
        self.place_without_color = self.get_parameter('place_without_color').value
        self.debug = self.get_parameter('debug').value

        self.servo_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.image_pub = self.create_publisher(Image, '~/image_result', 1)
        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        
        self.add_on_set_parameters_callback(self.parameter_callback)
        self.parameter_client = self.create_client(SetParametersAtomically, name + '/set_parameters_atomically')

        self.create_service(Trigger, '~/pick', self.start_pick_callback)
        self.create_service(Trigger, '~/place', self.start_place_callback)
        self.create_service(Trigger, '~/debug_pick', self.start_debug_pick_callback)
        self.create_service(SetString, '~/set_color', self.set_color_callback)

        self.transport_client = self.create_client(SetBool, 'navigation_transport/place')

        self.mecanum_pub.publish(Twist())

        time.sleep(2)
        self.action_init()

        if self.debug:
            time.sleep(2)
            self.action_debug()
            time.sleep(5)

            self.action_init()
            time.sleep(2)
            msg = Trigger.Request()
            self.start_pick_callback(msg, Trigger.Response())

        threading.Thread(target=self.action_thread, daemon=True).start()
        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def parameter_callback(self, params):
        for param in params:
            if param.name == 'status' and param.type_ == Parameter.Type.STRING:
                self.get_logger().info('status parameter change to %s' % param.value)
        return SetParametersResult(successful=True)

    def set_parameter(self, client, name, value):

        req = SetParametersAtomically.Request()
        req.parameters = [Parameter(name, Parameter.Type.STRING, value).to_parameter_msg()]
        client.call_async(req)

    def set_integer_array_parameter(self, name, value):
        req = SetParametersAtomically.Request()
        req.parameters = [Parameter(name, Parameter.Type.INTEGER_ARRAY, value).to_parameter_msg()]
        self.parameter_client.call_async(req)

    def publish_pwm_servo(self, positions, duration=0.5):

        msg = SetPWMServoState()
        for servo_id, position in positions.items():
            state = PWMServoState()
            state.id = [int(servo_id)]
            state.position = [int(position)]
            state.offset = [0]
            msg.state.append(state)
        msg.duration = duration
        self.servo_pub.publish(msg)

    def action_init(self):

        self.publish_pwm_servo({1: 2280, 2: 1185, 3: 1685, 4: 1500})

    def action_debug(self):

        self.publish_pwm_servo({1: 1730, 2: 1185})

    def action_pick(self):

        self.publish_pwm_servo({1: 1660, 2: 1185})
        time.sleep(0.5)
        self.publish_pwm_servo({1: 1660, 2: 1950})
        time.sleep(0.5)

    def action_place(self):

        self.publish_pwm_servo({1: 1660, 2: 1185})
        time.sleep(1.0)
        self.publish_pwm_servo({1: 2500, 2: 1185})
        time.sleep(0.5)

    def start_pick_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start pick")
        self.set_parameter(self.parameter_client, 'status', 'start_pick')
        
        self.linear_speed = 0
        self.angular_speed = 0
        self.yaw_angle = 90

        param = self.get_parameter('pick_stop_pixel_coordinate').value
        self.get_logger().info('\033[1;32mget pick stop pixel coordinate: %s\033[0m' % str(param))
        self.pick_stop_x = int(param[0] / 2) if _QVGA else param[0]
        self.pick_stop_y = int(param[1] / 2) if _QVGA else param[1]
        self.stop = True

        self.d_y = 5 if _QVGA else 10
        self.d_x = 5 if _QVGA else 10

        self.pick = False
        self.place = False

        self.status = "approach"
        if not self.target_color:
            self.target_color = 'red'
        self.broadcast_status = 'find_target'
        self.count_stop = 0
        self.count_turn = 0

        self.linear_pid.clear()
        self.angular_pid.clear()
        self.start_pick = True

        response.success = True
        response.message = "Pick started"
        return response 

    def start_debug_pick_callback(self, request, response):

        self.get_logger().info('\033[1;32m%s\033[0m' % "start debug_pick")

        self.mecanum_pub.publish(Twist())
        self.start_pick = False
        self.start_place = False

        self.action_debug()
        time.sleep(2)

        self.debug = True
        self.detect_count = 0
        if not self.target_color:
            self.target_color = 'red'
        self.start_pick = True

        response.success = True
        response.message = "debug_pick started"
        return response

    def set_color_callback(self, request, response):
        color = request.data.strip().lower()
        if color in self.lab_data:
            self.target_color = color
            self.get_logger().info('\033[1;32mset target color: %s\033[0m' % self.target_color)
            response.success = True
            response.message = "target color set to %s" % self.target_color
        else:
            valid_colors = ', '.join(self.lab_data.keys())
            self.get_logger().warn('invalid color: %s, valid: %s' % (request.data, valid_colors))
            response.success = False
            response.message = "invalid color, available: %s" % valid_colors
        return response

    def start_place_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start place")
        self.set_parameter(self.parameter_client, 'status', 'start_place')

        self.linear_speed = 0
        self.angular_speed = 0
        self.d_y = 15 if _QVGA else 30
        self.d_x = 15 if _QVGA else 30
        
        param = self.get_parameter('place_stop_pixel_coordinate').value
        if _QVGA:
            param = [int(param[0] / 2), int(param[1] / 2)]
        self.get_logger().info('\033[1;32mget place stop pixel coordinate: %s\033[0m' % str(param))
        self.place_stop_x = param[0]
        self.place_stop_y = param[1]
        self.stop = True
        self.pick = False
        self.place = False
        self.target_color = 'blue'
        self.broadcast_status = 'mission_completed'

        self.linear_pid.clear()
        self.angular_pid.clear()
        self.start_place = True

        response.success = True
        response.message = "Place started"
        return response 

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def color_detect(self, img):
        img_h, img_w = img.shape[:2]
        frame_resize = cv2.resize(img, self.image_proc_size, interpolation=cv2.INTER_NEAREST)
        frame_gb = cv2.GaussianBlur(frame_resize, (3, 3), 3)
        frame_lab = cv2.cvtColor(frame_gb, cv2.COLOR_BGR2LAB)

        frame_mask = cv2.inRange(frame_lab, tuple(self.lab_data[self.target_color]['min']),
                                 tuple(self.lab_data[self.target_color]['max']))

        eroded = cv2.erode(frame_mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

        contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]

        center_x, center_y, angle = -1, -1, -1
        if len(contours) != 0:
            areaMaxContour, area_max = common.get_area_max_contour(contours, 10)
            if areaMaxContour is not None:

                if 10 < area_max:
                    rect = cv2.minAreaRect(areaMaxContour)
                    angle = rect[2]
                    box = np.intp(cv2.boxPoints(rect))
                    for j in range(4):
                        box[j, 0] = int(common.val_map(box[j, 0], 0, self.image_proc_size[0], 0, img_w))
                        box[j, 1] = int(common.val_map(box[j, 1], 0, self.image_proc_size[1], 0, img_h))

                    cv2.drawContours(img, [box], -1, (0, 255, 255), 2)

                    ptime_start_x, ptime_start_y = box[0, 0], box[0, 1]
                    pt3_x, pt3_y = box[2, 0], box[2, 1]
                    radius = abs(ptime_start_x - pt3_x)
                    center_x, center_y = int((ptime_start_x + pt3_x) / 2), int((ptime_start_y + pt3_y) / 2)
                    cv2.circle(img, (center_x, center_y), 5, (0, 255, 255), -1)

        return center_x, center_y, angle

    def action_thread(self):
        while True:
            if self.pick:
                self.start_pick = False
                self.mecanum_pub.publish(Twist())

                self.action_pick()

                if self.broadcast and self.broadcast_status == 'crawl_succeeded':
                    self.broadcast_status = 'mission_completed'

                self.pick = False
                self.set_parameter(self.parameter_client, 'status', 'pick_finish')
                self.get_logger().info('pick finish')
                if self.broadcast:
                    self.transport_client.wait_for_service()
                    req = SetBool.Request()
                    req.data = True
                    res = self.send_request(self.transport_client, req)
                    if res.success:
                        self.get_logger().info('set place position success')
                    else:
                        self.get_logger().info('set place position failed')
            elif self.place:
                self.start_place = False
                self.mecanum_pub.publish(Twist())
                time.sleep(1)

                self.action_place()

                self.set_parameter(self.parameter_client, 'status', 'place_finish')
                self.get_logger().info('place finish')
                if self.broadcast and self.broadcast_status == 'mission_completed':
                    self.broadcast_status = ''
                self.place = False
            else:
                time.sleep(0.01)

    def pick_handle(self, image):
        twist = Twist()
        if not self.pick or self.debug:
            object_center_x, object_center_y, object_angle = self.color_detect(image)
            self.get_logger().info(f'object_angle:{object_angle}')
            if self.debug:
                self.detect_count += 1
                if self.detect_count > 10:
                    self.detect_count = 0
                    self.pick_stop_y = object_center_y
                    self.pick_stop_x = object_center_x
                    data = common.get_yaml_data(self.config_path)
                    data['/**']['ros__parameters']['pick_stop_pixel_coordinate'] = [self.pick_stop_x, self.pick_stop_y]
                    common.save_yaml_data(data, self.config_path)
                    self.get_logger().info('\033[1;32mcalibration done, saved pick_stop: [%d, %d]\033[0m' % (self.pick_stop_x, self.pick_stop_y))
                    self.set_integer_array_parameter('pick_stop_pixel_coordinate', [self.pick_stop_x, self.pick_stop_y])
                    self.debug = False
                    self.start_pick = False
                    self.action_init()
                    time.sleep(2)
                    self.start_pick_callback(Trigger.Request(), Trigger.Response())
                self.get_logger().info('x_y: ' + str([object_center_x, object_center_y]))
            elif object_center_x > 0:
                if self.broadcast and self.broadcast_status == 'find_target':
                    self.broadcast_status = 'crawl_succeeded'

                self.linear_pid.SetPoint = self.pick_stop_y
                if abs(object_center_y - self.pick_stop_y) <= self.d_y:
                    object_center_y = self.pick_stop_y
                if self.status != "align":
                    self.linear_pid.update(object_center_y)
                    tmp = self.linear_base_speed + self.linear_pid.output

                    self.linear_speed = tmp
                    if tmp > 0.3:
                        self.linear_speed = 0.3
                    if tmp < -0.3:
                        self.linear_speed = -0.3
                    if abs(tmp) <= 0.0075:
                        self.linear_speed = 0

                self.angular_pid.SetPoint = self.pick_stop_x
                if abs(object_center_x - self.pick_stop_x) <= self.d_x:
                    object_center_x = self.pick_stop_x
                if self.status != "align":
                    self.angular_pid.update(object_center_x)
                    tmp = self.angular_base_speed + self.angular_pid.output

                    self.angular_speed = tmp
                    if tmp > 1.2:
                        self.angular_speed = 1.2
                    if tmp < -1.2:
                        self.angular_speed = -1.2

                    if abs(tmp) <= 0.1:
                        self.angular_speed = 0
                if abs(self.linear_speed) == 0 and abs(self.angular_speed) == 0:
                    # MicroROS_Differential: stop briefly then pick
                    self.count_stop += 1
                    if self.count_stop > 15:
                        self.count_stop = 0
                        self.pick = True
                else:
                    if self.count_stop >= 10:
                        self.count_stop = 10
                    self.count_turn = 0
                    if self.status != 'align':
                        twist.linear.x = float(self.linear_speed)
                        twist.angular.z = float(self.angular_speed)

        self.mecanum_pub.publish(twist)

        return image

    def place_handle(self, image):
        twist = Twist()
        if not self.place or self.debug:
            object_center_x, object_center_y, object_angle = self.color_detect(image)
            if self.debug:
                self.get_logger().info('x_y: %s'%str(object_center_x, object_center_y))
            elif object_center_x > 0:

                self.linear_pid.SetPoint = self.place_stop_y
                if abs(object_center_y - self.place_stop_y) <= self.d_y:
                    object_center_y = self.place_stop_y
                self.linear_pid.update(object_center_y)
                tmp = self.linear_base_speed + self.linear_pid.output

                self.linear_speed = tmp
                if tmp > 0.3:
                    self.linear_speed = 0.3
                if tmp < -0.3:
                    self.linear_speed = -0.3
                if abs(tmp) <= 0.01:
                    self.linear_speed = 0

                self.angular_pid.SetPoint = self.place_stop_x
                if abs(object_center_x - self.place_stop_x) <= self.d_x:
                    object_center_x = self.place_stop_x

                self.angular_pid.update(object_center_x)
                tmp = self.angular_base_speed + self.angular_pid.output

                self.angular_speed = tmp
                if tmp > 1.2:
                    self.angular_speed = 1.2
                if tmp < -1.2:
                    self.angular_speed = -1.2
                if abs(tmp) <= 0.038:
                    self.angular_speed = 0

                if abs(self.linear_speed) == 0 and abs(self.angular_speed) == 0:
                    self.place = True
                else:
                    twist.linear.x = float(self.linear_speed)
                    twist.angular.z = float(self.angular_speed)

        self.mecanum_pub.publish(twist)

        return image

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():

            self.image_queue.get()

        self.image_queue.put(rgb_image)

    def main(self):
        while self.running:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                if not self.running:
                    break
                else:
                    continue
            if self.start_pick:
                self.stop = True
                result_image = self.pick_handle(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            elif self.start_place:
                self.stop = True
                if self.place_without_color:
                    self.place = True
                    result_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                else:
                    result_image = self.place_handle(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            else:
                if self.stop:
                    self.stop = False
                    self.mecanum_pub.publish(Twist())
                result_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            
            line_h = 240 if _QVGA else 480
            line_w = 320 if _QVGA else 640
            cv2.line(result_image, (self.pick_stop_x, 0), (self.pick_stop_x, line_h), (0, 255, 255), 2)
            cv2.line(result_image, (0, self.pick_stop_y), (line_w, self.pick_stop_y), (0, 255, 255), 2)
            if self.enable_display:
                cv2.imshow(self.name, result_image)
                cv2.waitKey(1)
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))
        
        self.action_init()
        self.mecanum_pub.publish(Twist())
        rclpy.shutdown()

def main():
    node = AutomaticPickNode('self_driving_automatic_pick')
    rclpy.spin(node)
    node.destroy_node()
 
if __name__ == "__main__":
    main()
