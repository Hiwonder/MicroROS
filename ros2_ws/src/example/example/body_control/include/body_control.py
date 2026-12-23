import os
import cv2
import time
import rclpy
import queue
import signal
import threading
import numpy as np
import faulthandler
import sdk.fps as fps
import mediapipe as mp
from rclpy.node import Node
from rclpy.qos import QoSProfile
from cv_bridge import CvBridge
from std_srvs.srv import SetBool, Trigger
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl, PWMServoState, SetPWMServoState

faulthandler.enable()

mp_pose = mp.solutions.pose

LEFT_SHOULDER = mp_pose.PoseLandmark.LEFT_SHOULDER
LEFT_ELBOW = mp_pose.PoseLandmark.LEFT_ELBOW
LEFT_WRIST = mp_pose.PoseLandmark.LEFT_WRIST
LEFT_HIP = mp_pose.PoseLandmark.LEFT_HIP

RIGHT_SHOULDER = mp_pose.PoseLandmark.RIGHT_SHOULDER
RIGHT_ELBOW = mp_pose.PoseLandmark.RIGHT_ELBOW
RIGHT_WRIST = mp_pose.PoseLandmark.RIGHT_WRIST
RIGHT_HIP = mp_pose.PoseLandmark.RIGHT_HIP

LEFT_KNEE = mp_pose.PoseLandmark.LEFT_KNEE
LEFT_ANKLE = mp_pose.PoseLandmark.LEFT_ANKLE

RIGHT_KNEE = mp_pose.PoseLandmark.RIGHT_KNEE
RIGHT_ANKLE = mp_pose.PoseLandmark.RIGHT_ANKLE
FACE_LANDMARKS = (
    mp_pose.PoseLandmark.NOSE,
    mp_pose.PoseLandmark.LEFT_EYE,
    mp_pose.PoseLandmark.RIGHT_EYE,
    mp_pose.PoseLandmark.LEFT_EAR,
    mp_pose.PoseLandmark.RIGHT_EAR,
)
UPPER_BODY_ANCHORS = (
    LEFT_SHOULDER, RIGHT_SHOULDER,
    LEFT_ELBOW, RIGHT_ELBOW,
    LEFT_WRIST, RIGHT_WRIST,
)
SERVO_PITCH = 4  # tilt 点头
SERVO_YAW = 3  # pan 摇头
SERVO_ARM = 1
SERVO_GRIPPER = 2
PITCH_INIT = 1800
YAW_INIT = 1500
ARM_INIT = 1200
GRIP_OPEN = 1500
SERVO_CENTER = 1500
ARM_EXIT = 1200
EXIT_POSE_DURATION = 0.3
MIN_BODY_VISIBILITY = 0.65
STABLE_ACTION_WINDOW = 4
STABLE_ACTION_COUNT = 3
REQUIRED_UPPER_BODY_LANDMARKS = (
    LEFT_SHOULDER, RIGHT_SHOULDER,
    LEFT_ELBOW, RIGHT_ELBOW,
    LEFT_WRIST, RIGHT_WRIST,
    LEFT_HIP, RIGHT_HIP,
)
REQUIRED_LOWER_BODY_LANDMARKS = (
    LEFT_HIP, RIGHT_HIP,
    LEFT_KNEE, RIGHT_KNEE,
    LEFT_ANKLE, RIGHT_ANKLE,
)

def to_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).lower() in ('1', 'true', 'yes', 'on')

def declare_parameter_if_not_declared(node, name, default_value):
    if not node.has_parameter(name):
        node.declare_parameter(name, default_value)
    return node.get_parameter(name).value

def get_joint_landmarks(img, landmarks):
    
    h, w, _ = img.shape
    landmarks = [(lm.x * w, lm.y * h) for lm in landmarks]
    return np.array(landmarks)

def is_face_only_detection(raw_landmarks, pixel_landmarks, image_shape):
    
    height, width = image_shape[:2]
    visible_face_points = sum(
        float(getattr(raw_landmarks[landmark_id], 'visibility', 0.0)) >= 0.55
        for landmark_id in FACE_LANDMARKS
    )
    in_frame_upper_body_points = sum(
        float(getattr(raw_landmarks[landmark_id], 'visibility', 0.0)) >= 0.45
        and 0 <= pixel_landmarks[landmark_id][0] < width
        and 0 <= pixel_landmarks[landmark_id][1] < height
        for landmark_id in UPPER_BODY_ANCHORS
    )
    return visible_face_points >= 3 and in_frame_upper_body_points < 4

def joint_distance(landmarks):
    distance_list = []

    d1 = landmarks[LEFT_HIP] - landmarks[LEFT_SHOULDER]
    d2 = landmarks[LEFT_HIP] - landmarks[LEFT_WRIST]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1/dis2, 1))
   
    d1 = landmarks[RIGHT_HIP] - landmarks[RIGHT_SHOULDER]
    d2 = landmarks[RIGHT_HIP] - landmarks[RIGHT_WRIST]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1/dis2, 1))
    
    d1 = landmarks[LEFT_HIP] - landmarks[LEFT_ANKLE]
    d2 = landmarks[LEFT_ANKLE] - landmarks[LEFT_KNEE]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1/dis2, 1))
   
    d1 = landmarks[RIGHT_HIP] - landmarks[RIGHT_ANKLE]
    d2 = landmarks[RIGHT_ANKLE] - landmarks[RIGHT_KNEE]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1/dis2, 1))
    
    return distance_list

def has_reliable_upper_body(raw_landmarks, pixel_landmarks):
    
    for landmark_id in REQUIRED_UPPER_BODY_LANDMARKS:
        landmark = raw_landmarks[landmark_id]
        if float(getattr(landmark, 'visibility', 0.0)) < MIN_BODY_VISIBILITY:
            return False

    shoulder_y = (pixel_landmarks[LEFT_SHOULDER][1] + pixel_landmarks[RIGHT_SHOULDER][1]) / 2
    hip_y = (pixel_landmarks[LEFT_HIP][1] + pixel_landmarks[RIGHT_HIP][1]) / 2
    shoulder_width = abs(pixel_landmarks[LEFT_SHOULDER][0] - pixel_landmarks[RIGHT_SHOULDER][0])
    hip_width = abs(pixel_landmarks[LEFT_HIP][0] - pixel_landmarks[RIGHT_HIP][0])
    torso_height = hip_y - shoulder_y
    left_arm_length = (
        np.linalg.norm(pixel_landmarks[LEFT_ELBOW] - pixel_landmarks[LEFT_SHOULDER])
        + np.linalg.norm(pixel_landmarks[LEFT_WRIST] - pixel_landmarks[LEFT_ELBOW])
    )
    right_arm_length = (
        np.linalg.norm(pixel_landmarks[RIGHT_ELBOW] - pixel_landmarks[RIGHT_SHOULDER])
        + np.linalg.norm(pixel_landmarks[RIGHT_WRIST] - pixel_landmarks[RIGHT_ELBOW])
    )

    return (
        torso_height > 30
        and shoulder_width > 32
        and hip_width > 18
        and left_arm_length > torso_height * 0.55
        and right_arm_length > torso_height * 0.55
    )

def has_reliable_lower_body(raw_landmarks, pixel_landmarks):
    
    for landmark_id in REQUIRED_LOWER_BODY_LANDMARKS:
        landmark = raw_landmarks[landmark_id]
        if float(getattr(landmark, 'visibility', 0.0)) < MIN_BODY_VISIBILITY:
            return False

    shoulder_y = (pixel_landmarks[LEFT_SHOULDER][1] + pixel_landmarks[RIGHT_SHOULDER][1]) / 2
    ankle_y = max(pixel_landmarks[LEFT_ANKLE][1], pixel_landmarks[RIGHT_ANKLE][1])
    return ankle_y - shoulder_y > 90

def classify_body_actions(landmarks, lower_body_visible):
    
    shoulder_y = (landmarks[LEFT_SHOULDER][1] + landmarks[RIGHT_SHOULDER][1]) / 2
    hip_y = (landmarks[LEFT_HIP][1] + landmarks[RIGHT_HIP][1]) / 2
    torso_height = max(1.0, hip_y - shoulder_y)

    left_side_raise = (
        landmarks[LEFT_WRIST][0] < landmarks[LEFT_SHOULDER][0] - torso_height * 0.35
        and landmarks[LEFT_WRIST][1] <= landmarks[LEFT_SHOULDER][1] + torso_height * 0.45
        and landmarks[LEFT_ELBOW][0] < landmarks[LEFT_SHOULDER][0] - torso_height * 0.12
    )
    right_side_raise = (
        landmarks[RIGHT_WRIST][0] > landmarks[RIGHT_SHOULDER][0] + torso_height * 0.35
        and landmarks[RIGHT_WRIST][1] <= landmarks[RIGHT_SHOULDER][1] + torso_height * 0.45
        and landmarks[RIGHT_ELBOW][0] > landmarks[RIGHT_SHOULDER][0] + torso_height * 0.12
    )
    left_leg_raise = lower_body_visible and (
        landmarks[LEFT_KNEE][1] < landmarks[RIGHT_KNEE][1] - torso_height * 0.25
        and landmarks[LEFT_ANKLE][1] < landmarks[RIGHT_ANKLE][1] - torso_height * 0.18
    )
    right_leg_raise = lower_body_visible and (
        landmarks[RIGHT_KNEE][1] < landmarks[LEFT_KNEE][1] - torso_height * 0.25
        and landmarks[RIGHT_ANKLE][1] < landmarks[LEFT_ANKLE][1] - torso_height * 0.18
    )
    return [left_side_raise, right_side_raise, left_leg_raise, right_leg_raise]

class BodyControlNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.name = name
        self.drawing = mp.solutions.drawing_utils
        self.body_detector = mp_pose.Pose(
            static_image_mode=False,
            min_tracking_confidence=0.7,
            min_detection_confidence=0.7)
        self.running = True
        self.is_running = False
        self.lock = threading.RLock()
        self.fps = fps.FPS()
        signal.signal(signal.SIGINT, self.shutdown)

        self.move_finish = True
        self.stop_flag = False
        self.left_hand_count = []
        self.right_hand_count = []
        self.left_leg_count = []
        self.right_leg_count = []

        self.detect_status = [0, 0, 0, 0]
        self.move_status = [0, 0, 0, 0]
        self.last_status = 0
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=1)
        self.image_sub = None
        self.image_qos = QoSProfile(depth=1)

        self.debug = to_bool(declare_parameter_if_not_declared(self, 'debug', False))
        self.enable_display = to_bool(declare_parameter_if_not_declared(self, 'enable_display', True))

        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, 'ros_robot_controller/set_buzzer', 1)
        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)

        self.mecanum_pub.publish(Twist())

        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        if self.debug:
            self.enter_srv_callback(Trigger.Request(), Trigger.Response())
            request = SetBool.Request()
            request.data = True
            self.set_running_srv_callback(request, SetBool.Response())
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.running = False

    def reset_state(self):
        self.move_finish = True
        self.stop_flag = False
        self.left_hand_count = []
        self.right_hand_count = []
        self.left_leg_count = []
        self.right_leg_count = []
        self.detect_status = [0, 0, 0, 0]
        self.move_status = [0, 0, 0, 0]
        self.last_status = 0
        with self.image_queue.mutex:
            self.image_queue.queue.clear()
        self.mecanum_pub.publish(Twist())

    def reset_detection_history(self):
        self.left_hand_count = []
        self.right_hand_count = []
        self.left_leg_count = []
        self.right_leg_count = []
        self.detect_status = [0, 0, 0, 0]

    def set_servos(self, *servos, duration=0.05):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for servo_id, position in servos:
            state = PWMServoState()
            state.id = [int(servo_id)]
            state.position = [int(position)]
            msg.state.append(state)
        self.pwm_pub.publish(msg)

    def set_enter_pose(self):
        self.set_servos([SERVO_PITCH, PITCH_INIT],
                        [SERVO_YAW, YAW_INIT],
                        [SERVO_ARM, ARM_INIT],
                        [SERVO_GRIPPER, GRIP_OPEN],
                        duration=0.3)

    def set_exit_pose(self):
        self.set_servos([SERVO_PITCH, SERVO_CENTER],
                        [SERVO_YAW, SERVO_CENTER],
                        [SERVO_ARM, ARM_EXIT],
                        [SERVO_GRIPPER, SERVO_CENTER],
                        duration=EXIT_POSE_DURATION)

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'body control enter')
        with self.lock:
            self.is_running = False
            self.reset_state()
            if self.image_sub is None:
                self.image_sub = self.create_subscription(
                    Image, 'usb_cam/image_raw', self.image_callback, self.image_qos)
            self.set_enter_pose()
        response.success = True
        response.message = 'Enter succeeded'
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'body control exit')
        try:
            if self.image_sub is not None:
                self.destroy_subscription(self.image_sub)
                self.image_sub = None
        except Exception as e:
            self.get_logger().error(str(e))
        with self.lock:
            self.is_running = False
            self.reset_state()
            self.set_exit_pose()
            time.sleep(EXIT_POSE_DURATION)
        response.success = True
        response.message = 'Exit succeeded'
        return response

    def set_running_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'set_running')
        with self.lock:
            self.is_running = request.data
            if not self.is_running:
                self.mecanum_pub.publish(Twist())
                self.move_finish = True
                self.move_status = [0, 0, 0, 0]
        response.success = True
        response.message = 'Running state set successfully'
        return response

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():

            self.image_queue.get()

        self.image_queue.put(rgb_image)

    def move(self, twist, duration):
        """只发 /controller/cmd_vel，持续 duration 秒后停车。"""
        with self.lock:
            is_running = self.is_running
        if not is_running:
            self.mecanum_pub.publish(Twist())
            self.move_finish = True
            return
        self.mecanum_pub.publish(twist)
        time.sleep(duration)
        self.mecanum_pub.publish(Twist())
        time.sleep(0.1)
        self.stop_flag = True
        self.move_finish = True

    def buzzer_warn(self):
        msg = BuzzerState()
        msg.enable = True
        _bc = BuzzerControl()
        _bc.freq = 1900
        _bc.on_time = 0.2
        _bc.off_time = 0.01
        _bc.repeat = 1
        msg.data = [_bc]
        self.buzzer_pub.publish(msg)

    def image_proc(self, image, control_enabled=True):
        image_flip = cv2.flip(cv2.cvtColor(image, cv2.COLOR_RGB2BGR), 1)
        results = self.body_detector.process(image)
        if results is not None and results.pose_landmarks is not None:
            raw_landmarks = results.pose_landmarks.landmark
            landmarks = get_joint_landmarks(image, raw_landmarks)
            if control_enabled and self.move_finish:
                if is_face_only_detection(raw_landmarks, landmarks, image.shape):
                    self.reset_detection_history()
                else:
                    twist = Twist()
                    distance_list = joint_distance(landmarks)

                    if distance_list[0] < 1:
                        self.detect_status[0] = 1
                    if distance_list[1] < 1:
                        self.detect_status[1] = 1
                    if 0 < distance_list[2] < 2:
                        self.detect_status[2] = 1
                    if 0 < distance_list[3] < 2:
                        self.detect_status[3] = 1

                    self.left_hand_count.append(self.detect_status[0])
                    self.right_hand_count.append(self.detect_status[1])
                    self.left_leg_count.append(self.detect_status[2])
                    self.right_leg_count.append(self.detect_status[3])

                    if len(self.left_hand_count) == STABLE_ACTION_WINDOW:
                        count = [sum(self.left_hand_count), 
                                 sum(self.right_hand_count), 
                                 sum(self.left_leg_count), 
                                 sum(self.right_leg_count)]

                        self.left_hand_count = []
                        self.right_hand_count = []
                        self.left_leg_count = []
                        self.right_leg_count = []
                    
                        if self.stop_flag:
                            if count[self.last_status - 1] <= 1:
                                self.stop_flag = False
                                self.move_status = [0, 0, 0, 0]
                                self.buzzer_warn()
                        else:
                            if count[0] >= STABLE_ACTION_COUNT:
                                self.move_status[0] = 1
                            if count[1] >= STABLE_ACTION_COUNT:
                                self.move_status[1] = 1
                            if count[2] >= STABLE_ACTION_COUNT:
                                self.move_status[2] = 1
                            if count[3] >= STABLE_ACTION_COUNT:
                                self.move_status[3] = 1

                            # 抬左手→前进 · 抬右手→后退 · 抬左脚→左转 · 抬右脚→右转
                            if self.move_status[0]:
                                self.move_finish = False
                                self.last_status = 1
                                twist.linear.x = 0.15
                                threading.Thread(target=self.move, args=(twist, 1.0), daemon=True).start()
                            elif self.move_status[1]:
                                self.move_finish = False
                                self.last_status = 2
                                twist.linear.x = -0.15
                                threading.Thread(target=self.move, args=(twist, 1.0), daemon=True).start()
                            elif self.move_status[2]:
                                self.move_finish = False
                                self.last_status = 3
                                twist.angular.z = 0.5
                                threading.Thread(target=self.move, args=(twist, 1.0), daemon=True).start()
                            elif self.move_status[3]:
                                self.move_finish = False
                                self.last_status = 4
                                twist.angular.z = -0.5
                                threading.Thread(target=self.move, args=(twist, 1.0), daemon=True).start()
                self.detect_status = [0, 0, 0, 0]
            
            result_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            self.drawing.draw_landmarks(
                result_image,
                results.pose_landmarks,
                mp_pose.POSE_CONNECTIONS)
            return cv2.flip(result_image, 1)
        else:
            return image_flip

    def main(self):
        while self.running:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                if not self.running:
                    break
                else:
                    continue
            try:
                with self.lock:
                    is_running = self.is_running
                if not is_running:
                    continue
                result_image = self.image_proc(np.copy(image), is_running)
            except BaseException as e:
                self.get_logger().info('\033[1;32m%s\033[0m' % e)
                result_image = cv2.flip(cv2.cvtColor(image, cv2.COLOR_RGB2BGR), 1)
            self.fps.update()
            result_image = self.fps.show_fps(result_image)
            if self.enable_display:
                cv2.imshow(self.name, result_image)
                key = cv2.waitKey(1)
                if key == ord('q') or key == 27:
                    self.mecanum_pub.publish(Twist())
                    self.running = False

        if self.enable_display:
            cv2.destroyAllWindows()
        rclpy.shutdown()

def main():
    node = BodyControlNode('body_control')
    rclpy.spin(node)
    try:
        node.set_exit_pose()
        time.sleep(EXIT_POSE_DURATION)
    except Exception:
        pass
    node.destroy_node()

if __name__ == "__main__":
    main()
