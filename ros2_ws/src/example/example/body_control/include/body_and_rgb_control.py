import os
import cv2
import time
import queue
import rclpy
import signal
import threading
import numpy as np
import faulthandler
import sdk.fps as fps
import mediapipe as mp
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from sdk.common import vector_2d_angle
from geometry_msgs.msg import Twist
from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl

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

STABLE_ACTION_WINDOW = 4
STABLE_ACTION_COUNT = 3
AKIMBO_ENTER_COUNT = 5


def get_joint_landmarks(img, landmarks):
    h, w, _ = img.shape
    landmarks = [(lm.x * w, lm.y * h) for lm in landmarks]
    return np.array(landmarks)


def joint_angle(landmarks):
    angle_list = []
    left_hand_angle1 = vector_2d_angle(
        landmarks[LEFT_SHOULDER] - landmarks[LEFT_ELBOW],
        landmarks[LEFT_WRIST] - landmarks[LEFT_ELBOW])
    angle_list.append(int(left_hand_angle1))

    left_hand_angle2 = vector_2d_angle(
        landmarks[LEFT_HIP] - landmarks[LEFT_SHOULDER],
        landmarks[LEFT_WRIST] - landmarks[LEFT_SHOULDER])
    angle_list.append(int(left_hand_angle2))

    right_hand_angle1 = vector_2d_angle(
        landmarks[RIGHT_SHOULDER] - landmarks[RIGHT_ELBOW],
        landmarks[RIGHT_WRIST] - landmarks[RIGHT_ELBOW])
    angle_list.append(int(right_hand_angle1))

    right_hand_angle2 = vector_2d_angle(
        landmarks[RIGHT_HIP] - landmarks[RIGHT_SHOULDER],
        landmarks[RIGHT_WRIST] - landmarks[RIGHT_SHOULDER])
    angle_list.append(int(right_hand_angle2))

    return angle_list


def is_akimbo(angle_list):
    """双手叉腰。"""
    return (
        -150 < angle_list[0] < -90
        and -30 < angle_list[1] < -10
        and 90 < angle_list[2] < 150
        and 10 < angle_list[3] < 30
    )


def joint_distance(landmarks):
    distance_list = []

    d1 = landmarks[LEFT_HIP] - landmarks[LEFT_SHOULDER]
    d2 = landmarks[LEFT_HIP] - landmarks[LEFT_WRIST]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1 / dis2, 1))

    d1 = landmarks[RIGHT_HIP] - landmarks[RIGHT_SHOULDER]
    d2 = landmarks[RIGHT_HIP] - landmarks[RIGHT_WRIST]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1 / dis2, 1))

    d1 = landmarks[LEFT_HIP] - landmarks[LEFT_ANKLE]
    d2 = landmarks[LEFT_ANKLE] - landmarks[LEFT_KNEE]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1 / dis2, 1))

    d1 = landmarks[RIGHT_HIP] - landmarks[RIGHT_ANKLE]
    d2 = landmarks[RIGHT_ANKLE] - landmarks[RIGHT_KNEE]
    dis1 = d1[0]**2 + d1[1]**2
    dis2 = d2[0]**2 + d2[1]**2
    distance_list.append(round(dis1 / dis2, 1))

    return distance_list


class BodyControlNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.name = name
        self.drawing = mp.solutions.drawing_utils
        self.body_detector = mp_pose.Pose(
            static_image_mode=False,
            min_tracking_confidence=0.7,
            min_detection_confidence=0.7)

        signal.signal(signal.SIGINT, self.shutdown)
        self.fps = fps.FPS()

        self.running = True
        self.move_finish = True
        self.stop_flag = False
        self.count_akimbo = 0
        self.can_control = False
        self.left_hand_count = []
        self.right_hand_count = []
        self.left_leg_count = []
        self.right_leg_count = []

        self.detect_status = [0, 0, 0, 0]
        self.move_status = [0, 0, 0, 0]
        self.last_status = 0
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)

        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, 'ros_robot_controller/set_buzzer', 1)

        self.mecanum_pub.publish(Twist())

        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start (hands on hips to start)')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.running = False

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():
            self.image_queue.get()
        self.image_queue.put(rgb_image)

    def move(self, twist, duration):
        """只发 /controller/cmd_vel。"""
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

    def image_proc(self, image):
        image_flip = cv2.flip(cv2.cvtColor(image, cv2.COLOR_RGB2BGR), 1)
        results = self.body_detector.process(image)
        if results is not None and results.pose_landmarks is not None:
            twist = Twist()
            landmarks = get_joint_landmarks(image, results.pose_landmarks.landmark)
            angle_list = joint_angle(landmarks)

            # 叉腰启动：稳定后蜂鸣一声，进入可控
            if is_akimbo(angle_list):
                self.count_akimbo += 1
            else:
                self.count_akimbo = 0

            if not self.can_control and self.count_akimbo >= AKIMBO_ENTER_COUNT:
                self.can_control = True
                self.count_akimbo = 0
                self.buzzer_warn()
                self.get_logger().info('\033[1;32m%s\033[0m' % 'hands on hips confirmed, body control started')

            status_text = 'READY' if self.can_control else 'AKIMBO TO START'
            cv2.putText(
                image, status_text, (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (0, 255, 0) if self.can_control else (0, 165, 255), 2)

            if self.can_control and self.move_finish and not is_akimbo(angle_list):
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
                    count = [
                        sum(self.left_hand_count),
                        sum(self.right_hand_count),
                        sum(self.left_leg_count),
                        sum(self.right_leg_count),
                    ]

                    self.left_hand_count = []
                    self.right_hand_count = []
                    self.left_leg_count = []
                    self.right_leg_count = []

                    if self.stop_flag:
                        if count[self.last_status - 1] <= 2:
                            self.stop_flag = False
                            self.move_status = [0, 0, 0, 0]
                            self.buzzer_warn()
                    else:
                        if count[0] > 2:
                            self.move_status[0] = 1
                        if count[1] > 2:
                            self.move_status[1] = 1
                        if count[2] > 2:
                            self.move_status[2] = 1
                        if count[3] > 2:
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
            self.result_publisher.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))
            return cv2.flip(result_image, 1)

        self.result_publisher.publish(self.bridge.cv2_to_imgmsg(image_flip, "bgr8"))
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
                result_image = self.image_proc(np.copy(image))
            except BaseException as e:
                self.get_logger().info('\033[1;32m%s\033[0m' % e)
                result_image = cv2.flip(cv2.cvtColor(image, cv2.COLOR_RGB2BGR), 1)
            self.fps.update()
            result_image = self.fps.show_fps(result_image)
            cv2.imshow(self.name, result_image)
            key = cv2.waitKey(1)
            if key == ord('q') or key == 27:
                self.mecanum_pub.publish(Twist())
                self.running = False
        rclpy.shutdown()


def main():
    node = BodyControlNode('body_control')
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
