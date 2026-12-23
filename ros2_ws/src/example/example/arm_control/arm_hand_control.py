import cv2
import math
import os
import queue
import threading
import time
import numpy as np
import rclpy
import mediapipe as mp
from rclpy.node import Node
from rclpy.qos import QoSProfile
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool, Trigger
from ros_robot_controller_msgs.msg import BuzzerState, BuzzerControl, SetPWMServoState, PWMServoState

SERVO_PITCH = 4  # tilt 点头
SERVO_YAW = 3  # pan 摇头
SERVO_ARM = 1
SERVO_GRIPPER = 2

PITCH_INIT, PITCH_MIN, PITCH_MAX = 1800, 900, 2100
YAW_INIT,   YAW_MIN,   YAW_MAX   = 1500, 1000, 2000
ARM_INIT,   ARM_MIN,   ARM_MAX   = 1200, 1100, 1900
GRIP_OPEN,  GRIP_CLOSE = 1500, 2200
SERVO_CENTER = 1500
ARM_EXIT = 1200
EXIT_POSE_DURATION = 0.3
ROCK_ARM_UP = 1800
ROCK_ARM_DOWN = 1200
ROCK_ARM_MOVE_DURATION = 0.3
ROCK_GRIPPER_OPEN = 1800
ROCK_GRIPPER_CLOSE = 1500
ROCK_GRIPPER_ACTION_DURATION = 0.15
ROCK_GRIPPER_CYCLES = 2
MOVE_LINEAR_SPEED = 0.2
MOVE_DISTANCE = 0.1
MOVE_DISTANCE_DURATION = MOVE_DISTANCE / MOVE_LINEAR_SPEED
MOVE_STOP_DURATION = 0.5
TURN_ANGULAR_SPEED = 1.3
FULL_TURN_DURATION = 2.0 * math.pi / TURN_ANGULAR_SPEED
SWAY_ANGULAR_SPEED = 1.75
SWAY_SEGMENT_DURATION = 0.35
SWAY_CYCLES = 2
GRIPPER_ACTION_DURATION = 0.05
GESTURE_RECOGNITION_COOLDOWN = 0.5
STABLE_GESTURE_FRAMES = 5
GESTURE_PRIORITY = ('rock', 'one', 'two', 'ok', 'open', 'close')

def to_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).lower() in ('1', 'true', 'yes', 'on')

def vector_2d_angle(v1, v2):

    v1, v2 = np.asarray(v1), np.asarray(v2)
    d = np.linalg.norm(v1) * np.linalg.norm(v2)
    if d < 1e-8:
        return 65535.0
    cos = v1.dot(v2) / d
    sin = np.cross(v1, v2) / d
    return float(np.degrees(np.arctan2(sin, cos)))

def hand_angle(landmarks):

    angles = []

    angles.append(vector_2d_angle(
        (landmarks[4][0] - landmarks[0][0], landmarks[4][1] - landmarks[0][1]),
        (landmarks[2][0] - landmarks[0][0], landmarks[2][1] - landmarks[0][1])))

    angles.append(vector_2d_angle(
        (landmarks[0][0] - landmarks[6][0], landmarks[0][1] - landmarks[6][1]),
        (landmarks[7][0] - landmarks[8][0], landmarks[7][1] - landmarks[8][1])))

    angles.append(vector_2d_angle(
        (landmarks[0][0] - landmarks[10][0], landmarks[0][1] - landmarks[10][1]),
        (landmarks[11][0] - landmarks[12][0], landmarks[11][1] - landmarks[12][1])))

    angles.append(vector_2d_angle(
        (landmarks[0][0] - landmarks[14][0], landmarks[0][1] - landmarks[14][1]),
        (landmarks[15][0] - landmarks[16][0], landmarks[15][1] - landmarks[16][1])))

    angles.append(vector_2d_angle(
        (landmarks[0][0] - landmarks[18][0], landmarks[0][1] - landmarks[18][1]),
        (landmarks[19][0] - landmarks[20][0], landmarks[19][1] - landmarks[20][1])))
    return [abs(a) for a in angles]

def is_thumb_extended(landmarks):

    mcp_angle = abs(vector_2d_angle(
        (landmarks[1][0] - landmarks[2][0], landmarks[1][1] - landmarks[2][1]),
        (landmarks[3][0] - landmarks[2][0], landmarks[3][1] - landmarks[2][1])))
    ip_angle = abs(vector_2d_angle(
        (landmarks[2][0] - landmarks[3][0], landmarks[2][1] - landmarks[3][1]),
        (landmarks[4][0] - landmarks[3][0], landmarks[4][1] - landmarks[3][1])))
    return mcp_angle >= 120.0 and ip_angle >= 140.0

def classify_gesture(angle_list, landmarks=None):

    THR_ANGLE = 65.
    THR_ANGLE_S = 49.
    THR_ANGLE_THUMB = 10.

    a = angle_list
    if 65535.0 in a:
        return 'none'
    if (a[0] > THR_ANGLE_THUMB and a[1] > THR_ANGLE and a[2] > THR_ANGLE and
            a[3] > THR_ANGLE and a[4] > THR_ANGLE):
        return 'close'
    if (a[0] > 5 and a[1] < THR_ANGLE_S and a[2] > THR_ANGLE and
            a[3] > THR_ANGLE and a[4] > THR_ANGLE):
        return 'one'
    if (a[0] > THR_ANGLE_THUMB and a[1] < THR_ANGLE_S and a[2] < THR_ANGLE_S and
            a[3] > THR_ANGLE and a[4] > THR_ANGLE):
        return 'two'

    thumb_open = is_thumb_extended(landmarks) if landmarks is not None else a[0] < THR_ANGLE_S
    if (thumb_open and a[1] < THR_ANGLE_S and a[2] > THR_ANGLE and
            a[3] > THR_ANGLE and a[4] < THR_ANGLE_S):
        return 'rock'
    if (a[0] > THR_ANGLE_THUMB and a[1] > THR_ANGLE and a[2] < THR_ANGLE_S and
            a[3] < THR_ANGLE_S and a[4] < THR_ANGLE_S):
        return 'ok'
    if (a[0] < THR_ANGLE_S and a[1] < THR_ANGLE_S and a[2] < THR_ANGLE_S and
            a[3] < THR_ANGLE_S and a[4] < THR_ANGLE_S):
        return 'open'
    return 'none'

class ArmHandControl(Node):
    def __init__(self):
        super().__init__('arm_hand_control', namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.bridge = CvBridge()
        self.declare_parameter('enable_display', True)
        self.declare_parameter('debug', False)
        self.image_topic = 'usb_cam/image_raw'
        self.enable_display = to_bool(self.get_parameter('enable_display').value)
        self.debug = to_bool(self.get_parameter('debug').value)

        self.lock = threading.RLock()
        self.motion_lock = threading.RLock()
        self.is_running = False
        self.image_sub = None
        self.image_qos = QoSProfile(depth=1)

        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.buzzer_pub = self.create_publisher(
            BuzzerState, 'ros_robot_controller/set_buzzer', 1)

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=2,
            model_complexity=0,
            min_detection_confidence=0.75,
            min_tracking_confidence=0.75)
        self.mp_draw = mp.solutions.drawing_utils

        self.last_grip = GRIP_OPEN

        self.hand_gesture_buf = {}
        self.hand_gesture_stable = {}
        self.gesture_stable = 'none'

        self.active_motion = 'stop'
        self.motion_running = False
        self.current_digit_gesture = 'none'
        self.digit_ready = True
        self.rock_action_ready = True
        self.next_gesture_ready_at = 0.0

        self.img_w, self.img_h = 640, 480

        self.image_queue = queue.Queue(maxsize=1)
        self.last_image_time = None
        self.image_warn_timer = self.create_timer(5.0, self.check_image_timeout)
        self.running = True

        self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)

        threading.Thread(target=self.main_loop, daemon=True).start()
        if self.debug:
            self.enter_srv_callback(Trigger.Request(), Trigger.Response())
            request = SetBool.Request()
            request.data = True
            self.set_running_srv_callback(request, SetBool.Response())

        if self.enable_display and not os.environ.get('DISPLAY'):
            self.get_logger().warn('DISPLAY is empty, cv2.imshow may not open a window')
        self.get_logger().info(f'subscribing image topic: {self.image_topic}')
        self.get_logger().info('\033[1;32mArmHandControl ready\033[0m')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def set_servos(self, *servos, duration=0.05):

        msg = SetPWMServoState()
        msg.duration = float(duration)
        for s in servos:
            st = PWMServoState()
            st.id = [int(s[0])]
            st.position = [int(s[1])]
            msg.state.append(st)
        self.pwm_pub.publish(msg)

    def publish_velocity(self, linear_x=0.0, angular_z=0.0):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.mecanum_pub.publish(twist)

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

    def stop_chassis(self):
        with self.motion_lock:
            self.active_motion = 'stop'
            self.motion_running = False
        self.publish_velocity()

    def reset_digit_gesture_state(self):
        with self.motion_lock:
            self.current_digit_gesture = 'none'
            self.digit_ready = True
            self.rock_action_ready = True
            self.next_gesture_ready_at = 0.0

    def set_gesture_ready_after_action(self, action_duration=0.0):

        with self.motion_lock:
            self.next_gesture_ready_at = max(
                self.next_gesture_ready_at,
                time.monotonic() + max(0.0, action_duration) + GESTURE_RECOGNITION_COOLDOWN,
            )
            self.current_digit_gesture = 'none'
            self.digit_ready = True

    def reset_gesture_state(self):
        self.hand_gesture_buf.clear()
        self.hand_gesture_stable.clear()
        self.gesture_stable = 'none'

    def get_hand_key(self, handedness, index, seen_keys):
        if handedness and handedness.classification:
            key = handedness.classification[0].label
        else:
            key = f'hand_{index}'
        if key in seen_keys:
            key = f'{key}_{index}'
        return key

    def update_hand_gesture(self, hand_key, gesture):
        gesture_buf = self.hand_gesture_buf.setdefault(hand_key, [])
        gesture_buf.append(gesture)
        if len(gesture_buf) > STABLE_GESTURE_FRAMES:
            gesture_buf.pop(0)

        if (len(gesture_buf) == STABLE_GESTURE_FRAMES and
                all(g == gesture for g in gesture_buf)):
            stable_gesture = gesture
        else:
            stable_gesture = 'none'
        self.hand_gesture_stable[hand_key] = stable_gesture
        return stable_gesture

    def select_control_gesture(self, stable_gestures):
        for gesture in GESTURE_PRIORITY:
            if gesture in stable_gestures:
                return gesture
        return 'none'

    def is_control_active(self):
        with self.lock:
            return self.running and self.is_running

    def sleep_while_control_active(self, duration):
        end_time = time.time() + duration
        while time.time() < end_time:
            if not self.is_control_active():
                return False
            time.sleep(0.02)
        return True

    def finish_motion(self, motion_name, completed):
        self.publish_velocity()
        with self.motion_lock:
            self.motion_running = False
            if self.active_motion == motion_name:
                self.active_motion = 'stop'
        if completed:
            self.set_gesture_ready_after_action()
            self.buzzer_warn()

    def move_forward_then_backward(self):

        completed = False
        try:
            self.publish_velocity(linear_x=MOVE_LINEAR_SPEED)
            if not self.sleep_while_control_active(MOVE_DISTANCE_DURATION):
                return
            self.publish_velocity()
            if not self.sleep_while_control_active(MOVE_STOP_DURATION):
                return
            self.publish_velocity(linear_x=-MOVE_LINEAR_SPEED)
            if not self.sleep_while_control_active(MOVE_DISTANCE_DURATION):
                return
            completed = True
        finally:
            self.finish_motion('forward_backward', completed)

    def rotate_left_right_sequence(self):

        completed = False
        try:
            for _ in range(SWAY_CYCLES):
                self.publish_velocity(angular_z=SWAY_ANGULAR_SPEED)
                if not self.sleep_while_control_active(SWAY_SEGMENT_DURATION):
                    return
                self.publish_velocity(angular_z=-SWAY_ANGULAR_SPEED)
                if not self.sleep_while_control_active(SWAY_SEGMENT_DURATION):
                    return
            completed = True
        finally:
            self.finish_motion('left_right_sequence', completed)

    def rotate_one_turn(self):

        completed = False
        try:
            self.publish_velocity(angular_z=TURN_ANGULAR_SPEED)
            completed = self.sleep_while_control_active(FULL_TURN_DURATION)
        finally:
            self.finish_motion('full_turn', completed)

    def rock_arm_action(self):

        completed = False
        try:
            self.set_servos([SERVO_ARM, ROCK_ARM_UP], duration=ROCK_ARM_MOVE_DURATION)
            if not self.sleep_while_control_active(ROCK_ARM_MOVE_DURATION):
                return

            for _ in range(ROCK_GRIPPER_CYCLES):
                self.set_servos(
                    [SERVO_GRIPPER, ROCK_GRIPPER_OPEN],
                    duration=ROCK_GRIPPER_ACTION_DURATION)
                if not self.sleep_while_control_active(ROCK_GRIPPER_ACTION_DURATION):
                    return
                self.set_servos(
                    [SERVO_GRIPPER, ROCK_GRIPPER_CLOSE],
                    duration=ROCK_GRIPPER_ACTION_DURATION)
                if not self.sleep_while_control_active(ROCK_GRIPPER_ACTION_DURATION):
                    return

            self.set_servos([SERVO_ARM, ROCK_ARM_DOWN], duration=ROCK_ARM_MOVE_DURATION)
            completed = self.sleep_while_control_active(ROCK_ARM_MOVE_DURATION)
        finally:
            self.finish_motion('rock_arm', completed)

    def handle_chassis_gesture(self, gesture):
        digit_gesture = gesture if gesture in ('one', 'two', 'ok', 'rock') else 'none'
        with self.motion_lock:
            now = time.monotonic()
            previous_digit = self.current_digit_gesture
            if digit_gesture == 'none':
                self.current_digit_gesture = 'none'
                self.digit_ready = True
                self.rock_action_ready = True
                allowed = False
            else:
                if digit_gesture != previous_digit:
                    self.current_digit_gesture = digit_gesture
                    self.digit_ready = True
                if (
                        self.digit_ready
                        and not self.motion_running
                        and (digit_gesture != 'rock' or self.rock_action_ready)
                        and now >= self.next_gesture_ready_at):
                    self.digit_ready = False
                    if digit_gesture == 'rock':
                        self.rock_action_ready = False
                    allowed = True
                else:
                    allowed = False

        if not allowed:
            return

        if digit_gesture == 'one':
            with self.motion_lock:
                if self.motion_running:
                    return
                self.active_motion = 'forward_backward'
                self.motion_running = True
            threading.Thread(
                target=self.move_forward_then_backward,
                daemon=True).start()
        elif digit_gesture == 'two':
            with self.motion_lock:
                if self.motion_running:
                    return
                self.active_motion = 'left_right_sequence'
                self.motion_running = True
            threading.Thread(
                target=self.rotate_left_right_sequence,
                daemon=True).start()
        elif digit_gesture == 'ok':
            self.stop_chassis()
            with self.motion_lock:
                if self.motion_running:
                    return
                self.motion_running = True
                self.active_motion = 'full_turn'
            threading.Thread(target=self.rotate_one_turn, daemon=True).start()
        elif digit_gesture == 'rock':
            with self.motion_lock:
                if self.motion_running:
                    return
                self.motion_running = True
                self.active_motion = 'rock_arm'
            threading.Thread(target=self.rock_arm_action, daemon=True).start()

    def is_motion_running(self):
        with self.motion_lock:
            return self.motion_running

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

    def reset_state(self):
        self.last_grip = GRIP_OPEN
        self.reset_gesture_state()
        self.stop_chassis()
        self.reset_digit_gesture_state()
        with self.image_queue.mutex:
            self.image_queue.queue.clear()

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'arm hand control enter')
        with self.lock:
            self.is_running = False
            self.last_image_time = None
            self.reset_state()
            if self.image_sub is None:
                self.image_sub = self.create_subscription(
                    Image, self.image_topic, self.image_callback, self.image_qos)
            self.set_enter_pose()
        response.success = True
        response.message = 'Enter succeeded'
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'arm hand control exit')
        try:
            if self.image_sub is not None:
                self.destroy_subscription(self.image_sub)
                self.image_sub = None
        except Exception as e:
            self.get_logger().error(str(e))
        with self.lock:
            self.is_running = False
            self.last_image_time = None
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
                self.reset_gesture_state()
                self.stop_chassis()
        response.success = True
        response.message = 'Running state set successfully'
        return response

    def image_callback(self, ros_img):
        self.last_image_time = time.time()
        cv_img = self.bridge.imgmsg_to_cv2(ros_img, 'bgr8')
        if self.image_queue.full():
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                pass
        self.image_queue.put(cv_img)

    def check_image_timeout(self):
        if self.image_sub is None:
            return
        if self.last_image_time is None:
            self.get_logger().warn(f'waiting for image on {self.image_topic}')
            return
        if time.time() - self.last_image_time > 5.0:
            self.get_logger().warn(f'no image received recently on {self.image_topic}')

    def main_loop(self):
        while self.running:
            try:
                img = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                continue

            with self.lock:
                is_running = self.is_running

            if not is_running:
                if self.enable_display:
                    cv2.imshow('Arm Hand Control', img)
                    key = cv2.waitKey(1) & 0xFF
                    if key == 27 or key == ord('q'):
                        self.running = False
                        break
                continue

            self.img_h, self.img_w = img.shape[:2]
            img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            results = self.hands.process(img_rgb)

            hand_found = False
            gesture_labels = []
            if results.multi_hand_landmarks:
                seen_hand_keys = set()
                frame_stable_gestures = []
                handedness_list = results.multi_handedness or []
                for index, hand_lms in enumerate(results.multi_hand_landmarks):
                    handedness = handedness_list[index] if index < len(handedness_list) else None
                    hand_key = self.get_hand_key(handedness, index, seen_hand_keys)
                    seen_hand_keys.add(hand_key)

                    self.mp_draw.draw_landmarks(
                        img, hand_lms, self.mp_hands.HAND_CONNECTIONS)

                    pixels = [(int(lm.x * self.img_w), int(lm.y * self.img_h))
                              for lm in hand_lms.landmark]

                    cx = int((pixels[0][0] + pixels[2][0] + pixels[9][0] + pixels[17][0]) / 4)
                    cy = int((pixels[0][1] + pixels[2][1] + pixels[9][1] + pixels[17][1]) / 4)

                    angles = hand_angle(pixels)
                    gesture = classify_gesture(angles, pixels)
                    stable_gesture = self.update_hand_gesture(hand_key, gesture)
                    if stable_gesture != 'none':
                        frame_stable_gestures.append(stable_gesture)

                    cv2.circle(img, (cx, cy), 6, (0, 255, 255), -1)
                    gesture_labels.append((stable_gesture, cx, cy))
                    hand_found = True

                for hand_key in list(self.hand_gesture_buf.keys()):
                    if hand_key not in seen_hand_keys:
                        self.hand_gesture_buf.pop(hand_key, None)
                        self.hand_gesture_stable.pop(hand_key, None)
                self.gesture_stable = self.select_control_gesture(frame_stable_gestures)

            if not hand_found:
                self.reset_gesture_state()
                self.handle_chassis_gesture('none')

            with self.lock:
                is_running = self.is_running

            gripper_gesture = self.gesture_stable in ('open', 'close')
            if is_running and gripper_gesture:
                self.handle_chassis_gesture('none')
            elif is_running:
                self.handle_chassis_gesture(self.gesture_stable)

            if is_running and self.is_motion_running():
                pass
            elif is_running and self.gesture_stable == 'open':
                if (
                        self.last_grip != GRIP_CLOSE
                        and time.monotonic() >= self.next_gesture_ready_at):
                    self.get_logger().info('\033[1;32mGesture: open → gripper CLOSE\033[0m')
                    self.set_servos(
                        [SERVO_GRIPPER, GRIP_CLOSE], duration=GRIPPER_ACTION_DURATION)
                    self.last_grip = GRIP_CLOSE
                    self.set_gesture_ready_after_action(GRIPPER_ACTION_DURATION)
                    self.buzzer_warn()
            elif is_running and self.gesture_stable == 'close':
                if (
                        self.last_grip != GRIP_OPEN
                        and time.monotonic() >= self.next_gesture_ready_at):
                    self.get_logger().info('\033[1;32mGesture: close → gripper OPEN\033[0m')
                    self.set_servos(
                        [SERVO_GRIPPER, GRIP_OPEN], duration=GRIPPER_ACTION_DURATION)
                    self.last_grip = GRIP_OPEN
                    self.set_gesture_ready_after_action(GRIPPER_ACTION_DURATION)
                    self.buzzer_warn()

            img = cv2.flip(img, 1)
            for gesture, cx, cy in gesture_labels:
                text_size, _ = cv2.getTextSize(
                    gesture, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
                text_x = min(max(0, self.img_w - cx - 1 + 12), self.img_w - text_size[0])
                text_y = min(max(text_size[1], cy), self.img_h - 1)
                cv2.putText(img, gesture, (text_x, text_y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

            if self.enable_display:
                cv2.imshow('Arm Hand Control', img)
                key = cv2.waitKey(1) & 0xFF
                if key == 27 or key == ord('q'):
                    self.running = False
                    break

        if self.enable_display:
            cv2.destroyAllWindows()

def main():
    rclpy.init()
    node = ArmHandControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop_chassis()
            node.set_exit_pose()
            time.sleep(EXIT_POSE_DURATION)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
