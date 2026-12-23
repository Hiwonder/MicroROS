import os
import threading
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from sdk.pid import PID
from std_srvs.srv import SetBool, Trigger

from ros_robot_controller_msgs.msg import PWMServoState, SetPWMServoState

SERVO_PITCH = 4  # tilt 点头
SERVO_YAW = 3  # pan 摇头
SERVO_ARM = 1
SERVO_GRIPPER = 2

PITCH_INIT, PITCH_MIN, PITCH_MAX = 1800, 1000, 2000
YAW_INIT, YAW_MIN, YAW_MAX = 1500, 800, 1900
ARM_INIT = 1200
GRIP_OPEN = 1500
SERVO_CENTER = 1500
ARM_EXIT = 1200
EXIT_POSE_DURATION = 0.3
DEAD_ZONE_X, DEAD_ZONE_Y = 15, 10
DETECTION_WIDTH = 320
FACE_SMOOTH_ALPHA_STABLE = 0.35
FACE_SMOOTH_ALPHA_FAST = 0.58
FAST_TRACK_ERROR = 80.0
FACE_LOST_RESET_TIME = 0.35
SERVO_UPDATE_INTERVAL = 0.06
SERVO_COMMAND_DURATION = 0.02
DISPLAY_INTERVAL = 1.0 / 30.0
FACE_BOX_HOLD_TIME = 0.25
SERVO_MIN_STEP = 2
SERVO_MAX_YAW_STEP = 26
SERVO_MAX_PITCH_STEP = 20

qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

def to_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).lower() in ('1', 'true', 'yes', 'on')

class FaceTrackNode(Node):
    def __init__(self):
        super().__init__('face_track', namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.declare_parameter('enable_display', True)
        self.declare_parameter('debug', False)
        self.image_topic = 'usb_cam/image_raw'
        self.enable_display = to_bool(self.get_parameter('enable_display').value)
        self.debug = to_bool(self.get_parameter('debug').value)

        self.pid_yaw = PID(P=0.25, I=0.000, D=0.000)
        self.pid_pitch = PID(P=0.10, I=0.000, D=0.000)

        self.pitch_pos = PITCH_INIT
        self.yaw_pos = YAW_INIT
        self.last_sent_pitch = PITCH_INIT
        self.last_sent_yaw = YAW_INIT
        self.last_servo_update = 0.0
        self.last_face_seen_at = 0.0
        self.filtered_face_center = None

        self.lock = threading.RLock()
        self.bridge = CvBridge()
        self.running = True
        self.is_running = False
        self.last_image_time = None
        self.image_qos = qos
        self.image_lock = threading.RLock()
        self.detector_lock = threading.RLock()
        self.latest_image = None
        self.latest_face_box = None
        self.latest_face_box_at = 0.0
        self.image_sub = None
        self.face_detection = None

        self.pwm_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)

        self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.image_warn_timer = self.create_timer(5.0, self.check_image_timeout)

        threading.Thread(target=self.tracking_loop, daemon=True).start()
        threading.Thread(target=self.main_loop, daemon=True).start()
        if self.debug:
            self.enter_srv_callback(Trigger.Request(), Trigger.Response())
            request = SetBool.Request()
            request.data = True
            self.set_running_srv_callback(request, SetBool.Response())

        if self.enable_display and not os.environ.get('DISPLAY'):
            self.get_logger().warn('DISPLAY is empty, cv2.imshow may not open a window')
        self.get_logger().info(f'subscribing image topic: {self.image_topic}')
        self.get_logger().info('\033[1;32mFaceTrackNode ready\033[0m')

    def get_node_state(self, request, response):
        response.success = True
        return response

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

    def reset_track_state(self, *, clear_image=True):
        self.pid_pitch.clear()
        self.pid_yaw.clear()
        self.pitch_pos = PITCH_INIT
        self.yaw_pos = YAW_INIT
        self.last_sent_pitch = PITCH_INIT
        self.last_sent_yaw = YAW_INIT
        self.last_servo_update = 0.0
        self.last_face_seen_at = 0.0
        self.filtered_face_center = None
        with self.image_lock:
            if clear_image:
                self.latest_image = None
            self.latest_face_box = None
            self.latest_face_box_at = 0.0

    def open_face_detection(self):
        with self.detector_lock:
            if self.face_detection is None:
                self.face_detection = mp.solutions.face_detection.FaceDetection(
                    model_selection=0,
                    min_detection_confidence=0.5)

    def close_face_detection(self):
        with self.detector_lock:
            detector = self.face_detection
            self.face_detection = None
            if detector is not None:
                detector.close()

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'face track enter')
        with self.lock:
            self.is_running = False
            self.last_image_time = None
            self.reset_track_state()
        if self.image_sub is None:
            self.image_sub = self.create_subscription(
                Image, self.image_topic, self.image_callback, self.image_qos)
        self.open_face_detection()
        with self.lock:
            self.set_enter_pose()
        response.success = True
        response.message = 'Enter succeeded'
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'face track exit')
        with self.lock:
            self.is_running = False
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
        self.close_face_detection()
        with self.lock:
            self.last_image_time = None
            self.reset_track_state()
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
                self.pid_pitch.clear()
                self.pid_yaw.clear()
        response.success = True
        response.message = 'Running state set successfully'
        return response

    def image_callback(self, ros_img):
        self.last_image_time = time.time()
        cv_img = self.bridge.imgmsg_to_cv2(ros_img, 'bgr8')
        cv_img = cv2.flip(cv_img, 1)
        with self.image_lock:
            self.latest_image = cv_img

    def check_image_timeout(self):
        if self.image_sub is None:
            return
        if self.last_image_time is None:
            self.get_logger().warn(f'waiting for image on {self.image_topic}')
            return
        if time.time() - self.last_image_time > 5.0:
            self.get_logger().warn(f'no image received recently on {self.image_topic}')

    def select_face(self, detections, image_width, image_height):
        best_face = None
        best_area = 0.0
        for detection in detections:
            box = detection.location_data.relative_bounding_box
            x1 = int(max(0.0, box.xmin) * image_width)
            y1 = int(max(0.0, box.ymin) * image_height)
            x2 = int(min(1.0, box.xmin + box.width) * image_width)
            y2 = int(min(1.0, box.ymin + box.height) * image_height)
            w = x2 - x1
            h = y2 - y1
            if w <= 0 or h <= 0:
                continue
            area = float(w * h)
            if area > best_area:
                best_area = area
                best_face = (x1, y1, w, h)
        return best_face

    def detect_face(self, image):
        image_height, image_width = image.shape[:2]
        scale = 1.0
        detect_image = image
        if image_width > DETECTION_WIDTH:
            scale = DETECTION_WIDTH / float(image_width)
            detect_height = max(1, int(image_height * scale))
            detect_image = cv2.resize(image, (DETECTION_WIDTH, detect_height))

        detect_height, detect_width = detect_image.shape[:2]
        rgb_image = cv2.cvtColor(detect_image, cv2.COLOR_BGR2RGB)
        rgb_image.flags.writeable = False
        with self.detector_lock:
            detector = self.face_detection
            if detector is None:
                return None
            results = detector.process(rgb_image)
        if not results.detections:
            return None

        face_box = self.select_face(results.detections, detect_width, detect_height)
        if face_box is None or scale == 1.0:
            return face_box

        x, y, w, h = face_box
        inv_scale = 1.0 / scale
        return (int(x * inv_scale),
                int(y * inv_scale),
                int(w * inv_scale),
                int(h * inv_scale))

    def smooth_face_center(self, face_cx, face_cy, image_cx, image_cy):
        if self.filtered_face_center is None:
            self.filtered_face_center = [face_cx, face_cy]
        else:
            error = max(abs(face_cx - image_cx), abs(face_cy - image_cy))
            alpha = FACE_SMOOTH_ALPHA_FAST if error > FAST_TRACK_ERROR else FACE_SMOOTH_ALPHA_STABLE
            self.filtered_face_center[0] = (
                alpha * face_cx + (1.0 - alpha) * self.filtered_face_center[0])
            self.filtered_face_center[1] = (
                alpha * face_cy + (1.0 - alpha) * self.filtered_face_center[1])
        return self.filtered_face_center

    def handle_face_lost(self):
        if time.monotonic() - self.last_face_seen_at > FACE_LOST_RESET_TIME:
            self.filtered_face_center = None
            self.pid_pitch.clear()
            self.pid_yaw.clear()

    def limit_servo_step(self, step, max_step):
        if abs(step) < SERVO_MIN_STEP:
            return 0
        return int(np.clip(step, -max_step, max_step))

    def track_face(self, face_box, image_width, image_height):
        x, y, w, h = face_box
        face_cx = x + w / 2.0
        face_cy = y + h / 2.0
        self.last_face_seen_at = time.monotonic()

        image_cx = image_width / 2.0
        image_cy = image_height / 2.0
        face_cx, face_cy = self.smooth_face_center(face_cx, face_cy, image_cx, image_cy)

        now = time.monotonic()
        if now - self.last_servo_update < SERVO_UPDATE_INTERVAL:
            return
        self.last_servo_update = now

        target_x = image_cx if abs(face_cx - image_cx) < DEAD_ZONE_X else face_cx
        self.pid_yaw.SetPoint = image_cx
        self.pid_yaw.update(target_x)
        yaw_step = self.limit_servo_step(-self.pid_yaw.output, SERVO_MAX_YAW_STEP)

        target_y = image_cy if abs(face_cy - image_cy) < DEAD_ZONE_Y else face_cy
        self.pid_pitch.SetPoint = image_cy
        self.pid_pitch.update(target_y)
        pitch_step = self.limit_servo_step(self.pid_pitch.output, SERVO_MAX_PITCH_STEP)
        if yaw_step == 0 and pitch_step == 0:
            return

        self.yaw_pos = int(np.clip(self.yaw_pos + yaw_step, YAW_MIN, YAW_MAX))
        self.pitch_pos = int(np.clip(self.pitch_pos + pitch_step, PITCH_MIN, PITCH_MAX))
        if self.pitch_pos == self.last_sent_pitch and self.yaw_pos == self.last_sent_yaw:
            return

        self.last_sent_pitch = self.pitch_pos
        self.last_sent_yaw = self.yaw_pos
        self.set_servos([SERVO_PITCH, self.pitch_pos],
                        [SERVO_YAW, self.yaw_pos],
                        duration=SERVO_COMMAND_DURATION)

    def draw_overlay(self, image, face_box):
        image_height, image_width = image.shape[:2]
        center = (image_width // 2, image_height // 2)
        cv2.drawMarker(image, center, (255, 255, 0), cv2.MARKER_CROSS, 24, 2)
        if face_box is None:
            cv2.putText(image, 'no face', (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 0, 255), 3)
            return image

        x, y, w, h = face_box
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
        return image

    def tracking_loop(self):
        while self.running and rclpy.ok():
            with self.lock:
                is_running = self.is_running
            if not is_running:
                time.sleep(0.02)
                continue

            with self.image_lock:
                image = None if self.latest_image is None else self.latest_image.copy()
            if image is None:
                time.sleep(0.02)
                continue

            image_height, image_width = image.shape[:2]
            face_box = self.detect_face(image)
            now = time.monotonic()
            if face_box is not None:
                with self.image_lock:
                    self.latest_face_box = face_box
                    self.latest_face_box_at = now
                with self.lock:
                    if self.is_running:
                        self.track_face(face_box, image_width, image_height)
            else:
                self.handle_face_lost()
                with self.image_lock:
                    if now - self.latest_face_box_at > FACE_BOX_HOLD_TIME:
                        self.latest_face_box = None

            sleep_time = max(0.0, SERVO_UPDATE_INTERVAL - (time.monotonic() - now))
            if sleep_time > 0:
                time.sleep(sleep_time)

    def main_loop(self):
        while self.running and rclpy.ok():
            start_time = time.time()
            with self.image_lock:
                image = None if self.latest_image is None else self.latest_image.copy()
                face_box = self.latest_face_box
                face_box_at = self.latest_face_box_at
            if image is None:
                time.sleep(0.02)
                continue
            if time.monotonic() - face_box_at > FACE_BOX_HOLD_TIME:
                face_box = None

            with self.lock:
                is_running = self.is_running

            if not is_running:
                if self.enable_display:
                    cv2.imshow('Face Track', image)
                    key = cv2.waitKey(1) & 0xFF
                    if key == 27 or key == ord('q'):
                        self.running = False
                        break
                time.sleep(DISPLAY_INTERVAL)
                continue

            result_image = self.draw_overlay(image, face_box)

            if self.enable_display:
                cv2.imshow('Face Track', result_image)
                key = cv2.waitKey(1) & 0xFF
                if key == 27 or key == ord('q'):
                    self.running = False
                    break
            end_time = time.time()
            dt_time = end_time - start_time
            if dt_time < DISPLAY_INTERVAL:
                time.sleep(DISPLAY_INTERVAL - dt_time)

        if self.enable_display:
            cv2.destroyAllWindows()

    def destroy_node(self):
        self.running = False
        try:
            self.set_exit_pose()
            time.sleep(EXIT_POSE_DURATION)
        except Exception:
            pass
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
        self.close_face_detection()
        super().destroy_node()

def main():
    rclpy.init()
    node = FaceTrackNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
