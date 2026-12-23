import warnings
# MediaPipe/protobuf noise; correlated with callback stalls if left unchecked.
warnings.filterwarnings(
    'ignore',
    message='.*SymbolDatabase.GetPrototype\\(\\) is deprecated.*',
)

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import time
import math
import threading
import queue
import mediapipe as mp
from std_srvs.srv import SetBool, Trigger
from sdk.common import Heart
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState, BuzzerState, BuzzerControl


class GestureControlNode(Node):

    def __init__(self):
        super().__init__('gesture_control_node')
        self.declare_parameter('debug', False)
        self.declare_parameter('display', False)
        # Open-loop move: speed * (duration + duration_comp)
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('linear_duration', 1.0)
        self.declare_parameter('linear_duration_comp', 0.0)
        # Open-loop turn: angular.z for (turn_duration + left/right_comp)
        # Ideal one-rev time ≈ 2*pi/turn_speed; comps shorten/lengthen if over/under.
        self.declare_parameter('turn_speed', 1.0)
        self.declare_parameter('turn_duration', 0.0)  # 0 → auto 2*pi/turn_speed
        self.declare_parameter('turn_duration_comp_left', -1.5)   # gesture 3, +az
        self.declare_parameter('turn_duration_comp_right', -1.5)  # gesture 4, -az
        self.declare_parameter('motion_cooldown', 1.2)

        self.debug = bool(self.get_parameter('debug').value)
        self.display = bool(self.get_parameter('display').value)
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.linear_duration = float(self.get_parameter('linear_duration').value)
        self.linear_duration_comp = float(self.get_parameter('linear_duration_comp').value)
        self.turn_speed = float(self.get_parameter('turn_speed').value)
        turn_duration = float(self.get_parameter('turn_duration').value)
        self.turn_duration_comp_left = float(
            self.get_parameter('turn_duration_comp_left').value)
        self.turn_duration_comp_right = float(
            self.get_parameter('turn_duration_comp_right').value)
        self.motion_cooldown = float(self.get_parameter('motion_cooldown').value)
        if turn_duration > 1e-6:
            self.turn_duration = turn_duration
        else:
            self.turn_duration = (2.0 * math.pi / self.turn_speed) if self.turn_speed > 1e-6 else 6.28

        self.bridge = CvBridge()

        self._srv_group = ReentrantCallbackGroup()
        self._img_group = MutuallyExclusiveCallbackGroup()

        self.image_sub = self.create_subscription(
            Image, 'usb_cam/image_raw', self.image_callback, 10,
            callback_group=self._img_group)
        self.cmd_vel_pub = self.create_publisher(Twist, 'controller/cmd_vel', 10)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            model_complexity=0,
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5)
        self.mp_drawing = mp.solutions.drawing_utils

        self.pwm_servo_pub = self.create_publisher(
            SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.buzzer_pub = self.create_publisher(
            BuzzerState, 'ros_robot_controller/set_buzzer', 1)

        Heart(self, self.get_name() + '/heartbeat', 5, self._on_heartbeat_timeout)

        self.gesture_num = None
        self.results_lock = False
        self.results_list = []
        self.stable_count = 5
        self.gesture_control_enabled = False
        self.gesture_game_active = False
        # After a motion, require "no gesture" before the next one (avoids 2nd fire).
        self._gesture_armed = True
        self._motion_cooldown_until = 0.0
        self._debug_auto_timer = None
        self._control_thread = None
        self._motion_abort = threading.Event()
        self._frame_queue = queue.Queue(maxsize=1)
        self._worker_stop = threading.Event()
        self._worker = threading.Thread(target=self._process_loop, daemon=True)
        self._worker.start()

        self.create_service(
            Trigger, '~/enter', self.enter_srv_callback,
            callback_group=self._srv_group)
        self.create_service(
            Trigger, '~/exit', self.exit_srv_callback,
            callback_group=self._srv_group)
        self.create_service(
            SetBool, '~/set_running', self.set_running_srv_callback,
            callback_group=self._srv_group)

        self.get_logger().info(
            f'\033[1;32mstart (debug={self.debug}, display={self.display}, '
            f'turn={self.turn_speed:.2f}rad/s '
            f'L={self.turn_duration + self.turn_duration_comp_left:.2f}s '
            f'R={self.turn_duration + self.turn_duration_comp_right:.2f}s)\033[0m')
        if self.debug:
            self._debug_auto_timer = self.create_timer(
                1.0, self._debug_auto_start, callback_group=self._srv_group)

    def _on_heartbeat_timeout(self, _heart):
        if self.debug:
            return
        self.exit_srv_callback(request=Trigger.Request(), response=Trigger.Response())

    def _debug_auto_start(self):
        if self._debug_auto_timer is not None:
            self._debug_auto_timer.cancel()
            self.destroy_timer(self._debug_auto_timer)
            self._debug_auto_timer = None
        self.enter_srv_callback(Trigger.Request(), Trigger.Response())
        req = SetBool.Request()
        req.data = True
        self.set_running_srv_callback(req, SetBool.Response())

    def _publish_stop(self, times=8):
        self._motion_abort.set()
        stop = Twist()
        for _ in range(times):
            try:
                self.cmd_vel_pub.publish(stop)
            except Exception:
                break
            time.sleep(0.02)

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'gesture enter')
        self.gesture_game_active = True
        self.gesture_control_enabled = False
        self.results_lock = False
        self.results_list = []
        self.gesture_num = None
        self._gesture_armed = True
        self._motion_cooldown_until = 0.0
        self._motion_abort.set()
        self._publish_stop()
        self.set_servo_position(1, 1200, 2.0)
        self.set_servo_position(2, 1500, 2.0)
        self.set_servo_position(3, 1500, 2.0)
        self.set_servo_position(4, 1200, 2.0)
        response.success = True
        response.message = "Enter succeeded"
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'gesture exit')
        self.gesture_game_active = False
        self.gesture_control_enabled = False
        self.results_lock = False
        self.results_list = []
        self.gesture_num = None
        self._gesture_armed = True
        self._publish_stop()
        self.set_servo_position(1, 1200, 2.0)
        self.set_servo_position(2, 1500, 2.0)
        self.set_servo_position(3, 1500, 2.0)
        self.set_servo_position(4, 1500, 2.0)
        response.success = True
        response.message = "Exit succeeded"
        return response

    def set_running_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % f'set_running {request.data}')
        self.gesture_control_enabled = request.data
        if not request.data:
            self.results_lock = False
            self.results_list = []
            self.gesture_num = None
            self._publish_stop()
        else:
            self._gesture_armed = True
            self._motion_cooldown_until = 0.0
            self._motion_abort.clear()
        response.success = True
        response.message = "Running state set successfully"
        return response

    def set_servo_position(self, servo_id, position, duration=0.0):
        servo_state = PWMServoState()
        servo_state.id = [servo_id]
        servo_state.position = [position]
        set_pwm_servo_state_msg = SetPWMServoState()
        set_pwm_servo_state_msg.state = [servo_state]
        set_pwm_servo_state_msg.duration = duration
        self.pwm_servo_pub.publish(set_pwm_servo_state_msg)

    def buzzer_beep(self):
        msg = BuzzerState()
        msg.enable = True
        bc = BuzzerControl()
        bc.freq = 1900
        bc.on_time = 0.15
        bc.off_time = 0.01
        bc.repeat = 1
        msg.data = [bc]
        self.buzzer_pub.publish(msg)

    def vector_2d_angle(self, v1, v2):
        v1_x, v1_y = v1[0], v1[1]
        v2_x, v2_y = v2[0], v2[1]
        try:
            angle_ = math.degrees(math.acos(
                (v1_x * v2_x + v1_y * v2_y) / (
                    ((v1_x ** 2 + v1_y ** 2) ** 0.5) *
                    ((v2_x ** 2 + v2_y ** 2) ** 0.5))))
        except Exception:
            angle_ = 65535.0
        if angle_ > 180.0:
            angle_ = 65535.0
        return angle_

    def hand_angle(self, hand_):
        angle_list = []
        angle_list.append(self.vector_2d_angle(
            ((int(hand_[0][0]) - int(hand_[2][0])), (int(hand_[0][1]) - int(hand_[2][1]))),
            ((int(hand_[3][0]) - int(hand_[4][0])), (int(hand_[3][1]) - int(hand_[4][1])))))
        angle_list.append(self.vector_2d_angle(
            ((int(hand_[0][0]) - int(hand_[6][0])), (int(hand_[0][1]) - int(hand_[6][1]))),
            ((int(hand_[7][0]) - int(hand_[8][0])), (int(hand_[7][1]) - int(hand_[8][1])))))
        angle_list.append(self.vector_2d_angle(
            ((int(hand_[0][0]) - int(hand_[10][0])), (int(hand_[0][1]) - int(hand_[10][1]))),
            ((int(hand_[11][0]) - int(hand_[12][0])), (int(hand_[11][1]) - int(hand_[12][1])))))
        angle_list.append(self.vector_2d_angle(
            ((int(hand_[0][0]) - int(hand_[14][0])), (int(hand_[0][1]) - int(hand_[14][1]))),
            ((int(hand_[15][0]) - int(hand_[16][0])), (int(hand_[15][1]) - int(hand_[16][1])))))
        angle_list.append(self.vector_2d_angle(
            ((int(hand_[0][0]) - int(hand_[18][0])), (int(hand_[0][1]) - int(hand_[18][1]))),
            ((int(hand_[19][0]) - int(hand_[20][0])), (int(hand_[19][1]) - int(hand_[20][1])))))
        return angle_list

    def gesture(self, angle_list):
        gesture_num = 0
        thr_angle = 65.0
        thr_angle_s = 49.0
        thr_angle_thumb = 53.0
        if 65535.0 not in angle_list:
            if (angle_list[0] > 5) and (angle_list[1] < thr_angle_s) and (
                    angle_list[2] > thr_angle) and (angle_list[3] > thr_angle) and (
                    angle_list[4] > thr_angle):
                gesture_num = 1
            elif (angle_list[0] > thr_angle_thumb) and (angle_list[1] < thr_angle_s) and (
                    angle_list[2] < thr_angle_s) and (angle_list[3] > thr_angle) and (
                    angle_list[4] > thr_angle):
                gesture_num = 2
            elif (angle_list[0] > thr_angle_thumb) and (angle_list[1] < thr_angle_s) and (
                    angle_list[2] < thr_angle_s) and (angle_list[3] < thr_angle_s) and (
                    angle_list[4] > thr_angle):
                gesture_num = 3
            elif (angle_list[0] > thr_angle_thumb) and (angle_list[1] < thr_angle_s) and (
                    angle_list[2] < thr_angle_s) and (angle_list[3] < thr_angle_s) and (
                    angle_list[4] < thr_angle_s):
                gesture_num = 4
        return gesture_num

    def image_callback(self, msg):
        # Keep callback light so exit/set_running are never blocked by MediaPipe.
        try:
            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return
        if self._frame_queue.full():
            try:
                self._frame_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self._frame_queue.put_nowait(img)
        except queue.Full:
            pass

    def _run_timed_motion(self, twist, duration):
        """Publish twist for duration seconds, then stop burst."""
        duration = max(0.0, float(duration))
        t_end = time.time() + duration
        while time.time() < t_end:
            if (not self.gesture_control_enabled) or self._motion_abort.is_set():
                break
            self.cmd_vel_pub.publish(twist)
            time.sleep(0.05)
        stop = Twist()
        for _ in range(8):
            try:
                self.cmd_vel_pub.publish(stop)
            except Exception:
                break
            time.sleep(0.02)

    def _process_loop(self):
        while not self._worker_stop.is_set():
            try:
                img = self._frame_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            img_h, img_w = img.shape[:2]
            try:
                if self.gesture_control_enabled:
                    imgRGB = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                    results = self.hands.process(imgRGB)
                    if results.multi_hand_landmarks:
                        for hand_landmarks in results.multi_hand_landmarks:
                            self.mp_drawing.draw_landmarks(
                                img, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                            hand_local = [
                                (landmark.x * img_w, landmark.y * img_h)
                                for landmark in hand_landmarks.landmark]
                            if not hand_local:
                                continue
                            angle_list = self.hand_angle(hand_local)
                            gesture_results = self.gesture(angle_list)
                            cv2.putText(
                                img, str(gesture_results), (20, 50), 0, 2,
                                (255, 100, 0), 3)
                            if self.results_lock:
                                self.results_list = []
                            elif not gesture_results:
                                self._gesture_armed = True
                                self.results_list = []
                            elif self._gesture_armed and (
                                    time.time() >= self._motion_cooldown_until):
                                if self.results_list and gesture_results != self.results_list[-1]:
                                    self.results_list = []
                                self.results_list.append(gesture_results)
                                if len(self.results_list) >= self.stable_count:
                                    self._start_motion(self.results_list[-1])
                    else:
                        if not self.results_lock:
                            self._gesture_armed = True
                            self.results_list = []
            except Exception as e:
                self.get_logger().warn(f'gesture process error: {e}')
                self._publish_stop()
                self.results_lock = False
                self._gesture_armed = True

            if not self.gesture_game_active:
                continue
            try:
                self.result_publisher.publish(
                    self.bridge.cv2_to_imgmsg(img, encoding='bgr8'))
            except Exception:
                pass
            if self.display:
                try:
                    cv2.imshow('gesture_control', img)
                    cv2.waitKey(1)
                except Exception:
                    pass

    def _start_motion(self, gesture_num):
        if self._control_thread is not None and self._control_thread.is_alive():
            return
        self.gesture_num = gesture_num
        self.results_lock = True
        self._gesture_armed = False
        self.results_list = []
        self._motion_abort.clear()
        self.buzzer_beep()
        self._control_thread = threading.Thread(
            target=self.control_robot, daemon=True)
        self._control_thread.start()

    def control_robot(self):
        twist = Twist()
        if self.gesture_num == 1:
            twist.linear.x = self.linear_speed
            duration = self.linear_duration + self.linear_duration_comp
        elif self.gesture_num == 2:
            twist.linear.x = -self.linear_speed
            duration = self.linear_duration + self.linear_duration_comp
        elif self.gesture_num == 3:
            twist.angular.z = self.turn_speed
            duration = self.turn_duration + self.turn_duration_comp_left
        elif self.gesture_num == 4:
            twist.angular.z = -self.turn_speed
            duration = self.turn_duration + self.turn_duration_comp_right
        else:
            self.results_lock = False
            self._gesture_armed = True
            return

        self.get_logger().info(
            f'motion gesture={self.gesture_num} '
            f'lx={twist.linear.x:.2f} az={twist.angular.z:.2f} '
            f'duration={duration:.2f}s')
        try:
            self._run_timed_motion(twist, duration)
        finally:
            try:
                self.cmd_vel_pub.publish(Twist())
            except Exception:
                pass
            self._motion_cooldown_until = time.time() + self.motion_cooldown
            self.results_lock = False

    def destroy_node(self):
        self._worker_stop.set()
        self._publish_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GestureControlNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._publish_stop()
        except Exception:
            pass
        try:
            executor.shutdown()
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
