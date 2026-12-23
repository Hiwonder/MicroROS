import math
import time
import cv2
import queue
import rclpy
import threading
import numpy as np
import sdk.pid as pid
import sdk.common as common
from rclpy.node import Node
from sdk.common import Heart
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from interfaces.srv import SetInt64, SetFloat64List
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

CAR_WIDTH = 0.4

ENTER_POSE = [1200, 2450, 1300, 1500]  # id 1-4 · arm/grip/pan/tilt
EXIT_POSE = [1200, 1500, 1500, 1500]

class LidarController(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.name = name
        self.declare_parameter('debug', False)
        self.declare_parameter('display', False)
        self.debug = bool(self.get_parameter('debug').value)
        self.display = bool(self.get_parameter('display').value)
        self.running_mode = 0
        self.threshold = 0.65
        self.scan_angle = math.radians(360)
        self.speed = 0.36
        self.last_act = 0
        self.timestamp = 0
        self.angle_data = []
        self._debug_auto_timer = None

        # 避障：进入/退出距离滞回 + 限速，避免边缘来回切
        self.turn_lock_scale = 0.22
        self.turn_w_gain = 5.5
        self.avoid_twist = Twist()
        self.avoid_turn_sign = 1.0  # +1 左转 / -1 右转
        self.avoid_exit_margin = 0.10       # enter=threshold, exit=threshold+margin
        self.avoid_clear_confirm = 2
        self.avoid_clear_count = 0
        self.avoid_w_max = 0.80             # rad/s cap (~46°/s)
        self.avoid_turn_timeout = 2.5
        self.avoid_turning = False
        self.avoid_turn_deadline = 0.0
        self.avoid_min_cluster = 3          # 孤立近点不触发常规避障
        self.avoid_emergency = 0.25         # 特别近的点立即停车/转向
        self.avoid_car_margin = 0.05        # 车宽半宽外安全余量

        # Snappier follow yaw/dist; still keep some D for stability.
        self.pid_yaw = pid.PID(4.8, 0, 0.05)
        self.pid_dist = pid.PID(2.0, 0.00, 0.06)
        self.pid_yaw_guard = pid.PID(2.2, 0, 0.04)
        self.track_angle = 0.0
        self.track_dist = None
        self.track_stamp = 0.0
        self.track_hold = 0.9
        self.track_half = math.radians(70)
        # Lock on one blob, but follow moving target a bit more loosely.
        self.track_gate_deg = 35.0
        self.track_gate_dist = 0.35
        self.track_jump_angle_deg = 22.0
        self.track_jump_dist = 0.22
        self.track_smooth_alpha = 0.28
        self.track_miss = 0
        self.track_miss_max = 10
        self.track_assoc_hold = 0.35        # 丢目标后仅保留关联，不驱动
        self.cluster_jump = 0.12            # 相邻点欧氏距离跳变分簇
        self.angle_deadband_deg = 4.0
        self.guard_deadband_deg = 10.0
        self.yaw_w_scale = 5.2
        self.guard_w_scale = 2.8
        # Follow stop + align (farther stay, hysteresis yaw).
        self.stay_dist = 0.42
        self.stay_dist_tol = 0.04
        self.align_angle_in_deg = 4.0
        self.align_angle_out_deg = 9.0
        self.align_yaw_w_scale = 3.6
        self.align_wz_slew = 0.85
        self.align_confirm = 2
        self.yaw_aligned = False
        self.align_out_count = 0
        self.last_wz = 0.0
        self.wz_slew = 1.2
        self._wz_stamp = None
        self.lock = threading.RLock()
        self.lidar_sub = None
        self.image_sub = None
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(2)
        self._display_running = True
        self.mecanum_pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.create_service(SetInt64, '~/set_running', self.set_running_srv_callback)
        self.heart = Heart(self, self.name + '/heartbeat', 5, self._on_heartbeat_timeout)
        self.create_service(SetFloat64List, '~/set_param', self.set_parameters_srv_callback)
        self.pwm_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.exit_allowed = True
        if self.display:
            threading.Thread(target=self._display_loop, daemon=True).start()
        self.get_logger().info(
            f'\033[1;32mstart (debug={self.debug}, display={self.display})\033[0m')
        if self.debug:
            self._debug_auto_timer = self.create_timer(1.0, self._debug_auto_start)

    def _on_heartbeat_timeout(self, heart):
        if self.debug:
            return
        if self.exit_allowed:
            self.exit_srv_callback(request=Trigger.Request(), response=Trigger.Response())

    def _debug_auto_start(self):
        if self._debug_auto_timer is not None:
            self._debug_auto_timer.cancel()
            self.destroy_timer(self._debug_auto_timer)
            self._debug_auto_timer = None
        self.enter_srv_callback(Trigger.Request(), Trigger.Response())

    def get_node_state(self, request, response):
        response.success = True
        return response

    def _display_loop(self):
        while self._display_running:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                continue
            cv2.imshow('lidar', cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            cv2.waitKey(1)

    def reset_value(self):
        self.running_mode = 0
        self.threshold = 0.65
        self.scan_angle = math.radians(90)
        self.speed = 0.36
        self.last_act = 0
        self.timestamp = 0
        self.pid_yaw.clear()
        self.pid_dist.clear()
        self.pid_yaw_guard.clear()
        self.track_angle = 0.0
        self.track_dist = None
        self.track_stamp = 0.0
        self.track_miss = 0
        self.yaw_aligned = False
        self.align_out_count = 0
        self.last_wz = 0.0
        self._wz_stamp = None
        self.avoid_twist = Twist()
        self.avoid_turn_sign = 1.0
        self.avoid_clear_count = 0
        self.avoid_turning = False
        self.avoid_turn_deadline = 0.0

    def _sector_clearance(self, lidar_data, a_lo, a_hi, max_r=1.8):
        """Higher score = more open space in [a_lo, a_hi] (radians)."""
        vals = []
        for i, dist in enumerate(lidar_data.ranges):
            a = lidar_data.angle_min + i * lidar_data.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if a_lo <= a <= a_hi:
                if np.isfinite(dist) and dist > 0.05:
                    vals.append(min(float(dist), max_r))
                elif not np.isfinite(dist):
                    vals.append(max_r)
        if not vals:
            return 0.0
        arr = np.asarray(vals, dtype=float)
        # Near-field clearance dominates; mean fills in overall openness.
        return 0.65 * float(np.percentile(arr, 25)) + 0.35 * float(np.mean(arr))

    def _pick_avoid_turn(self, lidar_data):
        """Turn toward the side with fewer / farther obstacles."""
        left = self._sector_clearance(
            lidar_data, math.radians(25), math.radians(135))
        right = self._sector_clearance(
            lidar_data, math.radians(-135), math.radians(-25))
        margin = 0.06
        if left > right + margin:
            self.avoid_turn_sign = 1.0
        elif right > left + margin:
            self.avoid_turn_sign = -1.0
        return self.avoid_turn_sign

    def _scan_xy(self, lidar_data):
        angs, dists = [], []
        for i, dist in enumerate(lidar_data.ranges):
            a = lidar_data.angle_min + i * lidar_data.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if np.isfinite(dist) and dist > 0.05:
                angs.append(a)
                dists.append(float(dist))
            elif not np.isfinite(dist):
                angs.append(a)
                dists.append(10.0)
        if not angs:
            return None, None
        return np.asarray(angs, dtype=float), np.asarray(dists, dtype=float)

    def _front_blocked_at_yaw(self, angs, dists, yaw, half, threshold):
        """After turning by yaw, is the car-width corridor still blocked?"""
        da = np.arctan2(np.sin(angs - yaw), np.cos(angs - yaw))
        in_front = np.abs(da) <= half
        if not np.any(in_front):
            return True
        half_w = CAR_WIDTH * 0.5 + self.avoid_car_margin
        lat = np.abs(dists * np.sin(da))
        hit = in_front & (dists <= threshold) & (lat <= half_w)
        return bool(np.any(hit))

    def _turn_angle_to_clear(self, lidar_data, half, threshold):
        """
        Signed yaw (rad) to clear forward corridor, or None if no path.
        Prefers the emptier side; adds a small margin past first clear heading.
        """
        angs, dists = self._scan_xy(lidar_data)
        if angs is None:
            return None

        if not self._front_blocked_at_yaw(angs, dists, 0.0, half, threshold):
            return 0.0

        prefer = self._pick_avoid_turn(lidar_data)
        step = math.radians(3.0)
        max_search = math.radians(170.0)
        margin = math.radians(10.0)

        for direction in (prefer, -prefer):
            yaw = 0.0
            while abs(yaw) < max_search:
                yaw += step * direction
                if not self._front_blocked_at_yaw(
                        angs, dists, yaw, half, threshold):
                    out = yaw + margin * direction
                    if abs(out) > max_search:
                        out = math.copysign(max_search, out)
                    self.avoid_turn_sign = float(direction)
                    return out

        return None

    def _front_min_valid(self, front):
        valid = front[np.isfinite(front) & (front > 0.05)]
        if valid.size == 0:
            return float('inf')
        return float(valid.min())

    def _front_has_obstacle_cluster(self, front, enter_r):
        """True if >= avoid_min_cluster consecutive near points (filters noise)."""
        near = np.isfinite(front) & (front > 0.05) & (front <= enter_r)
        run = best = 0
        for v in near:
            if v:
                run += 1
                if run > best:
                    best = run
            else:
                run = 0
        return best >= self.avoid_min_cluster

    def _front_is_clear(self, front, exit_r):
        return self._front_min_valid(front) > exit_r

    def _extract_front_points(self, lidar_data, half, max_dist):
        angs, dists = [], []
        for i, dist in enumerate(lidar_data.ranges):
            if not np.isfinite(dist) or dist <= 0.08 or dist >= max_dist:
                continue
            a = lidar_data.angle_min + i * lidar_data.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= half:
                angs.append(a)
                dists.append(float(dist))
        if not angs:
            return None, None
        return np.asarray(angs, dtype=float), np.asarray(dists, dtype=float)

    def _cluster_points(self, angs, dists):
        """Cluster by adjacent Euclidean jump; return [(dist, angle, size), ...]."""
        order = np.argsort(angs)
        angs = angs[order]
        dists = dists[order]
        clusters = []
        cur_a = [float(angs[0])]
        cur_d = [float(dists[0])]
        for i in range(1, len(angs)):
            x0 = cur_d[-1] * math.cos(cur_a[-1])
            y0 = cur_d[-1] * math.sin(cur_a[-1])
            x1 = float(dists[i]) * math.cos(float(angs[i]))
            y1 = float(dists[i]) * math.sin(float(angs[i]))
            if math.hypot(x1 - x0, y1 - y0) > self.cluster_jump:
                clusters.append((
                    float(np.mean(cur_d)), float(np.mean(cur_a)), len(cur_a)))
                cur_a = [float(angs[i])]
                cur_d = [float(dists[i])]
            else:
                cur_a.append(float(angs[i]))
                cur_d.append(float(dists[i]))
        clusters.append((float(np.mean(cur_d)), float(np.mean(cur_a)), len(cur_a)))
        return clusters

    def _pick_track_target(self, lidar_data, half, max_dist):
        """Cluster + associate; use real scan angles (not reconstructed index)."""
        angs, dists = self._extract_front_points(lidar_data, half, max_dist)
        if angs is None:
            return None, None
        clusters = self._cluster_points(angs, dists)
        if not clusters:
            return None, None

        locked = (
            self.track_dist is not None
            and (time.time() - self.track_stamp) < self.track_hold
        )
        if locked:
            gate_a = math.radians(self.track_gate_deg)
            best = None
            best_score = 1e9
            for d, a, n in clusters:
                d_ang = abs(a - self.track_angle)
                d_rng = abs(d - self.track_dist)
                if d_ang > gate_a:
                    continue
                if d_rng > self.track_gate_dist * 1.5 and d_ang > gate_a * 0.5:
                    continue
                score = 0.3 * d + 1.8 * d_ang + 1.0 * d_rng - 0.02 * n
                if score < best_score:
                    best_score = score
                    best = (d, a)
            return (best[0], best[1]) if best else (None, None)

        # Acquire: nearest solid cluster (prefer size>=2 when available).
        solid = [c for c in clusters if c[2] >= 2]
        pool = solid if solid else clusters
        d, a, _ = min(pool, key=lambda c: c[0] + 0.15 * abs(c[1]))
        return d, a

    def _smooth_track(self, dist, angle, alpha=None):
        if alpha is None:
            alpha = self.track_smooth_alpha
        if self.track_dist is None:
            self.track_dist = dist
            self.track_angle = angle
            self.track_stamp = time.time()
            self.track_miss = 0
            return self.track_dist, self.track_angle

        d_ang = abs(math.degrees(angle - self.track_angle))
        d_rng = abs(dist - self.track_dist)
        if d_ang > self.track_jump_angle_deg or d_rng > self.track_jump_dist:
            if d_ang > self.track_jump_angle_deg * 1.6 and d_rng > self.track_jump_dist * 1.4:
                # Too large a jump: reject, caller should stop driving.
                self.track_miss += 1
                return None, None
            alpha = alpha * 0.25

        self.track_dist = (1.0 - alpha) * self.track_dist + alpha * dist
        self.track_angle = (1.0 - alpha) * self.track_angle + alpha * angle
        self.track_stamp = time.time()
        self.track_miss = 0
        return self.track_dist, self.track_angle

    def _limit_wz(self, wz, deadzone=0.06):
        now = time.monotonic()
        if self._wz_stamp is None:
            dt = 0.1
        else:
            dt = max(0.01, min(0.2, now - self._wz_stamp))
        self._wz_stamp = now
        step = self.wz_slew * dt
        dw = common.set_range(wz - self.last_wz, -step, step)
        self.last_wz = self.last_wz + dw
        if abs(self.last_wz) < deadzone:
            self.last_wz = 0.0
        return self.last_wz

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'lidar enter')
        self.pwm_controller(ENTER_POSE)
        self.reset_value()
        self.exit_allowed = True
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        if self.lidar_sub is None:
            self.lidar_sub = self.create_subscription(LaserScan, 'scan', self.lidar_callback, qos)
        if self.image_sub is None:
            self.image_sub = self.create_subscription(
                Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.heart.heartbeat_stamp = 0
        response.success = True
        response.message = "Enter succeeded"
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'lidar exit')
        with self.lock:
            if not self.exit_allowed:
                response.success = True
                response.message = "Exit blocked"
                return response
            self.exit_allowed = False
            self.pwm_controller(EXIT_POSE)
            self.reset_value()
            self.mecanum_pub.publish(Twist())
            try:
                if self.lidar_sub is not None:
                    self.destroy_subscription(self.lidar_sub)
                    self.lidar_sub = None
                if self.image_sub is not None:
                    self.destroy_subscription(self.image_sub)
                    self.image_sub = None
            except Exception as e:
                self.get_logger().error(str(e))
            self.heart.heartbeat_stamp = 0
        response.success = True
        response.message = "Exit succeeded"
        return response

    def set_running_srv_callback(self, request, response):
        
        self.get_logger().info(str(request))
        new_running_mode = request.data
        self.get_logger().info('\033[1;32m%s\033[0m' % ("set_running " + str(new_running_mode)))
        if not 0 <= new_running_mode <= 3:
            response.success = False
            response.message = "Invalid running mode {}".format(new_running_mode)
        else:
            response.success = True
            response.message = "Running state set successfully"
            with self.lock:
                self.running_mode = new_running_mode
                self.pid_yaw.clear()
                self.pid_dist.clear()
                self.pid_yaw_guard.clear()
                self.track_angle = 0.0
                self.track_dist = None
                self.track_stamp = 0.0
                self.track_miss = 0
                self.yaw_aligned = False
                self.align_out_count = 0
                self.last_wz = 0.0
                self._wz_stamp = None
                self.timestamp = 0
                self.avoid_twist = Twist()
                self.avoid_clear_count = 0
                self.avoid_turning = False
                self.avoid_turn_deadline = 0.0
        self.mecanum_pub.publish(Twist())
        return response

    def set_parameters_srv_callback(self, request, response):
        
        new_parameters = request.data
        new_threshold, new_scan_angle, new_speed = new_parameters
        self.get_logger().info("\033[1;32mn_t:{:2f}, n_a:{:2f}, n_s:{:2f}\033[0m".format(new_threshold, new_scan_angle, new_speed))
        if not 0.3 <= new_threshold <= 1.5:
            response.success = False
            response.message = "New threshold ({:.2f}) is out of range (0.3 ~ 1.5)".format(new_threshold)
            return response
        if not 0 <= new_scan_angle <= 90:
            response.success = False
            response.message = "New scan angle ({:.2f}) is out of range (0 ~ 90)"
            return response
        if not new_speed > 0:
            response.success = False
            response.message = "Invalid speed"
            return response

        with self.lock:
            self.threshold = new_threshold
            self.scan_angle = math.radians(new_scan_angle)
            self.speed = new_speed
        response.success = True
        response.message = "Parameters set successfully"
        return response

    def pwm_controller(self, position_data):
        pwm_list = []
        msg = SetPWMServoState()
        msg.duration = 0.2
        for i in range(len(position_data)):
            pos = PWMServoState()
            pos.id = [i + 1]
            pos.position = [int(position_data[i])]
            pwm_list.append(pos)
        msg.state = pwm_list
        self.pwm_pub.publish(msg)

    def lidar_callback(self, lidar_data):
        # /scan：滤波后 LaserScan，角系 0=+x 前方、逆时针为正（见需求规格 §6）
        twist = Twist()
        with self.lock:
            # 跟随/警卫用更宽前向窗；避障仍用 self.scan_angle
            if self.running_mode in (2, 3):
                half = self.track_half
            else:
                half = self.scan_angle / 2.0
            left_vals = []
            right_vals = []
            for i, dist in enumerate(lidar_data.ranges):
                a = lidar_data.angle_min + i * lidar_data.angle_increment
                a = math.atan2(math.sin(a), math.cos(a))
                if 0.0 <= a <= half:
                    left_vals.append(dist)
                elif -half <= a < 0.0:
                    right_vals.append(dist)

            # 从前向两侧展开：left[0]/right[0] 靠近前方
            left_range = np.array(left_vals, dtype=float)
            right_range = np.array(right_vals[::-1], dtype=float)

            if self.running_mode == 1:
                front = np.append(right_range[::-1], left_range)
                enter_r = self.threshold
                exit_r = self.threshold + self.avoid_exit_margin
                front_min = self._front_min_valid(front)
                emergency = front_min <= self.avoid_emergency
                blocked = emergency or self._front_has_obstacle_cluster(
                    front, enter_r)
                clear_go = self._front_is_clear(front, exit_r)
                w_max = self.avoid_w_max

                if self.avoid_turning:
                    now = time.monotonic()
                    if now > self.avoid_turn_deadline:
                        # 单次转向超时：停车等待，避免狭窄环境空转
                        self.avoid_turning = False
                        self.avoid_clear_count = 0
                        self.last_act = 0
                        self.last_wz = 0.0
                        self.mecanum_pub.publish(Twist())
                    elif clear_go:
                        self.avoid_clear_count += 1
                        if self.avoid_clear_count >= self.avoid_clear_confirm:
                            self.avoid_turning = False
                            self.avoid_clear_count = 0
                            self.last_act = 0
                            twist.linear.x = self.speed
                            twist.angular.z = 0.0
                            self.last_wz = 0.0
                            self.avoid_twist = twist
                            self.mecanum_pub.publish(twist)
                        else:
                            # 接近可通行：同向慢转，继续确认
                            twist.linear.x = 0.0
                            twist.angular.z = w_max * self.avoid_turn_sign * 0.4
                            self.last_wz = twist.angular.z
                            self.avoid_twist = twist
                            self.mecanum_pub.publish(twist)
                    else:
                        self.avoid_clear_count = 0
                        # 保留转向方向，每帧按前方空旷程度调速
                        scale = 1.0
                        if front_min > enter_r * 0.85:
                            scale = 0.5
                        twist.linear.x = 0.0
                        twist.angular.z = w_max * self.avoid_turn_sign * scale
                        self.last_wz = twist.angular.z
                        self.avoid_twist = twist
                        self.mecanum_pub.publish(twist)
                elif blocked:
                    turn = self._turn_angle_to_clear(
                        lidar_data, half, exit_r)
                    if turn is None:
                        # 无路可走：停车等待
                        self.avoid_turning = False
                        self.last_act = 0
                        self.last_wz = 0.0
                        self.mecanum_pub.publish(Twist())
                    elif abs(turn) < 1e-3:
                        self.last_act = 0
                        twist.linear.x = self.speed
                        twist.angular.z = 0.0
                        self.last_wz = 0.0
                        self.avoid_twist = twist
                        self.mecanum_pub.publish(twist)
                    else:
                        sign = 1.0 if turn >= 0.0 else -1.0
                        self.avoid_turn_sign = sign
                        self.avoid_turning = True
                        self.avoid_clear_count = 0
                        dt = abs(turn) / max(w_max, 1e-3)
                        self.avoid_turn_deadline = time.monotonic() + min(
                            self.avoid_turn_timeout, max(dt, 0.15) + 0.25)
                        self.last_act = 1
                        twist.linear.x = 0.0
                        twist.angular.z = w_max * sign
                        self.last_wz = twist.angular.z
                        self.avoid_twist = twist
                        self.mecanum_pub.publish(twist)
                else:
                    self.last_act = 0
                    twist.linear.x = self.speed
                    twist.angular.z = 0.0
                    self.last_wz = 0.0
                    self.avoid_twist = twist
                    self.mecanum_pub.publish(twist)
            elif self.running_mode == 2:
                max_dist = max(self.threshold * 1.5, 1.2)
                dist, angle = self._pick_track_target(
                    lidar_data, half, max_dist)
                if dist is not None:
                    dist, angle = self._smooth_track(dist, angle)
                    if dist is None:
                        # 目标跳变过大：停车确认，不沿用旧目标开车
                        self.last_wz = 0.0
                        self.mecanum_pub.publish(Twist())
                        return
                else:
                    # 丢目标立即停车；短暂保留关联，不刷新观测时间
                    self.last_wz = 0.0
                    self.pid_yaw.clear()
                    self.pid_dist.clear()
                    self.align_out_count = 0
                    if time.time() - self.track_stamp > self.track_assoc_hold:
                        self.track_dist = None
                        self.track_miss = 0
                        self.yaw_aligned = False
                    self.mecanum_pub.publish(Twist())
                    return

                stay = self.stay_dist
                at_stay = abs(stay - dist) <= self.stay_dist_tol
                too_close = dist < (stay - self.stay_dist_tol)
                ang_deg = abs(math.degrees(angle))

                if at_stay or too_close:
                    old_slew = self.wz_slew
                    self.wz_slew = self.align_wz_slew
                    w_lim = self.speed * self.align_yaw_w_scale
                    if too_close and not at_stay:
                        self.pid_dist.update(stay - dist)
                        twist.linear.x = common.set_range(
                            self.pid_dist.output, -self.speed * 0.45, 0.0)
                    else:
                        twist.linear.x = 0.0
                        self.pid_dist.clear()

                    if self.yaw_aligned:
                        if ang_deg > self.align_angle_out_deg:
                            self.align_out_count += 1
                            if self.align_out_count >= self.align_confirm:
                                self.yaw_aligned = False
                                self.align_out_count = 0
                        else:
                            self.align_out_count = 0
                    else:
                        self.align_out_count = 0
                        if ang_deg <= self.align_angle_in_deg:
                            self.yaw_aligned = True

                    if self.yaw_aligned:
                        twist.angular.z = 0.0
                        self.last_wz = 0.0
                    else:
                        self.pid_yaw.update(-angle)
                        scale = min(1.0, max(0.45, ang_deg / 8.0))
                        twist.angular.z = common.set_range(
                            self.pid_yaw.output * scale, -w_lim, w_lim)
                    twist.angular.z = self._limit_wz(twist.angular.z, deadzone=0.05)
                    self.wz_slew = old_slew
                else:
                    self.yaw_aligned = False
                    self.align_out_count = 0
                    w_lim = self.speed * self.yaw_w_scale
                    self.pid_dist.update(stay - dist)
                    fwd_cap = self.speed * 0.75
                    if dist < stay + 0.25:
                        fwd_cap = self.speed * 0.5
                    twist.linear.x = common.set_range(
                        self.pid_dist.output, -self.speed * 0.55, fwd_cap)
                    if ang_deg > self.angle_deadband_deg:
                        self.pid_yaw.update(-angle)
                        twist.angular.z = common.set_range(
                            self.pid_yaw.output, -w_lim, w_lim)
                        # 偏角越大前进越慢；>45° 先转向再前进
                        if twist.linear.x > 0.0:
                            turn_scale = max(0.0, 1.0 - ang_deg / 45.0)
                            twist.linear.x *= turn_scale
                    else:
                        twist.angular.z = 0.0
                        self.last_wz = 0.0
                    if abs(twist.angular.z) > 1.0:
                        twist.linear.x *= 0.8
                    twist.angular.z = self._limit_wz(twist.angular.z)

                if abs(twist.linear.x) < 0.015:
                    twist.linear.x = 0.0
                self.mecanum_pub.publish(twist)
            elif self.running_mode == 3:
                max_dist = max(self.threshold * 1.5, 1.2)
                dist, angle = self._pick_track_target(
                    lidar_data, half, max_dist)

                if dist is None:
                    # 丢目标立即停止，不用旧角度继续转。
                    self.last_wz = 0.0
                    self.pid_yaw_guard.clear()
                    self.align_out_count = 0

                    # 短暂遮挡保留关联信息，但不刷新最后观测时间。
                    if time.time() - self.track_stamp > self.track_assoc_hold:
                        self.track_dist = None
                        self.yaw_aligned = False

                    self.mecanum_pub.publish(twist)
                    return

                # 使用当前观测，避免慢滤波造成车身转过头。
                self.track_dist = dist
                self.track_angle = angle
                self.track_stamp = time.time()
                self.track_miss = 0

                ang_deg = abs(math.degrees(angle))

                # 对准后保持停止；偏出 8° 立即重新转（快响应）。
                if self.yaw_aligned:
                    if ang_deg > 8.0:
                        self.align_out_count += 1
                        if self.align_out_count >= 1:
                            self.yaw_aligned = False
                            self.align_out_count = 0
                    else:
                        self.align_out_count = 0
                elif ang_deg <= 4.0:
                    self.yaw_aligned = True
                    self.align_out_count = 0

                if self.yaw_aligned:
                    self.last_wz = 0.0
                else:
                    # 目标在左侧 angle>0 → 左转；比例控制，靠近正前自动减速。
                    twist.angular.z = common.set_range(
                        1.3 * angle, -0.70, 0.70)
                    self.last_wz = twist.angular.z

                self.mecanum_pub.publish(twist)

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        if self.display:
            if self.image_queue.full():
                try:
                    self.image_queue.get_nowait()
                except queue.Empty:
                    pass
            self.image_queue.put(rgb_image)
        self.result_publisher.publish(self.bridge.cv2_to_imgmsg(rgb_image, "rgb8"))

    def destroy_node(self):
        self._display_running = False
        self.heart.destroy()
        super().destroy_node()

def main():
    node = LidarController('lidar_app')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.mecanum_pub.publish(Twist())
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

if __name__ == "__main__":
    main()
