#!/usr/bin/env python3

import os
import cv2
import queue
import rclpy
import threading
import numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import Trigger, SetBool
from interfaces.srv import SetString
from sensor_msgs.msg import CameraInfo, Image
from scipy.spatial.transform import Rotation as R
from ament_index_python.packages import get_package_share_directory
from pupil_apriltags import Detector as AprilDetector
from sdk.common import Heart
from app.obj_loader import OBJ as obj_load

MODEL_PATH = os.path.join(get_package_share_directory('app'), 'models')

TAG_HALF = 1.0
# 角点 TL, TR, BR, BL。X 向右、Y 向上，右手系下 +Z 朝向相机。
# Y 向下时两个平面解的 +Z 都背对相机，重投影更小的那一解会往卡片下方倒扣。
OBJP = np.array([[-TAG_HALF, TAG_HALF, 0],
                 [TAG_HALF, TAG_HALF, 0],
                 [TAG_HALF, -TAG_HALF, 0],
                 [-TAG_HALF, -TAG_HALF, 0]], dtype=np.float32)

# 投影后 XY 足迹约等于 tag 边长（OBJP 全边=2），略小于卡片
MODELS_SCALE = {
    'bicycle': 13.6,
    'fox': 1.1,
    'chair': 290.0,
    'cow': 0.117,
    'wolf': 0.167,
    'rat': 1.18,
    'pirate-ship-fat': 50.0,
    'rectangle': 80.0,
}

MODELS_YAW = {
    'bicycle': 180,
    'fox': 90,
    'chair': -90,
    'cow': 0,
    'wolf': 0,
    'rat': -90,
    'pirate-ship-fat': 0,
    'rectangle': 0,
}

DEFAULT_FACE_COLOR = (0, 200, 255)


class QRCodeDetectNode(Node):
    def __init__(self, name):
        super().__init__(name)

        self.declare_parameter('debug', False)
        self.declare_parameter('display', False)
        self.declare_parameter('default_model', 'fox')
        self.name = name
        self.debug = bool(self.get_parameter('debug').value)
        self.display = bool(self.get_parameter('display').value)
        self.default_model = str(self.get_parameter('default_model').value)

        self.camera_intrinsic = np.array([[500.0, 0.0, 320.0],
                                          [0.0, 500.0, 240.0],
                                          [0.0, 0.0, 1.0]], dtype=np.float64)
        self.dist_coeffs = np.zeros(5, dtype=np.float64)
        self._has_camera_info = False

        self.obj = None
        self.image_sub = None
        self.target_model = None
        self.camera_info_sub = None
        self.is_running = False
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.exit_allowed = True
        self.image_queue = queue.Queue(2)
        self._display_running = True
        self._debug_auto_timer = None
        # 平面 PnP 有两解，帧间锁定避免站立/躺平来回跳
        self._last_R = None
        self._last_t = None
        self._scaled_k_logged = False
        self._size_logged = False
        self._recipe = None
        self._last_tag_id = None

        # 必须解出 tag36h11 的码号。OpenCV 失败时再用 pupil，不用黑框猜测
        _dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        _params = cv2.aruco.DetectorParameters()
        _params.aprilTagQuadDecimate = 1.0
        _params.aprilTagDeglitch = 1
        _params.aprilTagMinWhiteBlackDiff = 2
        # 320x240 上 tag 像素少，放宽周长/阈值阈值
        _params.minMarkerPerimeterRate = 0.02
        _params.adaptiveThreshWinSizeMin = 3
        _params.adaptiveThreshWinSizeMax = 23
        _params.adaptiveThreshWinSizeStep = 4
        self.tag_detector = cv2.aruco.ArucoDetector(_dict, _params)
        self.april = AprilDetector(
            families='tag36h11',
            nthreads=1,
            quad_decimate=1.0,
            quad_sigma=0.8,
            refine_edges=1,
            decode_sharpening=0.25,
        )
        # pupil 绑定把 decode_sharpening 截成整数，0.25 会变成 0，320 上的小码解不出
        self.april.tag_detector_ptr.contents.decode_sharpening = 0.25
        self.april.tag_detector_ptr.contents.quad_sigma = 0.8
        self.april.tag_detector_ptr.contents.quad_decimate = 1.0

        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        self.create_service(SetString, '~/set_model', self.set_model_srv_callback)
        self.heart = Heart(self, self.name + '/heartbeat', 5, self._on_heartbeat_timeout)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)

        if self.display:
            threading.Thread(target=self._display_loop, daemon=True).start()

        self.get_logger().info(
            f'\033[1;32mstart AR (debug={self.debug}, display={self.display})\033[0m')
        if self.debug:
            self._debug_auto_timer = self.create_timer(1.0, self._debug_auto_start)

    def _on_heartbeat_timeout(self, heart):
        if self.debug:
            return
        if self.exit_allowed:
            self.exit_srv_callback(Trigger.Request(), Trigger.Response())

    def _debug_auto_start(self):
        if self._debug_auto_timer is not None:
            self._debug_auto_timer.cancel()
            self.destroy_timer(self._debug_auto_timer)
            self._debug_auto_timer = None
        self.enter_srv_callback(Trigger.Request(), Trigger.Response())
        req = SetString.Request()
        req.data = self.default_model
        self.set_model_srv_callback(req, SetString.Response())

    def get_node_state(self, request, response):
        response.success = True
        return response

    def _display_loop(self):
        while self._display_running:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                continue
            cv2.imshow('qrcode', cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            cv2.waitKey(1)

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'ar enter')
        with self.lock:
            self.obj = None
            self.target_model = None
            self._last_R = None
            self._last_t = None
            self.exit_allowed = True
            if self.image_sub is None:
                self.image_sub = self.create_subscription(
                    Image, 'usb_cam/image_raw', self.image_callback, 1)
            if self.camera_info_sub is None:
                self.camera_info_sub = self.create_subscription(
                    CameraInfo, 'usb_cam/camera_info', self.camera_info_callback, 1)
            self.heart.heartbeat_stamp = 0
            # enter 时直接进入运行，无需再调 set_running
            self.is_running = True
        self.get_logger().info('\033[1;32m%s\033[0m' % 'set_running True')
        response.success = True
        response.message = "Enter succeeded"
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'ar exit')
        with self.lock:
            if not self.exit_allowed:
                response.success = True
                response.message = "Exit blocked"
                return response
            self.exit_allowed = False
            self.obj = None
            self.target_model = None
            self.is_running = False
            self._last_R = None
            self._last_t = None
            try:
                if self.image_sub is not None:
                    self.destroy_subscription(self.image_sub)
                    self.image_sub = None
                if self.camera_info_sub is not None:
                    self.destroy_subscription(self.camera_info_sub)
                    self.camera_info_sub = None
            except Exception as e:
                self.get_logger().error(str(e))
            self.heart.heartbeat_stamp = 0
        response.success = True
        response.message = "Exit succeeded"
        return response

    def set_running_srv_callback(self, request, response):
        with self.lock:
            self.is_running = bool(request.data)
            if not self.is_running:
                self._last_R = None
                self._last_t = None
            self.get_logger().info(
                '\033[1;32m%s\033[0m' % ('set_running ' + str(self.is_running)))
        response.success = True
        response.message = "Running state set successfully"
        return response

    def set_model_srv_callback(self, request, response):
        with self.lock:
            if request.data == "":
                self.target_model = None
                self.obj = None
                self.get_logger().info('\033[1;32m%s\033[0m' % 'set model cleared')
                response.success = True
                response.message = "Model cleared"
                return response

            name = request.data.strip()
            if name not in MODELS_SCALE:
                response.success = False
                response.message = "Unknown model, use: {}".format(
                    ', '.join(sorted(MODELS_SCALE.keys())))
                self.get_logger().error(response.message)
                return response

            model_file = os.path.join(MODEL_PATH, name + '.obj')
            if not os.path.isfile(model_file):
                response.success = False
                response.message = f"Model not found: {model_file}"
                self.get_logger().error(response.message)
                return response
            self.get_logger().info('\033[1;32m%s\033[0m' % "set model {}".format(name))

            self.target_model = name
            obj = obj_load(model_file, swapyz=True)
            obj.faces = obj.faces[::-1]
            new_faces = []
            yaw = MODELS_YAW.get(name, 0)
            rot = R.from_euler('xyz', (0, 0, yaw), degrees=True)
            scale = MODELS_SCALE[name]
            # 自行车 obj 原点在车身外。按缩放后的包围盒中心平移到码面，和其它模型一样落在标签上
            offset = np.zeros(3)
            if name == 'bicycle':
                verts = np.asarray([v[:3] for v in obj.vertices], dtype=np.float64) * scale
                center = (verts.min(axis=0) + verts.max(axis=0)) * 0.5
                offset = np.array([center[0], center[1], 0.0])
            for face in obj.faces:
                face_vertices = face[0]
                points = []
                colors = []
                for vertex in face_vertices:
                    data = obj.vertices[vertex - 1]
                    points.append(data[:3])
                    if name not in ('cow', 'wolf', 'rat'):
                        if len(data) > 3:
                            colors.append(data[3:])
                points = np.asarray(points, dtype=np.float64) * scale - offset
                points = rot.apply(points)
                if len(colors) > 0:
                    color = tuple(255 * np.array(colors[0]))
                else:
                    color = DEFAULT_FACE_COLOR
                new_faces.append((points, color))
            self.obj = new_faces
            self._last_R = None
            self._last_t = None
        response.success = True
        response.message = "Model set successfully"
        return response

    def _select_pose(self, rvecs_list, tvecs_list, errs, pts2d, K, dist):
        center = np.mean(pts2d, axis=0)
        # 标签上沿：TL、TR 的中点。模型 +Z 要朝这边立，朝反方向就是倒扣
        tag_up = (pts2d[0] + pts2d[1]) * 0.5 - center
        tag_up_n = float(np.linalg.norm(tag_up))
        candidates = []
        for rv, tv, err in zip(rvecs_list, tvecs_list, errs):
            Rmat, _ = cv2.Rodrigues(rv)
            t = np.asarray(tv, dtype=np.float64).reshape(3)
            tn = np.linalg.norm(t)
            if tn < 1e-6:
                continue
            # tag +Z 朝向相机：与从码指向相机的方向一致
            facing = -float(np.dot(Rmat[:, 2], t / tn))
            # 码上方一点应比码心更靠近相机（站立而非穿进桌面）
            above = Rmat @ np.array([0.0, 0.0, 0.5]) + t
            stands_up = float(above[2]) < float(t[2])
            reproj = float(np.atleast_1d(err)[0])
            score = facing * 20.0 - reproj
            if stands_up:
                score += 5.0
            if facing < 0.0:
                score -= 50.0
            obj = np.array([[[0.0, 0.0, 0.0]], [[0.0, 0.0, 0.8]]], dtype=np.float32)
            proj, _ = cv2.projectPoints(obj, rv, tv, K, dist)
            proj = proj.reshape(-1, 2)
            model_up = proj[1] - proj[0]
            model_n = float(np.linalg.norm(model_up))
            if tag_up_n > 1.0 and model_n > 0.5:
                align = float(np.dot(model_up, tag_up) / (model_n * tag_up_n))
                if align < 0.0:
                    score -= 40.0
                else:
                    score += 15.0 * align
            if self._last_R is not None:
                # 与上一帧旋转越接近分越高（抑制双解跳变）
                score += 3.0 * float(np.trace(self._last_R.T @ Rmat))
                score -= 0.5 * float(np.linalg.norm(t - self._last_t))
            candidates.append((score, rv, tv, Rmat, t))
        if not candidates:
            rv, tv = rvecs_list[0], tvecs_list[0]
            Rmat, _ = cv2.Rodrigues(rv)
            return rv, tv, Rmat, np.asarray(tv, dtype=np.float64).reshape(3)
        candidates.sort(key=lambda x: x[0], reverse=True)
        _, rv, tv, Rmat, t = candidates[0]
        return rv, tv, Rmat, t

    def _intrinsics(self, width, height):
        if self._has_camera_info:
            K = np.asarray(self.camera_intrinsic, dtype=np.float64)
            cx, cy = float(K[0, 2]), float(K[1, 2])
            if 0.0 < cx < width and 0.0 < cy < height and float(K[0, 0]) > 1.0:
                return K, np.asarray(self.dist_coeffs, dtype=np.float64)
        # 640x480 的 fx=500、主点 (320,240) 能把模型立在码上。图传是 320x240，主点要落到 (160,120)
        sx = float(width) / 640.0
        sy = float(height) / 480.0
        K = np.array([[500.0 * sx, 0.0, 320.0 * sx],
                      [0.0, 500.0 * sy, 240.0 * sy],
                      [0.0, 0.0, 1.0]], dtype=np.float64)
        if not self._scaled_k_logged:
            self._scaled_k_logged = True
            self.get_logger().info(
                f'intrinsics for {width}x{height}: fx={K[0, 0]:.0f} cx={K[0, 2]:.0f} cy={K[1, 2]:.0f}')
        return K, np.zeros(5, dtype=np.float64)

    def _fit_preview(self, image):
        height, width = image.shape[:2]
        if width <= 640 and height <= 480:
            return image
        scale = min(320.0 / width, 240.0 / height)
        size = (max(1, int(round(width * scale))), max(1, int(round(height * scale))))
        return cv2.resize(image, size, interpolation=cv2.INTER_AREA)

    def _pupil_markers(self, gray, min_margin=6.0):
        tags = self.april.detect(np.ascontiguousarray(gray))
        corners = []
        id_list = []
        for tag in tags:
            ham = int(tag.hamming)
            margin = float(tag.decision_margin)
            if ham > 1:
                continue
            # 320 上正常码 margin 也会掉到个位数；错码一般过不了 hamming
            if ham == 1 and margin < 15.0:
                continue
            if margin < min_margin:
                continue
            # pupil 角点顺序和 OpenCV 的 TL,TR,BR,BL 不同
            pts = np.asarray(tag.corners, dtype=np.float32)[[1, 0, 3, 2]]
            corners.append(pts.reshape(1, 4, 2))
            id_list.append(int(tag.tag_id))
        if not corners:
            return None, None
        return corners, np.array(id_list, dtype=np.int32).reshape(-1, 1)

    def _scale_corners(self, corners, scale):
        if corners is None or scale == 1.0:
            return corners
        return [(np.asarray(c, dtype=np.float32) * scale) for c in corners]

    def _unflip_corners(self, corners, width):
        # 水平翻转后的 TL,TR,BR,BL 映回原图，并换回左右顺序
        out = []
        for c in corners:
            pts = np.asarray(c, dtype=np.float32).reshape(4, 2).copy()
            pts[:, 0] = (width - 1) - pts[:, 0]
            pts = pts[[1, 0, 3, 2]]
            out.append(pts.reshape(1, 4, 2))
        return out

    def _detect_view(self, gray):
        try:
            corners, ids = self._pupil_markers(gray)
        except Exception:
            corners, ids = None, None
        if ids is not None:
            return corners, ids
        corners, ids, _rejected = self.tag_detector.detectMarkers(gray)
        if ids is not None and corners:
            return corners, ids
        return None, None

    def _views_320(self, gray):
        # 格子只有几个像素，放到 640x480 再解，角点再缩回 320x240
        up = cv2.resize(gray, (gray.shape[1] * 2, gray.shape[0] * 2), interpolation=cv2.INTER_CUBIC)
        # 对着亮屏幕时标签发灰，用局部亮度把黑白拉回来
        bg = cv2.GaussianBlur(up, (0, 0), 7)
        boost = np.clip(up.astype(np.float32) / np.maximum(bg, 1) * 140.0, 0, 255).astype(np.uint8)
        return up, boost

    def _detect_markers(self, gray):
        h, w = gray.shape[:2]
        if w > 400 and h > 300:
            return self._detect_view(gray)
        up, boost = self._views_320(gray)
        views = (up, boost)
        recipes = []
        if self._recipe is not None:
            recipes.append(self._recipe)
        for flip in (0, 1):
            for vi in (0, 1):
                recipes.append((flip, vi))
        seen = set()
        uw = up.shape[1]
        for flip, vi in recipes:
            if (flip, vi) in seen:
                continue
            seen.add((flip, vi))
            img = views[vi] if flip == 0 else cv2.flip(views[vi], 1)
            corners, ids = self._detect_view(img)
            if ids is None:
                continue
            self._recipe = (flip, vi)
            if flip:
                corners = self._unflip_corners(corners, uw)
            return self._scale_corners(corners, 0.5), ids
        self._recipe = None
        return None, None

    def camera_info_callback(self, msg):
        with self.lock:
            self.camera_intrinsic = np.array(msg.k).reshape(3, -1)
            self.dist_coeffs = np.array(msg.d)
            self._has_camera_info = True

    def image_callback(self, ros_image):
        if not self._size_logged:
            self._size_logged = True
            self.get_logger().info(f'image {ros_image.width}x{ros_image.height}')
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        result_image = np.copy(rgb_image)
        with self.lock:
            try:
                result_image = self.image_proc(rgb_image, result_image)
            except Exception as e:
                self.get_logger().info(str(e))
        result_image = self._fit_preview(result_image)
        if self.display:
            if self.image_queue.full():
                try:
                    self.image_queue.get_nowait()
                except queue.Empty:
                    pass
            self.image_queue.put(result_image)
        self.result_publisher.publish(self.bridge.cv2_to_imgmsg(result_image, "rgb8"))

    def image_proc(self, rgb_image, result_image):
        if not self.is_running or self.target_model is None or self.obj is None:
            return result_image
        gray = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2GRAY)
        corners, ids = self._detect_markers(gray)
        if ids is None:
            return result_image
        tag_id = int(np.asarray(ids).ravel()[0])
        if tag_id != self._last_tag_id:
            self._last_tag_id = tag_id
            self.get_logger().info(f'tag {tag_id}')
        K, dist = self._intrinsics(rgb_image.shape[1], rgb_image.shape[0])
        for i, marker_corners in enumerate(corners):
            pts2d = marker_corners.reshape(4, 2).astype(np.float32)
            thick = max(2, int(rgb_image.shape[1]) // 160)
            cv2.polylines(
                result_image, [pts2d.astype(np.int32)], True, (0, 255, 0), thick)
            # IPPE_SQUARE 在这套 OpenCV 上深度接近 0，320x240 里模型会被投到画面外。IPPE 仍给出平面两解
            ok, rvecs_list, tvecs_list, errs = cv2.solvePnPGeneric(
                OBJP, pts2d, K, dist, flags=cv2.SOLVEPNP_IPPE)
            if not ok or not rvecs_list:
                ok2, rvec, tvec = cv2.solvePnP(OBJP, pts2d, K, dist)
                if not ok2:
                    continue
                rvecs_list, tvecs_list, errs = [rvec], [tvec], [0.0]
            rvecs, tvecs, Rmat, t = self._select_pose(
                rvecs_list, tvecs_list, errs, pts2d, K, dist)
            self._last_R, self._last_t = Rmat, t
            for points, color in self.obj:
                dst, _ = cv2.projectPoints(
                    points.reshape(-1, 1, 3) / 100.0, rvecs, tvecs, K, dist)
                imgpts = dst.astype(int)
                if self.target_model == 'cow':
                    fill = (0, 255, 255)
                elif self.target_model == 'wolf':
                    fill = (255, 255, 0)
                else:
                    fill = color if color is not None else DEFAULT_FACE_COLOR
                cv2.fillConvexPoly(result_image, imgpts, fill)
        return result_image


def main():
    rclpy.init()
    node = QRCodeDetectNode('ar_app')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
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
