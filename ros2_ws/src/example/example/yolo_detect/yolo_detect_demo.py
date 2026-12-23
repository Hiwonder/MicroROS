import cv2
import os
import time
import queue
import rclpy
import signal
import threading
import numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from interfaces.msg import ObjectInfo, ObjectsInfo
from ultralytics import YOLO

MODEL_ROOTS = [
    '/home/ubuntu/third_party/yolo',
    '/home/ubuntu/third_party/yolo/yolo26',
    '/home/ubuntu/third_party/yolo/yolov11',
]

class Colors:
    def __init__(self):
        hex = ('FF3838', 'FF9D97', 'FF701F', 'FFB21D', 'CFD231', '48F90A', '92CC17', '3DDB86', '1A9334', '00D4BB',
               '2C99A8', '00C2FF', '344593', '6473FF', '0018EC', '8438FF', '520085', 'CB38FF', 'FF95C8', 'FF37C7')
        self.palette = [self.hex2rgb('#' + c) for c in hex]
        self.n = len(self.palette)

    def __call__(self, i, bgr=False):
        c = self.palette[int(i) % self.n]
        return (c[2], c[1], c[0]) if bgr else c

    @staticmethod
    def hex2rgb(h):
        return tuple(int(h[1 + i:1 + i + 2], 16) for i in (0, 2, 4))

colors = Colors()
 
def set_optional_msg_field(msg, field_name, value):
    if hasattr(msg, field_name):
        setattr(msg, field_name, value)

def find_pt_model(model_name):
    if os.path.isfile(model_name):
        return model_name

    filename = model_name if model_name.endswith('.pt') else f'{model_name}.pt'
    for root in MODEL_ROOTS:
        candidate = os.path.join(root, filename)
        if os.path.isfile(candidate):
            return candidate

    for root in MODEL_ROOTS:
        if not os.path.isdir(root):
            continue
        for dirpath, _, files in os.walk(root):
            if filename in files:
                return os.path.join(dirpath, filename)

    search_paths = ', '.join(path for path in MODEL_ROOTS if os.path.isdir(path))
    raise FileNotFoundError(f'YOLO pt model not found: {filename}. Searched: {search_paths}')

def normalize_names(names):
    if isinstance(names, dict):
        return [str(names[key]) for key in sorted(names, key=lambda x: int(x))]
    if isinstance(names, list):
        return [str(name) for name in names]
    return []

class yoloNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.start = self.get_parameter('start').value
        self.image_topic = 'usb_cam/image_raw'
        self.model_name = self.get_parameter('model_name').value
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.model_size = int(self.get_parameter('model_size').value)

        self.nms_threshold = 0.5
        self.fps = 0.0
        model_path = find_pt_model(self.model_name)
        self.model = YOLO(model_path)
        self.classes = normalize_names(self.model.names)
        if self.model_size <= 0:
            self.model_size = int(self.model.overrides.get('imgsz', 640))
        self.get_logger().info(f"Using YOLO model: {model_path}")
        self.get_logger().info(
            f"model:{self.model_name}, task:{self.model.task}, size:{self.model_size}, classes:{len(self.classes)}")

        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)
        self.running = True
        self.prev_time = time.time()

        signal.signal(signal.SIGINT, self.shutdown)

        self.create_service(Trigger, '~/start', self.start_srv_callback)
        self.create_service(Trigger, '~/stop', self.stop_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)

        self.image_sub = self.create_subscription(Image, self.image_topic, self.image_callback, 1)
        self.object_pub = self.create_publisher(ObjectsInfo, '~/object_detect', 1)
        self.result_image_pub = self.create_publisher(Image, '~/image_result', 1)

        threading.Thread(target=self.image_proc, daemon=True).start()

        if self.start:
            self.start_srv_callback(Trigger.Request(), Trigger.Response())

    def get_node_state(self, request, response):
        response.success = True
        return response

    def start_srv_callback(self, request, response):
        self.get_logger().info("Start YOLO detection")
        self.start = True
        response.success = True
        response.message = "Start succeeded"
        return response

    def stop_srv_callback(self, request, response):
        self.get_logger().info("Stop YOLO detection")
        self.start = False
        response.success = True
        response.message = "Stop succeeded"
        return response

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        if self.image_queue.full():
            self.image_queue.get()
        self.image_queue.put(cv_image)

    def shutdown(self, signum, frame):
        self.running = False
        self.get_logger().info("Shutting down YOLO node")

    def image_proc(self):
        while self.running:
            try:
                result_image = self.image_queue.get(timeout=1)
            except queue.Empty:
                continue

            if self.start:
                t_start = time.time()
                
                try:
                    objects_info = ObjectsInfo()
                    h, w = result_image.shape[:2]

                    results = self.model(result_image, imgsz=self.model_size, conf=self.conf_threshold, iou=self.nms_threshold)[0]

                    is_obb = results.obb is not None
                    boxes_data = results.obb if is_obb else results.boxes

                    for box in boxes_data:
                        cls_id = int(box.cls[0])
                        score = float(box.conf[0])
                        cls_name = self.classes[cls_id] if cls_id < len(self.classes) else f"id_{cls_id}"
                        color = colors(cls_id, True)

                        object_info = ObjectInfo()
                        object_info.class_name = cls_name
                        object_info.score = score
                        object_info.width = w
                        object_info.height = h

                        if is_obb:
                            obb_data = box.xywhr[0].cpu().numpy()
                            cx, cy, bw, bh, rad = obb_data
                            angle_deg = int(np.degrees(rad))
                            object_info.box = [int(cx), int(cy), int(bw), int(bh)]
                            set_optional_msg_field(object_info, 'angle', angle_deg)
                            
                            points = box.xyxyxyxy[0].cpu().numpy().astype(int)
                            cv2.polylines(result_image, [points], isClosed=True, color=color, thickness=2)
                            cv2.putText(result_image, f"{cls_name} {angle_deg}deg", tuple(points[0]),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
                        else:
                            x1, y1, x2, y2 = map(int, box.xyxy[0])
                            object_info.box = [x1, y1, x2, y2]
                            set_optional_msg_field(object_info, 'angle', 0)
                            
                            cv2.rectangle(result_image, (x1, y1), (x2, y2), color, 2)
                            cv2.putText(result_image, f"{cls_name}:{score:.2f}", (x1, y1 - 10),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

                        objects_info.objects.append(object_info)

                    t_end = time.time()
                    time_delta = t_end - t_start
                    if time_delta > 0:
                        current_fps = 1.0 / time_delta
                        self.fps = (self.fps * 0.9) + (current_fps * 0.1)

                    cv2.putText(result_image, f"FPS: {self.fps:.1f}", (20, 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)

                    cv2.imshow("yolo_detect_demo", result_image)
                    if cv2.waitKey(1) == 27: 
                        break
                    self.object_pub.publish(objects_info)
                    self.result_image_pub.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))
                except Exception as e:
                    self.get_logger().error(f"Detection error: {e}")
            else:
                self.result_image_pub.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))

def main():
    node = yoloNode('yolo_node')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
